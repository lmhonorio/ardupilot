import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from destino_apriltag import localizar, medir, ponto_de_parada, synchronized_scan
from docking_apriltag.config import load
from envio_xy import Envio
from parede_dock import calibrar_parede, face_overlay
import ordem_xy
from servidor import Map, load_points, save_map

PROFILE = Path(__file__).resolve().parents[2]/'companion/config/docking_apriltag.yaml'


class DestinoAprilTag(unittest.TestCase):
    def setUp(self):
        self.cfg = load(PROFILE)
        self.camera = self.cfg['camera']
        self.camera['K'] = [[900., 0., 544.], [0., 900., 544.], [0., 0., 1.]]
        self.camera['T_base_camera'] = [[0,0,1,.1], [-1,0,0,.02], [0,-1,0,.3], [0,0,0,1]]
        self.lidar = np.array([.06, 0., .2])
        # The physical center is deliberately off the camera and wall-normal axes.
        y, z = np.meshgrid(np.linspace(.215,.345,16), np.linspace(.035,.165,16))
        self.body = np.column_stack([np.full(y.size,2.),y.ravel(),z.ravel()])
        corners = np.array([[2,.36,.18],[2,.20,.18],[2,.20,.02],[2,.36,.02]])
        transform = np.array(self.camera['T_base_camera'])
        optical = (corners + self.lidar-transform[:3,3]) @ transform[:3,:3]
        self.pixels = cv2.projectPoints(optical,np.zeros(3),np.zeros(3),
                                        np.array(self.camera['K']),None)[0].reshape(4,2)
        self.center = np.array([2., .28, .1])

    def test_plano_montagem_invertida_e_recuo_no_segmento(self):
        pose = [3., -4., .1, 0.]
        yaw = .21
        imu = Rotation.from_euler('xyz', [.12,-.14,.71])
        flip = np.diag([1.,-1.,-1.])
        rotation = flip @ imu.as_matrix() @ flip @ Rotation.from_euler('z',yaw).as_matrix()
        xyz = self.body @ rotation.T + pose[:3]
        outside = np.array([[-1.,0.,0.],[2.,1.,.1]]) @ rotation.T + pose[:3]
        scan = (12., np.vstack((xyz,outside)), pose, imu.as_quat())
        measured, patch_points, outline, depth = medir(scan,self.pixels,self.camera,np.array(self.camera['T_base_camera'])[:3,3]-self.lidar,-1,yaw)
        self.assertEqual(depth, 'MID360')
        expected = rotation @ self.center + pose[:3]
        np.testing.assert_allclose(measured, expected, atol=1e-6)
        np.testing.assert_allclose(patch_points, xyz, atol=1e-5)
        expected_corners=np.array([[2,.36,.18],[2,.20,.18],[2,.20,.02],[2,.36,.02]])
        np.testing.assert_allclose(outline, expected_corners @ rotation.T + pose[:3], atol=1e-6)
        goal = ponto_de_parada(pose, measured)
        self.assertAlmostEqual(math.dist(goal,expected[:2]), .5)
        self.assertAlmostEqual(math.dist(goal,pose[:2])+.5, math.dist(expected[:2],pose[:2]))
        with self.assertRaisesRegex(ValueError,'menos de 50'):
            ponto_de_parada(pose, [3.3,-4.,7.])

    def test_quatro_cantos_com_lidar_esparso_apenas_para_previa(self):
        pose = [0.,0.,0.,0.]
        points = np.array([self.center, [2,1,.1], [1, .28,.1]])
        scan = 12., points, pose, [0.,0.,0.,1.]
        origin = np.asarray(self.camera['T_base_camera'])[:3,3]-self.lidar
        with self.assertRaisesRegex(ValueError,'cobertura'):
            medir(scan,self.pixels,self.camera,origin,1,0.)
        center, patch_points, outline, depth = medir(scan,self.pixels,self.camera,origin,1,0.,preview_size=.16)
        self.assertEqual(depth,'câmera')
        np.testing.assert_allclose(center,self.center,atol=1e-6)
        np.testing.assert_allclose(patch_points,[self.center],atol=1e-5)
        self.assertEqual(np.shape(outline),(4,3))

    def dock_faces(self):
        width, height = 1., .9
        y,z=np.meshgrid(np.linspace(-width/2,width/2,32)+self.center[1],
                        np.linspace(-height/2,height/2,28)+self.center[2])
        back=np.column_stack([np.full(y.size,2.),y.ravel(),z.ravel()])
        x=np.linspace(1.,2.,32)[None,:]+np.zeros_like(z)
        sides=[np.column_stack([x.ravel(), np.full(y.size,edge),z.ravel()])
               for edge in (self.center[1]-width/2,self.center[1]+width/2)]
        return back, *sides

    def test_calibrar_fundo_com_pose_optica_deslocada(self):
        back,left,right=self.dock_faces()
        pts=np.vstack([back,left,right])
        angle=Rotation.from_euler('zyx',[.65,.075,.02]).as_matrix()
        offset=np.array([-3.,2.,.2])
        world=pts@angle.T+offset
        target=self.center@angle.T+offset
        guess=(self.center+[-.55,.18,.15])@angle.T+offset
        wall=calibrar_parede(world[world[:,2]>.2], [world], offset,guess,.16)
        np.testing.assert_allclose(wall['center'], target,atol=.025)
        outline=self.body[[0,15,255,240]]@angle.T+offset
        overlay=face_overlay(wall,world,[],outline,.16)
        corners=np.array(overlay['corners'])
        np.testing.assert_allclose(corners.mean(axis=0),wall['center'])
        normal=np.cross(wall['across'],wall['up'])
        np.testing.assert_allclose((corners-target)@normal,0.,atol=.015)
        self.assertAlmostEqual(np.linalg.norm(corners[0]-corners[1]),.16)
        with self.assertRaisesRegex(ValueError,'incompleto'):
            calibrar_parede(back,[back,left],np.zeros(3),self.center,.16)
        with self.assertRaisesRegex(ValueError,'incompleto'):
            calibrar_parede(pts,[],np.zeros(3),self.center,.16)

    def test_confirmacao_no_mapa_exige_direcao_da_tag_e_fundo(self):
        from parede_dock import confirmar_parede_cadastrada
        back,left,right = self.dock_faces()
        pts=np.vstack([back,left,right])
        wall=calibrar_parede(pts,[pts],np.zeros(3),self.center,.16)
        measured=confirmar_parede_cadastrada(wall,[back],np.zeros(3),self.center,registrada=True)
        np.testing.assert_allclose(measured['center'],self.center,atol=.025)
        with self.assertRaisesRegex(ValueError,'laterais'):
            confirmar_parede_cadastrada(wall,[back],np.zeros(3),self.center)
        with self.assertRaisesRegex(ValueError,'Direção'):
            confirmar_parede_cadastrada(wall,[pts],np.zeros(3),self.center+[0,1,0],registrada=True)
        with self.assertRaisesRegex(ValueError,'fundo'):
            confirmar_parede_cadastrada(wall,[left],np.zeros(3),self.center,registrada=True)

    def test_parede_nao_inclui_baia_vizinha(self):
        back,left,right = self.dock_faces()
        neighbor = np.vstack([back, left]) + [0.,-1.,0.]
        cloud = np.vstack([back,left,right,neighbor])
        wall = calibrar_parede(cloud,[cloud],np.zeros(3),self.center,.16)
        self.assertAlmostEqual(wall['width_m'],1.,delta=.03)
        np.testing.assert_allclose(wall['center'],self.center,atol=.025)

    def test_intervalo_da_camera_com_relogios_distintos(self):
        live = Map(keep_tag_scans=True)
        now = time.monotonic()
        offset = 1000.
        ts = now+offset
        live.pose = [1.,2.,0.,.1]
        for dt in [-.1,0.,.1]:
            live.pose_samples.append((ts+dt,live.pose))
        live.tag_scans.append((ts,None,live.pose,None))
        nav = SimpleNamespace(lock=threading.Lock(), clock=(now,offset,offset+.01))
        self.assertEqual(synchronized_scan(live,nav,now,.08,live.collection)[0],ts)
        live.pose_samples.append((ts-.02,[1.1,2.,0.,.1]))
        with self.assertRaisesRegex(ValueError,'parado'):
            synchronized_scan(live,nav,now,.08,live.collection)
        with self.assertRaisesRegex(ValueError,'coleta'):
            synchronized_scan(live,nav,now,.08,'outra')

    def test_imagem_ate_mapa_persistido_e_ordem_recebida(self):
        # Render one real dictionary ID onto the projected tag quadrilateral.
        dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        marker=(cv2.aruco.generateImageMarker(dictionary,0,160) if hasattr(cv2.aruco,'generateImageMarker')
                else cv2.aruco.drawMarker(dictionary,0,160))
        H=cv2.getPerspectiveTransform(np.float32([[0,0],[159,0],[159,159],[0,159]]),
                                      self.pixels.astype('f4'))
        image=cv2.warpPerspective(marker,H,(1088,1088),borderValue=255)
        with TemporaryDirectory() as folder:
            root=Path(folder)
            cfg=self.cfg.copy()
            cfg.pop('registry')
            cfg['validated']=True
            cfg['camera']['latency_bound_s']=.1
            cfg['camera']['position_from_lidar_m']=(np.array(self.camera['T_base_camera'])[:3,3]-self.lidar).tolist()
            profile=root/'measured.yaml'
            profile.write_text(yaml.safe_dump(cfg))
            live=Map(inverted=False,keep_tag_scans=True)
            live.pose=[0.,0.,0.,0.]
            live.pose_stamp=time.time()
            live.pose_time=live.updated=time.monotonic()
            live.cells={i:p for i,p in enumerate(self.body)}
            samples=[(live.pose_stamp+dt,self.body,live.pose,[0,0,0,1]) for dt in [-.35,0.]]
            live.tag_scans.append((live.pose_stamp,np.vstack(self.dock_faces()),live.pose,[0,0,0,1]))
            with patch('destino_apriltag.MjpegCamera') as camera, patch(
                    'destino_apriltag.synchronized_scan', side_effect=samples):
                camera.return_value.snapshot.side_effect=[(image,time.monotonic(),i) for i in [1,2]]
                tag, overlay=localizar(profile,live,None,live.collection)
            self.assertEqual(tag['id'],0)
            np.testing.assert_allclose(tag['center'], self.center, atol=.008)
            goal=ponto_de_parada(live.pose,tag['center'])
            with patch.object(threading.Thread,'start'):
                client=Envio('rover@teste',root)
            client.last_seen=time.monotonic()
            meta,points,track=client.prepare(live,goal,live.collection)
            meta['apriltag']=tag
            track['tag_overlay']=overlay
            pi=root/'pi'
            pi.mkdir()
            def receive(args,payload):
                return json.dumps(ordem_xy.receive(payload,args[-1])).encode()
            with patch.object(ordem_xy,'ROOT',pi),patch.object(client,'remote_command',receive):
                client.deliver(meta,points,track,save_map)
            sent,xyz=ordem_xy.decode((pi/(meta['id']+'.xy')).read_bytes())
            self.assertEqual(sent['apriltag']['id'],0)
            self.assertEqual(sent['goal'],goal)
            saved = json.loads((root/(meta['map']+'.json')).read_text())
            self.assertEqual(saved['docking'], sent)
            self.assertEqual(saved['tag_overlay'], overlay)
            self.assertTrue(overlay['points'])
            self.assertEqual(overlay['depth'], 'parede')
            np.testing.assert_equal(xyz,load_points(root/(meta['map']+'.ply')))
