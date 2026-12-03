import hashlib
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
import uuid

import numpy as np

from localizacao_xy import Localizacao, command, transform
import ordem_xy


class OrdemXY(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(180)
        u = rng.uniform(-2, 2, 2000)
        z = rng.uniform(0, 1.6, 2000)
        self.map = np.vstack((np.column_stack((u, np.full(len(u), 2.), z)),
                              np.column_stack((np.full(len(u), 2.), u, z))))
        self.meta = dict(version=1, frame='camera_init', collection=uuid.uuid4().hex,
                         id=uuid.uuid4().hex, stamp=time.time(), origin=[0,0,0],
                         goal=[1,0], pose=[0,0,0,0], sign=1, yaw=0, exclusion=0)

    def test_registro_corrige_pose_e_comando_converge(self):
        scan = transform(self.map, [.09, -.1, .04])
        pose, residual = Localizacao(self.map).match(scan, [.09,-.1,0,.04], 0)
        np.testing.assert_allclose(pose, [0,0,0,0], atol=.035)
        self.assertLess(residual,.035)
        for target in ([1,0], [-.8,.35], [.03,-.7]):
            p = list(pose)
            for _ in range(5000):
                v, w, dist = command(p, target)
                if v == w == 0:
                    break
                p[0] += .05*v*math.cos(p[3])
                p[1] += .05*v*math.sin(p[3])
                p[3] += .05*w
            self.assertLessEqual(dist,.02)

    def test_recusa_sem_sobreposicao_ou_so_piso(self):
        ref = Localizacao(self.map)
        with self.assertRaises(ValueError):
            ref.match(self.map+[6,6,0], [0,0,0,0], 0)
        flat = self.map.copy()
        flat[:, 2] = 0
        with self.assertRaises(ValueError):
            Localizacao(flat).match(flat, [0,0,0,0], 0)

    def test_web_salva_e_envia_nuvem_inteira(self):
        import json
        import threading
        from envio_xy import Envio
        from servidor import DISPLAY_LIMIT, Map, load_points, save_map

        with tempfile.TemporaryDirectory() as folder:
            pc, pi = Path(folder)/'pc', Path(folder)/'pi'
            pc.mkdir()
            pi.mkdir()
            with patch.object(threading.Thread, 'start'):
                client = Envio('rover@teste', pc)
            client.current = {'state': 'livre'}
            client.last_seen = time.monotonic()
            live = Map()
            live.pose = [0., 0., 0., 0.]
            live.updated = live.pose_time = time.monotonic()
            live.pose_stamp = time.time()
            live.cells = {k: [k*.1, 0., 0.] for k in range(DISPLAY_LIMIT + 1)}
            meta, points, track = client.prepare(live, [1., 0.], live.collection)
            def deliver(args, payload):
                return json.dumps(ordem_xy.receive(payload, args[-1])).encode()
            with patch.object(ordem_xy, 'ROOT', pi), patch.object(client, 'remote_command', deliver):
                client.deliver(meta, points, track, save_map)
            manifest, remote = ordem_xy.decode((pi/(meta['id']+'.xy')).read_bytes())
            self.assertEqual(len(remote), DISPLAY_LIMIT + 1)
            np.testing.assert_array_equal(remote, load_points(pc/(meta['map']+'.ply')))
            saved = json.loads((pc/(meta['map']+'.json')).read_text())
            self.assertEqual(saved['docking'], manifest)
            self.assertEqual(manifest['goal'], [1., 0.])

    def test_entrega_atomica_unica_e_cancelamento(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(ordem_xy, 'ROOT', Path(folder)):
            payload = ordem_xy.encode(self.meta, self.map)
            digest = hashlib.sha256(payload).hexdigest()
            with self.assertRaises(ValueError):
                ordem_xy.receive(payload[:-100], digest)
            self.assertEqual(ordem_xy.status()['state'], 'livre')
            first = ordem_xy.receive(payload, digest)
            self.assertEqual(ordem_xy.receive(payload, digest), first)
            other = ordem_xy.encode(dict(self.meta, id=uuid.uuid4().hex), self.map)
            with self.assertRaisesRegex(ValueError, 'manobra'):
                ordem_xy.receive(other, hashlib.sha256(other).hexdigest())
            with self.assertRaises(ValueError):
                ordem_xy.cancel('outra')
            ordem_xy.cancel(first['id'])
            self.assertTrue((Path(folder)/(first['id']+'.cancel')).exists())
            _, restored = ordem_xy.decode((Path(folder)/(first['id']+'.xy')).read_bytes())
            np.testing.assert_array_equal(restored, self.map.astype('<f4'))

    def test_cadastro_sem_movimento_e_ativacao_em_outra_origem(self):
        wall = dict(center=[2,0,.4], across=[0,-1,0], up=[0,0,1], width_m=1.,height_m=.8)
        meta = dict(self.meta, kind='mapa', map_id=0, stable_seconds=10, wall=wall)
        data = ordem_xy.encode(meta, self.map)
        digest = hashlib.sha256(data).hexdigest()
        with tempfile.TemporaryDirectory() as folder, patch.object(ordem_xy, 'ROOT', Path(folder)):
            ordem_xy.store_map(data, digest)
            self.assertEqual(ordem_xy.status()['state'], 'livre')
            # 90-degree session rotation plus translation and a vertical origin offset.
            live = dict(self.meta, id=uuid.uuid4().hex, pose=[4,5,1,math.pi/2],
                        collection=uuid.uuid4().hex, map_id=0, tag_id=0,
                        wall=dict(wall,center=[4,7,1.4],across=[1,0,0]))
            for bad in (dict(live,map_id=1),dict(live,tag_id=1),
                        dict(live,wall=dict(live['wall'],width_m=2.))):
                with self.assertRaises(ValueError):
                    ordem_xy.activate_saved(bad)
            self.assertEqual(ordem_xy.status()['state'], 'livre')
            reply = ordem_xy.activate_saved(live)
            command, cloud = ordem_xy.decode((Path(folder)/(reply['id']+'.xy')).read_bytes())
            np.testing.assert_allclose(command['goal'], [4,6.5])
            np.testing.assert_allclose(cloud, np.c_[4-self.map[:,1],5+self.map[:,0],1+self.map[:,2]], atol=1e-6)
            self.assertEqual(command['reference_sha256'], digest)
            np.testing.assert_allclose(command['approach_points'], [[4,1.5],[4,3.5],[4,6.5]])

            # A saved charging point follows the same rigid transform as the cloud.
            for gps in [dict(source='unavailable', latitude=None, longitude=None),
                        dict(source='mavros', latitude=-21., longitude=-43.)]:
                charge = dict(xy=[1.5,.2], gps=gps)
                data = ordem_xy.encode(dict(meta, charging_point=charge, goal=charge['xy']), self.map)
                ordem_xy.store_map(data, hashlib.sha256(data).hexdigest(), replace_wall=True)
                target, _ = ordem_xy.prepared_reference(live)
                np.testing.assert_allclose(target['goal'], [3.8,6.5])
                self.assertEqual(target['home_gps'], gps)
                for p, length in zip(target['approach_points'], [5,3,0]):
                    self.assertAlmostEqual(math.dist(p, target['goal']), length)
                    axis = np.array(target['goal'])-live['wall']['center'][:2]
                    np.testing.assert_allclose(p, target['goal']+axis*length/np.linalg.norm(axis))

    def test_entrada_em_tres_etapas_a_partir_de_varios_rumos(self):
        from localizacao_xy import Percurso
        for x,y,yaw in [(0.,0.,0.), (2.,2.,-1.), (-7.,.4,2.8), (-3.,0.,0.)]:
            with self.subTest(pose=(x,y,yaw)):
                pose = [x,y,0.,yaw]
                path = Percurso([0.,0.], [.5,0.,.4])
                visited = []
                for tick in range(4000):
                    index = path.index
                    v,w,d,done = path.step(pose, tick*.05)
                    if path.index != index:
                        visited.append((index, math.dist(pose[:2], path.points[index])))
                    if done:
                        break
                    pose[0] += v*math.cos(pose[3])*.05
                    pose[1] += v*math.sin(pose[3])*.05
                    pose[3] += w*.05
                self.assertTrue(done)
                self.assertEqual([i for i, _ in visited], [0,1])
                self.assertTrue(all(d<=.12 for _,d in visited))
                self.assertLessEqual(d,.02)
        with self.assertRaisesRegex(ValueError, 'eixo'):
            Percurso([0.,0.], [0.,0.,.4])


    def test_sobrescrever_mapa_preserva_referencia_calibrada(self):
        wall = dict(center=[2,0,.4], across=[0,-1,0], up=[0,0,1], width_m=1., height_m=.8)
        original = dict(self.meta, kind='mapa', map_id=0, stable_seconds=10, wall=wall)
        old = ordem_xy.encode(original, self.map)
        new = ordem_xy.encode(dict(original, collection=uuid.uuid4().hex, wall=None), self.map + 1)
        old_hash, new_hash = (hashlib.sha256(data).hexdigest() for data in (old, new))
        with tempfile.TemporaryDirectory() as tmp, patch.object(ordem_xy, 'ROOT', Path(tmp)):
            folder = Path(tmp)/'mapas'
            ordem_xy.store_map(old, old_hash)
            with self.assertRaisesRegex(ValueError, 'parede cadastrada'):
                ordem_xy.store_map(new, new_hash)
            self.assertEqual((folder/'0.xy').read_bytes(), old)
            for _ in range(2):
                response = ordem_xy.store_map(new, new_hash, replace_wall=True)
                self.assertEqual(response, dict(map_id=0, sha256=new_hash, dock=False))
            self.assertEqual((folder/'0.xy').read_bytes(), new)
            self.assertEqual((folder/'anteriores'/f'0-{old_hash}.xy').read_bytes(), old)
            with self.assertRaisesRegex(ValueError, 'mapa 0 na Raspberry está salvo sem a parede'):
                ordem_xy.prepared_reference(dict(original, tag_id=0))
            self.assertEqual(ordem_xy.status()['state'], 'livre')

    def test_grava_recarga_no_pc_e_na_pi_e_preserva_em_ordem_xy(self):
        import json
        import threading
        from envio_xy import Envio
        from servidor import save_map

        with tempfile.TemporaryDirectory() as tmp, patch.object(threading.Thread, 'start'):
            folder = Path(tmp)
            pi = folder/'pi'
            pi.mkdir()
            client = Envio('rover@teste', folder)
            def remote(args, payload):
                if args[0] == 'cadastrar':
                    result = ordem_xy.store_map(payload, args[1], replace_wall=args[2:] == ['--substituir'])
                else:
                    self.assertEqual(args[0], 'receber')
                    result = ordem_xy.receive(payload, args[1])
                return json.dumps(result).encode()
            meta = dict(self.meta, map_id=0, stable_seconds=10)
            with patch.object(ordem_xy, 'ROOT', pi), patch.object(client, 'remote_command', remote):
                for xy, lat in [([1., 2.], -21.), ([2., 3.], -22.)]:
                    charge = dict(xy=xy, source='manual', gps=dict(latitude=lat, longitude=-43., datum='WGS84', source='manual'))
                    saved = dict(meta, charging_point=charge, goal=xy)
                    client.deliver(saved, self.map, {}, save_map, archive_only=True)
                    local = json.loads((folder/(saved['map']+'.json')).read_text())['docking']
                    current = (pi/'mapas/0.xy').read_bytes()
                    target, _ = ordem_xy.decode(current)
                    self.assertEqual(local['charging_point'], charge)
                    self.assertEqual(target['charging_point'], charge)
                    self.assertEqual(target['goal'], xy)
                self.assertEqual(ordem_xy.status()['state'], 'livre')
                client.deliver(dict(meta), self.map, {}, save_map)
                self.assertEqual((pi/'mapas/0.xy').read_bytes(), current)

    def test_frenagem_sem_girar_apos_cruzar(self):
        from localizacao_xy import Aproximacao
        for final, success in [(1.015,True),(1.08,False)]:
            control = Aproximacao([1.,0.], [1.5,0.,0.])
            control.step([0.,0.,0.,0.], 1.)
            self.assertGreater(control.step([.96,0.,0.,0.], 2.)[0],0.)
            for t in (2.1,2.4,2.7):
                self.assertEqual(control.step([final,0.,0.,0.], t)[:2],(0.,0.))
            if success:
                self.assertTrue(control.step([final,0.,0.,0.],3.)[-1])
            else:
                with self.assertRaisesRegex(ValueError,'fora da tolerância'):
                    control.step([final,0.,0.,0.],3.)

    def test_estabilidade_por_voxel_com_relogio_do_sensor(self):
        from types import SimpleNamespace as NS
        from servidor import Map
        live = Map(stable_seconds=10.)
        stamp = NS(sec=1,nanosec=0)
        scan = NS(header=NS(frame_id='camera_init',stamp=stamp))
        for t in range(1,13):
            stamp.sec = t
            points = [[1.,2.,.4]]
            if t<5 or t>9:
                points.append([3.,2.,.4])
            with patch('common.ros_cloud.cloud_xyz', return_value=np.array(points)):
                live.add(scan)
            self.assertEqual(len(live.snapshot()),int(t>11))
        live.reset(live.collection)
        self.assertFalse(live.pending or live.cells)

    def test_comando_missao_exige_item_final_tipo_timeout_e_id(self):
        from types import SimpleNamespace as Msg
        from missao_tag import marker
        item = dict(command=42702,frame=2,param1=42.,param2=0.,param3=0.,param4=0.,
                    x_lat=0.,y_long=0.,z_alt=0.)
        plan = Msg(current_seq=1,waypoints=[Msg(**dict(item,command=16)),Msg(**item)])
        self.assertEqual(marker(plan)[0],0)
        plan.current_seq=0
        self.assertIsNone(marker(plan))
        plan.current_seq=1
        for changes in (dict(command=16),dict(param1=0.),dict(param2=10.),dict(param3=-1.),
                        dict(param3=.5),dict(param3=1e7)):
            plan.waypoints[-1] = Msg(**dict(item,**changes))
            self.assertIsNone(marker(plan))

    def test_guided_enable_final_seleciona_estacao_pela_camera(self):
        from types import SimpleNamespace as Msg
        from missao_tag import marker, matches_handoff, visible_station
        wp = Msg(command=92, frame=2, param1=1.,param2=0.,param3=0.,param4=0.,
                 x_lat=0.,y_long=0.,z_alt=0.)
        plan = Msg(current_seq=1,waypoints=[Msg(**dict(vars(wp),command=16)),wp])
        key, token = marker(plan)
        self.assertIsNone(key)
        plan.waypoints[0].x_lat = -22.
        plan.waypoints[0].z_alt = 142.
        self.assertEqual(marker(plan)[1], token)
        self.assertTrue(matches_handoff(plan, dict(map_id=7,mission_token=token)))
        self.assertFalse(matches_handoff(plan, dict(map_id=7,mission_token='outra')))
        wp.param1=0.
        self.assertIsNone(marker(plan))
        wp.param1=1.
        plan.current_seq=0
        self.assertIsNone(marker(plan))
        self.assertEqual(visible_station({0:(7.,None,7.),7:(5.,None,9.1)},10.),7)
        self.assertIsNone(visible_station({0:(7.,None,7.)},10.))
        with self.assertRaisesRegex(ValueError,'Várias'):
            visible_station({0:(9.8,None,9.8),7:(9.9,None,9.9)},10.)

    def test_tag_congelada_exige_imobilidade_desde_a_imagem(self):
        from missao_tag import stationary_window
        scans = [(i/10.,None,[0.,0.,0.,0.],[0.,0.,0.,1.]) for i in range(41)]
        self.assertEqual(stationary_window(scans,1.,.5,4.1)[-1][0],4.)
        for invalid in (scans[7:],scans[:9]+scans[18:],
                        scans[:20]+[(2.,None,[.08,0.,0.,0.],scans[20][3])]+scans[21:],
                        scans[:20]+[(2.,None,scans[20][2],[0.,0.,.1,.994987])]+scans[21:]):
            with self.assertRaises(ValueError):
                stationary_window(invalid,1.,.5,4.1)
        with self.assertRaises(ValueError):
            stationary_window(scans,1.,.5,5.)
