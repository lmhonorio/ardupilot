import copy
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
import cv2
import numpy as np
import yaml
from docking_apriltag.config import load
from docking_apriltag.detector import Detector
from docking_apriltag.camera import MjpegCamera
from mission_manager.geometry import fuse

CONFIG=Path(__file__).resolve().parents[3]/'companion/config/docking_apriltag.yaml'


class Tags(unittest.TestCase):
    def setUp(self):
        self.config=load(CONFIG)
        self.detector=Detector(self.config)
        self.station=self.config['registry'][0]
        self.tag=self.station['apriltags'][0]

    def test_requires_commissioning(self):
        with self.assertRaisesRegex(ValueError,'comissionado'):load(CONFIG,control=True)

    def test_rotations_and_duplicate_ids(self):
        for mutate in ('rotation','duplicate','delay'):
            c=yaml.safe_load(CONFIG.read_text())
            if mutate=='rotation':c['camera']['T_base_camera'][0][0]=.7
            elif mutate=='duplicate':c['stations'][0]['tags']*=2
            else:c['camera']['latency_bound_s']=float('nan')
            with tempfile.TemporaryDirectory() as d:
                path=Path(d)/'config.yaml';path.write_text(yaml.safe_dump(c))
                with self.assertRaises(ValueError):load(path)

    def test_detect_actual_apriltag_pixels(self):
        canvas=np.full((1088,1088),255,np.uint8)
        marker=(cv2.aruco.generateImageMarker(self.detector.dictionary,0,300)
                if hasattr(cv2.aruco,'generateImageMarker') else cv2.aruco.drawMarker(self.detector.dictionary,0,300))
        canvas[300:600,400:700]=marker
        self.assertEqual(set(self.detector.detect(canvas)),{0})
        self.assertFalse(self.detector.detect(np.full_like(canvas,255)))

    def project(self,forward,right,yaw):
        T=np.eye(4);c,s=math.cos(yaw),math.sin(yaw)
        T[:3,:3]=[[c,-s,0],[s,c,0],[0,0,1]];T[:3,3]=[forward,-right,0]
        Tct=np.linalg.inv(self.detector.Tbc)@T@np.asarray(self.tag['T_station_tag'])
        h=self.tag['size_m']/2
        obj=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],float)
        return cv2.projectPoints(obj,cv2.Rodrigues(Tct[:3,:3])[0],Tct[:3,3],self.detector.K,self.detector.D)[0].reshape(4,2)

    def test_pose_axes_station_and_camera_offsets(self):
        for f,r,y in [(1.2,.13,.12),(.4,-.08,-.15),(2.,.2,.2)]:
            prior=dict(forward=f,right=r,normal_yaw=y)
            result=self.detector.pose(self.project(f,r,y),self.tag,prior)
            for key,value in prior.items():self.assertAlmostEqual(result[key],value,places=5)

    def test_divergent_lidar_and_tiny_marker_rejected(self):
        with self.assertRaises(ValueError):self.detector.pose(self.project(1.2,.1,.1),self.tag,dict(forward=4,right=0,normal_yaw=0))
        with self.assertRaises(ValueError):self.detector.pose(np.array([[0,0],[8,0],[8,8],[0,8]]),self.tag)

    def test_other_station_never_identifies(self):
        station=dict(self.station,apriltags=[dict(self.tag,id=1)])
        marker=(cv2.aruco.generateImageMarker(self.detector.dictionary,0,300)
                if hasattr(cv2.aruco,'generateImageMarker') else cv2.aruco.drawMarker(self.detector.dictionary,0,300))
        canvas=np.full((1088,1088),255,np.uint8);canvas[300:600,300:600]=marker
        with self.assertRaises(ValueError):self.detector.observe(canvas,station)

    def test_fusion_stationary_and_consistency_gates(self):
        lp=dict(forward=1.,right=.1,normal_yaw=.1,stamp=10.,rms=.01,n=100)
        tag=dict(forward=1.05,right=.12,normal_yaw=.12,stamp=10.,reprojection_px=.1,
                 identity_ok=True,stationary=True,source='apriltag')
        fused=fuse(lp,tag,10.1)
        self.assertEqual(fused['fusion'],'lidar_apriltag')
        self.assertLessEqual(abs(fused['forward']-lp['forward']),.015)
        self.assertEqual(fuse(lp,dict(tag,stationary=False),10.1)['fusion'],'apriltag_not_trusted')
        self.assertEqual(fuse(lp,dict(tag,forward=2),10.1)['fusion'],'apriltag_divergent')
        self.assertEqual(fuse(lp,dict(tag,stamp=9),10.1)['fusion'],'apriltag_not_trusted')
        with self.assertRaises(ValueError):fuse(dict(lp,stamp=9),tag,10.1)

    def test_camera_stale_receipt_rejected(self):
        import threading
        camera=MjpegCamera.__new__(MjpegCamera);camera.config=self.config['camera']
        camera.lock=threading.Lock();camera.frame=np.zeros((8,8,3),np.uint8)
        camera.received=time.monotonic()-3;camera.sequence=1;camera.error=''
        with self.assertRaises(ValueError):camera.snapshot()

    def test_mjpeg_reconnect_and_resolution_gate(self):
        import http.server,threading
        ok,jpeg=cv2.imencode('.jpg',np.zeros((16,16,3),np.uint8));assert ok
        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                self.send_response(200);self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame');self.end_headers()
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'+jpeg.tobytes()+b'\r\n')
            def log_message(self,*args):pass
        server=http.server.ThreadingHTTPServer(('127.0.0.1',0),Handler)
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        c=dict(self.config['camera'],url='http://127.0.0.1:%d/video'%server.server_port,width=16,height=16,reconnect_s=.1,manage_stream=False)
        camera=MjpegCamera(c)
        try:
            until=time.monotonic()+3
            while camera.sequence<3 and time.monotonic()<until:time.sleep(.03)
            self.assertGreaterEqual(camera.sequence,3)
        finally:camera.close()
        wrong=MjpegCamera(dict(c,width=32))
        try:
            time.sleep(.3)
            with self.assertRaises(ValueError):wrong.snapshot()
            self.assertEqual(wrong.sequence,0)
        finally:wrong.close();server.shutdown();server.server_close()


if __name__=='__main__':unittest.main()
