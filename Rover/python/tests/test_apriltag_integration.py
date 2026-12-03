"""Integration selection and freshness gates, with no ROS/MAVLink traffic."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch,MagicMock
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'python'))
from mission_manager.perception import Perception
from docking_apriltag.config import load
spec=importlib.util.spec_from_file_location('tag_stack',ROOT/'companion/stack.py')
stack=importlib.util.module_from_spec(spec);spec.loader.exec_module(stack)


class Integration(unittest.TestCase):
    def test_profile_selects_apriltag_instead_of_no_qr(self):
        config=yaml.safe_load((ROOT/'companion/config/simulation.yaml').read_text())
        config['docking_vision_config']='/config/docking_apriltag.yaml'
        command=dict(stack.commands(config,Path('/data/test')))['manager']
        self.assertIn('--vision-config',command)
        self.assertNotIn('--no-qr',command)

    def test_backend_selects_http_without_ros_camera_or_pan_tilt(self):
        c=yaml.safe_load((ROOT/'companion/config/docking_apriltag.yaml').read_text())
        c['validated']=True;c['camera']['latency_bound_s']=.2
        with tempfile.TemporaryDirectory() as temp:
            file=Path(temp)/'tags.yaml';file.write_text(yaml.safe_dump(c))
            with patch('mission_manager.perception.ros.get_param',return_value=False), \
                 patch('mission_manager.perception.Sensores'),patch('mission_manager.perception.threading.Thread'), \
                 patch('docking_apriltag.camera.MjpegCamera') as http, \
                 patch('docking_apriltag.detector.Detector'), \
                 patch('mission_manager.perception.ros.node'), \
                 patch('docking_apriltag.debug_image.DebugImage'), \
                 patch('mission_manager.perception.DockingCamera') as old:
                p=Perception(NS(),'/rover','/cloud','/odom',vision_config=str(file))
                http.assert_not_called();old.assert_not_called()
                self.assertIsNone(p.joints)
                self.assertFalse(hasattr(p,'pan'))
                p.close();http.assert_not_called()

    def test_no_tag_cannot_authorize_entry_or_exit(self):
        import threading
        p=Perception.__new__(Perception);p.lock=threading.Lock();p.tag_config={'camera':{'max_frame_age_s':.5}}
        p.lidar=dict(forward=1,right=0,normal_yaw=0,stamp=10,rms=.01,n=100)
        p.qr=None;p.wall=time.monotonic();p.error='';p.points=[]
        with self.assertRaisesRegex(ValueError,'AprilTag'):p.snapshot()
        p.qr=dict(received_wall=time.monotonic()-1)
        with self.assertRaisesRegex(ValueError,'AprilTag'):p.snapshot()


if __name__=='__main__':unittest.main()
