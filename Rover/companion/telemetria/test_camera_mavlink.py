"""ROS/MAVLink to HTTP integration on loopback with a simulated phone."""
import json
import os
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from camera_mavlink import Camera, INFO, START, STOP, STATUS, convert_to_bytes, convert_to_rosmsg
from camera_mavlink import mav, Mavlink, qos_profile_sensor_data, rclpy


class Phone(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path != '/mjpeg/status':
            return self.send_error(404)
        self.send_response(200)
        self.end_headers()
        self.wfile.write(json.dumps({'enabled': self.server.enabled}).encode())

    def do_POST(self):
        if self.path not in ('/mjpeg/on', '/mjpeg/off'):
            return self.send_error(404)
        self.server.posts.append(self.path)
        if self.server.fail:
            return self.send_error(503)
        self.server.enabled = self.path.endswith('/on')
        self.send_response(200)
        self.end_headers()


class TestCamera(unittest.TestCase):
    def setUp(self):
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        rclpy.init(domain_id=179)
        self.addCleanup(rclpy.try_shutdown)
        self.phone = ThreadingHTTPServer(('127.0.0.1', 0), Phone)
        self.phone.posts, self.phone.enabled, self.phone.fail = [], False, False
        threading.Thread(target=self.phone.serve_forever, daemon=True).start()
        self.addCleanup(self.phone.server_close)
        self.addCleanup(self.phone.shutdown)
        config = dict(url=f'http://127.0.0.1:{self.phone.server_port}/stream.mjpg',
                      read_timeout_s=.3, width=1088, height=1088)
        self.camera = Camera(config, 88)
        self.addCleanup(self.camera.destroy_node)
        self.addCleanup(self.camera.worker.shutdown)
        self.peer = rclpy.create_node('bancada_camera')
        self.addCleanup(self.peer.destroy_node)
        self.link = mav.MAVLink(None, 255, 190)
        self.rx = []
        self.tx = self.peer.create_publisher(Mavlink, '/uas88/mavlink_source', qos_profile_sensor_data)
        self.peer.create_subscription(Mavlink, '/uas88/mavlink_sink',
                                      lambda f: self.rx.append(self.link.decode(convert_to_bytes(f))),
                                      qos_profile_sensor_data)
        self.until(lambda: self.tx.get_subscription_count() and
                   any(m.get_type() == 'HEARTBEAT' for m in self.rx))

    def until(self, condition):
        deadline = time.monotonic() + 4
        while not condition() and time.monotonic() < deadline:
            rclpy.spin_once(self.camera, timeout_sec=.005)
            rclpy.spin_once(self.peer, timeout_sec=.005)
        self.assertTrue(condition())

    def publish(self, cmd):
        cmd.pack(self.link)
        self.link.seq = (self.link.seq + 1) % 256
        self.tx.publish(convert_to_rosmsg(cmd))

    def command(self, value, p1=0, system=88, component=100):
        self.publish(self.link.command_long_encode(system, component, value, 0, p1, 0, 0, 0, 0, 0, 0))

    def ack(self, command, result=mav.MAV_RESULT_ACCEPTED):
        self.until(lambda: any(m.get_type() == 'COMMAND_ACK' and m.command == command and
                               m.result == result and m.target_system == self.link.srcSystem for m in self.rx))
        self.rx.clear()

    def test_only_executed_camera_commands_toggle(self):
        self.command(START, system=87)
        self.command(START, component=1)
        self.command(mav.MAV_CMD_VIDEO_START_STREAMING)
        self.publish(self.link.mission_item_int_encode(88, 1, 5, 0, START, 0, 1, 0, 0, 0, 0, 0, 0, 0))
        self.command(mav.MAV_CMD_REQUEST_MESSAGE, INFO)
        self.until(lambda: any(m.get_msgId() == INFO for m in self.rx))
        self.assertEqual(self.phone.posts, [])
        self.command(START, 2)
        self.ack(START, mav.MAV_RESULT_DENIED)
        self.command(START)
        self.ack(START)
        self.command(START)
        self.ack(START)
        self.assertEqual(self.phone.posts, ['/mjpeg/on'])
        self.command(mav.MAV_CMD_REQUEST_MESSAGE, STATUS)
        self.until(lambda: any(m.get_msgId() == STATUS and m.video_status == 1 for m in self.rx))
        self.link = mav.MAVLink(None, 88, 1)
        self.publish(self.link.command_int_encode(0, 0, 0, STOP, 0, 0, 0, 0, 0, 0, 0, 0, 0))
        self.ack(STOP)
        self.command(STOP, system=0, component=0)
        self.ack(STOP)
        self.assertFalse(self.phone.enabled)
        self.assertEqual(self.phone.posts, ['/mjpeg/on', '/mjpeg/off'])

    def test_failed_stop_can_be_retried(self):
        self.phone.enabled, self.phone.fail = True, True
        self.command(STOP)
        self.ack(STOP, mav.MAV_RESULT_FAILED)
        self.assertTrue(self.phone.enabled)
        self.phone.fail = False
        self.command(STOP)
        self.ack(STOP)
        self.assertFalse(self.phone.enabled)


if __name__ == '__main__':
    unittest.main()
