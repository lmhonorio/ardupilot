"""Exercise the Samsung HTTP contract with independent read-only consumers."""
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time
import unittest

import cv2
import numpy as np

from docking_apriltag.camera import MjpegCamera


class CameraPower(unittest.TestCase):
    def test_readers_never_switch_phone(self):
        enabled = False
        clients = 0
        posts = []
        lock = threading.Lock()
        jpeg = cv2.imencode('.jpg', np.zeros((16,16,3), np.uint8))[1].tobytes()

        class Phone(BaseHTTPRequestHandler):
            def do_POST(self):
                nonlocal enabled
                if self.path not in ('/mjpeg/on', '/mjpeg/off'):
                    return self.send_error(404)
                with lock:
                    enabled = self.path.endswith('/on')
                    posts.append(self.path)
                self.send_response(200)
                self.end_headers()

            def do_GET(self):
                nonlocal clients
                if self.path == '/mjpeg/status':
                    with lock:
                        data = json.dumps(dict(enabled=enabled, clients=clients)).encode()
                    self.send_response(200)
                    self.end_headers()
                    self.wfile.write(data)
                    return
                if self.path != '/stream.mjpg':
                    return self.send_error(404)
                with lock:
                    if not enabled:
                        return self.send_error(503)
                    clients += 1
                try:
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.end_headers()
                    while enabled:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'+jpeg+b'\r\n')
                        time.sleep(.02)
                except OSError:
                    pass
                finally:
                    with lock:
                        clients -= 1

            def log_message(self, *args):
                pass

        server = ThreadingHTTPServer(('127.0.0.1', 0), Phone)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        config = dict(url=f'http://127.0.0.1:{server.server_port}/stream.mjpg',
                      read_timeout_s=.5, reconnect_s=.05, width=16, height=16)
        def open_reader():
            reader = MjpegCamera(config)
            self.addCleanup(reader.close)
            deadline = time.monotonic()+3
            while not reader.sequence and time.monotonic() < deadline:
                time.sleep(.02)
            self.assertGreater(reader.sequence, 0)
            return reader
        # The stream may be unavailable on boot, then enabled by MAVLink.
        stopped = MjpegCamera(config)
        self.addCleanup(stopped.close)
        time.sleep(.15)
        self.assertFalse(enabled)
        self.assertEqual(posts, [])
        stopped.close()
        enabled = True
        first = open_reader()
        second = open_reader()
        first.close()
        self.assertTrue(enabled)
        deadline = time.monotonic()+1
        while clients != 1 and time.monotonic() < deadline:
            time.sleep(.02)
        self.assertEqual(clients, 1)
        second.close()
        self.assertTrue(enabled)
        self.assertEqual(posts, [])
