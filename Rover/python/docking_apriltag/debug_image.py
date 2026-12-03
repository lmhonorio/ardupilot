"""Bounded, subscriber-driven JPEG visualization; never commands the vehicle."""
import threading
import time
import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage
from rclpy.qos import qos_profile_sensor_data


class DebugImage:
    def __init__(self, node, config):
        options = config.get('debug_image', {})
        self.node = node
        self.width = int(options.get('width', 640))
        self.hz = float(options.get('hz', 5))
        self.quality = int(options.get('jpeg_quality', 75))
        if not 64 <= self.width <= 1920 or not .1 <= self.hz <= 15 or not 10 <= self.quality <= 95:
            raise ValueError('debug_image: width/hz/jpeg_quality fora dos limites')
        self.pub = node.create_publisher(CompressedImage,
            options.get('topic', '/docking/debug/image/compressed'), qos_profile_sensor_data)
        self.known = {t['id'] for s in config['registry'] for t in s['apriltags']}
        self.lock = threading.Lock()
        self.pending = None
        self.last = 0.
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def submit(self, frame, detections):
        now = time.monotonic()
        if self.pub.get_subscription_count() == 0 or now-self.last < 1/self.hz:
            return
        self.last = now
        # Frame owns its storage and is never modified by the detector.
        with self.lock:
            self.pending = (frame, detections, self.node.get_clock().now().to_msg(), now)

    def _run(self):
        while not self.done.wait(.01):
            with self.lock:
                item, self.pending = self.pending, None
            if item is None or self.pub.get_subscription_count() == 0:
                continue
            frame, detections, stamp, received = item
            if time.monotonic()-received > .5:
                continue
            try:
                scale = min(1., self.width/frame.shape[1])
                out = cv2.resize(frame, (round(frame.shape[1]*scale), round(frame.shape[0]*scale)))
                for tag_id, corners in detections.items():
                    pts = np.rint(corners*scale).astype(np.int32)
                    color = (0,255,0) if tag_id in self.known else (0,165,255)
                    cv2.polylines(out, [pts], True, color, 2)
                    x,y = pts[0]
                    cv2.putText(out, 'ID %s'%tag_id, (max(0,x),max(18,y-8)),
                        cv2.FONT_HERSHEY_SIMPLEX,.6,color,2)
                cv2.putText(out, 'AprilTag: %d | visualizacao'%len(detections), (10,25),
                    cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),1)
                ok, encoded = cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY,self.quality])
                if ok:
                    msg = CompressedImage()
                    msg.header.stamp = stamp  # Processing time, NOT camera exposure time.
                    msg.header.frame_id = 'docking_camera_optical'
                    msg.format = 'bgr8; jpeg compressed bgr8'
                    msg.data = encoded.tobytes()
                    self.pub.publish(msg)
            except Exception as exc:
                self.node.get_logger().warning('Imagem de debug: %s'%exc)

    def close(self):
        self.done.set()
        self.thread.join(timeout=2)
        self.node.destroy_publisher(self.pub)
