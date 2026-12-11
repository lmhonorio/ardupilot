"""Bounded MJPEG reader. Receipt time is NOT a sensor exposure timestamp."""
import threading
import time
import urllib.request
import cv2
import numpy as np


class MjpegCamera:
    def __init__(self, config):
        self.config = config
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.frame = None
        self.received = 0.
        self.sequence = 0
        self.error = 'Aguardando imagem'
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        # Capture commands own the phone's power, including during reconnection.
        while not self.stop.is_set():
            try:
                self.read_stream()
            except Exception as error:
                with self.lock:
                    self.frame = None
                    self.error = str(error)
            self.stop.wait(self.config['reconnect_s'])

    def read_stream(self):
        with urllib.request.urlopen(self.config['url'], timeout=self.config['read_timeout_s']) as response:
            if 'multipart/x-mixed-replace' not in response.headers.get('Content-Type', '').lower():
                raise ValueError('Servidor nao retornou MJPEG multipart')
            buffer = b''
            last_frame = time.monotonic()
            while not self.stop.is_set():
                data = response.read1(65536)
                if not data:
                    raise EOFError('Servidor encerrou o MJPEG')
                buffer += data
                if len(buffer) > 8*1024*1024:
                    raise ValueError('JPEG excede 8 MiB ou stream invalido')
                while True:
                    start = buffer.find(b'\xff\xd8')
                    end = buffer.find(b'\xff\xd9', start+2) if start >= 0 else -1
                    if end < 0:
                        break
                    encoded, buffer = buffer[start:end+2], buffer[end+2:]
                    frame = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        continue
                    if frame.shape[:2] != (self.config['height'], self.config['width']):
                        raise ValueError('Resolucao MJPEG difere da calibracao')
                    last_frame = time.monotonic()
                    with self.lock:
                        self.frame = frame
                        self.received = last_frame
                        self.sequence += 1
                        self.error = ''
                if time.monotonic()-last_frame > self.config['read_timeout_s']:
                    raise ValueError('Sem JPEG completo recente')

    def snapshot(self):
        with self.lock:
            frame, received, seq, error = self.frame, self.received, self.sequence, self.error
        if frame is None or time.monotonic()-received > self.config['max_frame_age_s']:
            raise ValueError('Camera MJPEG indisponivel/desatualizada: '+error)
        return frame, received, seq

    def close(self, *, wait=True):
        self.stop.set()
        if wait:
            self.thread.join()
