#!/usr/bin/env python3
"""Visualizador RTSP/TCP com OpenCV, reconexao e diagnostico sem janela."""
import argparse
import json
import os
import threading
import time
from urllib.parse import urlsplit

# The VS Code Snap exports GTK/GIO paths incompatible with system OpenCV/Qt.
# Clean only this process's graphics paths; do not modify ROS or shell setup.
for variable in ('GTK_EXE_PREFIX', 'GTK_PATH', 'GTK_IM_MODULE_FILE',
                 'GDK_PIXBUF_MODULE_FILE', 'GDK_PIXBUF_MODULEDIR', 'GIO_MODULE_DIR',
                 'QT_PLUGIN_PATH', 'QT_QPA_PLATFORM_PLUGIN_PATH'):
    if '/snap/' in os.environ.get(variable, ''):
        os.environ.pop(variable, None)

# Force interleaved TCP to match the server, before importing OpenCV.
os.environ['OPENCV_FFMPEG_CAPTURE_OPTIONS'] = 'rtsp_transport;tcp'
import cv2
import numpy as np


class Receiver:
    def __init__(self, url, retry):
        self.url = url
        self.retry = retry
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.frame = None
        self.stamp = 0.
        self.status = 'Conectando...'
        self.frames = 0
        self.connections = 0
        self.thread = threading.Thread(target=self.run, daemon=True)

    def state(self, message):
        with self.lock:
            changed = message != self.status
            self.status = message
            self.frame = None
        if changed:
            print(message, flush=True)

    def run(self):
        try:
            while not self.stop.is_set():
                capture = None
                try:
                    capture = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG, [
                        cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 3000,
                        cv2.CAP_PROP_READ_TIMEOUT_MSEC, 2000])
                    if not capture.isOpened():
                        self.state('Aguardando publicacao RTSP; tentando novamente...')
                    else:
                        connected = False
                        while not self.stop.is_set():
                            ok, frame = capture.read()
                            if not ok:
                                self.state('Transmissao interrompida; reconectando...')
                                break
                            with self.lock:
                                if not connected:
                                    self.connections += 1
                                    connected = True
                                    print('Recebendo video.', flush=True)
                                self.frame = frame
                                self.stamp = time.monotonic()
                                self.frames += 1
                                self.status = 'Ao vivo'
                except cv2.error as error:
                    self.state('Erro no decodificador; reconectando...')
                    print(str(error), flush=True)
                finally:
                    if capture is not None:
                        capture.release()
                self.stop.wait(self.retry)
        finally:
            self.stop.set()

    def snapshot(self):
        with self.lock:
            return self.frame, self.stamp, self.status, self.frames, self.connections


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('url', nargs='?', default='rtsp://127.0.0.1:9001/mqtt')
    parser.add_argument('--retry', type=float, default=2., help='Intervalo de reconexao em segundos')
    parser.add_argument('--duration', type=float, default=0., help='Duracao em segundos; 0 = continuo')
    parser.add_argument('--sem-janela', action='store_true', help='Decodifica e conta frames, sem interface')
    args = parser.parse_args()
    parsed = urlsplit(args.url)
    if parsed.scheme != 'rtsp' or not parsed.hostname or any(c in args.url for c in '\r\n'):
        parser.error('Informe rtsp://host:porta/caminho')
    if not np.isfinite(args.retry) or args.retry < .1 or not np.isfinite(args.duration) or args.duration < 0:
        parser.error('--retry deve ser >= 0.1 e --duration >= 0, ambos finitos')
    receiver = Receiver(args.url, args.retry)
    title = 'Rover - Video RTSP'
    print('Visualizador RTSP/TCP. Q, Esc, fechar janela ou Ctrl+C para sair.', flush=True)
    print('Sem video? Confira a publicacao no servidor e o caminho do stream.', flush=True)
    if not args.sem_janela:
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, 960, 540)
    start = time.monotonic()
    receiver.thread.start()
    try:
        while not receiver.stop.is_set():
            if args.duration and time.monotonic()-start >= args.duration:
                break
            if args.sem_janela:
                receiver.stop.wait(.1)
                continue
            frame, stamp, status, _, _ = receiver.snapshot()
            if frame is None or time.monotonic()-stamp > 2:
                shown = np.zeros((360, 640, 3), dtype=np.uint8)
                if frame is not None:
                    status = 'Sem frames recentes; aguardando...'
                cv2.putText(shown, status, (15, 170), cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1)
            else:
                shown = frame  # Latest decoded frame only; no unbounded display queue.
            cv2.imshow(title, shown)
            if cv2.waitKey(30) & 255 in (27, ord('q'), ord('Q')):
                break
            if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        receiver.stop.set()
        receiver.thread.join(timeout=7)
        if not args.sem_janela:
            cv2.destroyAllWindows()
    _, _, _, frames, connections = receiver.snapshot()
    print(json.dumps({'frames': frames, 'connections': connections, 'elapsed_s': round(time.monotonic()-start, 2)}))
    return 1 if args.sem_janela and args.duration and frames == 0 else 0


if __name__ == '__main__':
    raise SystemExit(main())
