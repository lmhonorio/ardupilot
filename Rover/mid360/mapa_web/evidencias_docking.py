"""Fotografias da estação ao terminar cada entrada e cópia das evidências para o PC."""
import io
import fcntl
import json
from http.client import HTTPException
import logging
import os
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time
from urllib.request import urlopen

from PIL import Image


CAMERA_URL = 'http://192.168.1.5/docker'
SAMSUNG_URL = 'http://192.168.1.161:8080/stream.mjpg'
MAX_BYTES = 8 * 1024 * 1024
MAX_AGE = 20


def primeiro_jpeg(url):
    deadline = time.monotonic() + 4
    buf = bytearray()
    with urlopen(url, timeout=3) as response:
        if response.headers.get_content_type() not in ('image/jpeg', 'multipart/x-mixed-replace'):
            raise ValueError('A câmera da estação não retornou JPEG ou MJPEG')
        start = -1
        while time.monotonic() < deadline and len(buf) < MAX_BYTES:
            previous = len(buf)
            data = response.read1(min(65536, MAX_BYTES - previous))
            if not data:
                break
            buf.extend(data)
            if start < 0:
                start = buf.find(b'\xff\xd8', max(0, previous-1))
            if start >= 0:
                end = buf.find(b'\xff\xd9', max(start+2, previous-1))
                if end >= 0:
                    jpeg = bytes(buf[start:end+2])
                    with Image.open(io.BytesIO(jpeg), formats=('JPEG',)) as image:
                        image.load()
                    return jpeg
    raise ValueError('A câmera encerrou ou excedeu o limite sem um JPEG completo')


class EvidenciasDocking:
    def __init__(self, folder, url, samsung_url=None):
        self.folder = Path(folder)
        self.url = url
        self.samsung_url = samsung_url
        self.last_job = None

    def observe(self, state, age):
        job = state.get('id')
        outcome = state.get('state')
        if (outcome not in ('concluída', 'interrompida') or state.get('kind', 'xy') not in ('xy', 'docking')
                or not isinstance(job, str) or not re.fullmatch('[0-9a-f]{32}', job)
                or not 0 <= age < MAX_AGE):
            return
        name = job if outcome == 'concluída' else job+'-interrompida'
        if name == self.last_job:
            return
        self.last_job = name
        deadline = time.monotonic()+MAX_AGE-age
        if self.samsung_url and state.get('kind') == 'docking':
            threading.Thread(target=self.capture, args=(name+'-samsung', deadline, self.samsung_url),
                             name='foto-samsung', daemon=True).start()
        thread = threading.Thread(target=self.capture, args=(name, deadline),
                                  name='foto-docking', daemon=True)
        thread.start()
        return thread

    def capture(self, job, deadline, url=None):
        photo = self.folder / f'{job}.jpg'
        for attempt in range(3):
            if time.monotonic() >= deadline:
                break
            try:
                self.folder.mkdir(parents=True, exist_ok=True)
                if photo.is_file():
                    return
                jpeg = primeiro_jpeg(url or self.url)
                if time.monotonic() >= deadline:
                    break
                with tempfile.NamedTemporaryFile(dir=self.folder, suffix='.tmp', delete=False) as tmp:
                    try:
                        tmp.write(jpeg)
                        tmp.flush()
                        os.fchmod(tmp.fileno(), 0o644)  # Remote SSH reader copies from the container volume.
                        os.fsync(tmp.fileno())
                        # Do not replace an existing photo even if two PC sessions see the event.
                        os.link(tmp.name, photo)
                    finally:
                        Path(tmp.name).unlink(missing_ok=True)
                print(f'Evidência de docking salva em {photo}', flush=True)
                return
            except FileExistsError:
                return
            except (OSError, ValueError, EOFError, HTTPException, Image.DecompressionBombError) as exc:
                logging.warning('Foto do docking %s, tentativa %d: %s', job, attempt+1, exc)
                if attempt < 2:
                    time.sleep(1)
        logging.error('Tentativa de docking %s terminou sem foto da estação', job)

def copiar_fotos(remote, folder):
    if not re.fullmatch(r'[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+', remote):
        raise ValueError('Endereço SSH inválido para sincronizar evidências')
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    pattern = re.compile(r'[a-f0-9]{32}(?:-interrompida)?(?:-samsung)?\.jpg')
    existing = [p.name for p in folder.glob('*.jpg') if pattern.fullmatch(p.name)]
    # Publish complete files only; a concurrent local capture keeps its original.
    with tempfile.TemporaryDirectory(dir=folder, prefix='.recebendo-') as stage:
        subprocess.run([
            'rsync', '-rt', '--compare-dest='+str(folder.resolve()), '--exclude-from=-',
            '--include=*.jpg', '--include=logsdedocking.txt', '--include=ensaio-*.json', '--exclude=*',
            '-e', 'ssh -o BatchMode=yes -o ConnectTimeout=4 -o ServerAliveInterval=3 -o ServerAliveCountMax=2',
            '--', remote+':rover_apriltag/docking-xy/evidencias_docking/', stage+'/'
        ], input=''.join(name+'\n' for name in existing).encode(),
           capture_output=True, timeout=60, check=True)
        staged_log = Path(stage)/'logsdedocking.txt'
        manifests = list(Path(stage).glob('ensaio-*.json'))
        if staged_log.exists() or manifests:
            # The web server and the desktop photo service can sync simultaneously.
            folder_fd = os.open(folder, os.O_RDONLY)
            try:
                fcntl.flock(folder_fd, fcntl.LOCK_EX)
                local_log = folder/staged_log.name
                if staged_log.exists() and (not local_log.exists() or staged_log.stat().st_size >= local_log.stat().st_size):
                    staged_log.replace(local_log)
                for manifest in manifests:
                    final = folder/manifest.name
                    if not final.exists() or json.loads(manifest.read_bytes())['revisao'] > json.loads(final.read_bytes())['revisao']:
                        manifest.replace(final)
            finally:
                os.close(folder_fd)
        for photo in Path(stage).glob('*.jpg'):
            if pattern.fullmatch(photo.name):
                try:
                    os.link(photo, folder/photo.name)
                    print(f'Evidência de docking recebida em {folder/photo.name}', flush=True)
                except FileExistsError:
                    pass


def sincronizar(remote, folder, stop):
    """Recover original frames after a disconnect, even if other jobs ran meanwhile."""
    warned = False
    while not stop.is_set():
        try:
            copiar_fotos(remote, folder)
            warned = False
        except (OSError, subprocess.SubprocessError) as exc:
            if not warned:
                logging.warning('Sincronização das fotos da Raspberry pendente: %s', exc)
            warned = True
        stop.wait(5 if not warned else 15)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Copiar fotos originais do docking para este PC.')
    parser.add_argument('remote')
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    sincronizar(args.remote, args.folder, threading.Event())
