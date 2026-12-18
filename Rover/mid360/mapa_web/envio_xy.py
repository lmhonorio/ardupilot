"""Cliente de entrega e consulta. Nenhum setpoint passa por esta conexão."""
import cobertura
import hashlib
import json
import math
import os
import re
from pathlib import Path
import shlex
import subprocess
import threading
import time
import uuid

from ordem_xy import ACTIVE, atomic, docking_points, encode, station_geometry


class RemoteOrders:
    def __init__(self, remote):
        self.ssh = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4',
                    '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2', '--', remote]

    def remote_command(self, args, payload=None):
        cmd = ['docker', 'exec', '-i', 'rover-docking-xy',
               '/opt/rover/Rover/companion/entrypoint.sh', 'python', '/opt/mapa/ordem_xy.py', *args]
        try:
            result = subprocess.run(self.ssh + [shlex.join(cmd)], input=payload or b'',
                                    capture_output=True, timeout=65)
        except (OSError, subprocess.SubprocessError) as exc:
            raise ValueError('Sem confirmação da Raspberry; confira o estado da ordem') from exc
        if result.returncode:
            detail = result.stderr.decode(errors='replace').splitlines()
            raise ValueError(detail[-1] if detail else 'Ordem sem confirmação')
        return result.stdout


class Envio(RemoteOrders):
    def __init__(self, remote, folder):
        from evidencias_docking import CAMERA_URL, SAMSUNG_URL, EvidenciasDocking, sincronizar
        super().__init__(remote)
        self.folder = Path(folder)
        self.evidence = EvidenciasDocking(self.folder / 'evidencias_docking',
                                         os.getenv('ROVER_DOCK_CAMERA_URL', CAMERA_URL),
                                         os.getenv('ROVER_CAMERA_URL', SAMSUNG_URL))
        self.lock = threading.RLock()
        self.current = {}
        self.generation = 0
        self.transmitting = None
        self.last_seen = 0.
        self.stop = threading.Event()
        threading.Thread(target=self.monitor, daemon=True).start()
        threading.Thread(target=sincronizar, args=(remote, self.evidence.folder, self.stop),
                         name='copiar-fotos-docking', daemon=True).start()

    def monitor(self):
        while not self.stop.is_set():
            # One short query, including after restarting the desktop. The Pi is authoritative.
            with self.lock:
                generation = self.generation
            try:
                # stat and cat the same inode: the executor atomically replaces status.json.
                probe = ("test \"$(docker inspect -f '{{.State.Running}}' rover-docking-xy)\" = true"
                         " && exec 3< ~/rover_apriltag/docking-xy/status.json"
                         " && modified=$(stat -Lc %Y /proc/self/fd/3)"
                         " && echo $(( $(date +%s) - modified )) && cat <&3")
                proc = subprocess.run(self.ssh + [probe],
                                      capture_output=True, timeout=7, check=True)
                age, payload = proc.stdout.split(b'\n', 1)
                state = json.loads(payload)
                state['report_age_s'] = int(age)
                with self.lock:
                    if not self.transmitting and generation == self.generation:
                        self.current, self.last_seen = state, time.monotonic()
                self.evidence.observe(state, int(age))
            except (OSError, ValueError, subprocess.SubprocessError):
                pass
            self.stop.wait(1.5)

    def view(self):
        with self.lock:
            return dict(self.transmitting or self.current,
                        online=time.monotonic()-self.last_seen < 6)

    def available(self):
        state = self.view()
        if not state['online']:
            raise ValueError('Aguardando confirmação do executor na Raspberry')
        if state.get('state') in (*ACTIVE, 'enviando'):
            raise ValueError('Uma manobra já está em andamento na Raspberry')

    def prepare(self, live, goal, collection, *, key=None, reference_only=False):
        with self.lock, live.lock:
            self.available()
            if (not isinstance(goal, list) or len(goal) != 2 or
                    not all(type(x) in (float,int) and math.isfinite(x) for x in goal)):
                raise ValueError('Destino X,Y inválido')
            if (collection != live.collection or live.updated is None or not live.pose or
                    time.monotonic()-min(live.updated, live.pose_time) > 2):
                raise ValueError('Selecione o ponto na coleta ao vivo com nuvem e odometria recentes')
            if math.dist(goal, live.pose[:2]) > 30:
                raise ValueError('Escolha um destino a até 30 m')
            meta = dict(version=1, id=uuid.uuid4().hex, collection=collection, frame='camera_init',
                        stamp=live.pose_stamp, pose=list(live.pose), sign=live.axis_sign,
                        origin=live.lidar_origin.tolist(), yaw=live.yaw_offset,
                        exclusion=live.exclusion, goal=goal,
                        floor_runs=cobertura.runs(live.floor_cells | live.reference_floor))
            if key is not None:
                meta.update(map_id=key, wall=live.dock_wall(key), stable_seconds=live.stable_seconds)
            points = None if reference_only else live.visible_points()
            if points is not None and len(points) < 45:
                raise ValueError('Aguardando pontos suficientes no mapa')
            self.generation += 1
            self.transmitting = dict(id=meta['id'], goal=goal, state='enviando')
            return meta, points, dict(pose=list(live.pose), trail=list(live.trail),
                                      radius=live.search_radius, exclusion=live.exclusion,
                                      mounting='invertida' if live.axis_sign < 0 else 'normal')

    def finish_transfer(self):
        with self.lock:
            self.generation += 1
            self.transmitting = None

    def deliver(self, meta, points, track, save_map, *, archive_only=False):
        try:
            if archive_only:
                meta.update(station_geometry(meta))
                meta['approach_points'] = docking_points(meta['goal'], meta.get('wall'))
            name = save_map(self.folder, points, meta.get('map_id') if archive_only else None)
            meta['map'] = name
            atomic(self.folder/(name+'.json'), json.dumps(dict(track, map_id=meta.get('map_id'), docking=meta)).encode())
            if 'map_id' in meta:
                data = encode(dict(meta, kind='mapa'), points)
                digest = hashlib.sha256(data).hexdigest()
                args = ['cadastrar', digest]
                if archive_only:
                    args.append('--substituir')
                reply = json.loads(self.remote_command(args, data))
                if (archive_only or not reply.get('preserved')) and reply['sha256'] != digest:
                    raise ValueError('Revisão de mapa não confirmada')
                if archive_only:
                    info = f"estação {meta.get('tag_id',meta['map_id'])} · {len(meta.get('stations') or [1])} destino(s) de recarga"
                    return f"Mapa {reply['map_id']} salvo no PC ({name}.ply) e na Raspberry · {info}."
            data = encode(meta, points)
            digest = hashlib.sha256(data).hexdigest()
            reply = json.loads(self.remote_command(['receber', digest], data))
            with self.lock:
                self.current = reply
            return 'Mapa e destino recebidos pela Raspberry. Ordem ' + meta['id']
        finally:
            self.finish_transfer()

    def use_saved(self, meta):
        try:
            result = json.loads(self.remote_command(['usar-mapa'], json.dumps(meta, allow_nan=False).encode()))
            with self.lock:
                self.current = result
            return f"Mapa {meta['map_id']} aberto na Raspberry. Ordem {result['id']} recebida."
        finally:
            self.finish_transfer()

    def wall(self, key):
        from servidor import load_points
        reply = json.loads(self.remote_command(['parede', str(key)]))
        name = reply.get('name') or ''
        if re.fullmatch(r'[0-9]{8}-[0-9]{6}-[a-f0-9]{8}(?:-id-[0-9]+)?', name):
            path = self.folder/(name+'.ply')
            if path.exists():
                return reply['wall'], load_points(path)
        return reply['wall'], None

    def cancel(self):
        state = self.view()
        if state.get('state') not in ACTIVE:
            raise ValueError('Nenhuma manobra confirmada para cancelar')
        self.remote_command(['cancelar', state['id']])
