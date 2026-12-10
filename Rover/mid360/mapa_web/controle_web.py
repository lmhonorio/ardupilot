import json
import math
import os
from pathlib import Path
import re
import select
import shlex
import subprocess
import tempfile
import threading
import time
from envio_xy import Envio
from filtro_movimento import FiltroColeta
from ordem_xy import ACTIVE, docking_points


def waypoint_gps(goal, pose, geo):
    from missions.geometry import gps_offset
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    distance = math.hypot(dx, dy)
    if distance > 30:
        raise ValueError('Escolha um destino a até 30 m.')
    # Map yaw increases to the left. Geographic bearing increases to the right.
    bearing = math.radians(geo['heading']) + pose[3] - math.atan2(dy, dx)
    lat, lon = gps_offset(geo['lat'], geo['lon'], distance * math.cos(bearing),
                          distance * math.sin(bearing))
    return lat, (lon + 180) % 360 - 180


def mission_message(process, timeout):
    if not select.select([process.stdout], [], [], timeout)[0]:
        raise ValueError('Sem resposta da missão. Confira a lista na Cube antes de usar AUTO.')
    line = process.stdout.readline()
    if not line:
        raise ValueError('A conexão de missão encerrou. Confira a lista na Cube antes de usar AUTO.')
    data = json.loads(line)
    if 'error' in data:
        raise ValueError(data['error'])
    return data


def save_mission(folder, backup):
    folder.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', prefix='antes-auto-', suffix='.waypoints',
                                     dir=folder, delete=False) as file:
        file.write('QGC WPL 110\n')
        for seq, item in enumerate(backup['rows']):
            frame, command, *params, autocontinue = item
            fields = [seq, int(seq == backup['current']), frame, command, *params, int(autocontinue)]
            file.write('\t'.join(map(str, fields)) + '\n')
        file.flush()
        os.fsync(file.fileno())
    return file.name


class Navigation:
    def __init__(self, live, args):
        self.live=live
        self.lock=threading.RLock()
        self.onboard = None
        self.ready=False
        self.guided_wait = 'Aguardando estado da Cube'
        self.clock=None
        self.geo = {}
        self.geo_time = 0.
        self.auto_busy = False
        self.auto_result = ''
        self.message='Visualização'
        self.next_probe=0.
        self.process=None
        self.closed=threading.Event()
        self.mapping_filter = FiltroColeta()
        self.mapping_enabled = False
        if args.navegar or getattr(args, 'offline', True) is False:
            self.remote = os.environ['ROVER_REMOTE']
            if not re.fullmatch(r'[a-zA-Z0-9_.]+@[a-zA-Z0-9_.-]+',self.remote):
                raise ValueError('Destino SSH inválido.')
            if args.navegar:
                self.backup_dir = Path(getattr(args, 'pasta', Path.home()/'MapasRover')) / 'missoes'
                self.onboard = Envio(self.remote, self.backup_dir.parent)
            self.supervisor = threading.Thread(target=self.supervise, name='mapscan-telemetria', daemon=True)
            self.supervisor.start()

    def supervise(self):
        while not self.closed.is_set():
            try:
                self.reconnect_if_closed()
            except OSError as exc:
                with self.lock:
                    self.message = f'Telemetria SSH indisponível: {exc}'
            self.closed.wait(1.)

    def reconnect_if_closed(self):
        with self.lock:
            if not hasattr(self, 'remote') or self.closed.is_set():
                return
            if time.monotonic() < self.next_probe:
                return
            if self.process is not None:
                if self.worker.is_alive():
                    return
                self.process.stdin.close()
                self.process.stdout.close()
                if self.process.poll() is None:
                    self.process.terminate()
                try:
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
            self.next_probe = time.monotonic()+5.
            code = Path(__file__).with_name('saida_mavros.py').read_text()
            cmd = 'docker exec -i rover-telemetria-mavros-1 /opt/rover/Rover/companion/entrypoint.sh python -u -c '+shlex.quote(code)
            self.process=subprocess.Popen(['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=10',
                '-o','ServerAliveInterval=5','-o','ServerAliveCountMax=3',
                self.remote,cmd],stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0)
            self.clock = None
            self.geo = {}
            self.guided_wait = 'Aguardando estado da Cube'
            self.message='Aguardando MAVROS, GUIDED e armamento manual'
            self.worker=threading.Thread(target=self.run,daemon=True)
            self.worker.start()

    def pose_wait_reason(self):
        now=time.monotonic()
        if self.live.pose is None:
            return 'Aguardando a primeira posição do FAST-LIO'
        if self.clock is None or now-self.clock[0]>8:
            return 'Aguardando sincronização com a Raspberry'
        if not 0 <= now-self.live.pose_time < .6:
            return 'O PC está aguardando nova odometria do FAST-LIO'
        _,low,high=self.clock
        if now+low-self.live.pose_stamp < -.1:
            return 'O horário da odometria está à frente do relógio estimado da Raspberry'
        upper_age = now+high-self.live.pose_stamp
        if upper_age >= .8:
            return f'Odometria atrasada (idade estimada de até {upper_age:.2f} s, limite 0,80 s)'
        return ''

    def fresh(self):
        return not self.pose_wait_reason()

    @property
    def goal(self):
        state = self.onboard.view() if self.onboard else {}
        return state.get('goal') if state.get('state') in (*ACTIVE, 'enviando') else None

    def gps_wait_reason(self):
        if time.monotonic() - self.geo_time > 2 or not self.geo:
            return 'Aguardando telemetria GPS da Raspberry'
        reason = self.geo.get('reason') or self.pose_wait_reason()
        if reason:
            return reason
        if self.live.pose_at(self.geo['stamp']) is None:
            return 'Aguardando posição global e pose do mapa contemporâneas'
        return ''

    def charging_point(self, key, collection, selected, gps):
        # The caller holds the navigation and map locks throughout the snapshot.
        if collection != self.live.collection:
            raise ValueError('A coleta mudou. Escolha novamente o ponto de recarga.')
        overlay = self.live.tag_overlay
        source = 'manual'
        if selected is None:
            if not overlay or overlay['id'] != key or overlay['collection'] != collection:
                raise ValueError('Escolha o ponto de recarga no mapa ou calibre a parede do AprilTag desse ID.')
            selected = overlay['destination'][:2]
            source = 'apriltag'
        if not isinstance(selected, list) or len(selected) != 2 or not all(
                type(v) in (int, float) and math.isfinite(v) for v in selected):
            raise ValueError('Ponto de recarga X,Y inválido.')
        wall = self.live.dock_wall(key)
        if wall is None and overlay and overlay.get('id') == key and overlay.get('collection') == collection:
            wall = overlay.get('wall')
        if wall:
            selected = docking_points(None if source == 'apriltag' else selected, wall)[-1]
        if gps is None:
            reason = self.gps_wait_reason()
            if reason:
                location = dict(latitude=None, longitude=None, source='unavailable', reason=reason)
            else:
                lat, lon = waypoint_gps(selected, self.live.pose_at(self.geo['stamp']), self.geo)
                location = dict(latitude=lat, longitude=lon, source='mavros', stamp=self.geo['stamp'])
        else:
            if (not isinstance(gps, list) or len(gps) != 2 or
                    not all(type(v) in (int, float) and math.isfinite(v) for v in gps) or
                    not -90 <= gps[0] <= 90 or not -180 <= gps[1] <= 180):
                raise ValueError('Latitude ou longitude do ponto de recarga inválida.')
            location = dict(latitude=gps[0], longitude=gps[1], source='manual')
        return dict(xy=selected, source=source, gps=dict(location, datum='WGS84'))

    def auto_wait_reason(self):
        if self.auto_busy:
            return 'Gravando e conferindo a missão na Cube'
        if self.onboard and not self.onboard.view()['online']:
            return 'Aguardando o executor de docking na Raspberry'
        if self.goal is not None:
            return 'Cancele o destino GUIDED antes de preparar a missão'
        if self.geo.get('mode') == 'AUTO':
            return 'Saia de AUTO para editar a missão'
        return self.gps_wait_reason()

    def prepare_auto(self, goal):
        # Called under the navigation lock; release it before transfer so telemetry keeps updating.
        with self.live.lock:
            reason = self.auto_wait_reason()
            if reason:
                raise ValueError(reason)
            if not isinstance(goal, list) or len(goal) != 2 or not all(
                    type(x) in (float, int) and math.isfinite(x) for x in goal):
                raise ValueError('Destino X,Y inválido.')
            target = waypoint_gps(goal, self.live.pose_at(self.geo['stamp']), self.geo)
        self.auto_busy = True
        self.auto_result = ''
        return target

    def upload_auto(self, target):
        backup = None
        try:
            self.next_probe = time.monotonic()+5.
            code = Path(__file__).with_name('missao_auto.py').read_text()
            command = shlex.join(['docker','exec','-i','rover-mapa-auto',
                '/opt/rover/Rover/companion/entrypoint.sh','python','-u','-c',code,
                *(str(x) for x in target)])
            with subprocess.Popen(['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=8',
                                   '-o','ServerAliveInterval=5','-o','ServerAliveCountMax=3',
                                   self.remote,command], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as process:
                try:
                    original = mission_message(process, 75)
                    backup = save_mission(self.backup_dir, original)
                    process.stdin.write(b'GRAVAR\n')
                    process.stdin.flush()
                    result = mission_message(process, 205)
                finally:
                    process.stdin.close()
                    if process.poll() is None:
                        try: process.wait(timeout=3)
                        except subprocess.TimeoutExpired: process.kill()
            message = (f"WP {result['index']} confirmado como próximo e último "
                       f"({result['latitude']:.7f}, {result['longitude']:.7f}). "
                       f"Cruzeiro {result['speed']:g} m/s, limite de giro {result['turn_rate']:g} °/s. "
                       f"Itens posteriores removidos: {result['removed']}. Selecione AUTO para executar.")
            self.auto_result = message
            return message
        except (ValueError, OSError) as exc:
            self.auto_result = str(exc) + (f' Cópia anterior: {backup}' if backup else '')
            raise ValueError(self.auto_result) from exc
        finally:
            with self.lock:
                self.auto_busy = False

    def run(self):
        last_ping = 0.
        buffer = b''
        last_response = time.monotonic()
        try:
            while not self.closed.is_set() and self.process.poll() is None:
                now = time.monotonic()
                if now - last_response > 12.:
                    break
                if now - last_ping >= .5:
                    with self.lock:
                        self.process.stdin.write((json.dumps(['ping', now, self.mapping_enabled])+'\n').encode())
                        self.process.stdin.flush()
                    last_ping = now
                if select.select([self.process.stdout], [], [], .05)[0]:
                    block = os.read(self.process.stdout.fileno(), 8192)
                    if not block:
                        break
                    end = time.monotonic()
                    last_response = end
                    lines = (buffer + block).split(b'\n')
                    buffer = lines.pop()
                    with self.lock:
                        for line in lines:
                            if line.startswith(b'CLOCK '):
                                _, sent, remote = line.split()
                                if end - float(sent) < .35:
                                    self.clock = end, float(remote)-end, float(remote)-float(sent)
                            elif line.startswith(b'GEO '):
                                self.geo = json.loads(line[4:])
                                self.geo_time = end
                            elif line.startswith(b'MOTION '):
                                self.mapping_filter.record(*json.loads(line[7:]))
                            elif line.startswith(b'GUIDED '):
                                self.guided_wait = line[7:].decode()
                                self.ready = not self.guided_wait
        except (OSError, ValueError):
            pass  # The supervisor reconnects after the worker exits.
        finally:
            with self.lock:
                self.mapping_filter.inputs.clear()
                self.mapping_filter.restart()
                self.clock = None
                self.geo = {}
                self.ready=False;self.message='Conexão de navegação encerrada'

    def close(self):
        self.closed.set()
        if self.onboard:
            self.onboard.stop.set()
        if hasattr(self, 'supervisor'):
            self.supervisor.join()
        if self.process:
            self.worker.join(2)
            self.process.stdin.close()
            try:self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:self.process.terminate()
