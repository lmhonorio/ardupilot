"""Mapa local do MID360 a partir das varreduras registradas pelo FAST-LIO."""
import argparse
from collections import deque
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

import numpy as np
import yaml
import cobertura
from controle_web import Navigation
from navegacao import observed_floor
from visibilidade import FREE_SCANS, FREE_WINDOW_S, VOXEL_M, voxel_observations
from ordem_xy import docking_points, map_id, map_stations, station_geometry

HERE = Path(__file__).resolve().parent
LIVE_MAX_AGE = 3.
STREAM_TIMEOUT = 10.
RETRY_SECONDS = 5.
DISPLAY_LIMIT = 45000
POINT_LIMIT = 1000000
WEB_MAP_DEPTH_BELOW_LIDAR_M = 0.20
WEB_MAP_MIN_RANGE_XY_M = 0.40
HEADER = ('ply\nformat binary_little_endian 1.0\nelement vertex {}\n'
          'property float x\nproperty float y\nproperty float z\nend_header\n')


class Map:
    def __init__(self, yaw_offset=0., inverted=True, lidar_origin=(0., 0., 0.), radius=WEB_MAP_MIN_RANGE_XY_M,
                 *, max_depth_below_lidar=None, min_range_xy=0., keep_tag_scans=False, stable_seconds=0.,
                 free_scans=0):
        self.cells = {}
        self.floor_cells = set()
        self.reference_floor = set()
        self.reference_cells = {}
        self.reference = {}
        self.stable_seconds = stable_seconds
        self.free_scans = free_scans
        self.free_observations = {}
        self.removed_voxels = 0
        self.pending = {}
        self.last_prune = 0.
        self.lock = threading.RLock()
        self.condition = threading.Condition(self.lock)
        self.search_radius = radius
        self.max_depth_below_lidar = max_depth_below_lidar
        self.min_range_xy = min_range_xy
        self.exclusion = 0.
        self.near_ranges = {}
        self.hidden = set()
        self.capture_frames = None
        self.capture_moved = False
        self.collection = uuid.uuid4().hex
        self.updated = None
        self.full = False
        self.yaw_offset = yaw_offset
        self.axis_sign = -1 if inverted else 1
        self.lidar_origin = np.asarray(lidar_origin, dtype=float)
        if self.lidar_origin.shape != (3,) or not np.isfinite(self.lidar_origin).all():
            raise ValueError('Translação LiDAR → IMU inválida no perfil FAST-LIO.')
        self.pose = None
        self.latest_scan = None
        self.trail = []
        self.dock_walls = {}
        self.stations = {}
        self.station_map_id = None
        self.tag_overlay = None
        self.tag_scans = deque(maxlen=64 if keep_tag_scans else 0)
        self.pose_samples = deque(maxlen=64)
        self.pose_time = self.pose_stamp = self.cloud_stamp = 0.

    def reset(self, expected, *, new_origin=False):
        with self.lock:
            if self.collection != expected:
                raise ValueError('A coleta já mudou. Atualize o mapa antes de iniciar outro.')
            self.collection = uuid.uuid4().hex
            self.cells.clear()
            self.floor_cells.clear()
            self.reference_floor.clear()
            self.reference_cells.clear()
            self.reference = {}
            self.pending.clear()
            self.free_observations.clear()
            self.removed_voxels = 0
            self.last_prune = 0.
            self.near_ranges.clear()
            self.hidden.clear()
            self.trail.clear()
            self.dock_walls.clear()
            self.stations.clear()
            self.station_map_id = None
            self.tag_scans.clear()
            self.tag_overlay = None
            self.pose_samples.clear()
            self.pose = self.updated = self.latest_scan = None
            self.full = False
            if new_origin:
                # The replacement estimator may start on an earlier sensor clock.
                self.pose_time = self.pose_stamp = self.cloud_stamp = 0.

    def lidar_pose(self, msg):
        if msg.header.frame_id != 'camera_init':
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):
            return
        if abs(math.hypot(q.x,q.y,q.z,q.w)-1)>.02:
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        # FAST-LIO publishes the IMU origin. Rotate the calibrated lever arm
        # into camera_init before expressing the LiDAR center in the web map.
        vector = np.array([q.x, q.y, q.z])
        cross = 2 * np.cross(vector, self.lidar_origin)
        center = [p.x, p.y, p.z] + (self.lidar_origin + q.w*cross + np.cross(vector, cross))
        return [center[0], self.axis_sign*center[1], self.axis_sign*center[2],
                self.axis_sign*yaw + self.yaw_offset]

    def pose_at(self, stamp):
        # Called with live.lock held; compare the Pi timestamps from both sensors.
        nearest = min(self.pose_samples, key=lambda sample: abs(sample[0] - stamp), default=None)
        return nearest[1] if nearest and abs(nearest[0] - stamp) <= .20 else None

    def odometry(self, msg, pose=None):
        with self.lock:
            collection = self.collection
        if pose is None:
            pose = self.lidar_pose(msg)
        if pose is None:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        with self.lock:
            if collection != self.collection or stamp <= self.pose_stamp:
                return
            self.pose_samples.append((stamp, pose))
            self.pose, self.pose_time, self.pose_stamp = pose,time.monotonic(),stamp
            if self.capture_frames is not None:
                yaw_change = math.remainder(pose[3]-self.capture_origin[3], 2*math.pi)
                if math.dist(pose[:3], self.capture_origin[:3]) > .03 or abs(yaw_change) > math.radians(3):
                    self.capture_moved = True
                    self.condition.notify_all()
            if not self.trail or math.dist(self.trail[-1],pose[:3])>=.05:
                self.trail.append(pose[:3])
                if len(self.trail)>50000:
                    self.trail=self.trail[::2]


    def add(self, msg, odom=None, *, start_collection=None, corrected_pose=None):
        from common.ros_cloud import cloud_xyz
        if msg.header.frame_id != 'camera_init':
            return
        with self.lock:
            collection = self.collection
        pose = self.lidar_pose(odom) if odom is not None else None
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        needs_pose = self.min_range_xy or self.max_depth_below_lidar is not None
        points = cloud_xyz(msg) if pose is not None or not needs_pose else ()
        if not len(points):
            # A missing pose or an empty scan cannot establish free space.
            with self.lock:
                if collection == self.collection and stamp > self.cloud_stamp:
                    self.free_observations.clear()
            return
        # Rx(pi) for an upside-down sensor initialized on level ground.
        points = points * np.array([1, self.axis_sign, self.axis_sign], dtype=points.dtype)
        yaw_delta = 0.
        if corrected_pose is not None:
            yaw_delta = corrected_pose[3] - pose[3]
            c, s = math.cos(yaw_delta), math.sin(yaw_delta)
            points[:, :2] = (points[:, :2] - pose[:2]) @ [[c, s], [-s, c]] + corrected_pose[:2]
            pose = corrected_pose
        ranges = None
        if pose is not None:
            ranges = np.hypot(points[:, 0]-pose[0], points[:, 1]-pose[1])
            # Prefer a return seen from outside the footprint in a shared voxel.
            order = np.argsort(-ranges)
            points, ranges = points[order], ranges[order]
        # Structure capture estimates the floor from the original synchronized scan.
        capture_points, capture_ranges = points, ranges
        floor = set()
        if pose is not None and odom is not None:
            paired_stamp = odom.header.stamp.sec + odom.header.stamp.nanosec*1e-9
            if abs(paired_stamp-stamp) <= .05:
                floor = cobertura.floor_hits(points,pose,max(self.exclusion,self.search_radius,self.min_range_xy))
        if self.min_range_xy:
            keep = ranges >= self.min_range_xy
            points, ranges = points[keep], ranges[keep]
        if self.max_depth_below_lidar is not None:
            cutoff = points.dtype.type(pose[2] - self.max_depth_below_lidar)
            keep = points[:, 2] >= cutoff
            points, ranges = points[keep], ranges[keep]
        keys, indices = np.unique(np.floor(points / VOXEL_M).astype(np.int64),
                                  axis=0, return_index=True)
        with self.lock:
            if collection != self.collection:
                return
            if start_collection is not None:
                # The remote sensor clock may have restarted during the disconnect.
                self.reset(start_collection, new_origin=True)
            elif stamp <= self.cloud_stamp:
                return
            if stamp-self.cloud_stamp > 2.:
                self.free_observations.clear()
            if len(self.floor_cells)+len(floor) <= cobertura.MAX_CELLS:
                self.floor_cells.update(floor)
            self.cloud_stamp = stamp
            if pose is not None:
                self.latest_scan = (stamp, capture_points, pose)
            if self.tag_scans.maxlen and pose is not None:
                q = odom.pose.pose.orientation
                c, s = math.cos(yaw_delta/2), self.axis_sign*math.sin(yaw_delta/2)
                attitude = (c*q.x-s*q.y, c*q.y+s*q.x, c*q.z+s*q.w, c*q.w-s*q.z)
                self.tag_scans.append((stamp, capture_points, pose, attitude))
            if self.capture_frames is not None and pose is not None and len(self.capture_frames) < 10:
                local = capture_ranges <= self.search_radius+2
                self.capture_frames.append((capture_points[local], capture_ranges[local], pose))
                self.condition.notify_all()
            # Count repeated sensor observations, never elapsed desktop time.
            max_gap = 2.
            if self.stable_seconds and stamp-self.last_prune >= max_gap:
                self.pending = {k: span for k, span in self.pending.items() if stamp-span[1] <= max_gap}
                self.last_prune = stamp
            keys = list(map(tuple, keys))
            if self.free_scans and (self.cells or self.reference_cells):
                odom_stamp = (odom.header.stamp.sec + odom.header.stamp.nanosec*1e-9
                              if pose is not None else -math.inf)
                if abs(odom_stamp-stamp) <= .05:
                    self.remove_departed(capture_points, pose, keys, stamp)
                else:
                    self.free_observations.clear()
            for key, idx in zip(keys, indices):
                if self.stable_seconds and key not in self.cells:
                    span = self.pending.get(key)
                    if (span is None and key not in self.reference_cells and
                            len(self.pending)+len(self.cells)+len(self.reference_cells) >= POINT_LIMIT):
                        self.full = True
                        continue
                    first = span[0] if span and stamp-span[1] <= max_gap else stamp
                    if stamp-first <= self.stable_seconds:
                        self.pending[key] = (first, stamp)
                        continue
                    del self.pending[key]
                if (len(self.cells)+len(self.reference_cells) >= POINT_LIMIT
                        and key not in self.cells and key not in self.reference_cells):
                    self.full = True
                    continue
                distance = ranges[idx] if ranges is not None else math.inf
                if distance <= self.search_radius:
                    if key in self.cells and distance < self.near_ranges.get(key, math.inf):
                        continue
                    self.near_ranges[key] = distance
                else:
                    self.near_ranges.pop(key, None)
                if self.exclusion > self.min_range_xy and distance <= self.exclusion:
                    self.hidden.add(key)
                else:
                    self.hidden.discard(key)
                self.cells[key] = points[idx].copy()
                self.reference_cells.pop(key, None)
            if self.free_scans and self.full and len(self.cells)+len(self.reference_cells)+len(self.pending) < POINT_LIMIT:
                self.full = False
            self.updated = time.monotonic()
            self.condition.notify_all()
            return True

    def remove_departed(self, returns, pose, hit_keys, stamp):
        # A registered hit or foreground veto invalidates earlier free-space evidence.
        # A scan which samples another direction contributes nothing.
        cutoff = stamp - FREE_WINDOW_S
        hits = set(hit_keys)
        votes = {key: times for key, times in self.free_observations.items()
                 if times[-1] >= cutoff and key not in hits}
        observations = voxel_observations((self.cells, self.reference_cells), returns, pose[:3],
                                          max(self.min_range_xy, self.exclusion), self.max_depth_below_lidar)
        removed = []
        for key, free in observations:
            if not free:
                votes.pop(key, None)
            elif key not in hits:
                recent = [t for t in votes.get(key, ()) if t >= cutoff]
                recent.append(stamp)
                if len(recent) >= self.free_scans:
                    removed.append(key)
                    votes.pop(key, None)
                else:
                    votes[key] = recent
        self.free_observations = votes
        for key in removed:
            self.cells.pop(key, None)
            self.reference_cells.pop(key, None)
            self.pending.pop(key, None)
            self.near_ranges.pop(key, None)
            self.hidden.discard(key)
        self.removed_voxels += len(removed)

    def use_reference(self, cells, reference):
        with self.lock:
            # Measured voxels always take precedence, including masked returns.
            cells = {key: p for key, p in cells.items() if key not in self.cells}
            if len(self.cells)+len(cells) > POINT_LIMIT:
                raise ValueError('A soma do mapa escolhido e da coleta excede o limite de pontos.')
            reference = dict(reference)
            self.reference_floor = cobertura.from_runs(reference.pop("floor_runs", []))
            self.reference_cells, self.reference = cells, reference
            self.free_observations.clear()
            self.stations = dict(reference.get('stations', {}))
            self.station_map_id = reference.get('map_id')
            self.dock_walls.clear()

    def dock_wall(self, key):
        if key in self.dock_walls:
            return self.dock_walls[key]
        if str(key) in self.stations:
            return self.stations[str(key)].get('wall')
        if not self.reference.get('stations') and self.reference.get('map_id') == key:
            return self.reference.get('wall')

    def stations_with_destination(self, key, tag, charging, wall):
        stations = dict(self.stations) if self.station_map_id == key else {}
        stations[str(tag)] = dict(tag_id=tag, goal=charging['xy'], charging_point=charging, wall=wall)
        return map_stations(dict(stations=stations))

    def visible_points(self, preview=False):
        values = ([point for k, point in self.cells.items() if k not in self.hidden]
                  if self.hidden else list(self.cells.values()))
        values.extend(self.reference_cells.values())
        if preview:
            values = values[::max(1, math.ceil(len(values)/DISPLAY_LIMIT))]
        return np.asarray(values, dtype='<f4').reshape(-1, 3)

    def snapshot(self, preview=False):
        with self.lock:
            return self.visible_points(preview)

    def begin_capture(self):
        with self.lock:
            now = time.monotonic()
            if self.capture_frames is not None:
                raise ValueError('Captura já em andamento.')
            if self.pose is None or self.updated is None or now-min(self.pose_time,self.updated) > 1:
                raise ValueError('Aguarde pose e nuvem recentes.')
            self.capture_origin = self.pose
            self.capture_moved = False
            self.capture_frames = []

    def finish_capture(self, floor_z=None, height=None):
        with self.condition:
            try:
                enough = self.condition.wait_for(
                    lambda: self.capture_moved or len(self.capture_frames) == 10, timeout=8)
                if self.capture_moved:
                    raise ValueError('O rover se moveu. Capture novamente com ele parado.')
                if not enough:
                    raise ValueError('Não chegaram dez varreduras sincronizadas. Tente novamente.')
                if floor_z is None:
                    cloud = np.concatenate([points for points, _, _ in self.capture_frames])
                    floor_z = observed_floor(cloud, self.capture_origin, self.search_radius)
                maximum = 0.
                for points, distances, pose in self.capture_frames:
                    top = pose[2]+.05 if height is None else floor_z+height
                    candidates = ((distances <= self.search_radius) & (points[:, 2] > floor_z+.05)
                                  & (points[:, 2] <= top))
                    maximum = max(maximum, float(distances[candidates].max(initial=0.)))
                if not maximum:
                    raise ValueError('Nenhum retorno da estrutura na faixa de obstáculos.')
                self.set_exclusion(maximum)
                return maximum
            finally:
                self.capture_frames = None

    def set_exclusion(self, radius):
        # Caller holds the map lock. Observations once made outside stay visible.
        self.hidden = {key for key, distance in self.near_ranges.items()
                       if radius > self.min_range_xy and distance <= radius}
        self.exclusion = radius
        self.collection = uuid.uuid4().hex

def save_map(directory, points, key=None):
    if not len(points):
        raise ValueError('Aguardando a primeira varredura registrada.')
    name = datetime.now().strftime('%Y%m%d-%H%M%S-') + uuid.uuid4().hex[:8]
    if key is not None:
        name += f'-id-{map_id(key)}'
    with tempfile.NamedTemporaryFile(dir=directory, delete=False) as file:
        temporary = Path(file.name)
        try:
            file.write(HEADER.format(len(points)).encode())
            points.tofile(file)
            file.flush()
            os.fsync(file.fileno())
            temporary.rename(directory / (name+'.ply'))
        finally:
            temporary.unlink(missing_ok=True)
    return name


def load_points(file):
    with file.open('rb') as stream:
        header = [stream.readline(120) for _ in range(7)]
        count = int(header[2].split()[2])
        if not 0 < count <= POINT_LIMIT or b''.join(header) != HEADER.format(count).encode():
            raise ValueError('Formato de mapa incompatível.')
        points = np.fromfile(stream, dtype='<f4', count=3*count)
        if len(points) != count*3:
            raise ValueError('Arquivo incompleto.')
        return points.reshape(-1, 3)


def saved_maps(folder):
    revisions = []
    for path in folder.glob('*.ply'):
        try:
            revisions.append((path.stem[:15], path.stat().st_mtime_ns, path.stem))
        except FileNotFoundError:
            continue
    return [name for _, _, name in sorted(revisions, reverse=True)]


def resume_live_map(live, folder, name, *, filtered=False):
    """Resume a desktop handover only within the same running FAST-LIO session."""
    if not re.fullmatch(r'[0-9]{8}-[0-9]{6}-[0-9a-f]{8}(?:-id-[0-9]{1,6})?', name):
        raise ValueError('Cópia da coleta inválida')
    track = json.loads((folder/(name+'.json')).read_bytes())
    meta = track['docking']
    instance = estimator_instance()
    if (instance != track['fast_lio_instance'] or not instance.endswith(' true') or
            not 0 <= time.time()-track['checkpoint_time'] < 120 or
            track.get('motion_filter', False) != filtered or
            meta['frame'] != 'camera_init' or meta['sign'] != live.axis_sign or
            meta['yaw'] != live.yaw_offset or meta['origin'] != live.lidar_origin.tolist() or
            track['radius'] != live.search_radius or meta['stable_seconds'] != live.stable_seconds):
        raise ValueError('Sessão FAST-LIO ou montagem incompatível com a cópia da coleta')
    points = load_points(folder/(name+'.ply'))
    cells = dict(zip(map(tuple, np.floor(points/VOXEL_M).astype(np.int64)), points))
    if len(cells) != len(points):
        raise ValueError('Voxels duplicados na cópia da coleta')
    live.collection = meta['collection']
    live.floor_cells = cobertura.from_runs(meta.get("floor_runs", []))
    live.cells = cells
    live.trail = track['trail']
    live.exclusion = meta['exclusion']
    live.tag_overlay = track.get('tag_overlay')
    if live.tag_overlay and live.tag_overlay.get('wall'):
        live.tag_overlay['destination'][:2] = docking_points(None, live.tag_overlay['wall'])[-1]
    live.reference = track.get('live_reference') or {}
    live.stations = map_stations(meta)
    live.station_map_id = meta.get('map_id')
    if meta.get('wall'):
        live.dock_walls[meta.get('tag_id',meta['map_id'])] = meta['wall']

    return instance


def estimator_instance():
    return subprocess.check_output(ssh_command(
        "docker inspect -f '{{.Id}} {{.State.StartedAt}} {{.State.Running}}' rover-mid360-fastlio"),
        timeout=12, text=True).strip()


def ssh_command(command):
    remote = os.environ.get('ROVER_REMOTE', '')
    if not re.fullmatch(r'[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+', remote):
        raise ValueError('Destino SSH inválido em ROVER_REMOTE.')
    return ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4',
            '-o', 'ConnectionAttempts=2', '--', remote, command]


def check_ssh():
    cmd = ssh_command('true')
    try:
        subprocess.run(cmd, check=True, timeout=12, stdin=subprocess.DEVNULL,
                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    except (OSError, subprocess.SubprocessError) as exc:
        detail = (getattr(exc, 'stderr', '') or '').strip()
        raise ValueError(f'SSH indisponível para {cmd[-2]}. Confira a rede da Raspberry.'
                         + (f' ({detail})' if isinstance(detail, str) and detail else '')) from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--offline', action='store_true', help='Somente abrir mapas salvos')
    parser.add_argument('--sem-browser', action='store_true')
    parser.add_argument('--porta', type=int, default=8765)
    parser.add_argument('--pasta', type=Path, default=Path.home()/'MapasRover')
    parser.add_argument('--navegar', action='store_true', help='Habilita navegação GUIDED e preparo de missão AUTO pelo MAVROS físico')
    parser.add_argument('--config-apriltag', type=Path,
                        default=HERE.parents[1]/'companion/config/docking_apriltag.yaml')
    parser.add_argument('--raio', type=float, default=WEB_MAP_MIN_RANGE_XY_M, help='Raio de captura centrado no MID360 em metros (padrão %(default)s)')
    parser.add_argument('--piso-z', type=float, help='Z do piso no mapa corrigido, positivo para cima (m)')
    parser.add_argument('--altura', type=float, help='Altura a proteger acima do piso (m)')
    parser.add_argument('--montagem', choices=('invertida','normal'), default='invertida')
    parser.add_argument('--frente-graus', type=float, default=0., help='Ângulo anti-horário de X da IMU até a frente do rover')
    args = parser.parse_args()
    if not .1 <= args.raio <= 3 or not math.isfinite(args.frente_graus):
        parser.error("Confira --raio e --frente-graus.")
    if args.navegar and args.offline:
        parser.error('--navegar exige modo ao vivo')
    if args.piso_z is not None and not math.isfinite(args.piso_z):
        parser.error('--piso-z deve ser finito')
    if args.altura is not None and (not math.isfinite(args.altura) or args.altura <= .05):
        parser.error('--altura deve ser finita e maior que 0,05 m')
    folder = args.pasta.expanduser().resolve()
    folder.mkdir(parents=True, exist_ok=True)
    profile = HERE.parent/'fast_lio_raspberry'/'config.yaml'
    mapping = yaml.safe_load(profile.read_text())['/**']['ros__parameters']['mapping']
    def new_map():
        return Map(math.radians(args.frente_graus), args.montagem == 'invertida', mapping['extrinsic_T'],
                   args.raio, max_depth_below_lidar=WEB_MAP_DEPTH_BELOW_LIDAR_M,
                   min_range_xy=WEB_MAP_MIN_RANGE_XY_M, keep_tag_scans=args.navegar, stable_seconds=10.,
                   free_scans=FREE_SCANS)

    save_lock = threading.Lock()
    preview_lock = threading.Lock()
    original, experiment = new_map(), new_map()
    live = original
    resume = os.environ.pop('ROVER_MAPA_RETOMAR', '')
    session = resume_live_map(live, folder, resume) if resume else None
    filtered_resume = os.environ.pop('ROVER_MAPA_RETOMAR_FILTRADO', '')
    if filtered_resume:
        # Restore the experimental points for later comparison. Only the checkbox selects them.
        if resume_live_map(experiment, folder, filtered_resume, filtered=True) != session:
            raise ValueError('As coletas original e filtrada pertencem a sessões diferentes.')
    stream_ok = False
    from mapa_salvo import MapSelection, SavedViews
    saved_views = SavedViews(folder, live)
    from localizacao_apriltag import CameraLocalizer
    visual = CameraLocalizer(folder, args.config_apriltag, os.environ.get('ROVER_CAMERA_URL'))
    restart_requested = threading.Event()
    tag_busy = False
    operation = ''
    expected_collection = None
    active_bridge = None
    restarting = False
    error = ''
    progress = ''
    pipeline = HERE.parent/'fast_lio_raspberry'

    def has_live_data():
        with live.lock:
            return bool(stream_ok and live.updated and
                        time.monotonic()-min(live.updated, live.pose_time) < LIVE_MAX_AGE)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, body, mime, code=200):
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == '/':
                self.send((HERE/'index.html').read_bytes(), 'text/html; charset=utf-8')
            elif path == '/status':
                with nav.lock, live.lock:
                    connected = has_live_data()
                    age = time.monotonic()-live.updated if live.updated else None
                    fusion = nav.mapping_filter
                    status = dict(radius=args.raio, min_range_xy=live.min_range_xy, mounting=args.montagem, count=len(live.cells)-len(live.hidden)+len(live.reference_cells),
                                  motion_filter=(live is experiment), filter_source=fusion.source,
                                  filter_message=fusion.message, filter_weight=fusion.filter.model_weight,
                                  live_reference=live.reference, stations=live.stations, station_map_id=live.station_map_id,
                                  removed_voxels=live.removed_voxels, free_scans=live.free_scans,
                                  free_window_s=FREE_WINDOW_S,
                                  pending_voxels=len(live.pending), age=age, full=live.full, collection=live.collection, tag_overlay=live.tag_overlay,
                                  exclusion=live.exclusion, capturing=live.capture_frames is not None)
                    status.update(pose=live.pose, pose_age=time.monotonic()-live.pose_time if live.pose else None,
                                  trail=list(live.trail))
                    wait_reason = nav.pose_wait_reason()
                    status.update(nav_enabled=args.navegar, fresh=not wait_reason, pose_wait=wait_reason,
                                  ready=nav.ready, guided_wait=nav.guided_wait, goal=nav.goal,
                                  route=[live.pose[:2], nav.goal] if live.pose and nav.goal else [],
                                  xy=nav.onboard.view() if nav.onboard else {}, nav=nav.message)
                    status.update(auto_wait=nav.auto_wait_reason(), auto_busy=nav.auto_busy,
                                  auto_result=nav.auto_result)
                    status['charging_gps_wait'] = nav.gps_wait_reason()
                    status.update(tag_busy=tag_busy, restarting=restarting, estimator_status=progress, error=error)
                status.update(app='mapScan', live_connected=connected, map_selection=selection.view())
                if not connected:
                    status.update(pose=None, tag_overlay=None, trail=[], route=[], ready=False, fresh=False)
                status.update(files=saved_maps(folder),
                              offline=args.offline)
                self.send(json.dumps(status).encode(), 'application/json')
            elif re.fullmatch(r'/track/[0-9]{8}-[0-9]{6}-[0-9a-f]{8}(?:-id-[0-9]{1,6})?', path):
                track=folder/(path.split('/')[-1]+'.json')
                data = json.loads(track.read_bytes()) if track.exists() else {}
                if 'docking' in data:
                    data['docking'] = station_geometry(data['docking'])
                    meta = data['docking']
                    meta['stations'] = map_stations(dict(meta, map_id=meta.get('map_id', data.get('map_id'))))
                overlay = data.get('tag_overlay')
                if overlay and overlay.get('wall') and overlay.get('destination'):
                    station = data.get('docking', {}).get('stations', {}).get(str(overlay.get('id')), {})
                    goal = station.get('goal')
                    overlay['destination'][:2] = goal or docking_points(None, overlay['wall'])[-1]
                self.send(json.dumps(data).encode(), 'application/json')
            elif re.fullmatch(r'/localizar/[0-9]{8}-[0-9]{6}-[0-9a-f]{8}(?:-id-[0-9]{1,6})?', path):
                name = path.split('/')[-1]
                selected = selection.view()
                revision = selected['revision']
                try:
                    if not has_live_data():
                        raise ValueError('Aguardando dados atuais do FAST-LIO.')
                    result = saved_views.locate(name, revision)
                    if not has_live_data():
                        raise ValueError('Sem varredura recente do FAST-LIO.')
                except (ValueError, OSError, IndexError) as exc:
                    result = dict(pose=None, trail=[], message=str(exc))
                if (not args.offline and result['pose'] is None and selected['name']==name
                        and not selected.get('live')):
                    optical = visual.locate(name, revision, live.collection)
                    if optical['pose'] is None:
                        result['message'] += ' Câmera: '+optical['message']
                    else:
                        result = optical
                        if has_live_data():
                            saved_views.suggest_camera_pose(name, revision, optical['collection'], optical['pose'])
                self.send(json.dumps(result,allow_nan=False).encode(), 'application/json')
            elif path == '/floor':
                with live.lock:
                    if self.headers.get('X-Rover-Collection') != live.collection:
                        self.send(b'Coleta mudou', 'text/plain', 409)
                        return
                    rows = cobertura.runs(live.floor_cells | live.reference_floor)
                self.send(json.dumps(rows).encode(), 'application/json')
            elif path == '/live':
                with nav.lock, live.lock:
                    expected = self.headers.get('X-Rover-Collection', live.collection)
                    # Browsers can display accumulated geometry while the current pose is unavailable.
                    accumulated = self.headers.get('X-Rover-View') == 'acumulado'
                    data = live.snapshot(True).tobytes() if expected == live.collection and (accumulated or has_live_data()) else b''
                self.send(data, 'application/octet-stream')
            elif re.fullmatch(r'/saved/[0-9]{8}-[0-9]{6}-[0-9a-f]{8}(?:-id-[0-9]{1,6})?', path):
                try:
                    points = load_points(folder/(path.split('/')[-1]+'.ply'))
                    self.send(points[::max(1, math.ceil(len(points)/DISPLAY_LIMIT))].tobytes(), 'application/octet-stream')
                except (ValueError, OSError, IndexError) as exc:
                    self.send(str(exc).encode(), 'text/plain', 404)
            else:
                self.send_error(404)

        def do_POST(self):
            nonlocal live, restarting, progress, error, operation, expected_collection, tag_busy
            if self.path == '/teste/previa-docking' and self.headers.get('X-Rover-Map') == 'previa':
                if not preview_lock.acquire(blocking=False):
                    self.send('Já existe uma prévia em cálculo.'.encode(), 'text/plain; charset=utf-8', 409)
                    return
                try:
                    collection = self.headers.get('X-Rover-Collection')
                    revision = self.headers.get('X-Rover-Revision')
                    def check_view():
                        selected = selection.view()
                        if (args.offline or not has_live_data() or live.collection != collection or
                                str(selected['revision']) != revision or live is experiment):
                            raise ValueError('Use a coleta FAST-LIO atual e atualize a visualização.')
                        if nav.goal or nav.auto_busy or (nav.onboard and
                                nav.onboard.view().get('state') in ('enviando', 'recebida', 'executando')):
                            raise ValueError('Já existe uma manobra em andamento.')
                    with nav.lock:
                        check_view()
                    cmd = 'docker exec -i rover-missao-dock /opt/rover/Rover/companion/entrypoint.sh timeout 58 python -'
                    proc = subprocess.run(ssh_command(cmd), input=(HERE/'previa_docking.py').read_bytes(),
                                          capture_output=True, timeout=65)
                    if proc.returncode:
                        lines = proc.stderr.decode(errors='replace').strip().splitlines()
                        raise ValueError(lines[-1] if lines else 'Tempo esgotado ao consultar o planejador.')
                    result = json.loads(proc.stdout)
                    with nav.lock, live.lock:
                        check_view()
                        if math.dist(live.pose[:2],result['raw'][:2]) > .35:
                            raise ValueError('Pose ao vivo mudou ou o referencial divergiu. Recalcule a prévia.')
                    self.send(json.dumps(result, allow_nan=False).encode(), 'application/json')
                except (OSError, ValueError, subprocess.SubprocessError) as exc:
                    self.send(str(exc).encode(), 'text/plain; charset=utf-8', 409)
                finally:
                    preview_lock.release()
                return
            if self.path == '/filtro-movimento' and self.headers.get('X-Rover-Map') == 'filtro-movimento':
                try:
                    value = self.headers.get('X-Rover-Filter')
                    if value not in ('on', 'off'):
                        raise ValueError('Informe se o filtro deve estar ligado ou desligado.')
                    with nav.lock, saved_views.lock, selection.condition, live.lock:
                        if args.offline or self.headers.get('X-Rover-Collection') != live.collection:
                            raise ValueError('Selecione a coleta ao vivo atual.')
                        if (selection.current.get('name') and not selection.current.get('live')
                                or restarting or nav.auto_busy or nav.goal or tag_busy or live.capture_frames is not None):
                            raise ValueError('Volte à coleta ao vivo e aguarde o término da operação atual.')
                        target = experiment if value == 'on' else original
                        if target is not live:
                            nav.mapping_enabled = target is experiment
                            nav.mapping_filter.inputs.clear()
                            nav.mapping_filter.restart()
                            if target is experiment:
                                # Resume only with fresh scans. Time spent paused cannot establish voxel stability.
                                with experiment.lock:
                                    experiment.pending.clear()
                                    experiment.free_observations.clear()
                                    experiment.pose_samples.clear()
                                    experiment.tag_scans.clear()
                                    experiment.updated = experiment.latest_scan = experiment.pose = None
                                    if not experiment.cells and not experiment.cloud_stamp:
                                        experiment.set_exclusion(original.exclusion)
                            live = nav.live = saved_views.live = target
                            if selection.current.get('live'):
                                selection.select('')
                    self.send(b'OK', 'text/plain')
                except ValueError as exc:
                    self.send(str(exc).encode(), 'text/plain; charset=utf-8', 409)
                return
            if self.path == '/selecionar-mapa' and self.headers.get('X-Rover-Map') == 'selecionar':
                name = self.headers.get('X-Rover-Revision', '')
                if name and (not re.fullmatch(r'[0-9]{8}-[0-9]{6}-[0-9a-f]{8}(?:-id-[0-9]{1,6})?', name)
                             or not (folder/(name+'.ply')).is_file()):
                    self.send(b'Mapa indisponivel', 'text/plain', 404)
                    return
                self.send(json.dumps(selection.select(name)).encode(), 'application/json')
                return
            if self.path == '/usar-ao-vivo' and self.headers.get('X-Rover-Map') == 'usar-ao-vivo':
                try:
                    name = self.headers.get('X-Rover-Revision')
                    revision = int(self.headers.get('X-Rover-Selection', ''))
                    collection = self.headers.get('X-Rover-Collection')

                    def check_selection():
                        current = selection.view()
                        if not name or (current['name'],current['revision']) != (name,revision) or current.get('live'):
                            raise ValueError('O mapa selecionado mudou. Atualize a visualização.')
                        if not has_live_data() or collection != live.collection:
                            raise ValueError('Aguardando localização na coleta atual.')

                    check_selection()
                    cells, reference, received = saved_views.prepare_live(name, revision, collection)
                    with nav.lock, selection.condition, live.lock:
                        check_selection()
                        if received is None or time.monotonic()-received >= LIVE_MAX_AGE:
                            raise ValueError('A localização expirou. Aguarde a próxima varredura.')
                        if tag_busy or restarting or error or nav.auto_busy or nav.goal is not None or live.capture_frames is not None:
                            raise ValueError('Aguarde o término da operação em andamento.')
                        live.use_reference(cells, reference)
                        # Keep the selected revision and its pending station upload.
                        selection.current['live'] = True
                    self.send('Mapa incorporado à coleta ao vivo.'.encode(), 'text/plain; charset=utf-8')
                except (ValueError, OSError, TypeError, KeyError, IndexError) as exc:
                    self.send(str(exc).encode(), 'text/plain; charset=utf-8', 409)
                return
            if self.path == '/clear-trail' and self.headers.get('X-Rover-Map') == 'clear-trail':
                with nav.lock, live.lock:
                    if args.offline or self.headers.get('X-Rover-Collection') != live.collection:
                        self.send('A coleta mudou ou está offline.'.encode(), 'text/plain; charset=utf-8', 409)
                        return
                    live.trail.clear()
                self.send('Percurso apagado. Os próximos movimentos iniciam um novo traçado.'.encode(),
                          'text/plain; charset=utf-8')
                return
            if self.path in ('/capture-structure', '/clear-structure') and self.headers.get('X-Rover-Map') == self.path[1:]:
                try:
                    with nav.lock:
                        if args.offline or tag_busy or restarting or error or nav.goal is not None or nav.auto_busy:
                            raise ValueError('Use o mapa ao vivo com aquisição ativa e sem destino em execução.')
                        with live.lock:
                            if self.headers.get('X-Rover-Collection') != live.collection:
                                raise ValueError('A coleta mudou. Atualize o mapa.')
                            if live.capture_frames is not None:
                                raise ValueError('Captura já em andamento.')
                            if self.path == '/clear-structure':
                                live.set_exclusion(0.)
                        if self.path == '/capture-structure':
                            if self.headers.get('X-Rover-Area-Livre') != 'confirmada':
                                raise ValueError('Confirme que a área ao redor está livre de obstáculos.')
                            live.begin_capture()
                    radius = live.finish_capture(args.piso_z, args.altura) if self.path == '/capture-structure' else 0.
                    self.send(json.dumps(dict(exclusion=radius)).encode(), 'application/json')
                except ValueError as exc:
                    self.send(str(exc).encode(), 'text/plain; charset=utf-8', 409)
                return
            if self.path in ('/nearest-dock', '/goal-tag') and self.headers.get('X-Rover-Map') == 'navigate':
                try:
                    with nav.lock, live.lock:
                        if (not nav.onboard or not nav.ready or tag_busy or restarting or error
                                or live.collection != self.headers.get('X-Rover-Collection')):
                            raise ValueError('Confira a coleta atual, a comunicação, o GUIDED e o armamento.')
                        nav.onboard.available()
                    result = json.loads(nav.onboard.remote_command(['mais-proxima', self.headers['X-Rover-Collection']]))
                    self.send(f"Docking na Raspberry · mapa {result['map_id']} · estação {result['tag_id']}".encode(),
                              'text/plain; charset=utf-8')
                except (TypeError, ValueError, OSError) as exc:
                    self.send(str(exc).encode(), 'text/plain; charset=utf-8', 409)
                return
            if self.path in ('/reset', '/reset-fast-lio') and self.headers.get('X-Rover-Map') == self.path[1:]:
                try:
                    with nav.lock:
                        if tag_busy:
                            raise ValueError('Aguarde a medição do AprilTag.')
                        if args.offline:
                            raise ValueError('Abra o mapa ao vivo para iniciar uma coleta.')
                        if nav.auto_busy:
                            raise ValueError('Aguarde a gravação da missão.')
                        if self.path == '/reset-fast-lio' and nav.onboard:
                            nav.onboard.available()
                        if nav.goal is not None:
                            raise ValueError('Cancele a navegação antes de iniciar outro mapa.')
                        if restarting:
                            raise ValueError('Já há uma operação do mapa em andamento.')
                        if live.capture_frames is not None:
                            raise ValueError('Aguarde a captura da estrutura.')
                        collection = self.headers.get('X-Rover-Collection')
                        if live.collection != collection:
                            raise ValueError('A coleta já mudou. Atualize o mapa.')
                        restarting = True
                        operation = 'probe' if self.path == '/reset' else 'estimator'
                        progress = ('Testando SSH da Raspberry…' if self.path == '/reset'
                                    else 'Reiniciando FAST-LIO na Raspberry…')
                    if self.path == '/reset':
                        try:
                            started = time.monotonic()
                            check_ssh()
                            with live.condition:
                                if live.updated is not None and started - live.updated < 3:
                                    live.condition.wait_for(lambda: live.updated is not None and
                                                            live.updated >= started, timeout=2)
                            with nav.lock:
                                nav.reconnect_if_closed()
                                with live.lock:
                                    healthy = (not error and active_bridge is not None and
                                               active_bridge.poll() is None and live.updated is not None and
                                               live.updated >= started and
                                               time.monotonic()-min(live.updated, live.pose_time) < 3)
                                if healthy:
                                    live.reset(collection)
                                    progress = 'SSH ativo. Nova coleta iniciada.'
                                    restarting = False
                                else:
                                    operation = 'reconnect'
                                    expected_collection = collection
                                    progress = 'SSH ativo. Reabrindo a ponte da nuvem…'
                                    restart_requested.set()
                        except (ValueError, OSError) as exc:
                            with nav.lock:
                                restarting = False
                                progress = str(exc)
                            raise ValueError(str(exc)) from exc
                        self.send(progress.encode(), 'text/plain; charset=utf-8', 200 if healthy else 202)
                    else:
                        with nav.lock:
                            operation = 'estimator'
                            restart_requested.set()
                        self.send(b'OK', 'text/plain', 202)
                except ValueError as exc:
                    self.send(str(exc).encode(), 'text/plain; charset=utf-8', 409)
                return
            if self.path in ('/goal', '/preview-tag', '/calibrate-tag', '/goal-auto', '/cancel') and self.headers.get('X-Rover-Map') == 'navigate' and args.navegar:
                measuring = False
                try:
                    if self.path == '/cancel':
                        nav.onboard.cancel()
                        self.send(b'OK', 'text/plain')
                        return
                    collection = self.headers.get('X-Rover-Collection')
                    tag_request = self.path in ('/preview-tag', '/calibrate-tag')
                    if not tag_request:
                        size = int(self.headers.get('Content-Length', 0))
                        if not 0 < size <= 256:
                            raise ValueError('Destino inválido')
                        goal = json.loads(self.rfile.read(size))
                    with nav.lock:
                        if not has_live_data() or tag_busy or restarting or error or live.capture_frames is not None:
                            raise ValueError('Aguarde o término da operação do mapa.')
                        if collection != live.collection:
                            raise ValueError('Escolha um destino no mapa atual.')
                        if not tag_request:
                            from acesso_p2 import protection_radius
                            with live.lock:
                                if not live.pose or not cobertura.covered_segment(live.floor_cells | live.reference_floor,
                                        live.pose,goal,protection_radius(live.exclusion)):
                                    raise ValueError('Trajeto direto atravessa piso desconhecido no mapa.')
                        if self.path == '/goal-auto':
                            target = nav.prepare_auto(goal)
                        else:
                            if nav.auto_busy or (self.path not in ('/preview-tag','/calibrate-tag') and not nav.ready):
                                raise ValueError('Confira armamento e GUIDED e aguarde a gravação de missão.')
                            if tag_request:
                                if nav.goal is not None:
                                    raise ValueError('Aguarde o término da navegação para medir a parede.')
                                measuring = tag_busy = True
                                with live.lock:
                                    live.tag_overlay = None
                            else:
                                key = map_id(self.headers.get('X-Rover-Map-ID'))
                                meta, points, track = nav.onboard.prepare(live, goal, collection, key=key)
                                with live.lock:
                                    live.tag_overlay = None
                    if self.path == '/goal-auto':
                        result = nav.upload_auto(target)
                    else:
                        if tag_request:
                            from destino_apriltag import localizar
                            tag, overlay = localizar(args.config_apriltag, live, nav, collection,
                                            os.environ.get('ROVER_CAMERA_URL'), allow_preview=True,
                                            recalibrate=self.path == '/calibrate-tag', reference_for=nav.onboard.wall)
                            with nav.lock, live.lock:
                                if collection != live.collection or live.pose is None or restarting or error:
                                    raise ValueError('Estado do rover ou da aquisição mudou durante a medição')
                                if not 0 <= live.pose_stamp-tag['stamp'] <= 2 or math.dist(
                                        live.pose[:3], tag['rover_pose'][:3]) > .04:
                                    raise ValueError('Pose mudou ou a medição do AprilTag expirou')
                                goal = docking_points(None, overlay['wall'])[-1]
                                overlay.update(id=tag['id'], destination=[*goal, live.pose[2]],
                                               calibrated=tag['calibrated'], collection=collection)
                                if self.path == '/calibrate-tag':
                                    live.dock_walls[tag['id']] = overlay['wall']
                                live.tag_overlay = overlay
                            self.send(f"AprilTag {tag['id']} · parede medida. Salve a estação no mapa.".encode(),
                                      'text/plain; charset=utf-8')
                            return
                        else:
                            result = nav.onboard.deliver(meta, points, track, save_map)
                    self.send(result.encode(), 'text/plain; charset=utf-8')
                except (ValueError, TypeError, OSError) as exc:
                    self.send(str(exc).encode(), 'text/plain; charset=utf-8', 409)
                finally:
                    if measuring:
                        with nav.lock:
                            tag_busy = False
                return
            if self.path != '/save' or self.headers.get('X-Rover-Map') not in ('save', 'save-recharge'):
                self.send_error(400)
                return
            if not save_lock.acquire(blocking=False):
                self.send('Salvamento em andamento.'.encode(), 'text/plain; charset=utf-8', 409)
                return
            try:
                key = map_id(self.headers.get('X-Rover-Map-ID'))
                collection = self.headers.get('X-Rover-Collection')
                size = int(self.headers.get('Content-Length', 0))
                if not 0 <= size <= 1024:
                    raise ValueError('Dados do ponto de recarga inválidos.')
                body = json.loads(self.rfile.read(size)) if size else {}
                if not isinstance(body, dict):
                    raise ValueError('Informe o ponto de recarga em X,Y.')
                tag = map_id(body.get('tag_id', key))
                if args.navegar:
                    with nav.lock, live.lock:
                        if tag_busy or restarting or error or live.capture_frames is not None or not live.pose:
                            raise ValueError('Aguarde uma coleta estável')
                        charging = nav.charging_point(tag, collection, body.get('xy'), body.get('gps'))
                        meta, points, track = nav.onboard.prepare(live, charging['xy'], collection, key=key)
                        meta['motion_filter'] = track['motion_filter'] = live is experiment
                        meta.update(charging_point=charging, tag_id=tag, wall=live.dock_wall(tag))
                        overlay = live.tag_overlay
                        if overlay and overlay['id'] == tag and overlay['collection'] == collection:
                            track['tag_overlay'] = overlay
                            if meta['wall'] is None and overlay.get('depth') == 'parede':
                                meta['wall'] = overlay['wall']
                        stations = meta['stations'] = live.stations_with_destination(key, tag, charging, meta.get('wall'))
                    result = nav.onboard.deliver(meta, points, track, save_map, archive_only=True)
                    with live.lock:
                        if live.collection == collection:
                            live.stations, live.station_map_id = stations, key
                    if charging['gps']['source'] == 'unavailable':
                        result += ' Sem posição GPS no salvamento.'
                    self.send(result.encode(), 'text/plain; charset=utf-8')
                    return
                with nav.lock, live.lock:
                    charging = nav.charging_point(tag, collection, body.get('xy'), body.get('gps'))
                    wall = live.dock_wall(tag)
                    overlay = live.tag_overlay
                    if wall is None and overlay and overlay.get('id') == tag and overlay.get('collection') == collection:
                        wall = overlay.get('wall')
                    stations = live.stations_with_destination(key, tag, charging, wall)
                    track = dict(map_id=key, motion_filter=live is experiment, radius=args.raio, exclusion=live.exclusion, mounting=args.montagem,
                                 docking=dict(floor_runs=cobertura.runs(live.floor_cells | live.reference_floor), stations=stations, tag_id=tag, goal=charging['xy'], charging_point=charging, wall=wall,
                                              approach_points=docking_points(charging['xy'], wall)),
                                 pose=live.pose, pose_stamp=live.pose_stamp, collection=live.collection,
                                 yaw=live.yaw_offset, origin=live.lidar_origin.tolist(), trail=list(live.trail))
                    if live.tag_overlay is not None:
                        track['tag_overlay'] = live.tag_overlay
                    points = live.visible_points()
                name = save_map(folder, points, key)
                try:
                    (folder/(name+'.json')).write_text(json.dumps(track))
                except OSError:
                    (folder/(name+'.ply')).unlink()
                    raise
                with live.lock:
                    if live.collection == collection:
                        live.stations, live.station_map_id = stations, key
                result = f'Mapa {key} salvo no PC ({name}.ply).'
                if charging['gps']['source'] == 'unavailable':
                    result += ' Sem posição GPS no salvamento.'
                self.send(result.encode(), 'text/plain; charset=utf-8')
            except (OSError, ValueError) as exc:
                self.send(str(exc).encode(), 'text/plain; charset=utf-8', 409)
            finally:
                save_lock.release()

    server = ThreadingHTTPServer(('127.0.0.1', args.porta), Handler)
    nav = Navigation(live,args)
    from envio_xy import RemoteOrders
    remote = None if args.offline else nav.onboard or RemoteOrders(os.environ['ROVER_REMOTE'])
    selection = MapSelection(folder, remote)
    if live.reference.get('name'):
        with selection.condition:
            selection.current.update(name=live.reference['name'], live=True,
                                     message='Referência retomada na coleta ao vivo.')
    stop = threading.Event()

    @contextmanager
    def child_process(command):
        child = subprocess.Popen(command, start_new_session=True)
        try:
            yield child
        finally:
            if child.poll() is None:
                try:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
                except ProcessLookupError:
                    pass

    def receive(action, collection, instance):
        nonlocal restarting, progress, active_bridge, error, session, stream_ok
        waiting = True
        reset_on_pair = action == 'reconnect' or (session is not None and instance != session)
        last_pair = None
        import rclpy
        from message_filters import Subscriber, TimeSynchronizer
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
        from std_msgs.msg import Header
        from rclpy.qos import qos_profile_sensor_data
        node = rclpy.create_node('mapa_web_pc')
        try:
            odom = Subscriber(node, Odometry, '/lio_pi/odometry', qos_profile=qos_profile_sensor_data)
            cloud = Subscriber(node, PointCloud2, '/lio_pi/cloud_registered', qos_profile=qos_profile_sensor_data)
            def on_odometry(msg):
                if not waiting:
                    original.odometry(msg)

            filter_collection = None
            def on_pair(cloud_msg, odom_msg):
                nonlocal waiting, restarting, progress, error, session, stream_ok, last_pair, filter_collection
                reset_maps = waiting and reset_on_pair
                new_session = session is not None and instance != session
                reset_raw = reset_maps and (new_session or live is original)
                accepted = original.add(cloud_msg, odom_msg, start_collection=original.collection if reset_raw else None)
                if accepted:
                    last_pair = time.monotonic()
                    with nav.lock:
                        if reset_maps and (new_session or live is experiment):
                            experiment.reset(experiment.collection, new_origin=True)
                        if waiting:
                            original.odometry(odom_msg)
                            session = instance
                            stream_ok = True
                            if not restart_requested.is_set():
                                progress = ('FAST-LIO zerado. Nova pose e nuvem recebidas.' if action == 'estimator'
                                            else 'MapScan conectado. Nuvem e posição ao vivo.')
                                restarting = False
                                error = ''
                            waiting = False
                        if live is experiment:
                            fusion = nav.mapping_filter
                            if filter_collection != experiment.collection:
                                fusion.restart()
                                filter_collection = experiment.collection
                            stamp = original.cloud_stamp
                            raw = original.lidar_pose(odom_msg)
                            # Only use destinations expressed in this FAST-LIO session.
                            job = nav.onboard.view() if nav.onboard else {}
                            active = (job.get('state') == 'executando' and job.get('online')
                                      and 0 <= job.get('report_age_s', -1) < 3)
                            same_frame = job.get('collection') in (original.collection, experiment.collection)
                            goal = job.get('goal') if active and same_frame else None
                            distance = job.get('distance') if active and not same_frame else None
                            if goal is None and distance is None:
                                for layer in (experiment, original):
                                    overlay = layer.tag_overlay or {}
                                    if overlay.get('collection') == layer.collection and overlay.get('destination'):
                                        goal = overlay['destination'][:2]
                                    else:
                                        goal = layer.reference.get('goal')
                                    if goal is not None:
                                        break
                            pose = fusion.pose(stamp, raw, goal, distance)
                            if pose is not None and experiment.add(cloud_msg, odom_msg, corrected_pose=pose):
                                experiment.odometry(odom_msg, pose)

            odom.registerCallback(on_odometry)
            pairs = TimeSynchronizer([cloud, odom], 12)
            pairs.registerCallback(on_pair)
            publisher = node.create_publisher(PointCloud2, '/lio_pi/map_pc', qos_profile_sensor_data)

            def publish_map():
                if not publisher.get_subscription_count():
                    return
                with nav.lock, live.lock:
                    if not has_live_data():
                        return
                    points = live.snapshot(preview=True)
                    points[:, 1:] *= live.axis_sign
                    stamp_ns = round(live.cloud_stamp * 1e9)
                header = Header(frame_id='camera_init')
                header.stamp.sec, header.stamp.nanosec = divmod(stamp_ns, 10**9)
                publisher.publish(create_cloud_xyz32(header, points))

            node.create_timer(1.0, publish_map)
            command = [sys.executable, str(pipeline/'receber_resultados.py'), '--sem-mapa-pc']
            with child_process(command) as bridge:
                with nav.lock:
                    active_bridge = bridge
                deadline = time.monotonic() + 20
                while not stop.is_set() and not restart_requested.is_set():
                    if bridge.poll() is not None:
                        raise RuntimeError('A ponte SSH da nuvem encerrou.')
                    rclpy.spin_once(node, timeout_sec=.15)
                    if time.monotonic() > (deadline if last_pair is None else last_pair + STREAM_TIMEOUT):
                        raise RuntimeError('Sem novas varreduras sincronizadas do FAST-LIO.')
        finally:
            with nav.lock:
                active_bridge = None
                stream_ok = False
            node.destroy_node()

    def acquisition():
        nonlocal restarting, progress, error
        archived_collections = set()
        action = 'initial'
        start_needed = not resume
        collection = live.collection
        while not stop.is_set():
            with nav.lock:
                if restart_requested.is_set():
                    action, collection = operation, expected_collection or live.collection
                    restart_requested.clear()
            try:
                if start_needed or action == 'estimator':
                    check_ssh()
                    command = (ssh_command('docker restart rover-mid360-fastlio') if action == 'estimator'
                               else [str(pipeline/'iniciar.sh'), '--sem-rviz'])
                    with child_process(command) as process:
                        deadline = time.monotonic() + 45 if action == 'estimator' else time.monotonic() + 120
                        while process.poll() is None:
                            if stop.wait(.15):
                                return
                            if restart_requested.is_set():
                                break
                            if time.monotonic() > deadline:
                                raise RuntimeError('Sem confirmação do reinício pela Raspberry.')
                        if restart_requested.is_set():
                            continue
                        if process.returncode:
                            raise RuntimeError('Falha ao iniciar FAST-LIO. Confira o SSH e o contêiner rover-mid360-fastlio.')
                    start_needed = False
                if action == 'estimator':
                    with nav.lock:
                        for layer in (original, experiment):
                            layer.reset(layer.collection, new_origin=True)
                        nav.mapping_filter.inputs.clear()
                        nav.mapping_filter.restart()
                        error = ''
                        progress = 'FAST-LIO reiniciado. Aguardando nova odometria e nuvem…'
                instance = estimator_instance()
                if not instance.endswith(' true'):
                    raise ValueError('O contêiner FAST-LIO está parado na Raspberry.')
                with nav.lock:
                    collection = live.collection
                    if session is not None and instance != session and action != 'estimator':
                        for layer in (original, experiment):
                            with layer.lock:
                                if layer.collection in archived_collections or not (layer.cells or layer.trail):
                                    continue
                                archive = folder/'backups'
                                archive.mkdir(exist_ok=True)
                                points = layer.visible_points()
                                name = save_map(archive, points) if len(points) else 'percurso-'+layer.collection
                                track = dict(collection=layer.collection, trail=layer.trail, pose=layer.pose,
                                             tag_overlay=layer.tag_overlay, mounting=args.montagem, motion_filter=layer is experiment,
                                             radius=layer.search_radius, exclusion=layer.exclusion,
                                             floor_runs=cobertura.runs(layer.floor_cells | layer.reference_floor))
                                (archive/(name+'.json')).write_text(json.dumps(track))
                                archived_collections.add(layer.collection)
                receive(action, collection, instance)
            except Exception as exc:
                with nav.lock:
                    error = str(exc)
                    restarting = False
                    progress = 'MapScan aguardando a Raspberry. Reconexão automática em 5 s.'
                if action != 'reconnect':
                    action = 'retry'
                # A manual operation can wake the loop before the next automatic attempt.
                restart_requested.wait(RETRY_SECONDS)
    worker = None
    try:
        if not args.offline:
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            worker = threading.Thread(target=acquisition, daemon=True)
            worker.start()
        url = f'http://127.0.0.1:{server.server_port}'
        print(f'MapScan · {url}  |  Mapas: {folder}', flush=True)
        if not args.sem_browser:
            threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        visual.close()
        selection.close()
        nav.close()
        if worker:
            worker.join(5)
        if not args.offline and rclpy.ok():
            rclpy.shutdown()
        server.server_close()


if __name__ == '__main__':
    main()
