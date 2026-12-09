"""Reconhecimento passivo da estação e transferência de AUTO para a saída em ré."""
import hashlib
import math
import re
import time
import uuid

import numpy as np

import ordem_xy as orders
from localizacao_xy import Localizacao, SaidaDock


class AutoEdge:
    """Um pedido por transição observada, inclusive quando o operador arma já em AUTO."""

    def __init__(self):
        self.last = None
        self.epoch = self.changes = 0
        self.armed = False
        self.pending = False
        self.ready_since = None

    def update(self, mode, armed, fresh, now):
        if not fresh or (self.last and not 0 <= now-self.last[1] < 2.5):
            self.changes += 1
            self.last = None
            self.pending = False
            self.ready_since = None
        if not fresh:
            return
        if not self.last or mode != self.last[0] or armed != self.armed:
            self.changes += 1
        self.armed = armed
        if mode == 'AUTO' and self.last and self.last[0] != 'AUTO':
            self.epoch += 1
            self.pending = True
        if mode != 'AUTO' or not armed:
            self.ready_since = None
        if mode != 'AUTO':
            self.pending = False
        if self.pending and armed and self.ready_since is None:
            self.ready_since = now
        self.last = (mode, now)


def sources():
    # Older installations have only the last order, before the per-station index.
    last = orders.status()
    previous = last.get('id', '')
    for registry in sorted((orders.ROOT/'mapas').glob('*.xy')):
        key = orders.map_id(registry.stem)
        pointer = orders.ROOT/f'referencia-dock-{key}'
        job = pointer.read_text().strip() if pointer.exists() else previous
        if re.fullmatch('[0-9a-f]{32}', job):
            path = orders.ROOT/(job+'.xy')
            if path.exists():
                yield key, path
        yield key, registry


class DockReference:
    def __init__(self, path, key):
        from servidor import Map
        m, self.points = orders.decode(path.read_bytes())
        if m.get('map_id') != key or m.get('kind') not in ('mapa', 'docking', 'saida'):
            raise ValueError('Sem referência de docking')
        wall = m.get('wall')
        orders.check_wall(wall)
        if m['kind'] == 'docking':
            charge = m['goal']
        elif m['kind'] == 'saida':
            charge = m['charging_xy']
        elif m.get('charging_point'):
            charge = orders.station_geometry(m)['charging_point']['xy']
        else:
            across = np.array(wall['across'][:2])
            normal = np.array([across[1], -across[0]]) / np.linalg.norm(across)
            charge = (np.array(wall['center'][:2]) + .50 * normal).tolist()
        self.route = SaidaDock(charge, wall)
        self.meta = m
        self.geom = Map(m['yaw'], m['sign'] == -1, m['origin'])
        self.registration = None
        self.flip = np.array([1, m['sign'], m['sign']], dtype=np.float32)
        self.history = []

    def observe(self, ts, scan, odom):
        raw = self.geom.lidar_pose(odom)
        if raw is None or math.dist(raw[:2], self.route.charge) > 1.20:
            self.history.clear()
            self.registration = None
            return
        try:
            if self.registration is None:
                self.registration = Localizacao(self.points)
            pose, _ = self.registration.match(scan()*self.flip, raw, self.meta['exclusion'])
        except ValueError:
            self.history.clear()
            return
        if math.dist(pose[:2], self.route.charge) > .20:
            self.history.clear()
            return
        if self.history and not 0 < ts-self.history[-1][0] <= .6:
            self.history.clear()
        self.history = (self.history+[(ts, raw, pose)])[-3:]

    def docked(self, now):
        return (len(self.history) == 3 and -.05 <= now-self.history[-1][0] < .60 and
                all(math.dist(p[:3], self.history[0][2][:3]) <= .035 and
                    abs(math.remainder(p[3]-self.history[0][2][3], 2*math.pi)) <= math.radians(3)
                    for _, _, p in self.history))

    def dispatch(self):
        ts, raw, pose = self.history[-1]
        if not self.route.inside(pose):
            raise ValueError('Rover dentro da estação, mas desalinhado para a ré')
        m = self.meta
        request = {k: m[k] for k in ('version','collection','frame','map_id','sign','yaw',
                                      'origin','exclusion','wall')}
        request.update(kind='saida', id=uuid.uuid4().hex, stamp=ts, pose=raw,
                       charging_xy=self.route.charge.tolist(), goal=self.route.points[-1],
                       approach_points=self.route.points)
        packet = orders.encode(request, self.points)
        return orders.receive(packet, hashlib.sha256(packet).hexdigest())


class Monitor:
    def __init__(self, lidar):
        from message_filters import Subscriber, TimeSynchronizer
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data as qos
        from sensor_msgs.msg import PointCloud2
        self.latest = None
        self.last = self.checked = 0.
        self.cache = {}
        self.sync = TimeSynchronizer([
            Subscriber(lidar, PointCloud2, '/lio_pi/cloud_registered', qos_profile=qos),
            Subscriber(lidar, Odometry, '/lio_pi/odometry', qos_profile=qos)], 12)
        self.sync.registerCallback(self.pair)

    def pair(self, scan, odom):
        from docking_apriltag.entrar import stamp
        if scan.header.frame_id == odom.header.frame_id == 'camera_init':
            self.latest = (stamp(odom), scan, odom)

    def refresh(self):
        from common.ros_cloud import cloud_xyz
        if time.monotonic()-self.checked >= 1.:
            cache = {}
            for key, path in sources():
                stat = path.stat()
                idx = key, path, stat.st_ino, stat.st_mtime_ns
                if idx in self.cache:
                    cache[idx] = self.cache[idx]
                else:
                    try:
                        cache[idx] = DockReference(path, key)
                    except (KeyError, ValueError):
                        cache[idx] = None
            self.cache = cache
            self.checked = time.monotonic()
        sample = self.latest
        if sample and sample[0] != self.last and -.1 <= time.time()-sample[0] < .55:
            ts, msg, odom = sample
            self.last = ts
            points = None
            def scan():
                nonlocal points
                if points is None:
                    points = cloud_xyz(msg)
                return points
            for ref in self.cache.values():
                if ref is not None:
                    ref.observe(ts, scan, odom)
        hits = {}
        for (key, *_), ref in self.cache.items():
            if ref is not None and ref.docked(time.time()):
                hits.setdefault(key, ref)  # prefer the entry aligned to the current FAST-LIO session
        return list(hits.values())

def handoff(refs, node, request, read_state, changes, *, start_mode='AUTO'):
    """Claim this AUTO edge and deliver the order only after a fresh GUIDED heartbeat."""
    if orders.status()['state'] in orders.ACTIVE:
        raise ValueError('Já existe uma manobra na Raspberry')
    if read_state() != (start_mode, changes):
        raise ValueError('Operador mudou o estado antes da saída')
    if len(refs) != 1 or not refs[0].route.inside(refs[0].history[-1][2]):
        request('HOLD')
        raise ValueError('Saída bloqueada: estação ambígua ou rumo incompatível. HOLD solicitado.')
    if node.count_publishers('/mavros/setpoint_raw/local') > 0:
        raise ValueError('Outro controlador já publica velocidades')
    reply = request('GUIDED')
    deadline = time.monotonic()+4
    try:
        while time.monotonic() < deadline:
            state = read_state()
            if state not in ((start_mode, changes), ('GUIDED', changes+1)):
                raise ValueError('Operador interrompeu a transferência para a saída')
            if reply.done():
                if not reply.result().mode_sent:
                    raise ValueError('Cube recusou GUIDED para a saída')
                if state[0] == 'GUIDED':
                    return refs[0].dispatch()
            time.sleep(.025)
        raise ValueError('Sem confirmação de GUIDED para a saída')
    except Exception:
        if read_state() == ('GUIDED', changes+1):
            request('HOLD')
        raise
