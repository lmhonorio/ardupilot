"""Relocalização em HOLD durante uma ordem embarcada de entrada."""
import math
import time
from collections import deque
from contextlib import contextmanager, nullcontext

import numpy as np
import cv2
from scipy.spatial.transform import Rotation

from localizacao_xy import transform

def close_pose(a, b, distance, angle):
    return (math.dist(a[:3], b[:3]) <= distance and
            abs(math.remainder(a[3]-b[3], math.tau)) <= angle)


class StableFix:
    """Exige repouso tanto na odometria como no registro independente da nuvem."""
    def __init__(self):
        self.samples = deque()

    def observe(self, ts, raw, measured):
        if self.samples:
            last = self.samples[-1][0]
            if (not 0 < ts-last <= .55 or
                    not close_pose(raw, self.samples[0][1], .025, math.radians(2)) or
                    not close_pose(measured, self.samples[0][2], .035, math.radians(2))):
                self.samples.clear()
        self.samples.append((ts, raw, measured))
        return len(self.samples) >= 4 and ts-self.samples[0][0] >= 1.


def tag_seed(observed_center, observed_normal, wall):
    """Transformação SE(2) que leva o plano medido ao centro da parede cadastrada."""
    normal = np.cross(wall['across'], wall['up'])
    if abs(observed_normal[2]) > .25 or abs(normal[2]) > .25:
        raise ValueError('Plano da tag não é vertical')
    yaw = math.remainder(math.atan2(normal[1], normal[0]) -
                         math.atan2(observed_normal[1], observed_normal[0]), math.tau)
    center = transform(np.asarray([observed_center], dtype=float), [0., 0., yaw])[0]
    return np.array([*(np.array(wall['center'][:2])-center[:2]), yaw])


@contextmanager
def station_camera(node, meta):
    """Usa apenas pixels do ID da ordem. O componente MAVLink controla o vídeo."""
    from geometry_msgs.msg import PolygonStamped
    from rclpy.qos import qos_profile_sensor_data
    from docking_apriltag.config import load
    from docking_apriltag.entrar import stamp
    from docking_apriltag.destino import centro_no_plano
    tag = meta.get('tag_id')
    wall = meta.get('wall')
    if tag is None or wall is None:
        yield None
        return
    try:
        config = load('/config/docking_apriltag.yaml')
        camera = config['camera']
        offset = np.asarray(camera['position_from_lidar_m'], dtype=float)
        if offset.shape != (3,) or not np.isfinite(offset).all():
            raise ValueError('Montagem câmera/LiDAR inválida')
    except (OSError, ValueError, TypeError, KeyError) as exc:
        node.get_logger().warning(f'Câmera indisponível na recuperação: {exc}')
        yield None
        return
    pixels = None
    entered = time.time()
    def callback(msg):
        nonlocal pixels
        if msg.header.frame_id == 'docking_camera_optical' and len(msg.polygon.points) == 4:
            pixels = stamp(msg), [[p.x,p.y] for p in msg.polygon.points]
    sub = node.create_subscription(PolygonStamped, f'/docking/apriltag_{tag}/pixels', callback, qos_profile_sensor_data)

    def seed(ts, raw, points, quat):
        frame = pixels
        if frame is None or frame[0] < entered or abs(ts-frame[0]) > .25:
            raise ValueError('Aguardando imagem recente da tag')
        sign = np.diag([1., meta['sign'], meta['sign']])
        rotation = sign @ Rotation.from_quat(quat).as_matrix() @ sign @ Rotation.from_euler('z',meta['yaw']).as_matrix()
        body = (points-raw[:3]) @ rotation
        try:
            center, normal, _, _ = centro_no_plano(body, frame[1], camera, offset)
        except (cv2.error, np.linalg.LinAlgError) as exc:
            raise ValueError('Plano da tag indisponível nesta imagem') from exc
        return tag_seed(rotation @ center + raw[:3], rotation @ normal, wall)
    try:
        yield seed
    finally:
        node.destroy_subscription(sub)


def match_station(registration, points, raw, exclusion, anchor, visual_seed=None, *, tag_registered=False):
    original = registration.correction.copy()
    for visual in ([True, False] if visual_seed is not None else [False]):
        try:
            registration.correction = visual_seed() if visual else original.copy()
            if not np.isfinite(registration.correction).all():
                raise ValueError('Transformação visual inválida')
            if tag_registered:
                measured, residual = registration.track(points, raw, exclusion, tag_registered=True)
            else:
                measured, residual = registration.match(points, raw, exclusion)
            if not close_pose(measured, anchor, .55, math.radians(22)):
                raise ValueError('Posição recuperada incompatível com a última posição confirmada')
            return measured, residual, 'AprilTag + LiDAR' if visual else 'LiDAR'
        except ValueError:
            registration.correction = original.copy()
            if not visual:
                raise


def wait_fix(ctl, meta, registration, latest, anchor, authorized, update, arrival, ready=None):
    from common.ros_cloud import cloud_xyz
    flip = np.array([1, meta['sign'], meta['sign']], dtype=np.float32)
    stable = StableFix()
    previous = time.time()  # only use measurements acquired after HOLD
    last_report = -math.inf
    reason = 'Aguardando varredura recente'
    with (nullcontext() if meta.get('kind') == 'docking' else station_camera(ctl.node, meta)) as camera:
        while True:
            authorized()
            sample = latest()
            if sample and sample[0] > previous and -.1 <= time.time()-sample[0] < .55:
                ts, raw, scan, quat = sample
                previous = ts
                try:
                    points = cloud_xyz(scan)*flip
                    before = registration.correction.copy()
                    seed = (lambda: camera(ts, raw, points, quat)) if camera else None
                    pose, residual, source = match_station(registration, points, raw, meta['exclusion'], anchor, seed,
                                                           tag_registered=meta.get('registration_source') == 'apriltag_lidar')
                    if time.time()-ts > .55:
                        registration.correction = before
                        raise ValueError('Registro atrasado durante a recuperação')
                    at_end = arrival(pose)
                    confirmed = at_end or stable.observe(ts, raw, pose)
                    reason = f'Confirmando repouso e posição por {source}'
                except ValueError as exc:
                    reason = str(exc)
                    stable.samples.clear()
                else:
                    # Cancellation and control errors are not registration failures.
                    if confirmed:
                        authorized()
                        if at_end or ready is None or ready(ts):
                            return ts, raw, pose, residual, source, at_end
                        reason = 'Mapa confirmado. Aguardando ExternalNav com a estação freada'
            elif time.time()-previous > .55:
                stable.samples.clear()
                reason = 'Aguardando varredura recente'
            if time.monotonic()-last_report > 2:
                update(message=reason)
                last_report = time.monotonic()
            time.sleep(.04)
