"""Evidência óptica após confirmação de repouso em HOLD pelo executor."""
from datetime import datetime, timezone
import fcntl
import json
import os
import threading
import time

import cv2
import numpy as np

from docking_apriltag.config import load


def posicao_tag2(pixels, camera):
    """Centro da tag de 50 mm no referencial óptico (direita, baixo, frente), em metros."""
    pixels = np.asarray(pixels, dtype=float).reshape(4, 2)
    if not np.isfinite(pixels).all() or min(np.linalg.norm(
            pixels - np.roll(pixels, 1, axis=0), axis=1)) < 24:
        raise ValueError('Tag 2 pequena ou inválida para medição')
    square = .025 * np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
    K = np.asarray(camera['K'], dtype=float)
    D = np.asarray(camera['D'], dtype=float)
    ok, r, t = cv2.solvePnP(square, pixels, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError('Falha na pose da tag 2')
    rotation = cv2.Rodrigues(r)[0]
    projected = cv2.projectPoints(square, r, t, K, D)[0].reshape(4, 2)
    residual = np.linalg.norm(projected - pixels, axis=1)
    if (not np.isfinite(t).all() or not np.isfinite(residual).all() or max(residual) > 2
            or min((square @ rotation.T + t.ravel())[:, 2]) <= 0):
        raise ValueError('Reprojeção da tag 2 inconsistente')
    return t.ravel()


def gravar_linha(path, row):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a+', encoding='utf-8') as log:
        fcntl.flock(log, fcntl.LOCK_EX)
        log.seek(0)
        for line in log:
            if json.loads(line)['ordem'] == row['ordem']:
                return
        log.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
        log.flush()
        os.fsync(log.fileno())


def medir_apos_hold(node, meta, em_hold, path, timeout=6.):
    from geometry_msgs.msg import PolygonStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import TimeReference

    start = time.time()
    deadline = time.monotonic() + timeout
    guard = threading.Lock()
    utc = None
    values = []
    last_stamp = 0.
    reason = 'Sem imagem recente da tag 2'
    subscriptions = []
    row = dict(ordem=meta['id'], estacao=meta.get('tag_id'), tag_id=2, lado_m=.05,
               distancia_m=None, x_m=None, y_m=None, z_m=None,
               referencial='docking_camera_optical', calibracao_validada=False)

    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def clock(msg):
        nonlocal utc
        reference, receipt = seconds(msg.time_ref), seconds(msg.header.stamp)
        if reference >= 1577836800 and abs(time.time() - receipt) < 2.5:
            with guard:
                utc = reference + (start - receipt)

    def frame(msg):
        nonlocal last_stamp, reason
        stamp = seconds(msg.header.stamp)
        if (msg.header.frame_id != 'docking_camera_optical' or len(msg.polygon.points) != 4
                or stamp < start or not -.05 <= time.time() - stamp <= camera['max_frame_age_s']):
            return
        with guard:
            if stamp <= last_stamp:
                return
            last_stamp = stamp
            try:
                values.append(posicao_tag2([[p.x, p.y] for p in msg.polygon.points], camera))
                del values[:-3]
            except (cv2.error, ValueError) as exc:
                values.clear()
                reason = str(exc)

    try:
        config = load('/config/docking_apriltag.yaml')
        camera = config['camera']
        row['calibracao_validada'] = config['validated']
        subscriptions.append(node.create_subscription(TimeReference, '/mavros/time_reference', clock, qos_profile_sensor_data))
        subscriptions.append(node.create_subscription(PolygonStamped, '/docking/apriltag_2/pixels', frame, qos_profile_sensor_data))
        while time.monotonic() < deadline:
            if not em_hold():
                reason = 'HOLD deixou de ser confirmado'
                break
            with guard:
                if len(values) == 3 and time.time() - last_stamp <= camera['max_frame_age_s']:
                    if max(np.linalg.norm(p-q) for i, p in enumerate(values) for q in values[:i]) <= .01:
                        if utc is not None or time.monotonic() >= deadline - .15:
                            center = np.median(values, axis=0)
                            row['x_m'], row['y_m'], row['z_m'] = center.round(4).tolist()
                            row['distancia_m'] = round(float(np.linalg.norm(center)), 4)
                            break
                    else:
                        reason = 'As posições 3D das três imagens diferem mais de 1 cm'
            time.sleep(.04)
    except Exception as exc:
        reason = str(exc)
    finally:
        for sub in subscriptions:
            node.destroy_subscription(sub)
    with guard:
        row['hora_docking'] = datetime.fromtimestamp(utc if utc is not None else start,
                                                     timezone.utc).isoformat(timespec='milliseconds')
        row['fonte_hora'] = 'Cube' if utc is not None else 'relógio da Raspberry'
    if row['distancia_m'] is None:
        row['motivo'] = reason
    gravar_linha(path, row)
    return row
