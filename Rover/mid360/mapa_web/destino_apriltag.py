"""Medição no PC do ponto de parada entre o centro do MID360 e o AprilTag."""
import math
import os
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from docking_apriltag.camera import MjpegCamera
from docking_apriltag.config import load
from docking_apriltag.destino import centro_no_plano
from docking_apriltag.detector import Detector
from ordem_xy import calibrated_wall, station_adjustment
from parede_dock import calibrar_parede, confirmar_parede_cadastrada, face_overlay, parede_por_registro


def escolher_tag(visible, saved):
    candidates = visible.keys() & saved or visible.keys()
    return max(candidates, key=lambda i: (abs(cv2.contourArea(
        np.asarray(visible[i], dtype=np.float32))), -i), default=None)


def projecao_visual(body, corners, camera, origin, size):
    # Display-only fallback when a single scan cannot constrain the tag plane.
    half = size / 2
    square = np.float64([[-half,half,0], [half,half,0], [half,-half,0], [-half,-half,0]])
    pixels = np.asarray(corners, dtype=float).reshape(4, 2)
    if min(np.linalg.norm(pixels-np.roll(pixels, 1, axis=0), axis=1)) < 10:
        raise ValueError('AprilTag pequeno demais para a prévia óptica')
    K, D = np.asarray(camera['K'], float), np.asarray(camera['D'], float)
    ok, rv, tv = cv2.solvePnP(square, pixels, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError('Falha na projeção dos cantos do AprilTag')
    axes = cv2.Rodrigues(rv)[0]
    ctr = tv.ravel()
    optical_corners = square @ axes.T + ctr
    fitted = cv2.projectPoints(square, rv, tv, K, D)[0].reshape(-1, 2)
    if (not np.isfinite(optical_corners).all() or min(optical_corners[:,2]) <= 0 or
            np.linalg.norm(ctr) > 10 or np.max(np.linalg.norm(fitted-pixels, axis=1)) > 2):
        raise ValueError('Reprojeção óptica insuficiente para a prévia')
    camera_axes = np.asarray(camera['T_base_camera'], float)[:3,:3]
    local = ((body-origin) @ camera_axes - ctr) @ axes
    inside = (np.abs(local[:,:2]) <= half).all(axis=1) & (np.abs(local[:,2]) <= .035)
    return camera_axes @ ctr + origin, body[inside], optical_corners @ camera_axes.T + origin


def medir(scan, corners, camera, camera_from_lidar, sign, yaw_offset, *, preview_size=None):
    stamp, points, pose, quaternion = scan
    flip = np.diag([1., sign, sign])
    # FAST-LIO gives the IMU attitude. Convert from body FLU to corrected web-map axes.
    rotation = (flip @ Rotation.from_quat(quaternion).as_matrix() @ flip @
                Rotation.from_euler('z', yaw_offset).as_matrix())
    body = (points - pose[:3]) @ rotation
    try:
        center, _, patch, outline = centro_no_plano(body, corners, camera, camera_from_lidar)
        source = 'MID360'
    except ValueError:
        if preview_size is None:
            raise
        center, patch, outline = projecao_visual(body, corners, camera, camera_from_lidar, preview_size)
        source = 'câmera' 
    return ((rotation @ center + pose[:3]).tolist(),
            (patch @ rotation.T + pose[:3]).round(5).tolist(),
            (outline @ rotation.T + pose[:3]).tolist(), source)


def synchronized_scan(live, nav, received, latency, collection):
    with nav.lock, live.lock:
        if live.collection != collection:
            raise ValueError('A coleta mudou durante a leitura da câmera')
        if not nav.clock or time.monotonic()-nav.clock[0] > 8:
            raise ValueError('Aguardando sincronização entre os relógios do PC e da Raspberry')
        _, low, high = nav.clock  # Pi epoch minus PC monotonic, lower and upper bounds
        start, end = received+low-latency, received+high
        if not live.tag_scans or live.pose is None:
            raise ValueError('Aguardando varredura registrada do MID360')
        scan = min(live.tag_scans, key=lambda s: abs(s[0]-(start+end)/2))
        if abs(scan[0]-(start+end)/2) > .30:
            raise ValueError('Sem varredura contemporânea à imagem')
        first, last = min(start, scan[0]), max(end, scan[0])
        initial, final = live.pose_at(first), live.pose_at(last)
        if initial is None or final is None:
            raise ValueError('Aguardando odometria no intervalo de captura')
        poses = [p for ts, p in live.pose_samples if first <= ts <= last]
        for p in [initial, *poses, final, live.pose]:
            if (math.dist(p[:3], scan[2][:3]) > .025 or
                    abs(math.remainder(p[3]-scan[2][3], 2*math.pi)) > math.radians(1.5)):
                raise ValueError('Mantenha o rover parado enquanto o PC localiza o AprilTag')
        return scan


class CameraRelay(MjpegCamera):
    """Read the latest frame from the desktop's existing, uncropped Samsung relay."""
    def run(self):
        timeout_ms = round(1000*self.config['read_timeout_s'])
        cap = cv2.VideoCapture(os.getenv('ROVER_CAMERA_RTSP', 'rtsp://127.0.0.1:9001/samsung'),
                               cv2.CAP_FFMPEG, [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, max(6500, timeout_ms),
                                                cv2.CAP_PROP_READ_TIMEOUT_MSEC, timeout_ms])
        try:
            while not self.stop.is_set():
                ok, frame = cap.read()
                if not ok:
                    raise ValueError('Sem imagem no relay RTSP local do Samsung')
                h, w = frame.shape[:2]
                if abs(h-w*self.config['height']/self.config['width']) > 1:
                    raise ValueError('Proporção do relay difere da calibração')
                with self.lock:
                    self.frame, self.received = frame, time.monotonic()
                    self.sequence += 1
        except (ValueError, cv2.error) as exc:
            with self.lock:
                self.frame, self.error = None, str(exc)
        finally:
            cap.release()


def localizar(path, live, nav, collection, url=None, *, allow_preview=False, recalibrate=False, reference_for=None):
    config = load(path)
    camera = config['camera']
    if url:
        camera['url'] = url
    detector = Detector(config)
    known = {tag['id']: tag['size_m'] for station in config['registry'] for tag in station['apriltags']}
    known[2] = .05
    with live.lock:
        saved_ids = {int(key) for key in live.stations}
        if not saved_ids and live.reference.get('wall'):
            saved_ids.add(live.reference.get('tag_id', live.reference.get('map_id')))
    camera_from_lidar = np.asarray(camera.get('position_from_lidar_m'), float)
    if camera.get('position_from_lidar_m') is None:
        lidar = np.asarray(config.get('docking', {}).get('lidar_in_base_m'), float)
        if lidar.shape == (3,):
            camera_from_lidar = np.asarray(camera['T_base_camera'])[:3, 3] - lidar
    reader = MjpegCamera(camera)
    source = 'MJPEG'
    latency = camera.get('latency_bound_s')
    started = time.monotonic()
    deadline = started+10
    last_seq = None
    previous = None
    references = {}
    reason = 'Aguardando câmera'
    try:
        while time.monotonic() < deadline:
            try:
                frame, receipt, seq = reader.snapshot()
            except ValueError as exc:
                reason = str(exc)
                if source == 'MJPEG' and 'HTTP Error 503' in reason and time.monotonic()-started > 3:
                    reader.close()
                    reader = CameraRelay(camera)
                    source = 'RTSP'
                    latency = camera.get('rtsp_latency_bound_s')
                    deadline = time.monotonic()+13
                    last_seq = None
                previous = None
                time.sleep(.04)
                continue
            if seq == last_seq:
                time.sleep(.025)
                continue
            last_seq = seq
            visible = detector.detect(frame)
            if source == 'RTSP' and not visible and max(frame.shape[:2]) <= 800:
                # The 640 px relay can leave a distant tag only ~15 px wide.
                larger = cv2.resize(frame, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
                visible = {i: (corners + .5)/2 - .5 for i,corners in detector.detect(larger).items()}
            tag = escolher_tag(visible, saved_ids)
            if tag is None:
                reason = f'Nenhum AprilTag de estação visível. IDs detectados: {sorted(visible)}'
                previous = None
                continue
            if camera_from_lidar.shape != (3,) or not np.isfinite(camera_from_lidar).all():
                raise ValueError(f'AprilTag {tag} detectado. Falta a posição da câmera em relação ao MID360.')
            timed = type(latency) in (int, float) and 0 <= latency <= 2
            calibrated = config['validated'] and timed
            if not calibrated and not allow_preview:
                raise ValueError(f'AprilTag {tag} detectado. Valide a calibração e o atraso {source}.')
            try:
                # Without measured video latency, use a recent stationary window for display only.
                scan = synchronized_scan(live, nav, receipt, latency if timed else .5, collection)
                scale = np.array([camera['width']/frame.shape[1], camera['height']/frame.shape[0]])
                pixels = (visible[tag] + .5) * scale - .5
                center, _, outline, depth = medir(
                    scan, pixels, camera, camera_from_lidar, live.axis_sign, live.yaw_offset,
                    preview_size=known.get(tag) if allow_preview else None)
                # The LiDAR plane gives metric corners even for an unlisted station tag.
                side = known.get(tag) or float(np.median(np.linalg.norm(
                    np.asarray(outline)-np.roll(outline, 1, axis=0), axis=1)))
            except ValueError as exc:
                previous = None
                reason = str(exc)
                time.sleep(.035)
                continue
            if previous and previous[0] == tag and scan[0] == previous[1]:
                time.sleep(.035)
                continue
            if (previous and previous[0] == tag and previous[3] == depth and 0 < scan[0]-previous[1] <= 1.0
                    and math.dist(previous[2], center) <= (.25 if depth == 'câmera' else .04)):
                center = np.mean([previous[2], center], axis=0).tolist()
                with live.lock:
                    if collection != live.collection:
                        raise ValueError('A coleta mudou durante a calibração da parede')
                    mapped = live.visible_points()
                    paired = [item for item in live.tag_scans if abs(item[0]-scan[0]) < 20]
                    raw = [item[1] for item in paired]
                    saved = live.dock_wall(tag)
                if reference_for and tag not in references:
                    references[tag] = reference_for(tag)
                    # SSH lookup may have aged this observation.
                    previous = None
                    deadline = time.monotonic()+6
                    continue
                stored, cloud = references.get(tag, (None,None))
                reference = saved or stored
                if reference:
                    try:
                        measured = confirmar_parede_cadastrada(reference,raw,scan[2],center)
                    except ValueError:
                        try:
                            measured = calibrar_parede(mapped,raw,scan[2],center,side)
                        except ValueError:
                            if cloud is None:
                                raise
                            measured = parede_por_registro(stored,cloud,paired,center,live.exclusion)
                else:
                    measured = calibrar_parede(mapped,raw,scan[2],center,side)
                if saved and not recalibrate:
                    if (math.dist(saved['center'],measured['center'])>.15 or
                            abs(np.dot(saved['across'],measured['across']))<.98):
                        raise ValueError('A parede mudou de posição; calibre novamente o fundo do dock.')
                    wall = saved
                else:
                    wall = calibrated_wall(measured, reference or {})
                overlay = face_overlay(wall, mapped, raw, outline, side)
                tag_info = dict(id=tag, video=source, center=wall['center'], stamp=scan[0],
                                rover_pose=scan[2], standoff_m=station_adjustment(wall)[1], calibrated=calibrated,
                                verified=depth=='MID360' and math.dist(center,wall['center'])<=.10)
                return tag_info, overlay
            previous = tag, scan[0], center, depth
            reason = f'Aguardando confirmação da posição do AprilTag {tag} em outra varredura'
    finally:
        # The persistent web server can release HTTP in the reader thread.
        # Returning the measured pose immediately preserves its freshness check.
        reader.close(wait=False)
    raise ValueError(reason)
