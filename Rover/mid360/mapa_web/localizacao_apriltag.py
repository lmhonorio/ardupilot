"""Pose do centro do MID360 em um mapa salvo, observada pela câmera do rover."""
import json
import math
import threading
import time

import cv2
import numpy as np
from scipy.optimize import least_squares

from docking_apriltag.camera import MjpegCamera
from docking_apriltag.config import load
from docking_apriltag.detector import Detector
from ordem_xy import map_stations


def landmarks(track, config):
    """Os cantos arquivados também guardam a rotação da tag na parede."""
    meta = track.get('docking') or {}
    overlay = track.get('tag_overlay') or {}
    sizes = {t['id']: t['size_m'] for s in config['registry'] for t in s['apriltags']}
    found = {}
    for station in map_stations(dict(meta, map_id=meta.get('map_id', track.get('map_id')))).values():
        key, wall = station['tag_id'], station['wall']
        if not wall:
            continue
        center = np.asarray(wall['center'], float)
        across, up = np.array(wall['across']), np.array(wall['up'])
        normal = np.cross(across, up)
        right = across
        size = sizes.get(key)
        if overlay.get('id') == key and overlay.get('depth') == 'parede':
            corners = np.asarray(overlay.get('corners'), float)
            if corners.shape == (4,3) and np.isfinite(corners).all():
                edge = corners[1]-corners[0]
                edge -= normal*np.dot(edge,normal)
                length = np.linalg.norm(edge)
                if .01 <= length <= 2:
                    right = edge/length
                    size = size or length
        if size is None:
            continue
        # Horizontal station frame: X into dock, Y left, Z up.
        heading = math.atan2(-normal[1], -normal[0])
        c, s = math.cos(heading), math.sin(heading)
        station_axes = np.array([[c,-s,0],[s,c,0],[0,0,1]])
        tag = np.eye(4)
        tag[:3,:3] = station_axes.T @ np.column_stack((right, np.cross(normal,right), normal))
        found[key] = (center, station_axes, dict(id=key, size_m=size, T_station_tag=tag))
    return found


def planar_observation(pixels, detector, landmark, camera):
    """Restringe a atitude ao piso plano para estimar a pose de um rover."""
    center, station_axes, tag = landmark
    pixels = np.asarray(pixels,float)
    side = np.linalg.norm(np.roll(pixels,-1,axis=0)-pixels,axis=1)
    if not np.isfinite(pixels).all() or min(side)<16:
        raise ValueError('Tag pequena demais para medir a pose.')
    h = tag['size_m']/2
    square = h*np.array([[-1,1,0],[1,1,0],[1,-1,0],[-1,-1,0]],float)
    basis = station_axes @ tag['T_station_tag'][:3,:3]
    # Fit the optical translation and map heading directly to the four pixels.
    # The saved wall defines the tag orientation including its roll.
    rays = cv2.undistortPoints(pixels[:,None,:],detector.K,detector.D).reshape(4,2)
    distance = tag['size_m']*detector.K[0,0]/max(side)
    t0 = distance*np.r_[rays.mean(axis=0),1.]
    mount = detector.Tbc[:3,:3]
    offset = np.asarray(camera['position_from_lidar_m'])
    def orientation(yaw):
        c,s = math.cos(yaw), math.sin(yaw)
        return np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def residual(params):
        rotation = (orientation(params[3]) @ mount).T @ basis
        rv = cv2.Rodrigues(rotation)[0]
        projection = cv2.projectPoints(square, rv, params[:3], detector.K, detector.D)[0]
        return (projection.reshape(4,2)-pixels).ravel()
    inward = math.atan2(station_axes[1,0],station_axes[0,0])
    candidates = []
    for initial in (inward-.65,inward+.65):
        sol = least_squares(residual, [*t0,initial], max_nfev=50)
        t, yaw = sol.x[:3], math.remainder(sol.x[3],math.tau)
        rover = orientation(yaw)
        optical = rover @ mount
        coords = square @ basis.T @ optical + t
        rms = float(np.sqrt(np.mean(np.sum(sol.fun.reshape(4,2)**2,axis=1))))
        if (not sol.success or not np.isfinite(sol.x).all() or min(coords[:,2]) <= 0
                or np.linalg.norm(t)>9 or (optical.T @ basis[:,2]) @ t >= 0 or rms>1.5):
            continue
        xyz = center - optical @ t - rover @ offset
        candidates.append((rms,[*xyz.tolist(),yaw]))
    if not candidates:
        raise ValueError('Cantos incompatíveis com a montagem e a parede cadastradas.')
    candidates.sort(key=lambda v:v[0])
    rms, pose = candidates[0]
    if any(r < rms+.05 and not compatible(pose,p) for r,p in candidates[1:]):
        raise ValueError('Pose visual ambígua neste ângulo.')
    return pose, rms


def visual_pose(image, detector, mapped, camera):
    visible = detector.detect(image)
    if not visible:
        raise ValueError('Nenhum AprilTag visível na câmera.')
    estimates = []
    reason = 'IDs visíveis sem posição cadastrada neste mapa: '+', '.join(map(str,sorted(visible)))
    for key in visible.keys() & mapped.keys():
        try:
            pose, rms = planar_observation(visible[key], detector, mapped[key], camera)
        except ValueError as exc:
            reason = f'AprilTag {key}: {exc}'
            continue
        estimates.append((abs(cv2.contourArea(visible[key].astype('float32'))), key, pose, rms))
    if not estimates:
        raise ValueError(reason)
    _, key, pose, residual = max(estimates)
    if any(not compatible(pose,other) for _,_,other,_ in estimates):
        raise ValueError('As tags visíveis discordam sobre a posição no mapa.')
    return dict(pose=pose, tag_id=key, reprojection_px=residual)


def compatible(a, b):
    return math.dist(a[:3],b[:3]) <= .15 and abs(math.remainder(a[3]-b[3],math.tau)) <= math.radians(8)


class CameraLocalizer:
    """One passive reader while a saved-map view requests optical localization."""
    def __init__(self, folder, config_path, url):
        self.folder, self.config_path, self.url = folder, config_path, url
        self.lock = threading.Lock()
        self.key = self.reader = self.timer = None
        self.last = self.confirmed = None
        self.seq = None

    def _reset(self):
        if self.timer:
            self.timer.cancel()
        if self.reader:
            self.reader.close(wait=False)
        self.reader = self.key = self.timer = self.last = self.confirmed = self.seq = None

    def close(self):
        with self.lock:
            self._reset()

    def expire(self, token):
        with self.lock:
            if self.timer is token:
                self._reset()

    def locate(self, name, revision, collection, *, track=None):
        result = dict(source='apriltag', pose=None, collection=collection, trail=[])
        with self.lock:
            try:
                key = (name,revision,collection)
                if self.key != key:
                    self._reset()
                    config = load(self.config_path)
                    camera = config['camera']
                    if self.url:
                        camera['url'] = self.url
                    offset = np.asarray(camera.get('position_from_lidar_m'),float)
                    if offset.shape != (3,) or not np.isfinite(offset).all():
                        raise ValueError('Montagem da câmera em relação ao MID360 indisponível.')
                    if track is None:
                        track = json.loads((self.folder/(name+'.json')).read_bytes())
                    self.mapped = landmarks(track,config)
                    if not self.mapped:
                        raise ValueError('Mapa sem AprilTag com posição e tamanho conhecidos.')
                    self.detector = Detector(config)
                    self.reader = MjpegCamera(camera)
                    self.camera, self.validated, self.key = camera, config['validated'], key
                if self.timer:
                    self.timer.cancel()
                timer = threading.Timer(5.,lambda:self.expire(timer))
                timer.daemon = True
                self.timer = timer
                timer.start()
                frame, receipt, seq = self.reader.snapshot()
                if seq != self.seq:
                    self.seq = seq
                    obs = visual_pose(frame,self.detector,self.mapped,self.camera)
                    self.confirmed = (obs if self.last and 0 < receipt-self.last[0] < 3
                                      and obs['tag_id']==self.last[1]['tag_id']
                                      and compatible(obs['pose'],self.last[1]['pose']) else None)
                    self.last = (receipt,obs)
                age = time.monotonic()-receipt
                if not self.confirmed or age > self.camera['max_frame_age_s']:
                    return dict(result,message='Confirmando a pose com outra imagem recente.')
                result.update(self.confirmed, pose_age_s=age, calibrated=self.validated,
                              message='Rover localizado por AprilTag')
                return result
            except (OSError, ValueError, KeyError, cv2.error) as exc:
                self.last = self.confirmed = None
                return dict(result,message=str(exc))
