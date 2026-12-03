"""AprilTag IDs and metric station pose using explicit calibrated transforms."""
import math
import cv2
import numpy as np
from .config import FAMILIES, matrix


def wrap(x):
    return (x+math.pi) % (2*math.pi)-math.pi


class Detector:
    def __init__(self, config):
        cv2.setNumThreads(1)
        self.config = config
        self.debug_callback = None
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILIES[config['family']]))
        for station in config['registry']:
            for tag in station['apriltags']:
                if tag['id'] >= len(self.dictionary.bytesList):
                    raise ValueError('ID fora da familia AprilTag')
        self.params = (cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create')
                       else cv2.aruco.DetectorParameters())
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.backend = cv2.aruco.ArucoDetector(self.dictionary, self.params) if hasattr(cv2.aruco, 'ArucoDetector') else None
        self.K = np.asarray(config['camera']['K'], float)
        self.D = np.asarray(config['camera']['D'], float)
        self.Tbc = matrix(config['camera']['T_base_camera'], 'T_base_camera')

    def detect(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        corners, ids, _ = (self.backend.detectMarkers(gray) if self.backend else
                          cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params))
        if ids is None:
            if self.debug_callback:self.debug_callback(image, {})
            return {}
        found = {}
        for corners_i, tag_id in zip(corners, ids.ravel()):
            tag_id = int(tag_id)
            if tag_id in found:
                raise ValueError('ID AprilTag repetido na imagem')
            found[tag_id] = corners_i.reshape(4, 2)
        if self.debug_callback:self.debug_callback(image, found)
        return found

    def pose(self, corners, tag, prior=None):
        pixels = np.asarray(corners, float).reshape(4, 2)
        if not np.isfinite(pixels).all() or min(np.linalg.norm(np.roll(pixels, -1, axis=0)-pixels, axis=1)) < 24:
            raise ValueError('Tag pequena/invalida para pose metrica')
        half = tag['size_m']/2
        obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], float)
        ok, rotations, translations, _ = cv2.solvePnPGeneric(obj, pixels, self.K, self.D,
                                                           flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            raise ValueError('PnP AprilTag falhou')
        # OpenCV 4.6 IPPE can lose the near-frontal hypothesis at rotations near
        # pi. Add an iterative hypothesis, subjected to exactly the same gates.
        iterative_ok, iterative_r, iterative_t = cv2.solvePnP(obj, pixels, self.K, self.D,
                                                             flags=cv2.SOLVEPNP_ITERATIVE)
        if iterative_ok:
            rotations = list(rotations)+[iterative_r]
            translations = list(translations)+[iterative_t]
        candidates = []
        for rotation, translation in zip(rotations, translations):
            # Refine both planar hypotheses; retain quality/ambiguity gates below.
            rotation, translation = cv2.solvePnPRefineLM(obj, pixels, self.K, self.D,
                                                        rotation.copy(), translation.copy())
            R = cv2.Rodrigues(rotation)[0]
            t = translation.reshape(3)
            if not np.isfinite(t).all() or np.min((obj @ R.T+t)[:, 2]) <= 0 or np.linalg.norm(t) > 8:
                continue
            if np.dot(R[:, 2], t) >= 0:
                continue  # Back of marker, not the printed face.
            projected = cv2.projectPoints(obj, rotation, translation, self.K, self.D)[0].reshape(4, 2)
            residual = float(np.sqrt(np.mean((projected-pixels)**2)))
            Tct = np.eye(4); Tct[:3, :3] = R; Tct[:3, 3] = t
            Tbs = self.Tbc @ Tct @ np.linalg.inv(matrix(tag['T_station_tag'], 'T_station_tag'))
            tilt = math.acos(float(np.clip(Tbs[2, 2], -1, 1)))
            if residual > 1 or tilt > math.radians(12):
                continue
            pose = dict(forward=float(Tbs[0, 3]), right=float(-Tbs[1, 3]), down=float(-Tbs[2, 3]),
                        normal_yaw=math.atan2(Tbs[1, 0], Tbs[0, 0]), reprojection_px=residual,
                        tag_id=tag['id'], source='apriltag', camera_range=float(np.linalg.norm(t)))
            score = residual
            if prior is not None:
                delta = math.hypot(pose['forward']-prior['forward'], pose['right']-prior['right'])
                angle = abs(wrap(pose['normal_yaw']-prior['normal_yaw']))
                if delta > .15 or angle > math.radians(8):
                    continue
                score += delta + angle
            candidates.append((score, pose))
        candidates.sort(key=lambda x: x[0])
        if not candidates:
            raise ValueError('Pose AprilTag sem qualidade ou inconsistente com LiDAR')
        if len(candidates) > 1 and candidates[1][0]-candidates[0][0] < .05:
            p, q = candidates[0][1], candidates[1][1]
            if math.hypot(p['forward']-q['forward'], p['right']-q['right']) > .04 or abs(wrap(p['normal_yaw']-q['normal_yaw'])) > math.radians(3):
                raise ValueError('Pose planar ambigua; aguarde outra observacao')
        return candidates[0][1]

    def observe(self, image, station, prior=None):
        detections = self.detect(image)
        poses = []
        for tag in station['apriltags']:
            if tag['id'] not in detections:
                continue
            try:
                poses.append(self.pose(detections[tag['id']], tag, prior))
            except ValueError:
                continue
        if not poses:
            raise ValueError('Nenhum AprilTag cadastrado desta estacao com pose valida')
        best = min(poses, key=lambda p: p['reprojection_px'])
        for pose in poses:
            if math.hypot(pose['forward']-best['forward'], pose['right']-best['right']) > .08 or abs(wrap(pose['normal_yaw']-best['normal_yaw'])) > math.radians(5):
                raise ValueError('AprilTags da estacao discordam; conferir cadastro/calibracao')
        best.update(identity_ok=True, tag_ids=[p['tag_id'] for p in poses])
        return best
