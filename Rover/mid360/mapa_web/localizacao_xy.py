"""Registro local do FAST-LIO sobre a nuvem congelada no momento do envio."""
import math

import numpy as np
from scipy.spatial import cKDTree

ARRIVAL_M = .02


def transform(points, correction):
    dx, dy, yaw = correction
    c, s = math.cos(yaw), math.sin(yaw)
    output = points.copy()
    output[:, 0] = c * points[:, 0] - s * points[:, 1] + dx
    output[:, 1] = s * points[:, 0] + c * points[:, 1] + dy
    return output


class Localizacao:
    def __init__(self, reference):
        self.tree = cKDTree(reference)
        self.correction = np.zeros(3)

    def match(self, scan, pose, exclusion):
        # Ignore chassis, ground below the web cut and distant, sparse returns.
        distance = np.linalg.norm(scan[:, :2] - pose[:2], axis=1)
        scan = scan[(distance > max(.65, exclusion)) & (distance < 18.) &
                    (scan[:, 2] >= pose[2] - .20)]
        _, idx = np.unique(np.floor(scan / .14).astype(np.int32), axis=0, return_index=True)
        sample = scan[idx[::max(1, math.ceil(len(idx) / 1800))]]
        correction = self.correction.copy()
        for _ in range(8):
            moved = transform(sample, correction)
            distances, nearest = self.tree.query(moved, distance_upper_bound=.30)
            keep = distances < .22
            if keep.sum() < 45 or keep.mean() < .48:
                raise ValueError('Cobertura insuficiente da varredura no mapa enviado')
            a = sample[keep, :2]
            b = self.tree.data[nearest[keep], :2]
            ca, cb = a.mean(axis=0), b.mean(axis=0)
            u, v = (a-ca).T
            x, y = (b-cb).T
            if np.linalg.eigvalsh(np.cov(a.T))[0] < .12:
                raise ValueError('Geometria insuficiente para localizar em X,Y')
            angle = math.atan2(u @ y - v @ x, u @ x + v @ y)
            translation = cb - transform(ca[None, :], [0, 0, angle])[0]
            updated = np.array([*translation, angle])
            change = np.linalg.norm(updated - correction)
            correction = updated
            if change < .001:
                break
        moved = transform(sample, correction)
        distances, neighbors = self.tree.query(moved, distance_upper_bound=.30)
        keep = distances < .15
        if keep.sum() < 45 or keep.mean() < .45 or np.median(distances[keep]) > .09:
            raise ValueError('Registro da nuvem impreciso')
        # Check horizontal observability with surface normals. A floor or a
        # single flat wall can give a low ICP residual while sliding along it.
        ids = neighbors[keep][::max(1, int(keep.sum()) // 100)]
        _, hood = self.tree.query(self.tree.data[ids], k=9)
        patches = self.tree.data[hood]
        centered = patches - patches.mean(axis=1, keepdims=True)
        vals, vecs = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
        planar = (vals[:, 0] < .45 * vals[:, 1]) & (vals[:, 1] > .002)
        normals = vecs[planar, :2, 0]
        if len(normals) < 12 or np.linalg.eigvalsh(normals.T @ normals)[0] / len(ids) < .025:
            raise ValueError('Mapa sem superfícies que restrinjam os dois eixos')
        corrected = transform(np.array([pose[:3]], dtype=float), correction)[0]
        previous = transform(np.array([pose[:3]], dtype=float), self.correction)[0]
        if (math.dist(corrected[:2], previous[:2]) > .30 or
                abs(math.remainder(correction[2]-self.correction[2], 2*math.pi)) > math.radians(8)
                or math.dist(corrected[:2], pose[:2]) > 1.0):
            raise ValueError('Correção incompatível com a sessão do FAST-LIO')
        self.correction = correction
        return [*corrected, pose[3] + correction[2]], float(np.median(distances[keep]))


def command(pose, goal):
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    distance = math.hypot(dx, dy)
    if distance <= ARRIVAL_M:
        return 0., 0., distance
    angle = math.remainder(math.atan2(dy, dx) - pose[3], 2 * math.pi)
    return (min(.12, .65 * distance) * max(0., 1 - abs(angle) / .38),
            max(-.45, min(.45, angle)), distance)


class Aproximacao:
    """Freia na chegada e trava a manobra ao cruzar o plano do destino."""

    def __init__(self, goal, wall_center=None):
        self.goal = np.asarray(goal, dtype=float)
        self.wall = None if wall_center is None else np.asarray(wall_center[:2], dtype=float)
        self.axis = None
        self.stopped = False
        self.settled_from = None
        self.last_stamp = None

    def step(self, pose, stamp):
        xy = np.asarray(pose[:2], dtype=float)
        delta = self.goal - xy
        distance = float(np.linalg.norm(delta))
        if self.axis is None:
            direction = delta if self.wall is None else self.wall-self.goal
            self.axis = direction/max(np.linalg.norm(direction), 1e-9)
        remaining = float(delta @ self.axis)
        v, w, _ = command(pose, self.goal)
        crossing = remaining <= 0
        self.stopped |= distance <= ARRIVAL_M or crossing
        if self.stopped:
            # Never steer back inside the dock. Confirm the final measured pose.
            if (self.settled_from is None or stamp-self.last_stamp > .55 or
                    np.linalg.norm(xy-self.settled_from[1]) > .012):
                self.settled_from = (stamp, xy)
            done = stamp-self.settled_from[0] >= .8
            if done and distance > .035:
                raise ValueError(f'Parada fora da tolerância: erro final {distance:.3f} m')
            v = w = 0.
        else:
            done = False
            if self.wall is not None and remaining < .30 and abs(w) > .35:
                raise ValueError('Rumo incompatível perto do dock; manobra interrompida')
            # Reserve distance for the age of a fresh scan, control and braking.
            v = min(v, max(0., remaining)*.55)
        self.last_stamp = stamp
        return v, w, distance, done


class Percurso:
    def __init__(self, goal, wall=None):
        from ordem_xy import docking_points
        self.points = docking_points(goal, wall) if wall is not None else [goal]
        self.index = 0
        self.arrival = Aproximacao(goal, wall)

    def step(self, pose, stamp):
        if self.index < len(self.points)-1 and math.dist(pose[:2], self.points[self.index]) <= .12:
            self.index += 1
        if self.index == len(self.points)-1:
            return self.arrival.step(pose, stamp)
        v, w, distance = command(pose, self.points[self.index])
        return v, w, distance, False

    @property
    def stage(self):
        return 'destino' if self.index == len(self.points)-1 else ('5 m', '3 m')[self.index]
