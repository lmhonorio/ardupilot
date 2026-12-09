"""Registro local do FAST-LIO sobre a nuvem congelada no momento do envio."""
import math
from collections import deque

import numpy as np

from ordem_xy import DOCK_OFFSETS_M, docking_points
from scipy.spatial import cKDTree

ARRIVAL_M = .02
ARRIVAL_YAW = math.radians(2.)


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


def command(pose, goal, *, steering_vector=None, stop_radius=ARRIVAL_M):
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    distance = math.hypot(dx, dy)
    if distance <= stop_radius:
        return 0., 0., distance
    if steering_vector is not None:
        dx, dy = steering_vector
    angle = math.remainder(math.atan2(dy, dx) - pose[3], 2 * math.pi)
    return (min(.12, .65 * distance) * max(0., 1 - abs(angle) / .38),
            max(-.45, min(.45, angle)), distance)


class ParadaXY:
    """Confirma uma janela contínua de posições estáveis no mesmo lado da tolerância."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = self.last_stamp = None

    def observe(self, xy, distance, stamp, yaw_error=0.):
        inside = distance <= ARRIVAL_M and abs(yaw_error) <= ARRIVAL_YAW
        if (self.anchor is None or not 0 < stamp-self.last_stamp <= .55 or
                inside != self.inside or math.dist(xy, self.anchor) > .006 or
                abs(math.remainder(yaw_error-self.anchor_yaw, 2*math.pi)) > math.radians(1.)):
            self.anchor = tuple(xy)
            self.anchor_yaw = yaw_error
            self.start = stamp
            self.inside = inside
        self.last_stamp = stamp
        if stamp-self.start < 1.:
            return False
        if not inside:
            raise ValueError(f'Parada fora da tolerância: erro X,Y {distance:.3f} m, '
                             f'erro de rumo {math.degrees(yaw_error):+.1f}°')
        return True


class Aproximacao:
    """Segue o eixo e trava a translação ao cruzar o plano do destino."""

    def __init__(self, goal, wall_center=None):
        self.goal = np.asarray(goal, dtype=float)
        self.wall = None if wall_center is None else np.asarray(wall_center[:2], dtype=float)
        self.axis = None
        self.stopped = False
        self.crossed = False
        self.trimming = False
        self.settling = ParadaXY()
        self.last_stamp = None
        self.progress = deque()

    def step(self, pose, stamp):
        xy = np.asarray(pose[:2], dtype=float)
        delta = self.goal - xy
        distance = float(np.linalg.norm(delta))
        if self.axis is None:
            direction = delta if self.wall is None else self.wall-self.goal
            self.axis = direction/max(np.linalg.norm(direction), 1e-9)
        remaining = float(delta @ self.axis)
        closing_speed = yaw_rate = axis_error = steering_error = 0.
        if self.last_stamp is not None and not 0 < stamp-self.last_stamp <= .55:
            self.progress.clear()
        self.progress.append((stamp, remaining, pose[3]))
        while len(self.progress) > 1 and stamp-self.progress[0][0] > .6:
            self.progress.popleft()
        elapsed = stamp-self.progress[0][0]
        if elapsed >= .20:
            closing_speed = max(0., (self.progress[0][1]-remaining) / elapsed)
            yaw_rate = math.remainder(pose[3]-self.progress[0][2], 2*math.pi) / elapsed
        if self.wall is not None:
            axis_error = math.remainder(math.atan2(self.axis[1], self.axis[0])-pose[3], 2*math.pi)
            side = self.axis[0]*delta[1]-self.axis[1]*delta[0]
            # Intercept the centreline early, then blend to its tangent on the final centimetres.
            intercept = math.atan2(2.4*side, max(.10, remaining))
            blend = min(1., max(0., (remaining-.035)/.115))
            steering_error = math.remainder(axis_error + blend*max(-.52, min(.52, intercept)), 2*math.pi)
        # Aim inside the acceptance disk to leave room for coast and pose noise.
        inner = .010
        creeping_slowly = elapsed >= .40 and closing_speed < .008
        self.crossed |= remaining <= 0
        can_settle = (self.stopped or self.last_stamp is None or remaining <= inner or
                      (elapsed >= .40 and closing_speed < .002))
        self.stopped = self.crossed or distance <= inner or (can_settle and distance <= ARRIVAL_M)
        if self.stopped:
            v = w = 0.
            # Hysteresis avoids restarting a pivot on small pose noise once centred.
            if self.wall is not None and distance <= ARRIVAL_M:
                if abs(axis_error) > ARRIVAL_YAW:
                    self.trimming = True
                elif abs(axis_error) <= ARRIVAL_YAW*.60:
                    self.trimming = False
            else:
                self.trimming = False
            if self.trimming:
                if abs(axis_error) > math.radians(15):
                    raise ValueError('Rumo fora da faixa de ajuste fino no destino')
                self.settling.reset()
                w = max(-.10, min(.10, .55*axis_error - .20*yaw_rate))
                if elapsed >= .40 and abs(yaw_rate) < .008:
                    w = math.copysign(max(abs(w), .04), axis_error)
                done = False
            else:
                done = self.settling.observe(xy, distance, stamp, axis_error)
        else:
            self.settling.reset()
            done = False
            if self.wall is None:
                v, w, _ = command(pose, self.goal, stop_radius=inner)
            else:
                if remaining < .10 and abs(axis_error) > math.radians(20):
                    raise ValueError('Rover fora da faixa de rumo para o ajuste fino junto ao destino')
                w = self.turn_rate(steering_error, yaw_rate, .22)
                v = .08
            # Reserve distance for latency and coast. As measured speed drops,
            # the reserve is released, allowing a rover that stopped short to creep forward.
            reserve = .85 * closing_speed + closing_speed**2 / (2 * .20)
            if (creeping_slowly and distance > ARRIVAL_M and .02 < remaining < .10
                    and abs(w) < .12 and v > 0.):
                # A small aligned command overcomes the dead band near the target.
                v = min(.025, (remaining-reserve)/.60)
            else:
                v = min(v, .45 * max(0., remaining-reserve))
            v = min(v, .08 if self.wall is not None else .12)
            if self.wall is not None:
                # Restore forward motion gradually after the nose follows the intercept direction.
                v *= max(0., 1.-abs(steering_error)/math.radians(12))
        self.last_stamp = stamp
        return v, w, distance, done

    @staticmethod
    def turn_rate(error, measured_rate, limit):
        rate = .95*error - .28*max(-.6, min(.6, measured_rate))
        if abs(measured_rate) < .01 and abs(error) > math.radians(1.2):
            rate = math.copysign(max(abs(rate), .045), error)
        return max(-limit, min(limit, rate))


class Percurso:
    def __init__(self, goal, wall=None):
        self.points = docking_points(goal, wall)
        self.index = 0
        self.choose_start = wall is not None
        self.arrival = Aproximacao(self.points[-1], wall['center'] if wall is not None else None)
        self.heading = None
        if wall is not None:
            last_leg = np.asarray(self.points[-1]) - self.points[-2]
            self.arrival.axis = last_leg / np.linalg.norm(last_leg)
            self.heading = math.atan2(last_leg[1], last_leg[0])

    def step(self, pose, stamp):
        if self.choose_start:
            p2, p1 = np.asarray(self.points[:2])
            inward = p1 - p2
            along = (np.asarray(pose[:2]) - p2) @ inward / np.linalg.norm(inward)
            # Latch the decision on the first registered pose, including the P2 plane.
            self.index = 1 if along >= -1e-9 else 0
            self.choose_start = False
        if self.index < len(self.points)-1 and math.dist(pose[:2], self.points[self.index]) <= .12:
            self.index += 1
        if self.index == len(self.points)-1:
            return self.arrival.step(pose, stamp)
        v, w, distance = command(pose, self.points[self.index])
        return v, w, distance, False

    @property
    def stage(self):
        return 'destino' if self.index == len(self.points)-1 else f'{DOCK_OFFSETS_M[self.index]:g} m'


class SaidaDock:
    """Segue o eixo em marcha à ré, com o LiDAR como referência de posição."""

    EXTRA_REVERSE_M = 1.0

    def __init__(self, goal, wall):
        p2, p1, charge = docking_points(goal, wall)
        self.charge = np.asarray(charge)
        self.outward = np.asarray(p2) - p1
        self.outward /= np.linalg.norm(self.outward)
        final = np.asarray(p2) + self.EXTRA_REVERSE_M * self.outward
        self.points = [p1, p2, final.tolist()]
        self.heading = math.atan2(-self.outward[1], -self.outward[0])
        self.index = 0
        self.previous_xy = None
        self.arrival = Aproximacao(final, final + self.outward)
        self.arrival.axis = self.outward

    def inside(self, pose):
        return (math.dist(pose[:2], self.charge) <= .20 and
                abs(math.remainder(pose[3] - self.heading, 2*math.pi)) <= math.radians(20))

    @property
    def stage(self):
        return ('ré até P1', 'ré até P2', f'ré até {self.EXTRA_REVERSE_M:g} m além de P2')[self.index]

    def passage_error(self, point, target):
        offset = np.asarray(point[:2])-target
        return (float(offset @ self.outward),
                float(offset @ [-self.outward[1], self.outward[0]]))

    def resume_passage(self, pose, stop):
        """Continue only a verified intermediate-plane crossing of the same order."""
        i = stop['leg']
        if i not in (0, 1) or math.dist(pose[:2], stop['pose'][:2]) > .45:
            raise ValueError('Posição atual incompatível com a parada na passagem')
        target = self.points[i]
        first, last = [self.passage_error(p, target) for p in (stop['pose'], pose)]
        if (not 0 <= first[0] <= .30 or not -.03 <= last[0] <= .45
                or max(abs(first[1]), abs(last[1])) > .12
                or abs(math.remainder(pose[3]-self.heading, 2*math.pi)) > math.radians(20)):
            raise ValueError('Passagem pelo eixo não confirmada pelo FAST-LIO')
        self.index = i+1
        self.previous_xy = None

    def step(self, pose, stamp):
        if abs(math.remainder(pose[3] - self.heading, 2*math.pi)) > math.radians(30):
            raise ValueError('Rover desalinhado com o eixo da saída em ré')
        rear = [*pose[:3], pose[3] + math.pi]
        if self.index < len(self.points)-1:
            target = self.points[self.index]
            delta = np.asarray(target) - pose[:2]
            remaining = float(delta @ self.outward)
            distance = float(np.linalg.norm(delta))
            xy = np.asarray(pose[:2])
            previous = self.previous_xy
            self.previous_xy = xy
            crossed = False
            if previous is not None and remaining <= 0:
                before, before_side = self.passage_error(previous, target)
                after, after_side = self.passage_error(xy, target)
                if before < 0 <= after and np.linalg.norm(xy-previous) <= .35:
                    side_at_plane = before_side + (after_side-before_side)*(-before)/(after-before)
                    crossed = abs(side_at_plane) <= .12 and abs(after_side) <= .12
            if distance <= .07 or crossed:
                self.index += 1
                return self.step(pose, stamp)
            elif remaining <= 0:
                raise ValueError(f'Rover passou pelo plano de P{self.index+1} fora da tolerância')
            else:
                steer = delta + max(0., .30-remaining) * self.outward
                v, w, _ = command(rear, target, steering_vector=steer)
                return -v, w, distance, False
        v, w, distance, done = self.arrival.step(rear, stamp)
        return -v, w, distance, done
