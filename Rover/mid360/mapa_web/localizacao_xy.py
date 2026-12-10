"""Registro local do FAST-LIO sobre a nuvem congelada no momento do envio."""
import math
import json
from collections import deque

import numpy as np

from ordem_xy import DOCK_OFFSETS_M, docking_points
from scipy.spatial import cKDTree

ARRIVAL_M = .02
ARRIVAL_YAW = math.radians(2.)
DOCK_ARRIVAL_M = .05
DOCK_ARRIVAL_YAW = math.radians(3.)
DOCK_SLOW_RADIUS_M = 2.
DOCK_SPEED_SCALE = .5
DOCK_PASSAGE_MIN_M_S = .05
DOCK_FINAL_MIN_M_S = .03
P2_YAW_TOLERANCE = math.radians(10.)
P2_ENTRY_RADIUS_M = .18
P2_DRIFT_RADIUS_M = .20
P2_TURN_LIMIT = .225
P2_PULSE_LIMIT = math.radians(20.)
P2_ALIGN_SECONDS = .5


def load_p2_calibration(path):
    try:
        data = json.loads(path.read_bytes())
    except FileNotFoundError:
        return {}
    rates = {}
    for name, direction in [('esquerda', 1), ('direita', -1)]:
        if name not in data:
            continue
        rate = math.radians(data[name]['comando_deg_s'])
        duration = data[name]['pulso_max_s']
        if not (0 < rate <= P2_PULSE_LIMIT and 0 < duration <= 4.):
            raise ValueError('Calibração de giro de P2 fora dos limites')
        rates[direction] = (rate, duration)
    return rates


def dock_cost(distance_m, heading_error_deg):
    return (100. * distance_m)**2 + 2. * heading_error_deg**2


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

    def __init__(self, *, docking=False):
        self.radius = DOCK_ARRIVAL_M if docking else ARRIVAL_M
        self.yaw_tolerance = DOCK_ARRIVAL_YAW if docking else ARRIVAL_YAW
        self.reset()

    def reset(self):
        self.anchor = self.last_stamp = None

    def observe(self, xy, distance, stamp, yaw_error=0.):
        inside = distance <= self.radius and abs(yaw_error) <= self.yaw_tolerance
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


def segment_intercept(remaining, side):
    """Intercept angle from the station tangent to a point ahead on P2 → goal."""
    # Project onto the finite segment. Shorten the lookahead near the dock.
    projected = min(DOCK_OFFSETS_M[0], max(0., remaining))
    lookahead = .32 + .40 * min(1., max(0., (remaining-1.15)/.50))
    target_remaining = max(0., projected - lookahead)
    return math.atan2(side, max(0., remaining - target_remaining))


class AxisPivot:
    """Correct station heading at rest using the rover's measured turn dead band."""
    def __init__(self, calibration, tolerance, max_pulse_s):
        self.calibration = calibration or {}
        self.tolerance = tolerance
        self.max_pulse_s = max_pulse_s
        self.samples = deque()
        self.reset()

    def reset(self):
        self.samples.clear()
        self.settled = False
        self.since = None
        self.boost = 0.
        self.pulse = None
        self.previous_attempt = None
        self.rest_until = 0.

    def step(self, error, stamp, motion_yaw):
        history = self.samples
        if history and not 0 < stamp-history[-1][0] <= .55:
            self.reset()
        dt = min(.2, stamp-history[-1][0]) if history else 0.
        history.append((stamp, motion_yaw))
        while len(history) > 2 and stamp-history[1][0] >= .35:
            history.popleft()
        elapsed = stamp-history[0][0]
        rate = math.remainder(motion_yaw-history[0][1], 2*math.pi)/elapsed if elapsed >= .10 else 0.
        side = 1 if error >= 0 else -1
        closing = side*rate
        remaining = max(0., abs(error) - 1.6*max(0., closing))
        coasting_into_gate = remaining <= self.tolerance and closing >= math.radians(.65)
        if self.pulse is not None:
            direction, start_yaw, deadline, magnitude = self.pulse
            rotation = direction * math.remainder(motion_yaw-start_yaw, 2*math.pi)
            if rotation < -math.radians(1.5):
                raise ValueError('Rover girou no sentido oposto durante o alinhamento')
            if (side != direction or stamp >= deadline or abs(error) <= self.tolerance
                    or coasting_into_gate or rotation >= math.radians(1.4) or abs(rate) >= math.radians(4.)):
                self.previous_attempt = (direction, start_yaw, magnitude)
                self.pulse = None
                self.rest_until = stamp + 1.3
                self.boost = 0.
            else:
                return direction*magnitude
        if abs(error) <= self.tolerance:
            self.boost = 0.
            if self.since is None:
                self.since = stamp
            if (stamp >= self.rest_until and stamp-self.since >= P2_ALIGN_SECONDS
                    and abs(rate) <= math.radians(2.)):
                self.settled = True
            return 0.
        self.since = None
        self.settled = False
        # Reduce the turn before crossing the axis to allow for actuator lag and coast.
        if stamp < self.rest_until or coasting_into_gate:
            self.boost = 0.
            return 0.
        if side in self.calibration and (
                abs(error) <= math.radians(8.) or self.calibration[side][0] > P2_TURN_LIMIT):
            if elapsed >= .16 and abs(rate) <= math.radians(.65):
                floor, duration = self.calibration[side]
                magnitude = floor
                if self.previous_attempt is not None:
                    last_side, start_yaw, last_magnitude = self.previous_attempt
                    rotation = side*math.remainder(motion_yaw-start_yaw, 2*math.pi)
                    if last_side == side and abs(rotation) < math.radians(.4):
                        # Include coast during the rest before increasing the next pulse.
                        magnitude = min(1.20*floor, last_magnitude + math.radians(2.))
                self.pulse = (side, motion_yaw, stamp+min(duration, self.max_pulse_s), magnitude)
                return side*magnitude
            return 0.
        if self.boost*error < 0:
            self.boost = 0.
        if elapsed >= .16 and abs(rate) < math.radians(1.):
            self.boost += math.copysign(.025*dt, error)
        else:
            self.boost *= max(0., 1.-3.*dt)
        self.boost = max(-.16, min(.16, self.boost))
        turn = math.copysign(remaining, error) + self.boost
        return max(-P2_TURN_LIMIT, min(P2_TURN_LIMIT, turn))


class Aproximacao:
    """Segue o eixo e trava a translação ao cruzar o plano do destino."""

    def __init__(self, goal, wall_center=None, *, docking=False, calibration=None):
        self.goal = np.asarray(goal, dtype=float)
        self.wall = None if wall_center is None else np.asarray(wall_center[:2], dtype=float)
        self.axis = None
        self.stopped = False
        self.crossed = False
        self.trimming = False
        self.docking = docking
        self.final_pivot = AxisPivot(calibration, DOCK_ARRIVAL_YAW, .60) if docking else None
        self.steering_error = 0.
        self.settling = ParadaXY(docking=docking)
        self.creep_boost = 0.
        self.last_stamp = None
        self.progress = deque()

    def step(self, pose, stamp, *, speed_scale=1., motion_yaw=None):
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
            self.creep_boost = 0.
        self.progress.append((stamp, remaining, pose[3]))
        while len(self.progress) > 2 and stamp-self.progress[1][0] >= .6:
            self.progress.popleft()
        elapsed = stamp-self.progress[0][0]
        dt = min(.2, max(0., stamp-self.last_stamp)) if self.last_stamp is not None else .05
        if elapsed >= .20:
            closing_speed = max(0., (self.progress[0][1]-remaining) / elapsed)
            yaw_rate = math.remainder(pose[3]-self.progress[0][2], 2*math.pi) / elapsed
        cruise = 0.
        if self.wall is not None:
            axis_error = math.remainder(math.atan2(self.axis[1], self.axis[0])-pose[3], 2*math.pi)
            side = self.axis[0]*delta[1]-self.axis[1]*delta[0]
            # Docking follows the projected segment right up to its endpoint.
            if self.docking:
                correction = segment_intercept(remaining, side)
                # Once the projected track is inside the final disk, roll onto the
                # station tangent before stopping. Keep correcting larger offsets.
                blend = max((remaining-.05)/.23, (abs(side)-.02)/.02)
                correction *= max(0., min(1., blend))
            else:
                intercept = math.atan2(2.4*side, max(.10, remaining))
                blend = min(1., max(0., (remaining-.035)/.115))
                correction = blend * max(-.52, min(.52, intercept))
            steering_error = math.remainder(axis_error + correction, 2*math.pi)
        self.steering_error = steering_error
        # Aim inside the acceptance disk to leave room for coast and pose noise.
        inner = .010
        creeping_slowly = elapsed >= .40 and closing_speed < .008
        self.crossed |= remaining <= 0
        if self.docking:
            can_settle = self.stopped or self.last_stamp is None or (elapsed >= .40 and closing_speed < .002)
            self.stopped = self.crossed or distance <= .03 or (can_settle and distance <= DOCK_ARRIVAL_M)
        else:
            can_settle = (self.stopped or self.last_stamp is None or remaining <= inner or
                          (elapsed >= .40 and closing_speed < .002))
            self.stopped = self.crossed or distance <= inner or (can_settle and distance <= ARRIVAL_M)
        if self.stopped:
            v = w = 0.
            self.creep_boost = 0.
            if self.docking:
                self.last_stamp = stamp
                if distance <= DOCK_ARRIVAL_M:
                    self.steering_error = axis_error
                    if abs(axis_error) > math.radians(15):
                        raise ValueError('Rumo fora da faixa de ajuste fino no destino')
                    w = self.final_pivot.step(axis_error, stamp, pose[3] if motion_yaw is None else motion_yaw)
                    if w or abs(axis_error) > DOCK_ARRIVAL_YAW or stamp < self.final_pivot.rest_until:
                        self.settling.reset()
                        return 0., w, distance, False
                return 0., 0., distance, self.settling.observe(xy, distance, stamp, axis_error)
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
            if self.final_pivot is not None and self.final_pivot.samples:
                self.final_pivot.reset()
            self.settling.reset()
            self.trimming = False
            done = False
            if self.wall is None:
                v, w, _ = command(pose, self.goal, stop_radius=inner)
            else:
                if not self.docking and remaining < .10 and abs(axis_error) > math.radians(20):
                    raise ValueError('Rover fora da faixa de rumo para o ajuste fino junto ao destino')
                # Blend cruise into the existing low-speed final approach by distance.
                cruise = min(1., max(0., (remaining-.6)/.45)) if self.docking else 0.
                w = self.turn_rate(steering_error, yaw_rate, .22 + .23*cruise)
                v = .08 + .04*cruise
                if self.docking:
                    # Up to 0.5 cm/s less after P1 at the final approach scale.
                    v -= .01 * min(1., max(0., (DOCK_OFFSETS_M[1]-remaining)/.25))
            # Reserve distance for latency and coast. As measured speed drops,
            # the reserve is released, allowing a rover that stopped short to creep forward.
            reserve = .85 * closing_speed + closing_speed**2 / (2 * .20)
            creeping = (creeping_slowly and distance > ARRIVAL_M and .02 < remaining < .10
                        and abs(w) < .12 and v > 0.)
            if creeping:
                # A small aligned command overcomes the dead band near the target.
                v = min(.025, max(0., remaining-reserve)/.60)
            else:
                v = min(v, .45 * max(0., remaining-reserve))
            v *= speed_scale
            # Recover traction gradually only when FAST-LIO measures a near-standstill.
            if speed_scale < 1. and creeping and closing_speed < .002:
                self.creep_boost = min(.035 - .025*speed_scale, self.creep_boost + .008*dt)
            else:
                self.creep_boost = max(0., self.creep_boost - .008*dt)
            if speed_scale < 1. and .02 < remaining < .10 and abs(w) < .12 and v > 0.:
                v = min(v + self.creep_boost, .035, max(0., remaining-reserve)/.60)
            stop_angle = math.radians(12)
            if self.docking and self.wall is not None:
                # When there is room to intercept the axis, steer while rolling.
                # Check the projected lateral offset over the next 20 cm first.
                projected_side = side + min(.20, max(0., remaining))*math.sin(axis_error)
                corridor = max(abs(side), abs(projected_side))
                clearance = min(1., max(0., (.10-corridor)/.025))
                approach = min(1., max(0., (remaining-.12)/.18))
                heading = min(1., max(0., (math.radians(15)-abs(axis_error))/math.radians(5)))
                stop_angle += math.radians(14)*min(clearance, approach, heading)
                stop_angle += cruise * (math.radians(28) - stop_angle)
            if self.wall is not None:
                # Restore forward motion gradually after the nose follows the intercept direction.
                v *= max(0., 1.-abs(steering_error)/stop_angle)
            if self.docking:
                # Release the traction floor as braking room or heading clearance runs out.
                room = max(0., remaining-reserve)
                aligned = min(1., max(0., (stop_angle-abs(steering_error))/math.radians(5+2*cruise)))
                floor = DOCK_FINAL_MIN_M_S + cruise*(DOCK_PASSAGE_MIN_M_S-DOCK_FINAL_MIN_M_S)
                v = max(v, min(floor, .55*room)*aligned)
        self.last_stamp = stamp
        return v, speed_scale * w, distance, done

    @staticmethod
    def turn_rate(error, measured_rate, limit):
        rate = .95*error - .28*max(-.6, min(.6, measured_rate))
        if abs(measured_rate) < .01 and abs(error) > math.radians(1.2):
            rate = math.copysign(max(abs(rate), .045), error)
        return max(-limit, min(limit, rate))


class Percurso:
    def __init__(self, goal, wall=None, *, p2_calibration=None):
        self.points = docking_points(goal, wall)
        self.index = 0
        self.choose_start = wall is not None
        self.aligning_p2 = False
        self.p2_heading_error_deg = self.steering_error = None
        self.p2_pivot = AxisPivot(p2_calibration, P2_YAW_TOLERANCE, 4.)
        self.arrival = Aproximacao(self.points[-1], wall['center'] if wall is not None else None,
                                   docking=wall is not None, calibration=p2_calibration)
        self.heading = None
        if wall is not None:
            last_leg = np.asarray(self.points[-1]) - self.points[-2]
            self.arrival.axis = last_leg / np.linalg.norm(last_leg)
            self.heading = math.atan2(last_leg[1], last_leg[0])

    def step(self, pose, stamp, *, motion_yaw=None):
        if self.choose_start:
            p2, p1 = np.asarray(self.points[:2])
            inward = p1 - p2
            along = (np.asarray(pose[:2]) - p2) @ inward / np.linalg.norm(inward)
            # Join the segment directly when the rover is already downstream of P2.
            if along >= -1e-9 and math.dist(pose[:2], p2) > P2_ENTRY_RADIUS_M:
                self.index = len(self.points)-1
            self.choose_start = False
        if self.heading is not None and self.index == 0:
            distance = math.dist(pose[:2], self.points[0])
            if distance <= (P2_DRIFT_RADIUS_M if self.aligning_p2 else P2_ENTRY_RADIUS_M):
                self.aligning_p2 = True
                self.steering_error = math.remainder(self.heading-pose[3], 2*math.pi)
                turn = self.p2_pivot.step(self.steering_error, stamp, pose[3] if motion_yaw is None else motion_yaw)
                if self.p2_pivot.settled:
                    self.p2_heading_error_deg = math.degrees(self.steering_error)
                    self.aligning_p2 = False
                    self.index = len(self.points)-1
                else:
                    return 0., turn, distance, False
            elif self.aligning_p2:
                self.aligning_p2 = False
                self.p2_pivot.reset()
        scale = 1.
        if self.heading is not None and math.dist(pose[:2], self.points[-1]) < DOCK_SLOW_RADIUS_M:
            scale = DOCK_SPEED_SCALE
        if self.index == len(self.points)-1:
            result = self.arrival.step(pose, stamp, speed_scale=scale, motion_yaw=motion_yaw)
            self.steering_error = self.arrival.steering_error
            return result
        delta = np.asarray(self.points[0]) - pose[:2]
        # Intercept the station axis upstream, then reach P2 along its tangent.
        axis = self.arrival.axis
        delta -= max(0., float(delta @ axis)-.55)*axis
        self.steering_error = math.remainder(math.atan2(delta[1], delta[0])-pose[3], 2*math.pi)
        v, w, distance = command(pose, self.points[self.index], steering_vector=delta)
        # Keep rolling through moderate course corrections. Fade to a pivot by 28 degrees.
        traction = min(1., max(0., (math.radians(28)-abs(self.steering_error))/math.radians(7)))
        return max(scale*v, DOCK_PASSAGE_MIN_M_S*traction), scale*w, distance, False

    @property
    def stage(self):
        if self.aligning_p2:
            return 'alinhar em P2'
        if self.heading is not None and self.index == len(self.points)-1:
            return 'segmento P2 → destino'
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
