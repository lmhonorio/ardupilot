"""Fusão planar de pose LiDAR com a resposta do rover aos setpoints BODY de GUIDED."""
import math
from collections import deque


class FiltroMovimento:
    # Nominal closed-loop dynamics (setpoint to actual speed), not motor PWM gains.
    TAU_V = .45
    TAU_W = .35
    NEAR_M = 3.
    NEAR_WEIGHT = .85
    FAR_WEIGHT = .20
    REFERENCE_DT = .20
    COMMAND_TIMEOUT = .55
    MAX_PREDICTION_S = 1.
    MAX_INNOVATION_M = .12
    MAX_INNOVATION_YAW = math.radians(10.)

    def __init__(self, goal):
        self.goal = tuple(goal) if goal is not None else None
        self.pose = None
        self.v = self.w = 0.
        self.commands = deque()
        self.command = (-math.inf, 0., 0.)
        self.at = self.last_fix = None
        self.model_weight = 0.
        self.innovation_m = 0.
        self.rest_anchor = None

    def sent(self, timestamp, v, w):
        """Record only setpoints successfully published, in the sensor clock's epoch."""
        if not all(math.isfinite(a) for a in (timestamp, v, w)):
            raise ValueError('Comando não finito no filtro de movimento')
        last = self.commands[-1] if self.commands else self.command
        if timestamp < last[0]:
            raise ValueError('Relógio dos comandos retrocedeu')
        self.commands.append((timestamp, v, w))

    def _propagate(self, end, target_v, target_w):
        # Integrate the first-order longitudinal/yaw dynamics and planar unicycle.
        # Subdivide curved paths; average speeds include acceleration and braking.
        if end > self.at and (target_v or target_w):
            self.rest_anchor = None
        while self.at < end:
            until = min(self.at + .05, end)
            dt = until-self.at
            fv = -math.expm1(-dt/self.TAU_V)
            fw = -math.expm1(-dt/self.TAU_W)
            travel = target_v*dt + (self.v-target_v)*self.TAU_V*fv
            turn = target_w*dt + (self.w-target_w)*self.TAU_W*fw
            heading = self.pose[3]+turn/2.
            self.pose[0] += travel*math.cos(heading)
            self.pose[1] += travel*math.sin(heading)
            self.pose[3] = math.remainder(self.pose[3]+turn, math.tau)
            self.v += (target_v-self.v)*fv
            self.w += (target_w-self.w)*fw
            self.at = until

    def _advance(self, end):
        ts, v, w = self.command
        self._propagate(min(end, ts+self.COMMAND_TIMEOUT), v, w)
        self._propagate(end, 0., 0.)

    def observe(self, stamp, measured, *, distance_to_goal=None):
        if len(measured) != 4 or not all(math.isfinite(a) for a in (stamp, *measured)):
            raise ValueError('Pose não finita no filtro de movimento')
        if self.pose is None:
            self.pose = list(measured)
            self.at = self.last_fix = stamp
            self.rest_anchor = tuple(measured)
            return list(self.pose)
        if stamp <= self.at or stamp-self.last_fix > self.MAX_PREDICTION_S:
            raise ValueError('Sem referência LiDAR contínua para o filtro de movimento')
        dt = stamp-self.last_fix
        while self.commands and self.commands[0][0] <= stamp:
            event = self.commands.popleft()
            self._advance(event[0])
            self.command = event
        self._advance(stamp)
        dx, dy = measured[0]-self.pose[0], measured[1]-self.pose[1]
        da = math.remainder(measured[3]-self.pose[3], math.tau)
        self.innovation_m = math.hypot(dx, dy)
        if self.innovation_m > self.MAX_INNOVATION_M or abs(da) > self.MAX_INNOVATION_YAW:
            raise ValueError(f'Modelo e LiDAR divergentes: {self.innovation_m:.2f} m, {math.degrees(da):+.1f}°')
        if self.command[1:] == (0., 0.) and abs(self.v) < .004 and abs(self.w) < .015:
            if self.rest_anchor is None:
                self.rest_anchor = tuple(measured)
            elif (math.dist(measured[:2], self.rest_anchor[:2]) > .08 or
                  abs(math.remainder(measured[3]-self.rest_anchor[3], math.tau)) > math.radians(6.)):
                raise ValueError('LiDAR indica deslocamento após repouso previsto; confira a localização')
        if distance_to_goal is None and self.goal is not None:
            distance_to_goal = math.dist(self.pose[:2], self.goal)
        near = distance_to_goal is not None and distance_to_goal < self.NEAR_M
        prior = self.NEAR_WEIGHT if near else self.FAR_WEIGHT
        self.model_weight = prior**(dt/self.REFERENCE_DT)
        gain = 1.-self.model_weight
        self.pose[0] += gain*dx
        self.pose[1] += gain*dy
        self.pose[2] = measured[2]
        self.pose[3] = math.remainder(self.pose[3]+gain*da, math.tau)
        self.last_fix = stamp
        return list(self.pose)


class FiltroColeta:
    """Align Pi-clock motion telemetry to each synchronized mapping scan, on the PC."""

    def __init__(self):
        self.inputs = deque(maxlen=256)
        self.restart()

    def restart(self):
        self.filter = FiltroMovimento(None)
        self.consumed = -math.inf
        self.source = ''
        self.last_sample = None
        self.message = 'Aguardando telemetria e varredura simultâneas'

    def record(self, stamp, v, w, source):
        if (all(math.isfinite(a) for a in (stamp, v, w))
                and (not self.inputs or stamp > self.inputs[-1][0])):
            self.inputs.append((stamp, v, w, source))

    def pose(self, stamp, raw, goal, distance_to_goal=None):
        if self.last_sample is not None:
            if stamp <= self.last_sample:
                return None
            if stamp-self.last_sample > self.filter.MAX_PREDICTION_S:
                self.restart()
        self.last_sample = stamp
        recent = [event for event in self.inputs if event[0] <= stamp]
        if not recent or stamp - recent[-1][0] > self.filter.COMMAND_TIMEOUT:
            self.restart()
            return None
        if self.filter.last_fix is not None and stamp - self.filter.last_fix > self.filter.MAX_PREDICTION_S:
            self.message = 'Coleta filtrada pausada por divergência. Confira a pose e desmarque e marque o filtro para retomar.'
            return None
        self.source = recent[-1][3]
        self.filter.goal = goal
        for ts, v, w, _ in recent:
            if ts > self.consumed:
                self.filter.sent(ts, v, w)
                self.consumed = ts
        try:
            pose = self.filter.observe(stamp, raw, distance_to_goal=distance_to_goal)
        except ValueError as exc:
            self.message = str(exc)
            return None
        self.message = ''
        return pose
