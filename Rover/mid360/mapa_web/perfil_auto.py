"""Perfil do último waypoint do mapa. Executado na Raspberry junto ao MAVROS."""
import json
import math
import os
from pathlib import Path
import tempfile
import time

import rclpy
from mavros_msgs.msg import State, WaypointList, WaypointReached
from mavros_msgs.srv import CommandLong, ParamSetV2
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

DIRECTORY = Path(os.environ.get('MAPA_PROFILE_DIR', '/var/lib/mapa-auto'))
TARGET = DIRECTORY / 'alvo.json'
JOURNAL = DIRECTORY / 'giro-original.json'
COMPLETED = DIRECTORY / 'concluido.json'
RATE = 'ATC_STR_RAT_MAX'
SPEED = .5


def save(path, data):
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
        json.dump(data, stream, allow_nan=False)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(stream.name, path)


def load(path):
    return json.loads(path.read_text()) if path.exists() else None


def matches(target, mission):
    if not target or mission is None:
        return False
    idx = target['index']
    if idx != mission.current_seq or len(mission.waypoints) != idx + 1 or idx < 2:
        return False
    speed, wp = mission.waypoints[-2:]
    return (speed.command == 178 and speed.param2 == SPEED and wp.command == 16
            and abs(wp.x_lat-target['lat']) < 1.2e-7 and abs(wp.y_long-target['lon']) < 1.2e-7)


class Guard:
    def __init__(self, node):
        self.node = node
        self.state = self.mission = None
        self.done = load(COMPLETED)
        self.state_time = 0.
        self.running = None
        self.get = node.create_client(GetParameters, '/mavros/param/get_parameters')
        self.set = node.create_client(ParamSetV2, '/mavros/param/set')
        self.cmd = node.create_client(CommandLong, '/mavros/cmd/command')
        node.create_subscription(State, '/mavros/state', self.on_state, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(WaypointList, '/mavros/mission/waypoints', self.on_list, qos)
        node.create_subscription(WaypointReached, '/mavros/mission/reached', self.reached, 5)

    def on_state(self, state):
        self.state = state
        self.state_time = time.monotonic()
        if state.connected and state.mode != 'AUTO' and self.done is not None:
            COMPLETED.unlink(missing_ok=True)
            self.done = None

    def on_list(self, mission):
        self.mission = mission

    def reached(self, msg):
        target = load(TARGET)
        if matches(target, self.mission) and msg.wp_seq == target['index']:
            save(COMPLETED, target)
            self.done = target

    def call(self, client, request):
        if not client.service_is_ready():
            raise ValueError(f'{client.srv_name} indisponível')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=4.)
        if not future.done():
            client.remove_pending_request(future)
            raise ValueError(f'{client.srv_name} sem resposta')
        result = future.result()
        if not getattr(result, 'success', True):
            raise ValueError(f'{client.srv_name} recusado')
        return result

    def rate(self):
        value = self.call(self.get, GetParameters.Request(names=[RATE])).values[0]
        if value.type != ParameterType.PARAMETER_DOUBLE or not math.isfinite(value.double_value):
            raise ValueError(f'Sem leitura de {RATE}')
        return value.double_value

    def set_rate(self, rate):
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=rate)
        result = self.call(self.set, ParamSetV2.Request(param_id=RATE, value=value))
        if not math.isclose(result.value.double_value, rate, rel_tol=1.e-5):
            raise ValueError(f'Cube não confirmou {RATE}={rate}')

    def active(self, target):
        return (self.state.armed and self.state.mode == 'AUTO' and target != self.done
                and matches(target, self.mission))

    def update(self):
        if not self.state or not self.state.connected or time.monotonic()-self.state_time > 3:
            return
        if self.state.mode == 'AUTO' and self.mission is None:
            return  # Wait for the mission following a node/FCU restart.
        target = load(TARGET)
        journal = load(JOURNAL)
        if not self.active(target):
            self.running = None
            if journal:
                # Preserve any subsequent manual edit to this parameter.
                if math.isclose(self.rate(), journal['limited'], rel_tol=1.e-5):
                    self.set_rate(journal['original'])
                JOURNAL.unlink()
            return
        if self.running == target:
            return
        if not journal:
            original = self.rate()
            if original <= 0:
                raise ValueError(f'{RATE} sem limite positivo para reduzir')
            journal = dict(original=original, limited=original / 2.)
            save(JOURNAL, journal)
        if not self.active(target):
            return
        self.set_rate(journal['limited'])
        if not self.active(target):
            return
        # Reassert the native mission speed when AUTO resumes directly at the NAV item.
        self.call(self.cmd, CommandLong.Request(command=178, param1=1., param2=SPEED, param3=-1.))
        self.running = target
        self.node.get_logger().info(f"WP {target['index']}: {SPEED} m/s, {journal['limited']} graus/s")


if __name__ == '__main__':
    DIRECTORY.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('mapa_perfil_auto')
    guard = Guard(node)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            try:
                guard.update()
            except (ValueError, OSError) as exc:
                node.get_logger().warning(str(exc), throttle_duration_sec=5.)
                time.sleep(.15)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
