"""Leitura, substituição da cauda e conferência da missão ArduRover via MAVROS."""
import json
import math
import select
import sys
import time

import rclpy
from mavros_msgs.msg import State, Waypoint, WaypointList
from mavros_msgs.srv import WaypointPull, WaypointPush, WaypointSetCurrent
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType
from rclpy.qos import qos_profile_sensor_data
from perfil_auto import RATE, SPEED, TARGET, save

FIELDS = ('frame', 'command', 'param1', 'param2', 'param3', 'param4',
          'x_lat', 'y_long', 'z_alt', 'autocontinue')


def row(wp):
    return [getattr(wp, name) for name in FIELDS]


def same_rows(actual, expected):
    if len(actual) != len(expected):
        return False
    for i, (a, b) in enumerate(zip(actual, expected)):
        for name, left, right in zip(FIELDS, a, b):
            if i == 0 and name in ('x_lat', 'y_long', 'z_alt'):
                continue  # Home is supplied by the FCU and can update while disarmed.
            tolerance = 1.1e-7 if name in ('x_lat', 'y_long') else 1.e-5
            if not (math.isclose(left, right, abs_tol=tolerance, rel_tol=0)
                    or (math.isnan(left) and math.isnan(right))):
                return False
    return True


class Mission:
    def __init__(self, node):
        self.node = node
        self.last_state = 0.
        self.mode = ''
        self.wps = None
        node.create_subscription(State, '/mavros/state', self.state, qos_profile_sensor_data)
        # Volatile by design: only accept a new list following an explicit FCU pull.
        node.create_subscription(WaypointList, '/mavros/mission/waypoints', self.list_received, 5)
        self.pull = node.create_client(WaypointPull, '/mavros/mission/pull')
        self.push = node.create_client(WaypointPush, '/mavros/mission/push')
        self.select = node.create_client(WaypointSetCurrent, '/mavros/mission/set_current')
        self.params = node.create_client(GetParameters, '/mavros/param/get_parameters')

    def state(self, msg):
        self.mode = msg.mode if msg.connected else ''
        self.last_state = time.monotonic()

    def list_received(self, msg):
        self.wps = msg

    def wait(self, predicate, seconds, error):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() >= deadline:
                raise ValueError(error)
            rclpy.spin_once(self.node, timeout_sec=.1)

    def editable(self):
        if not self.mode or time.monotonic() - self.last_state > 3:
            raise ValueError('Estado da Cube ausente ou desatualizado.')
        if self.mode == 'AUTO':
            raise ValueError('Saia de AUTO antes de editar a missão.')

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5):
            raise ValueError('Serviço indisponível: ' + client.srv_name)
        self.editable()
        future = client.call_async(request)
        self.wait(future.done, 45, 'Sem confirmação de ' + client.srv_name)
        result = future.result()
        if not getattr(result, 'success', True):
            raise ValueError('Operação recusada: ' + client.srv_name)
        return result

    def read(self):
        self.wps = None
        count = self.call(self.pull, WaypointPull.Request()).wp_received
        if count == 0:
            return 0, []
        self.wait(lambda: self.wps is not None and len(self.wps.waypoints) == count,
                  4, 'Faltou a lista de waypoints após a leitura.')
        if self.wps.current_seq >= count:
            raise ValueError('Índice atual incompatível com a missão lida.')
        return self.wps.current_seq, list(self.wps.waypoints)

    def edit(self, lat, lon):
        self.wait(lambda: bool(self.mode), 8, 'Sem conexão com a Cube.')
        current, original = self.read()
        # ArduPilot reserves sequence zero for HOME, including the first upload.
        home = Waypoint(frame=0, command=16, autocontinue=True)
        prefix = original[:current + 1] or [home]
        destination = Waypoint(frame=3, command=16, autocontinue=True,
                               x_lat=lat, y_long=lon, z_alt=0.)
        speed = Waypoint(frame=0, command=178, autocontinue=True, param1=1.,
                         param2=SPEED, param3=-1.)
        already_selected = (current >= 2 and current == len(original) - 1 and
                            same_rows([row(w) for w in original],
                                      [row(w) for w in original[:-2]] + [row(speed), row(destination)]))
        if already_selected:
            prefix = original[:-2]
        plan = prefix + [speed, destination]
        index = len(plan) - 1
        restart, rate = self.call(self.params, GetParameters.Request(
            names=['MIS_RESTART', RATE])).values
        if len(prefix) > 1 and (restart.type != ParameterType.PARAMETER_INTEGER or restart.integer_value != 0):
            raise ValueError('Para retomar no waypoint selecionado, configure MIS_RESTART=0.')
        if rate.type != ParameterType.PARAMETER_DOUBLE or not rate.double_value > 0:
            raise ValueError(f'{RATE} precisa ter um limite positivo para reduzir o giro à metade.')
        print(json.dumps(dict(current=current, rows=[row(w) for w in original])), flush=True)
        # The PC records the original before authorizing any mutation.
        if not select.select([sys.stdin], [], [], 15)[0] or sys.stdin.readline().strip() != 'GRAVAR':
            raise ValueError('Gravação não autorizada pelo aplicativo.')
        seq, again = self.read()
        if seq != current or not same_rows([row(w) for w in again], [row(w) for w in original]):
            raise ValueError('A missão mudou durante a preparação. Selecione o ponto novamente.')
        try:
            if not already_selected:
                sent = self.call(self.push, WaypointPush.Request(start_index=0, waypoints=plan))
                if sent.wp_transfered != len(plan):
                    raise ValueError('Quantidade de itens transferidos divergente.')
            # On resuming, ArduRover starts the DO_CHANGE_SPEED immediately before the NAV.
            self.call(self.select, WaypointSetCurrent.Request(wp_seq=index-1))
            seq, received = self.read()
            if seq == index-1:
                self.wait(lambda: self.wps is not None and self.wps.current_seq == index, 6,
                          'A Cube não confirmou o próximo waypoint de navegação.')
                seq = self.wps.current_seq
            if seq != index or not same_rows([row(w) for w in received], [row(w) for w in plan]):
                raise ValueError('A missão ou o índice relidos divergem do solicitado.')
            save(TARGET, dict(index=index, lat=received[-1].x_lat, lon=received[-1].y_long))
        except Exception as exc:
            raise ValueError(f'Gravação sem confirmação completa. Confira a missão antes de AUTO. {exc}') from exc
        print(json.dumps(dict(index=index, removed=0 if already_selected else max(0,len(original)-len(prefix)),
                              speed=SPEED, turn_rate=rate.double_value/2,
                              latitude=received[-1].x_lat, longitude=received[-1].y_long)), flush=True)


if __name__ == '__main__':
    latitude, longitude = map(float, sys.argv[1:3])
    rclpy.init(args=[])
    node = rclpy.create_node('mapa_web_editar_missao')
    try:
        Mission(node).edit(latitude, longitude)
    except Exception as exc:
        print(json.dumps(dict(error=str(exc))), flush=True)
        sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
