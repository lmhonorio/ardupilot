"""Sessões da estação iniciadas pela Cube. Não arma nem troca o modo do operador."""
import os
import struct
import threading
import time

REQUESTS = ('ST_DOCK', 'ST_EXIT', 'ST_TIME', 'ST_VOLTS', 'ST_HELD')
# Measured from the last valid confirmation. Cube resets the counter at
# 800 ms and aborts at 1800 ms without ST_AT. Never renew it from a stale fix.
CHARGE_FIX_TIMEOUT_S = 1.30


def native_plan(plan):
    return bool(plan and any(w.command == 42702 and w.param4 == 716 for w in plan.waypoints))


def encode_velocity(sequence, v=0., w=0.):
    if not (-.125 <= v <= .125 and -.46 <= w <= .46):
        raise ValueError('Velocidade fora do limite da estação')
    bits = ((sequence & 2047) << 21) | ((round(v*1000)+512) << 11) | (round(w*1000)+1024)
    return bits if bits < 2**31 else bits - 2**32


class StationLink:
    def __init__(self, node):
        from mavros.mavlink import convert_to_rosmsg
        from mavros_msgs.msg import Mavlink
        from pymavlink import mavutil
        from rclpy.qos import qos_profile_sensor_data as qos
        self.node = node
        self.convert = convert_to_rosmsg
        self.sysid = int(os.getenv('ROVER_SYSID', '1'))
        self.codec = mavutil.mavlink.MAVLink(None, self.sysid, mavutil.mavlink.MAV_COMP_ID_PATHPLANNER)
        self.tx = threading.Lock()
        self.latest = None
        self.direct = None
        if os.getenv('STATION_SOCKET'):
            from canal_estacao import StationSender
            self.direct = StationSender(os.environ['STATION_SOCKET'])
            node.context.on_shutdown(self.direct.close)
        self.pub = node.create_publisher(Mavlink, f'/uas{self.sysid}/mavlink_sink', qos)
        node.create_subscription(Mavlink, f'/uas{self.sysid}/mavlink_source', self.receive, qos)

    def receive(self, msg):
        if (msg.sysid != self.sysid or msg.compid != 1 or msg.msgid != 252 or
                msg.framing_status != msg.FRAMING_OK):
            return
        data = b''.join(x.to_bytes(8, 'little') for x in msg.payload64)
        token, value, raw = struct.unpack('<Ii10s', data[:msg.len].ljust(18, b'\0')[:18])
        name = raw.rstrip(b'\0').decode('ascii', errors='replace')
        if token and name in REQUESTS:
            self.latest = time.monotonic(), token, name, value

    def request(self):
        req = self.latest
        if req and time.monotonic()-req[0] < .85:
            return req[1:]
        return None

    def send(self, token, action, value=0):
        with self.tx:
            if self.direct:
                try:
                    self.direct.send(token, action, value)
                except OSError as exc:
                    self.node.get_logger().error(f'Canal da estação indisponível: {exc}', throttle_duration_sec=2.)
                    if action in ('ST_MOVE', 'ST_GO', 'ST_STOP'):
                        raise ValueError('Falha no canal direto da estação') from exc
                return
            msg = self.codec.named_value_int_encode(token, action.encode('ascii'), value)
            msg.pack(self.codec)
            self.codec.seq = (self.codec.seq + 1) % 256
            self.pub.publish(self.convert(msg))


class StationManager(StationLink):
    """Observador da missão. O processo de navegação é o único que envia movimento."""
    def __init__(self, node):
        super().__init__(node)
        self.token = self.job = self.outcome = self.station = None
        self.locating = None
        self.charge_ref = self.charge_at = None
        self.charge_waiting = False
        node.create_timer(.35, self.waiting)

    def waiting(self):
        req = self.request()
        if req and self.locating == req[0]:
            self.send(req[0], 'ST_KEEP' if req[1] == 'ST_HELD' else 'ST_WAIT')

    def locate_entry(self, monitor, req):
        """Only the owner of ST_DOCK may extend localization under the Cube brake."""
        from missao_tag import nearest_order
        token, _, value = req
        expected = req

        def retry(reason):
            nonlocal expected
            if expected == req:
                # Sequence zero precedes the executor's first command (one).
                end = time.monotonic()+1.2
                while self.request() == req and time.monotonic() < end:
                    self.send(token, 'ST_STOP', encode_velocity(0))
                    time.sleep(.08)
                expected = (token, 'ST_HELD', value)
            if self.request() != expected:
                raise ValueError('Sem confirmação da frenagem para relocalizar')
            self.node.get_logger().warning(f'DOCK {token} freado. Repetindo localização: {reason}')

        self.locating = token
        try:
            meta, points = nearest_order(monitor, lambda: self.request() == expected,
                                         select_tag=None if value == -1 else value, on_timeout=retry)
            if self.request() != expected:
                raise ValueError('A Cube cancelou a entrada')
            if expected != req:
                meta['station_preheld'] = True
            meta['station_token'] = token
            return meta, points
        finally:
            self.locating = None

    def poll(self, monitor, refs):
        import ordem_xy as orders
        from missao_tag import submit_nearest
        req = self.request()
        if not req:
            return False
        token, op, value = req
        if token != self.token:
            self.token, self.job, self.outcome, self.station = token, None, None, None
            self.charge_ref = self.charge_at = None
            self.charge_waiting = False
            self.node.get_logger().info(f'Estação {op}, argumento {value}, sessão {token}')
        try:
            if self.outcome:
                self.send(token, self.outcome)
                return True
            current = orders.status()
            if self.job:
                if current.get('id') != self.job:
                    raise ValueError('A ordem da estação mudou')
                if current['state'] in orders.ACTIVE:
                    self.send(token, 'ST_KEEP' if op == 'ST_HELD' else 'ST_WAIT')
                elif current['state'] in ('concluída', 'saída concluída') and op == 'ST_HELD':
                    self.outcome = 'ST_DONE'
                    self.send(token, self.outcome)
                elif current['state'] == 'interrompida':
                    raise ValueError(current.get('message', 'Manobra interrompida'))
                return True
            if current['state'] in orders.ACTIVE or op == 'ST_HELD':
                raise ValueError('Outra manobra ou sessão sem proprietário')
            if op == 'ST_DOCK':
                if refs:
                    raise ValueError('Rover já está na estação. Use UNDOCK.')
                meta, points = self.locate_entry(monitor, req)
                self.job = submit_nearest(meta, points)['id']
            elif not refs and self.station is None:
                self.send(token, 'ST_WAIT')
            elif not refs and op in ('ST_TIME', 'ST_VOLTS') and self.charge_at is not None:
                if self.charge_ref.outside_station:
                    raise ValueError('CHARGE perdeu a posição ou o alinhamento dentro da estação')
                if time.monotonic() - self.charge_at >= CHARGE_FIX_TIMEOUT_S:
                    raise ValueError('CHARGE sem confirmação da estação por 1,30 s')
                if not self.charge_waiting:
                    self.node.get_logger().warning('CHARGE aguardando nova confirmação do FAST-LIO')
                    self.charge_waiting = True
                # ST_WAIT does not advance the Cube's charge timer or authorize exit.
                self.send(token, 'ST_WAIT')
            elif len(refs) != 1:
                raise ValueError('Posição na estação ausente ou ambígua')
            else:
                ref = refs[0]
                key = (ref.meta['map_id'], int(ref.meta.get('tag_id', ref.meta['map_id'])))
                if self.station and self.station != key:
                    raise ValueError('Identificação da estação mudou')
                self.station = key
                if op == 'ST_EXIT':
                    if value != -1 and value != key[1]:
                        raise ValueError('ID incorreto para saída')
                    self.job = ref.dispatch(station_token=token)['id']
                else:
                    if not ref.route.inside(ref.history[-1][2]):
                        raise ValueError('CHARGE exige pose dentro e alinhada na estação')
                    now = time.monotonic()
                    if self.charge_waiting:
                        gap = now - self.charge_at
                        if gap >= CHARGE_FIX_TIMEOUT_S:
                            raise ValueError('CHARGE recuperou a posição após o limite de 1,30 s')
                        self.node.get_logger().info(f'CHARGE confirmado novamente após {gap:.2f} s')
                        self.charge_waiting = False
                    self.charge_ref, self.charge_at = ref, now
                    # A Cube mede o tempo ou a tensão. Aqui só se confirma a imobilidade no dock.
                    self.send(token, 'ST_AT')
        except Exception as exc:
            self.node.get_logger().error(f'Falha na estação: {exc}')
            self.outcome = 'ST_FAIL'
            self.send(token, self.outcome)
        return True


class StationControl(StationLink):
    """Adaptador do seguidor FAST-LIO. ST_HELD significa saída inibida dentro do modo."""
    def __init__(self, node, token, exiting):
        from mavros_msgs.msg import State
        from rclpy.qos import qos_profile_sensor_data as qos
        super().__init__(node)
        self.token = token
        self.action = 'ST_EXIT' if exiting else 'ST_DOCK'
        self.lock = threading.RLock()
        self.phase = 'preparo'
        self.measuring_final_stop = False
        self.sequence = 0
        self.state = None
        self.zero_since = None
        if not exiting:
            node.create_timer(.1, self.refresh_zero)
        node.create_subscription(State, '/mavros/state', self.state_cb, qos)

    def state_cb(self, state):
        self.state = state

    def held(self):
        req = self.request()
        return bool(req and req[:2] == (self.token, 'ST_HELD'))

    def check(self):
        from docking_apriltag.entrar import stamp
        state = self.state
        req = self.request()
        if (not req or req[0] != self.token or req[1] not in (self.action, 'ST_HELD') or
                state is None or not state.connected or not state.armed or state.system_status >= 5 or
                getattr(state, 'mode', None) in ('HOLD', 'MANUAL', 'STEERING', 'GUIDED') or
                not -.05 <= time.time()-stamp(state) < 2.5):
            raise ValueError('Sessão de estação encerrada ou telemetria inválida')
        if self.held() != (self.phase == 'hold_do_executor'):
            raise ValueError('Estado de frenagem da estação mudou')

    def command(self, action, v=0., w=0.):
        self.sequence += 1
        self.send(self.token, action, encode_velocity(self.sequence, v, w))

    def refresh_zero(self):
        # One bounded repeat while a scan is processed. Never extrapolate motion
        # or renew the timestamp of the original stationary command.
        with self.lock:
            if self.zero_since is None:
                return
            age = time.monotonic() - self.zero_since
            if age < .2:
                return
            self.zero_since = None
            if age > .45 or self.phase != 'controle':
                return
            try:
                self.check()
            except ValueError:
                return
            self.command('ST_MOVE', 0., 0.)

    def transition(self, brake):
        with self.lock:
            self.zero_since = None
        self.check()
        end = time.monotonic()+1.2
        while time.monotonic() < end:
            req = self.request()
            if not req or req[0] != self.token:
                break
            if self.held() == brake:
                self.phase = 'hold_do_executor' if brake else 'controle'
                self.check()
                return
            self.command('ST_STOP' if brake else 'ST_GO')
            time.sleep(.06)
        raise ValueError('Sem confirmação da transição da estação')

    def request_guided(self, expected_mode=None):
        self.transition(False)

    def velocity(self, v, w):
        with self.lock:
            self.zero_since = None
            self.check()
            if self.phase != 'controle' or (self.action == 'ST_EXIT' and v > 0):
                raise ValueError('Movimento da estação não autorizado')
            self.command('ST_MOVE', v, w)
            if self.action == 'ST_DOCK' and v == w == 0.:
                self.zero_since = time.monotonic()

    def hold_for_recovery(self, *, final_measurement=False):
        self.measuring_final_stop = final_measurement
        self.transition(True)

    def finish(self, require_hold=False):
        with self.lock:
            self.zero_since = None
        if not require_hold:
            self.send(self.token, 'ST_FAIL')
        elif not self.held():
            self.hold_for_recovery(final_measurement=True)
