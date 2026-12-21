"""Canal local para a sessão nativa da estação. Nunca repete movimento."""
from pathlib import Path
import socket
import stat
import struct
import time

from pymavlink.dialects.v20 import ardupilotmega as mav

# All processes run on the same Pi. Only local monotonic time is comparable.
FRAME = struct.Struct('!dIi10s')
MAX_AGE = .10
REQUESTS = ('ST_DOCK', 'ST_EXIT', 'ST_HELD', 'ST_TIME', 'ST_VOLTS')
ACTIONS = (b'ST_WAIT', b'ST_KEEP', b'ST_MOVE', b'ST_STOP', b'ST_GO', b'ST_AT', b'ST_DONE', b'ST_FAIL')


class StationSender:
    def __init__(self, path):
        self.path = path
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

    def send(self, token, action, value):
        data = FRAME.pack(time.monotonic(), token, value, action.encode('ascii'))
        # No replay after reconnect and no second path via MAVROS on failure.
        self.sock.sendto(data, self.path)

    def close(self):
        self.sock.close()


def listen(path):
    path = Path(path)
    if path.exists():
        if not stat.S_ISSOCK(path.lstat().st_mode):
            raise ValueError(f'Caminho do canal ocupado: {path}')
        path.unlink()
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    sock.bind(str(path))
    path.chmod(0o600)
    sock.setblocking(False)
    return sock


class StationRelay:
    """An independent check on the USB side, using only live Cube messages."""
    def __init__(self, sysid):
        self.sysid = sysid
        self.codec = mav.MAVLink(None, sysid, mav.MAV_COMP_ID_PATHPLANNER)
        self.heartbeat = self.session = self.lio = self.peer = None
        self.last_move = self.last_warning = None
        self.sent = self.dropped = 0
        self.max_age = self.max_gap = 0.

    def observe(self, msg, peer):
        if (peer[0] != '127.0.0.1' or msg.get_srcSystem() != self.sysid or
                msg.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1):
            return
        kind = msg.get_type()
        if kind == 'HEARTBEAT' and msg.type == mav.MAV_TYPE_GROUND_ROVER and msg.autopilot == mav.MAV_AUTOPILOT_ARDUPILOTMEGA:
            if self.peer != peer:
                self.session = self.lio = None
            self.peer = peer
            self.heartbeat = time.monotonic(), msg.custom_mode, bool(msg.base_mode & 128), msg.system_status
        elif self.peer == peer:
            if kind == 'NAMED_VALUE_INT' and msg.name in REQUESTS:
                if not self.session or self.session[1] != msg.time_boot_ms:
                    self.last_move = None
                    self.lio = None
                self.session = time.monotonic(), msg.time_boot_ms, msg.name
            elif kind == 'NAMED_VALUE_FLOAT' and msg.name == 'LIO_DOCK':
                self.lio = time.monotonic() if msg.value == 1. else None

    def packet(self, data):
        if len(data) != FRAME.size or not self.session or not self.heartbeat:
            return
        sent, token, value, action = FRAME.unpack(data)
        action = action.rstrip(b'\0')
        now = time.monotonic()
        stamp, active, operation = self.session
        hb, mode, armed, status = self.heartbeat
        if (action not in ACTIONS or not token or token != active or
                not 0 <= now-sent <= MAX_AGE or not 0 <= now-stamp < .85):
            return
        if action in (b'ST_GO', b'ST_MOVE'):
            if action == b'ST_GO':
                if operation != 'ST_HELD':
                    return
            elif operation not in ('ST_DOCK', 'ST_EXIT'):
                return
            speed = ((value >> 11) & 1023)-512
            yaw = (value & 2047)-1024
            if abs(speed) > 125 or abs(yaw) > 460 or (operation == 'ST_EXIT' and speed > 0):
                return
            # Zero commands keep the initial brake while LIO is being selected.
            # The Cube independently checks the sequence and the 600 ms watchdog.
            if speed or yaw or action == b'ST_GO':
                if (not armed or status >= 5 or mode not in (8, 10, 17) or now-hb >= 2.5
                        or self.lio is None or now-self.lio > 1.4):
                    return
        elif action == b'ST_AT' and operation not in ('ST_TIME', 'ST_VOLTS'):
            return
        elif action in (b'ST_DONE', b'ST_KEEP') and operation != 'ST_HELD':
            return
        if action == b'ST_MOVE':
            if self.last_move is not None:
                self.max_gap = max(self.max_gap, now-self.last_move)
            self.last_move = now
        elif action in (b'ST_STOP', b'ST_FAIL', b'ST_DONE'):
            self.last_move = None
        self.max_age = max(self.max_age, now-sent)
        msg = self.codec.named_value_int_encode(token, action, value)
        packet = msg.pack(self.codec)
        self.codec.seq = (self.codec.seq+1) % 256
        return packet

    def forward(self, data, udp):
        packet = self.packet(data)
        if packet is not None:
            udp.sendto(packet, self.peer)
            self.sent += 1
        else:
            self.dropped += 1
        now = time.monotonic()
        if self.last_warning is None or now-self.last_warning >= 5.:
            print(f'Canal estação: enviados={self.sent} descartados={self.dropped} '
                  f'fila_max_ms={1000*self.max_age:.1f} intervalo_move_max_ms={1000*self.max_gap:.1f}', flush=True)
            self.last_warning = now
            self.sent = self.dropped = 0
            self.max_age = self.max_gap = 0.
