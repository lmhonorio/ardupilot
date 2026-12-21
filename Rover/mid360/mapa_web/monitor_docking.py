"""Permissão temporária de realinhamento. Apenas observa a Cube e o executor."""
import re
import struct
import time

import ordem_xy


class RecoveryMonitor:
    def __init__(self, sysid):
        self.sysid = sysid
        self.brake = self.gps = None

    def receive(self, msg):
        if (msg.sysid != self.sysid or msg.compid != 1 or msg.msgid not in (251, 252)
                or msg.framing_status != msg.FRAMING_OK):
            return
        data = b''.join(x.to_bytes(8, 'little') for x in msg.payload64)
        key, value, name = struct.unpack('<If10s' if msg.msgid == 251 else '<Ii10s',
                                         data[:msg.len].ljust(18, b'\0')[:18])
        name = name.rstrip(b'\0')
        now = time.monotonic()
        if msg.msgid == 251 and name == b'LIO_SET':
            # Source 1 excludes ExternalNav. Never initialize from our own estimate.
            self.gps = now if value == 1. else None
        elif msg.msgid == 252 and name.startswith(b'ST_'):
            self.brake = (now, key) if name == b'ST_HELD' and key else None

    def permission(self, state, stamp):
        brake, gps = self.brake, self.gps
        now = time.monotonic()
        if (state.mode != 'AUTO' or not state.armed or not state.connected or state.system_status >= 5
                or not brake or now-brake[0] >= .7 or gps is None or now-gps >= 1.25):
            return None
        try:
            status = ordem_xy.status()
            job = status['id']
            if (status['state'] == 'executando' and status['kind'] == 'docking'
                    and status['station_action'] == 'DOCK' and status['recovering'] is True
                    and status['externalnav_ready'] is False and status['realign_token'] == brake[1]
                    and 0 <= now-status['realign_at'] < .65
                    and abs(stamp-status['realign_scan']) < .65
                    and re.fullmatch('[a-f0-9]{32}', job)
                    and not (ordem_xy.ROOT/(job+'.cancel')).exists()):
                return brake[1], job
        except (OSError, KeyError, TypeError, ValueError, OverflowError):
            return None
