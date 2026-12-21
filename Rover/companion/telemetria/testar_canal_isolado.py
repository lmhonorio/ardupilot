"""Use only in a disposable --network none container. Virtual Cube on private PTY."""
import os
from pathlib import Path
import select
import socket
import statistics
import tempfile
import threading
import time
import tty

from canal_estacao import StationSender, mav
from estacao import encode_velocity
from vigiar_link import acompanhar, identidade


def test_serial():
    if {i for _, i in socket.if_nameindex()} != {'lo'} or Path('/host-dev').exists():
        raise RuntimeError('Use Docker --network none sem dispositivos do host')
    with tempfile.TemporaryDirectory() as folder:
        path = folder+'/test.sock'
        os.environ['STATION_SOCKET'] = path
        master, slave = os.openpty()
        tty.setraw(slave)
        port = Path(os.ttyname(slave))
        stop = threading.Event()
        guard = threading.Thread(target=acompanhar, args=(port, identidade(port), stop))
        guard.start()
        sender = StationSender(path)
        cube = mav.MAVLink(None, 1, 1)
        cube.robust_parsing = True
        token = 4047181550
        sent, received = {}, {}
        def emit(m):
            os.write(master, m.pack(cube))
            cube.seq = (cube.seq+1) % 256
        start = time.monotonic()
        feed = start
        next_packet = start+4.
        try:
            while time.monotonic()-start < 14.:
                now = time.monotonic()
                if now >= feed:
                    emit(cube.heartbeat_encode(10, 3, 137, 10, 4, 3))
                    emit(cube.named_value_int_encode(token,b'ST_DOCK',-1))
                    emit(cube.named_value_float_encode(123,b'LIO_DOCK',1.))
                    feed = now+.15
                if now >= next_packet and len(sent)<120:
                    seq = len(sent)+1
                    sent[seq] = now
                    sender.send(token,'ST_MOVE',encode_velocity(seq,.10,-.02))
                    next_packet = now+.055
                if select.select([master],[],[],.005)[0]:
                    for msg in cube.parse_buffer(os.read(master,65536)) or ():
                        if msg.get_type()=='NAMED_VALUE_INT' and msg.name=='ST_MOVE':
                            seq = (msg.value>>21)&2047
                            assert seq in sent and seq not in received and msg.time_boot_ms == token
                            assert msg.value == encode_velocity(seq,.10,-.02) and msg.get_srcComponent()==195
                            received[seq] = time.monotonic()
                if len(sent)==120 and now-sent[120] > .8:
                    break  # no driver commands during this gap, never repeat a stale speed
            assert list(received)==list(sent) and len(sent)==120, (len(received),len(sent))
            delays = sorted(1000*(received[k]-sent[k]) for k in received)
            gap = max(1000*(received[k]-received[k-1]) for k in range(2,121))
            print(f'PTY: {len(received)}/120 mediana={statistics.median(delays):.2f} ms '
                  f'p95={delays[113]:.2f} ms max={max(delays):.2f} ms intervalo_max={gap:.2f} ms')
            assert gap < 600
        finally:
            stop.set()
            guard.join(6)
            sender.close()
            os.close(master)
            os.close(slave)


if __name__ == '__main__':
    test_serial()
