"""Tests of the local station path without a flight controller or serial port."""
import os
import tempfile
import unittest
from unittest.mock import Mock, patch

from canal_estacao import FRAME, StationRelay, listen, mav
from estacao import StationLink, encode_velocity


class StationChannelTests(unittest.TestCase):
    def setUp(self):
        clock = patch('time.monotonic', return_value=100.)
        self.now = clock.start()
        self.addCleanup(clock.stop)
        self.codec = mav.MAVLink(None, 1, 1)
        self.relay = StationRelay(1)
        self.peer = ('127.0.0.1', 33333)
        self.heartbeat()
        self.station()
        self.observe(self.codec.named_value_float_encode(1, b'LIO_DOCK', 1.))

    def observe(self, msg):
        self.relay.observe(self.codec.decode(bytearray(msg.pack(self.codec))), self.peer)

    def heartbeat(self, mode=10, armed=True):
        self.observe(self.codec.heartbeat_encode(10, 3, 128 if armed else 0, mode, 4, 3))

    def station(self, name=b'ST_DOCK'):
        self.observe(self.codec.named_value_int_encode(111, name, -1))

    def send(self, action=b'ST_MOVE', value=encode_velocity(1,.11,.2), token=111, at=100.):
        return self.relay.packet(FRAME.pack(at,token,value,action))

    def test_valid_move_is_sent_once_directly_and_with_original_sequence(self):
        with tempfile.TemporaryDirectory() as d, patch.dict(os.environ,STATION_SOCKET=d+'/canal',ROVER_SYSID='1'):
            with listen(d+'/canal') as sock:
                ctl = StationLink(Mock())
                self.addCleanup(ctl.direct.close)
                value = encode_velocity(1900,.115,-.1)
                ctl.send(111,'ST_MOVE',value)
                ctl.pub.publish.assert_not_called()
                out = Mock()
                self.relay.forward(sock.recv(128),out)
                out.sendto.assert_called_once()
                frame, peer = out.sendto.call_args.args
                decoded = self.codec.decode(bytearray(frame))
                self.assertEqual(peer,self.peer)
                self.assertEqual((decoded.get_srcSystem(),decoded.get_srcComponent()),(1,195))
                self.assertEqual((decoded.time_boot_ms,decoded.name,decoded.value),(111,'ST_MOVE',value))
                with self.assertRaises(BlockingIOError):
                    sock.recv(128)
            with self.assertRaises(ValueError):
                ctl.send(111,'ST_MOVE',value)
            ctl.pub.publish.assert_not_called()

    def test_stale_packets_and_other_sessions_are_dropped(self):
        self.assertIsNone(self.send(token=112))
        self.assertIsNone(self.send(at=99.31))
        self.assertIsNone(self.send(at=101.))
        self.assertIsNone(self.relay.packet(b''))
        self.assertIsNone(self.send(b'SET_MODE'))
        self.now.return_value = 101.
        self.assertIsNone(self.send(at=101.))
        self.station()
        self.assertIsNotNone(self.send(at=101.))

    def test_brake_and_source_authority(self):
        self.heartbeat(4)
        self.assertIsNone(self.send())
        self.heartbeat(10,False)
        self.assertIsNone(self.send())
        self.heartbeat()
        self.station(b'ST_HELD')
        self.assertIsNone(self.send())
        self.assertIsNotNone(self.send(b'ST_GO',encode_velocity(2)))
        self.observe(self.codec.named_value_float_encode(2,b'LIO_DOCK',0.))
        self.assertIsNone(self.send(b'ST_GO',encode_velocity(2)))
        self.station()
        self.assertIsNone(self.send())
        self.assertIsNotNone(self.send(value=encode_velocity(3)))
        self.assertIsNotNone(self.send(b'ST_STOP',encode_velocity(4)))

    def test_charge_and_reverse_are_separate(self):
        self.station(b'ST_TIME')
        self.assertIsNone(self.send())
        self.assertIsNotNone(self.send(b'ST_AT',0))
        self.station(b'ST_EXIT')
        self.assertIsNone(self.send(b'ST_AT',0))
        self.assertIsNone(self.send())
        self.assertIsNotNone(self.send(value=encode_velocity(1,-.1,0)))
        self.assertIsNone(self.send(value=0))
