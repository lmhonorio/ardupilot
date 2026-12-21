import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from mavros.mavlink import convert_to_rosmsg
from pymavlink import mavutil

import ordem_xy
from estacao import StationManager, encode_velocity
from monitor_docking import RecoveryMonitor


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.monitor = RecoveryMonitor(1)
        self.cube = mavutil.mavlink.MAVLink(None, 1, 1)
        self.state = SimpleNamespace(mode='AUTO', armed=True, connected=True, system_status=4)
        self.status = dict(id='a'*32, state='executando', kind='docking', station_action='DOCK',
                           recovering=True, externalnav_ready=False, realign_token=178,
                           realign_at=50., realign_scan=90.)

    def emit(self, packet):
        packet.pack(self.cube)
        self.monitor.receive(convert_to_rosmsg(packet))

    @patch('time.monotonic', return_value=50.)
    def test_requires_matching_brake_source_and_fresh_fix(self, now):
        with patch.object(ordem_xy, 'status', return_value=self.status):
            permit = lambda: self.monitor.permission(self.state, 90.)
            self.emit(self.cube.named_value_int_encode(178, b'ST_HELD', -1))
            self.assertIsNone(permit())
            self.emit(self.cube.named_value_float_encode(2, b'LIO_SET', 1.))
            self.assertEqual(permit(), (178, 'a'*32))
            for key, other in [('realign_token', 179), ('realign_scan',89.), ('realign_at',49.),
                               ('station_action','UNDOCK'), ('recovering',False),('state','interrompida')]:
                with patch.dict(self.status, {key:other}):
                    self.assertIsNone(permit(), key)
            for mode in ('MANUAL','HOLD','GUIDED'):
                with patch.object(self.state,'mode',mode):
                    self.assertIsNone(permit())
            self.emit(self.cube.named_value_float_encode(3, b'LIO_SET', 2.))
            self.assertIsNone(permit())
            self.emit(self.cube.named_value_float_encode(4, b'LIO_SET', 1.))
            self.emit(self.cube.named_value_int_encode(178, b'ST_DOCK', -1))
            self.assertIsNone(permit())
            self.emit(self.cube.named_value_int_encode(178, b'ST_HELD', -1))
            now.return_value = 50.8
            self.status['realign_at'] = 50.8
            self.assertIsNone(permit())

    def test_initial_retry_keeps_brake_without_releasing_or_duplicating_job(self):
        manager = StationManager(Mock())
        request = (178,'ST_DOCK',7)
        manager.request = Mock(return_value=request)
        def send(token, action, *args):
            if action == 'ST_STOP':
                self.assertEqual(args,(encode_velocity(0),))
                manager.request.return_value = (token,'ST_HELD',7)
        manager.send = Mock(side_effect=send)
        def locate(monitor, active, *, select_tag, on_timeout):
            self.assertEqual(select_tag, 7)
            for _ in range(3):
                on_timeout('Sem posição')
                self.assertTrue(active())
                manager.waiting()
                manager.send.assert_called_with(178,'ST_KEEP')
            return {}, []
        with patch('missao_tag.nearest_order', locate):
            meta, _ = manager.locate_entry(None,request)
        self.assertEqual(meta,dict(station_token=178,station_preheld=True))
        self.assertEqual([c.args[1] for c in manager.send.call_args_list],['ST_STOP']+['ST_KEEP']*3)

    def test_lost_token_never_submits_or_inherits_foreign_brake(self):
        manager = StationManager(Mock())
        manager.request = Mock(return_value=(179,'ST_HELD',7))
        manager.send = Mock()
        with patch('missao_tag.nearest_order',return_value=({},[])), self.assertRaises(ValueError):
            manager.locate_entry(None,(178,'ST_DOCK',7))
        manager.send.assert_not_called()
