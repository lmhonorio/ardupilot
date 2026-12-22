from types import SimpleNamespace as Msg
import time
import unittest
from unittest.mock import Mock, patch

from estacao import StationLink, StationManager, StationControl, encode_velocity, native_plan
import ordem_xy as orders
from missao_tag import marker


class StationTest(unittest.TestCase):
    def test_legacy_and_station_are_exclusive(self):
        plan = Msg(waypoints=[Msg(command=16), Msg(command=42702, param4=716)], current_seq=1)
        self.assertTrue(native_plan(plan))
        self.assertIsNone(marker(plan))
        plan.waypoints[1].param4 = 0
        self.assertFalse(native_plan(plan))

    def test_codec(self):
        for seq in (1, 1024, 2047, 2048):
            for v, w in ((-.12,.45), (0.,0.), (.125,-.46)):
                word = encode_velocity(seq,v,w)
                self.assertTrue(-2**31 <= word < 2**31)
                self.assertEqual((word>>21)&2047,seq%2048)
                self.assertEqual(((word>>11)&1023)-512,round(v*1000))
                self.assertEqual((word&2047)-1024,round(w*1000))
        for v,w in ((.13,0),(0,.47),(float('nan'),0)):
            with self.assertRaises(ValueError):
                encode_velocity(1,v,w)

    def test_mavros_round_trip_and_stale(self):
        from mavros.mavlink import convert_to_rosmsg
        from pymavlink import mavutil
        link = StationLink(Mock())
        fc = mavutil.mavlink.MAVLink(None, link.sysid, 1)
        msg = fc.named_value_int_encode(12345,b'ST_DOCK',-1)
        msg.pack(fc)
        packet = convert_to_rosmsg(msg)
        link.receive(packet)
        self.assertEqual(link.request(),(12345,'ST_DOCK',-1))
        packet.compid = 195
        link.latest = None
        link.receive(packet)
        self.assertIsNone(link.request())
        link.latest = (time.monotonic()-1,12345,'ST_DOCK',-1)
        self.assertIsNone(link.request())

    def setUp(self):
        self.manager = StationManager(Mock())
        self.manager.send = Mock()
        self.origin = Mock()
        self.origin.meta = {'map_id':'0','tag_id':7}
        self.origin.history = [(1, None, [0,0,0,0])]
        self.origin.outside_station = False
        self.origin.dispatch.return_value = dict(id='reverse')

    def poll(self, action, refs=(), token=1, value=-1, status=None):
        self.manager.latest = time.monotonic(),token,action,value
        with patch.object(orders, 'status', return_value=status or {'state':'livre'}):
            self.assertTrue(self.manager.poll(Mock(),refs))

    def test_charge_requires_a_unique_station(self):
        self.poll('ST_TIME',value=30)
        self.manager.send.assert_called_with(1,'ST_WAIT')
        self.poll('ST_TIME',[self.origin], value=30)
        self.manager.send.assert_called_with(1,'ST_AT')
        self.poll('ST_TIME',[self.origin,self.origin],value=30)
        self.manager.send.assert_called_with(1,'ST_FAIL')
        self.poll('ST_VOLTS',[self.origin,self.origin],token=2,value=24100)
        self.manager.send.assert_called_with(2,'ST_FAIL')

    def test_charge_recovers_missing_observation_in_both_modes(self):
        for token, op in enumerate(('ST_TIME', 'ST_VOLTS'), 10):
            with self.subTest(op=op), patch('estacao.time.monotonic') as now:
                for t, refs, expected in (
                        (0., [], 'ST_WAIT'), (.22, [self.origin], 'ST_AT'),
                        (.44, [], 'ST_WAIT'), (.66, [self.origin], 'ST_AT'),
                        (.88, [], 'ST_WAIT'), (1.54, [], 'ST_WAIT'),
                        (1.76, [self.origin], 'ST_AT')):
                    now.return_value = t
                    self.poll(op, refs, token)
                    self.manager.send.assert_called_with(token, expected)
                self.origin.dispatch.assert_not_called()

    def test_charge_timeout_is_from_last_fix_and_failure_is_latched(self):
        with patch('estacao.time.monotonic') as now:
            now.return_value = 0.
            self.poll('ST_TIME', [self.origin])
            for t in (.22, .44, .66, .88, 1.1):
                now.return_value = t
                self.poll('ST_TIME')
                self.manager.send.assert_called_with(1, 'ST_WAIT')
            now.return_value = 1.3
            self.poll('ST_TIME')
            self.manager.send.assert_called_with(1, 'ST_FAIL')
            self.poll('ST_TIME', [self.origin])
            self.manager.send.assert_called_with(1, 'ST_FAIL')
            self.poll('ST_TIME', token=2)
            self.manager.send.assert_called_with(2, 'ST_WAIT')
            self.poll('ST_TIME', [self.origin], token=2)
            self.manager.send.assert_called_with(2, 'ST_AT')
            now.return_value = 1.6
            self.poll('ST_TIME', token=2)
            now.return_value = 2.8
            self.poll('ST_TIME', [self.origin], token=2)
            self.manager.send.assert_called_with(2, 'ST_FAIL')

    def test_charge_never_reuses_fix_for_exit_or_contradictory_pose(self):
        self.poll('ST_VOLTS', [self.origin])
        self.poll('ST_VOLTS')
        self.poll('ST_EXIT', token=2)
        self.manager.send.assert_called_with(2, 'ST_WAIT')
        self.origin.dispatch.assert_not_called()
        self.poll('ST_TIME', [self.origin], token=3)
        self.origin.outside_station = True
        self.poll('ST_TIME', token=3)
        self.manager.send.assert_called_with(3, 'ST_FAIL')
        self.origin.outside_station = False
        self.poll('ST_TIME', [self.origin], token=4)
        self.poll('ST_TIME', token=4)
        self.origin.meta['tag_id'] = 8
        self.poll('ST_TIME', [self.origin], token=4)
        self.manager.send.assert_called_with(4, 'ST_FAIL')
        self.poll('ST_VOLTS', [self.origin], token=5)
        self.origin.route.inside.return_value = False
        self.poll('ST_VOLTS', [self.origin], token=5)
        self.manager.send.assert_called_with(5, 'ST_FAIL')

    def test_exit_once_then_confirm(self):
        self.poll('ST_EXIT',[self.origin],value=7)
        self.poll('ST_EXIT',[self.origin],value=7,status=dict(id='reverse',state='executando'))
        self.origin.dispatch.assert_called_once_with(station_token=1)
        self.poll('ST_HELD',status=dict(id='reverse',state='saída concluída'))
        self.manager.send.assert_called_with(1,'ST_DONE')
        self.poll('ST_EXIT',[self.origin],token=2,value=3)
        self.manager.send.assert_called_with(2,'ST_FAIL')

    def test_saida_com_aviso_de_precisao_libera_proximo_item(self):
        self.poll('ST_EXIT', [self.origin], value=7)
        result = dict(id='reverse', state='saída concluída', terminal_precision_miss=True,
                      distance=.65, hold_confirmed=True, final_pose_stable=True)
        self.poll('ST_EXIT', status=result)
        self.manager.send.assert_not_called()
        self.poll('ST_HELD', status=result)
        self.manager.send.assert_called_once_with(1, 'ST_DONE')

    def test_entry_selected_or_nearest(self):
        for token, arg in [(8,7),(9,-1)]:
            with patch('missao_tag.nearest_order',return_value=({},[])) as search, \
                 patch('missao_tag.submit_nearest',return_value=dict(id='d')) as submit:
                self.poll('ST_DOCK',token=token,value=arg)
                self.assertEqual(search.call_args.kwargs['select_tag'],None if arg==-1 else arg)
                self.assertEqual(submit.call_args.args[0]['station_token'],token)
                self.poll('ST_HELD',token=token,status=dict(id='d',state='interrompida'))
                self.manager.send.assert_called_with(token,'ST_FAIL')

    def test_refresh_only_once_for_recent_stop_in_valid_session(self):
        ctl = StationControl(Mock(), 9, False)
        ctl.phase = 'controle'
        ctl.send = Mock()
        ctl.check = Mock()
        with patch('estacao.time.monotonic',return_value=10.) as now:
            ctl.velocity(0.,0.)
            now.return_value = 10.25
            ctl.refresh_zero()
            ctl.refresh_zero()
            self.assertEqual(ctl.send.call_count,2)
            ctl.send.assert_called_with(9,'ST_MOVE',encode_velocity(2))
            for v,w in [(.08,0.),(0.,.25)]:
                ctl.velocity(0.,0.)
                ctl.velocity(v,w)
                now.return_value += .25
                ctl.refresh_zero()
            self.assertEqual(ctl.send.call_count,6)
            ctl.velocity(0.,0.)
            now.return_value += .5
            ctl.refresh_zero()
            ctl.velocity(0.,0.)
            ctl.check.side_effect = ValueError('cancelled')
            now.return_value += .25
            ctl.refresh_zero()
            self.assertEqual(ctl.send.call_count,8)

    def test_operator_cancels_control(self):
        ctl = StationControl(Mock(), 9, True)
        ctl.state = Msg(armed=True,connected=True,system_status=4,
                        header=Msg(stamp=Msg(sec=time.time(),nanosec=0)))
        ctl.latest = time.monotonic(),9,'ST_EXIT',-1
        ctl.request_guided()
        ctl.velocity(-.08,.01)
        with self.assertRaises(ValueError):
            ctl.velocity(.08,0)
        ctl.latest = time.monotonic(),10,'ST_DOCK',-1
        with self.assertRaises(ValueError):
            ctl.velocity(-.08,.01)
        ctl.latest = time.monotonic(),9,'ST_EXIT',-1
        ctl.state.armed = False
        with self.assertRaises(ValueError):
            ctl.velocity(-.08,.01)
