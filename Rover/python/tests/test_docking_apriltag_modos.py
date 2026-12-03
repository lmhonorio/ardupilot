import time
import unittest
from unittest.mock import Mock

from docking_apriltag.entrar import Controle
from mavros_msgs.msg import State


class Modos(unittest.TestCase):
    def setUp(self):
        node = Mock()
        node.count_publishers.return_value = 1
        self.ctl = Controle(node)
        self.ctl.pub.get_subscription_count.return_value = 1

    def receive(self, mode, armed=True):
        state = State(connected=True, armed=armed, mode=mode)
        state.header.stamp.sec, state.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
        self.ctl.state_cb(state)

    def switch(self, request):
        self.receive(request.custom_mode, self.ctl.state.armed)
        return Mock()

    def test_armado_em_manual_pode_pedir_guided(self):
        self.receive('MANUAL')
        self.ctl.mode.call_async.side_effect = self.switch
        self.ctl.request_guided()
        self.assertEqual(self.ctl.phase, 'controle')
        self.assertEqual(self.ctl.mode.call_async.call_args.args[0].custom_mode,'GUIDED')

    def test_desarmado_recusa_mesmo_apos_rearmar(self):
        self.receive('GUIDED',False)
        self.receive('GUIDED',True)
        with self.assertRaisesRegex(ValueError,'desarmado'):
            self.ctl.request_guided()
        self.ctl.finish()
        self.ctl.mode.call_async.assert_not_called()
        self.ctl.pub.publish.assert_not_called()

    def test_desarmar_cancela_e_solicita_hold(self):
        self.receive('GUIDED')
        self.ctl.request_guided()
        self.ctl.mode.call_async.assert_not_called()
        self.receive('GUIDED',False)
        with self.assertRaisesRegex(ValueError,'desarmado'):
            self.ctl.velocity(.1,0)
        self.ctl.mode.call_async.side_effect = self.switch
        self.ctl.finish()
        self.assertEqual(self.ctl.mode.call_async.call_args.args[0].custom_mode,'HOLD')
        self.ctl.pub.publish.assert_not_called()

    def test_manual_durante_controle_preserva_o_radio(self):
        self.receive('MANUAL')
        self.ctl.mode.call_async.side_effect = self.switch
        self.ctl.request_guided()
        self.ctl.mode.call_async.reset_mock()
        self.receive('MANUAL')
        self.ctl.finish()
        self.receive('AUTO')
        with self.assertRaises(ValueError):
            self.ctl.request_guided()
        self.ctl.mode.call_async.assert_not_called()
        self.ctl.pub.publish.assert_not_called()
