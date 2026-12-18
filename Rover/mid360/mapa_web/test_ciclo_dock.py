import tempfile
from pathlib import Path
from types import SimpleNamespace as Msg
import unittest
from unittest.mock import Mock, patch

from ciclo_dock import CycleControl, cycle_plan
from missao_tag import _manage, marker, plan_token
import ordem_xy as orders
from saida_dock import AutoEdge


def example():
    home = Msg(command=16, frame=0, param1=0, param2=0, param3=0, param4=0,
               x_lat=0., y_long=0., z_alt=0.)
    items = [home]
    for command, p1, p2 in [(92,1,0), (93,120,0), (177,1,15), (93,1,0)]:
        items.append(Msg(command=command, frame=2, param1=p1, param2=p2, param3=0,
                         param4=0, x_lat=0., y_long=0., z_alt=0.))
    return Msg(current_seq=1, waypoints=items)


class TestCycle(unittest.TestCase):
    def test_repetir_missao_simples_exige_nova_transicao_auto(self):
        plan = example()
        plan.waypoints = plan.waypoints[:2]
        token = plan_token(plan)
        for modes, expected in [
                (['AUTO'] * 12, 0),  # gerenciador reiniciado
                (['HOLD', 'AUTO', 'MANUAL'], 0),
                (['HOLD', 'OFFLINE'] + ['AUTO'] * 12, 0),
                (['HOLD'] + ['AUTO'] * 12, 1),
                (['HOLD'] + ['AUTO'] * 12 + ['MANUAL'] + ['AUTO'] * 12, 2)]:
            with self.subTest(modes=modes), tempfile.TemporaryDirectory() as folder:
                root = Path(folder)
                (root/'mission-claim').write_text(token)
                node, feed, monitor = Mock(), Mock(), Mock()
                feed.refresh.return_value = plan
                monitor.refresh.return_value = []
                clock = 100
                steps = iter(modes)
                def tick(_):
                    nonlocal clock
                    mode = next(steps)
                    clock += 1
                    heartbeat = next(c.args[2] for c in node.create_subscription.call_args_list
                                     if c.args[1] == '/mavros/state')
                    heartbeat(Msg(mode=mode, armed=True, connected=mode != 'OFFLINE',
                                  header=Msg(stamp=Msg(sec=clock,nanosec=0))))
                delivered = []
                def accept(request, points, *, retry_claim):
                    job = orders.status()['id']
                    self.assertEqual(retry_claim, (token, job))
                    self.assertEqual((root/'mission-claim').read_text(), token)
                    delivered.append(request)
                    orders.record('interrompida', id=str(len(delivered)))
                    return orders.status()
                with patch.object(orders, 'ROOT', root), patch('missao_tag.time.sleep', tick), \
                     patch('missao_tag.time.monotonic', lambda: clock), \
                     patch('missao_tag.time.time', lambda: clock), \
                     patch('missao_tag.nearest_order', return_value=({'map_id':0,'tag_id':7,'registration_source':'fast_lio'}, [])), \
                     patch('missao_tag.submit_nearest', accept):
                    orders.record('interrompida', id='anterior')
                    with self.assertRaises(StopIteration):
                        _manage(node, feed, monitor, AutoEdge(), Mock())
                self.assertEqual(len(delivered), expected)

    def test_plan_from_qground_and_legacy_final_only(self):
        plan = example()
        c = cycle_plan(plan)
        self.assertEqual((c.entry,c.delay,c.jump,c.end,c.seconds), (1,2,3,4,120))
        self.assertEqual(plan.waypoints[c.jump].param2, 15)
        self.assertEqual(marker(plan), (None,plan_token(plan)))
        for plan.current_seq in (0,2,3,4):
            self.assertIsNone(marker(plan))
        plan.current_seq = 1
        for name, value in [('param1',0),('param2',-1),('param2',1.5)]:
            wp = plan.waypoints[3]
            old = getattr(wp,name)
            setattr(wp,name,value)
            self.assertIsNone(marker(plan))
            setattr(wp,name,old)
        plan.waypoints.pop()
        self.assertIsNone(marker(plan))
        plan.waypoints = plan.waypoints[:2]
        self.assertEqual(marker(plan)[0],None)

    def test_mode_or_plan_change_interrupts_even_if_mode_returns_to_hold(self):
        plan = example()
        ctl = CycleControl.__new__(CycleControl)
        ctl.token = plan_token(plan)
        ctl.state = Mock(return_value=('HOLD',8))
        ctl.feed = Mock()
        ctl.feed.refresh.return_value = plan
        with self.assertRaisesRegex(ValueError,'Estado'):
            ctl.check([('HOLD',6)], [1])
        with self.assertRaisesRegex(ValueError,'Missão'):
            ctl.check([('HOLD',8)], [3])
        plan.waypoints[2].param1 += 1
        with self.assertRaisesRegex(ValueError,'Missão'):
            ctl.check([('HOLD',8)], [1])

    def test_no_exit_on_failed_arrival(self):
        c = CycleControl.__new__(CycleControl)
        c.cycle = cycle_plan(example())
        c.await_job = Mock(side_effect=ValueError('chegada fora da tolerância'))
        c.select = Mock()
        with patch('ciclo_dock.orders.status', return_value={'id':'a','state':'interrompida'}):
            with self.assertRaisesRegex(ValueError, 'tolerância'):
                c.run('a', 0, 1)
        c.select.assert_not_called()

    def test_cycle_tracks_two_executor_hold_resume_pairs(self):
        c = CycleControl.__new__(CycleControl)
        plan = example()
        c.token, c.feed = plan_token(plan), Mock()
        c.feed.refresh.return_value = plan
        states = [('AUTO',4), ('GUIDED',5), ('HOLD',6)]
        samples = [(0,'GUIDED',5), (0,'HOLD',6), (1,'HOLD',6), (1,'GUIDED',7),
                   (1,'HOLD',8), (2,'GUIDED',9), (2,'HOLD',10)]
        it = iter(samples)
        def status():
            n, mode, generation = next(it)
            c.state = lambda: (mode, generation)
            return dict(id='job', resume_count=n, state='concluída' if generation==10 else 'executando')
        with patch('ciclo_dock.orders.status',status), patch('ciclo_dock.time.sleep'):
            self.assertEqual(c.await_job('job',states,1,'concluída'),('HOLD',10))
