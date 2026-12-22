import hashlib
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch
import uuid

import numpy as np

import ordem_xy as orders
from localizacao_xy import DOCK_ARRIVAL_M, ParadaXY, SaidaDock
from saida_dock import AutoEdge, DockReference, handoff, sources


class SaidaTest(unittest.TestCase):
    def test_tolerancia_exclusiva_da_saida(self):
        check = ParadaXY(exiting=True)
        self.assertTrue(check.accepts(.10, math.radians(2)))
        self.assertTrue(check.accepts(.10447171, math.radians(.006)))
        self.assertTrue(check.accepts(.13070679, math.radians(-.66)))
        self.assertTrue(check.accepts(.50, 0.))
        self.assertFalse(check.accepts(.5001, 0.))
        self.assertFalse(check.accepts(.05, math.radians(2.1)))
        self.assertEqual(ParadaXY().radius, .02)
        self.assertEqual(DOCK_ARRIVAL_M, .05)

    def test_re_aceita_parada_estavel_antes_ou_depois_do_alvo(self):
        for x in (-3.91, -4.09, -4.55):
            with self.subTest(x=x):
                route = SaidaDock([0,0], dict(center=[.3,0,.4],across=[0,-1,0]))
                route.index = 2
                for i in range(6):
                    v, w, _, done = route.step([x,0,0,0], 1.+i*.2)
                    self.assertEqual((v,w), (0.,0.))
                    self.assertEqual(done, i == 5)

    def test_hold_freia_pela_velocidade_real_de_re(self):
        route = SaidaDock([0,0], dict(center=[.3,0,.4],across=[0,-1,0]))
        route.index=2
        self.assertFalse(route.brake_at_exit([-3.86,0,0,0], 1.))
        self.assertTrue(route.brake_at_exit([-3.92,0,0,0], 1.3))
        self.assertFalse(route.brake_at_exit([-3.92,0,0,0], 3.))
        self.assertTrue(route.brake_at_exit([-3.99,0,0,0], 3.05))

    def test_reverse_through_both_points_and_settle(self):
        for yaw in (0., 1.7, -2.9):
            forward = np.array([math.cos(yaw), math.sin(yaw)])
            across = np.array([forward[1], -forward[0]])
            goal = np.array([1.2, -.6])
            wall = dict(center=[*(goal+.5*forward+.08*across), .4], across=[*across, 0.])
            for offset, angle in ((0., 0.), (.08, -.12), (-.10, .16)):
                with self.subTest(yaw=yaw, offset=offset):
                    route = SaidaDock(goal, wall)
                    pose = [*(goal+.08*forward+offset*across), 0., yaw+angle]
                    self.assertTrue(route.inside(pose))
                    passed = []
                    p1,p2,final = np.array(route.points)
                    np.testing.assert_allclose(final-p2, (p2-p1)/np.linalg.norm(p2-p1))
                    zeros = 0
                    for tick in range(2700):
                        previous = route.index
                        v, w, _, done = route.step(pose, tick*.05)
                        self.assertLessEqual(v, 0.)
                        self.assertLessEqual(abs(math.remainder(pose[3]-yaw, 2*math.pi)), .5)
                        zeros = zeros+1 if v == w == 0 else 0
                        if route.index != previous:
                            passed.append((previous, math.dist(pose[:2], route.points[previous])))
                        if done:
                            break
                        pose[0] += .05*v*math.cos(pose[3])
                        pose[1] += .05*v*math.sin(pose[3])
                        pose[3] += .05*w
                    self.assertTrue(done)
                    self.assertGreaterEqual(zeros, 16)
                    self.assertEqual([idx for idx, _ in passed], [0,1])
                    self.assertTrue(all(d <= .07 for _,d in passed))
                    self.assertLessEqual(math.dist(pose[:2], final), .020)

    def test_no_pivot_or_shortcut_to_p2(self):
        route = SaidaDock([0,0], dict(center=[.5,0,0], across=[0,-1,0]))
        self.assertFalse(route.inside([0,0,0,math.pi]))
        with self.assertRaisesRegex(ValueError, 'desalinhado'):
            route.step([0,0,0,math.pi], 1.)
        with self.assertRaisesRegex(ValueError, 'P1'):
            route.step([-1.2,.2,0,0], 1.)

    def test_crossing_between_scans_and_resuming_same_gate(self):
        route = SaidaDock([0,0], dict(center=[.5,0,0], across=[0,-1,0]))
        route.step([-.90,.08,0,0], 1.)
        route.step([-1.08,.06,0,0], 1.2)
        self.assertEqual(route.index, 1)
        stop = dict(leg=0, pose=[-1.08,.06,0,0])
        route.resume_passage([-1.23,.08,0,0], stop)
        self.assertEqual(route.index, 1)
        with self.assertRaises(ValueError):
            route.resume_passage([-1.23,.18,0,0], stop)
        with self.assertRaises(ValueError):
            route.resume_passage([-2.,0,0,0], stop)
        route.step([-2.9,.16,0,0], 2.)
        with self.assertRaisesRegex(ValueError, 'P2'):
            route.step([-3.04,.15,0,0], 2.2)

    def test_edge_arming_and_no_replay_on_start_or_reconnect(self):
        edge = AutoEdge()
        for t in (1., 2.):
            edge.update('AUTO', True, True, t)
            self.assertFalse(edge.pending)
        edge.update('HOLD', False, True, 3.)
        edge.update('AUTO', False, True, 4.)
        self.assertTrue(edge.pending)
        self.assertIsNone(edge.ready_since)
        edge.update('AUTO', True, True, 4.5)
        self.assertEqual(edge.ready_since, 4.5)
        edge.pending = False
        edge.update('AUTO', True, True, 5.)
        self.assertFalse(edge.pending)
        edge.update('MANUAL', True, True, 5.2)
        edge.update('AUTO', True, True, 8.)
        self.assertFalse(edge.pending)

    def test_registered_pose_and_dispatch_without_mission_or_camera(self):
        rng = np.random.default_rng(7)
        u, z = rng.uniform(-3,3,2500), rng.uniform(0,1,2500)
        scan = np.vstack((np.c_[u, np.full(len(u), 2.), z], np.c_[np.full(len(u),2.), u, z]))
        wall = dict(center=[.5,0,.4], across=[0,-1,0], up=[0,0,1], width_m=1., height_m=.8)
        with tempfile.TemporaryDirectory() as tmp, patch.object(orders,'ROOT',Path(tmp)):
            meta = dict(version=1, id=uuid.uuid4().hex, collection=uuid.uuid4().hex,
                        frame='camera_init', kind='mapa', map_id=0, goal=[0,0], pose=[0,0,0,0],
                        origin=[0,0,0], yaw=0., sign=1, exclusion=0., stamp=time.time(),
                        stable_seconds=10, wall=wall, charging_point=dict(xy=[0,0]))
            payload = orders.encode(meta, scan)
            orders.store_map(payload, hashlib.sha256(payload).hexdigest())
            key, path = next(sources())
            ref = DockReference(path, key)
            now = time.time()
            with patch.object(ref.geom, 'lidar_pose', return_value=[0.,0.,0.,0.]):
                for i in (2, 1, 0):
                    ref.observe(now-i*.2, lambda: scan, None)
                self.assertTrue(ref.docked(now))
                self.assertFalse(ref.docked(now+.7))
                job = ref.dispatch()
                self.assertEqual(job['kind'], 'saida')
                command, points = orders.decode((Path(tmp)/(job['id']+'.xy')).read_bytes())
                self.assertNotIn('mission_token', command)
                self.assertEqual(command['approach_points'], [[-1.,0.],[-3.,0.],[-4.,0.]])
                self.assertEqual(command['goal'], [-4.,0.])
                np.testing.assert_allclose(points, scan, atol=1e-6)
                ref.observe(now+.2, lambda: scan+12, None)
                self.assertFalse(ref.docked(now+.2))
                self.assertFalse(ref.outside_station)
                for pose in ([.25,0.,0.,0.], [0.,0.,0.,math.radians(25)]):
                    with patch.object(ref.registration, 'match', return_value=(pose, 0.)):
                        ref.observe(now+.4, lambda: scan, None)
                        self.assertTrue(ref.outside_station)

    @patch.object(orders, 'status', return_value={'state':'livre'})
    def test_handoff_requires_ack_and_operator_authority(self, _):
        node, request, ref = Mock(), Mock(), Mock()
        node.count_publishers.return_value = 0
        request.return_value.done.return_value = True
        request.return_value.result.return_value.mode_sent = True
        ref.history = [(1., [], [0,0,0,0])]
        state = Mock(side_effect=[('AUTO', 4), ('GUIDED', 5)])
        self.assertEqual(handoff([ref], node, request, state, 4), ref.dispatch.return_value)
        request.assert_called_once_with('GUIDED')
        ref.dispatch.reset_mock()
        request.reset_mock()
        state = Mock(side_effect=[('AUTO', 6), ('MANUAL', 7), ('MANUAL', 7)])
        with self.assertRaisesRegex(ValueError, 'interrompeu'):
            handoff([ref], node, request, state, 6)
        ref.dispatch.assert_not_called()
        request.assert_called_once_with('GUIDED')
        request.reset_mock()
        with self.assertRaisesRegex(ValueError, 'ambígua'):
            handoff([ref,ref], node, request, lambda: ('AUTO', 4), 4)
        request.assert_called_once_with('HOLD')
