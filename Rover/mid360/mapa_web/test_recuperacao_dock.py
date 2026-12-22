"""Exercita o laço do executor com relógio, Cube e varreduras simulados."""
import contextlib
import math
from types import SimpleNamespace as Msg
from unittest import TestCase, mock

import numpy as np

import executar_xy as worker
from docking_apriltag.entrar import Controle
from localizacao_xy import Localizacao, transform
from recuperacao_dock import match_station, station_camera, tag_seed


class Recovery(TestCase):
    def run_job(self, *, goal=.36, intervention=None, outage=True, selection=None, passive=False, kind='docking',
                native=False, source_at=0., preheld=False, initial_side=0., exit_overrun=0.):
        clock, x, v = 100., 0., 0.
        self.commands = []
        node = mock.Mock()
        node.count_publishers.return_value = 1
        state = lambda mode, armed=True: Msg(connected=True, armed=armed, mode=mode, system_status=5 if intervention == 'ekf_critico' else 4,
            header=Msg(stamp=Msg(sec=int(clock), nanosec=int(clock%1*1e9))))
        events = self.events = []
        reports = self.reports = []
        pair = None
        filter_callback = None
        def subscribe(_type, topic, callback, _qos):
            nonlocal filter_callback
            if topic == '/mapscan/motion_filter_enabled':
                filter_callback = callback
            return mock.Mock()
        node.create_subscription.side_effect = subscribe
        def register(cb):
            nonlocal pair
            pair = cb
        self_commands = self.commands
        class FakeControl(Controle):
            def __init__(self, node):
                super().__init__(node)
                self.state = state('GUIDED')
                self.pub.get_subscription_count.return_value = 1
            def set_mode(self, mode):
                nonlocal x
                events.append(mode)
                if mode == 'HOLD' and (intervention == 'recuo_repetido' or
                        (intervention == 'recuo_uma_vez' and events.count('HOLD') == 1)):
                    x -= .045
                if intervention == 'hold_ignorado' and mode=='HOLD' and events.count('HOLD')==1:
                    return Msg(done=lambda:False)
                if intervention == 'hold_recusado' and mode=='HOLD':
                    return Msg(done=lambda:True, result=lambda:Msg(mode_sent=False))
                self.state_cb(state(mode))
                return Msg(done=lambda:True, result=lambda:Msg(mode_sent=True))
            def velocity(self, linear, angular):
                nonlocal v
                self.check()
                assert self.state.mode == 'GUIDED' and self.phase == 'controle'
                if getattr(self, 'require_lio_after', None):
                    assert not (linear or angular) or clock >= self.require_lio_after
                self_commands.append((linear,angular))
                v = linear
        if native:
            from estacao import StationControl
            class NativeControl(StationControl):
                def send(self, token, action, value=0):
                    nonlocal v
                    assert token == 123
                    events.append(action)
                    if action == 'ST_MOVE':
                        v = (((value >> 11) & 1023)-512)/1000.
                        self_commands.append((v, ((value & 2047)-1024)/1000.))
                        assert clock >= source_at or self_commands[-1] == (0., 0.)
                    elif action == 'ST_STOP':
                        v = 0.
                        self.latest = clock, 123, 'ST_HELD', -1
                    elif action == 'ST_GO':
                        assert clock >= source_at
                        self.latest = clock, 123, 'ST_DOCK', -1
            ctl = NativeControl(node,123,kind=='saida')
            ctl.state_cb(state('AUTO'))
            ctl.latest = clock,123,'ST_HELD' if preheld else ctl.action,-1
            node.count_publishers.return_value = 0
        else:
            ctl = FakeControl(node)
        ctl.require_lio_after = getattr(self, 'require_lio_after', None)
        def tick(_delay):
            nonlocal clock, x
            clock += .1
            if kind == 'saida' and ctl.phase == 'hold_do_executor':
                # Coast in small increments after braking, without teleporting the LiDAR.
                x = max(goal-exit_overrun, x-.08)
            elif abs(goal) > .1:
                x += v*.1
            mode, armed = ctl.state.mode, ctl.state.armed
            if selection is not None and filter_callback is not None:
                enabled = selection(clock)
                if enabled is not None:
                    filter_callback(Msg(data=enabled))
            if intervention == 'external' and clock >= 101.6:
                mode = 'HOLD'
            if ctl.phase == 'hold_do_executor' and intervention == 'radio':
                mode = 'MANUAL'
            if ctl.phase == 'hold_do_executor' and intervention == 'disarm':
                armed = False
            if native:
                ctl.latest = (clock, *ctl.latest[1:])
            ctl.state_cb(state(mode, armed))
            lidar = not outage or not 101.6 < clock < 106.5
            if intervention == 'perda_final' and (mode=='HOLD' or ctl.phase=='hold_do_executor'):
                lidar = False
            if lidar:
                odom = state(mode)
                odom.pose = Msg(pose=Msg(orientation=Msg(x=0.,y=0.,z=0.,w=1.)))
                pair(Msg(header=Msg(frame_id='camera_init')), odom)
            assert clock < (165 if kind == 'saida' else 150), (ctl.phase, x, events, reports[-1:])
        meta = dict(floor_runs=[[y,-70,70] for y in range(-12,13)],kind=kind, tag_id=0, goal=[goal,0.], sign=1, origin=[0.,0.,0.],
                    wall=dict(center=[goal+.3,0.,.2],across=[0,-1,0],up=[0,0,1]),
                    wall_center=[goal+.3,0.,.2], pose=[0.,0.,0.,0.], stamp=clock,
                    yaw=0., exclusion=.4, motion_filter=True)  # map acquired with the experimental layer
        lateral, yaw = (.13, math.radians(11.)) if intervention=='erro_residual' else (initial_side,0.)
        meta['pose'][1], meta['pose'][3] = lateral, yaw
        if kind == 'xy':
            meta['wall'] = meta['wall_center'] = None
        if kind == 'saida':
            meta['charging_xy'] = [0.,0.]
            meta['wall']['center'] = [.3,0.,.2]
        with contextlib.ExitStack() as stack:
            def replace(target, value):
                stack.enter_context(mock.patch(target, value))
            # Terminal/recovery fixtures start downstream of P1, in the same order.
            # Reproduce the two registered samples crossing P1 before the outage.
            if kind=='docking' and goal<1.:
                make_route = worker.Percurso
                def route_with_history(*args,**kw):
                    route = make_route(*args,**kw)
                    p1 = route.points[1][0]
                    for offset,ts in ((-.02,99.5),(.01,99.7)):
                        route.step([p1+offset,0.,0.,0.],ts)
                    self.assertIsNotNone(route.p1_error)
                    return route
                replace('executar_xy.Percurso',route_with_history)
            replace('time.time', lambda:clock)
            replace('time.monotonic', lambda:clock)
            replace('time.sleep', tick)
            replace('executar_xy.domain',lambda *a:contextlib.nullcontext(node))
            replace('executar_xy.Subscriber',mock.Mock())
            replace('executar_xy.TimeSynchronizer',lambda *_:Msg(registerCallback=register))
            replace('executar_xy.Controle',lambda _:ctl)
            if native:
                meta['station_token'] = 123
                meta['station_preheld'] = preheld
                replace('estacao.StationControl',lambda *_:ctl)
                dock_source = mock.Mock()
                dock_source.return_value.ready.side_effect = lambda: clock >= source_at
                replace('externalnav_dock.DockSource',dock_source)
                replace('medicao_final_dock.medir_apos_hold',mock.Mock(return_value={}))
            replace('home_xy.HomeDestino',mock.Mock())
            replace('executar_xy.Map.lidar_pose',lambda *_:[x,lateral,0.,yaw])
            replace('executar_xy.stamp',lambda _:clock)
            replace('executar_xy.cloud_xyz',lambda _:np.zeros((60,3)))
            replace('common.ros_cloud.cloud_xyz',lambda _:np.zeros((60,3)))
            replace('localizacao_xy.Localizacao.match',lambda _,scan,raw,ex:(list(raw),.04))
            replace('recuperacao_dock.station_camera',lambda *_:contextlib.nullcontext(None))
            reference = np.tile([0.,2.,.4],(60,1))
            if intervention=='retorno_no_eixo':
                reference[-1]=[goal,.25,.4]
            return worker.navigate(meta, reference, lambda: intervention=='cancel' and
                                   ctl.phase=='hold_do_executor', lambda **kw:reports.append(kw), passive=passive)

    def test_saida_em_missao_confirma_parada_mesmo_fora_da_referencia(self):
        for overrun in (.10447171, .50, .65):
            with self.subTest(overrun=overrun):
                result = self.run_job(goal=-4., kind='saida', native=True, outage=False,
                                      exit_overrun=overrun)
                self.assertTrue(result['hold_confirmed'] and result['final_pose_stable'])
                self.assertFalse(result['checking_final_hold'])
                self.assertEqual(result['arrival_tolerance_m'], .5)
                self.assertAlmostEqual(result['distance'], overrun)
                self.assertEqual(result['terminal_precision_miss'], overrun > .50)
                self.assertEqual(self.events[-1], 'ST_STOP')
                self.assertNotIn('ST_FAIL', self.events)

    def test_saida_nao_avanca_sem_pose_ou_com_intervencao(self):
        for intervention in ('perda_final', 'radio', 'disarm', 'cancel'):
            with self.subTest(intervention=intervention), self.assertRaises(ValueError):
                self.run_job(goal=-4., kind='saida', native=True, outage=False,
                             intervention=intervention, exit_overrun=.65)

    def test_waits_for_externalnav_without_repeated_release(self):
        result = self.run_job(goal=1.27, native=True, outage=False, source_at=120.)
        self.assertTrue(result['p1_confirmed'] and result['final_pose_stable'])
        self.assertEqual([e for e in self.events if e != 'ST_MOVE'], ['ST_STOP','ST_GO','ST_STOP'])
        lease = [s for s in self.reports if s.get('realign_token') == 123]
        self.assertGreater(lease[-1]['realign_at']-lease[0]['realign_at'], 8.)
        self.assertTrue(all(s['externalnav_ready'] is False for s in lease))
        self.assertEqual([s['resume_count'] for s in self.reports if 'resume_count' in s], [1])

    def test_relocalization_brake_handoff(self):
        result = self.run_job(goal=1.27, native=True, outage=False, source_at=108., preheld=True)
        self.assertEqual(self.events[0], 'ST_GO')
        self.assertTrue(result['p1_confirmed'] and result['final_pose_stable'])

    def test_cancel_native_recovery_before_source_ready(self):
        for intervention in ('radio','disarm','cancel'):
            with self.subTest(intervention=intervention), self.assertRaises(ValueError):
                self.run_job(goal=1.27,native=True,intervention=intervention,outage=False,source_at=130.)
            self.assertNotIn('ST_GO',self.events)
            self.assertFalse(any(v or w for v,w in self.commands))

    def test_native_auto_keeps_ownership_across_lidar_recovery(self):
        result = self.run_job(goal=1.27, native=True)
        self.assertTrue(result['p1_confirmed'] and result['final_pose_stable'])
        self.assertTrue(any(v > 0 for v, _ in self.commands))
        self.assertEqual([e for e in self.events if e != 'ST_MOVE'], ['ST_STOP', 'ST_GO', 'ST_STOP'])
        self.assertLessEqual(result['distance'],.02)

    def test_real_order_requires_measured_p1_after_localization_recovery(self):
        result=self.run_job(goal=1.27)
        self.assertTrue(result['p1_confirmed'] and result['hold_confirmed'])
        self.assertAlmostEqual(result['p1_error_cm'],0.)
        self.assertTrue(any(r.get('leg_index')==1 and not r.get('p1_confirmed') for r in self.reports))
        self.assertLess(self.events.index('GUIDED'),len(self.events)-1)

    @mock.patch.dict('os.environ', DOCK_AVOIDANCE='0')
    def test_direct_entry_through_p2_and_p1_without_planner(self):
        with mock.patch.object(worker,'AcessoP2',side_effect=AssertionError):
            result = self.run_job(goal=3.38, native=True, intervention='retorno_no_eixo', outage=False)
        self.assertTrue(result['p1_confirmed'] and result['hold_confirmed'])
        self.assertTrue(any(r.get('via_p2') and r['obstacle_avoidance'] is False for r in self.reports))
        self.assertLessEqual(result['distance'],.02)

    @mock.patch.dict('os.environ', DOCK_AVOIDANCE='1')
    def test_final_mapped_obstacle_vetoes_motion(self):
        with self.assertRaisesRegex(ValueError, 'Eixo bloqueado'):
            self.run_job(intervention='retorno_no_eixo',outage=False)
        self.assertFalse(any(v or w for v,w in self.commands))

    @mock.patch.dict('os.environ', DOCK_AVOIDANCE='0')
    def test_proximity_only_until_p1_and_reset_on_new_order(self):
        # The simulated rover travels along +X. P1 is at 0.27 m.
        with mock.patch.object(worker, 'immediate_contact',
                               side_effect=lambda scan, raw, radius: raw[0] >= .27) as probe:
            result = self.run_job(goal=1.27, native=True, outage=False)
        self.assertTrue(result['p1_confirmed'] and result['hold_confirmed'])
        self.assertTrue(probe.called)
        self.assertTrue(all(call.args[1][0] < .27 for call in probe.call_args_list))
        self.assertTrue(any(r.get('proximity_stop_enabled') is True for r in self.reports))
        self.assertTrue(any(r.get('proximity_stop_enabled') is False and r['p1_confirmed']
                            and r['speed_command_m_s'] > 0 for r in self.reports))
        with mock.patch.object(worker, 'immediate_contact', return_value=True):
            with self.assertRaisesRegex(ValueError, 'Parada de proximidade'):
                self.run_job(goal=1.27, native=True, outage=False)
        self.assertFalse(any(v or w for v,w in self.commands))

    def test_proximity_requires_crossing_and_current_side_of_p1(self):
        # Rotated axis: P1 at (0, 1), goal at (0, 0), forward along -Y.
        wall = dict(center=[0.,-.3,.4], across=[-1.,0.,0.], up=[0.,0.,1.])
        route = worker.Percurso([0.,0.], wall, require_p1=True)
        before, after = [0.,1.02,0.,-math.pi/2], [0.,.98,0.,-math.pi/2]
        route.select_start(before)
        self.assertTrue(worker.direct_proximity_enabled(route, after))
        route.observe_p1(before, 1.)
        route.observe_p1(after, 1.1)
        self.assertEqual(route.p1_error, 0.)
        self.assertFalse(worker.direct_proximity_enabled(route, after))
        self.assertTrue(worker.direct_proximity_enabled(route, before))
        route.p1_error = None
        self.assertTrue(worker.direct_proximity_enabled(route, after))

    @mock.patch.dict('os.environ', DOCK_AVOIDANCE='0')
    def test_after_p1_lidar_outage_still_brakes_and_recovery_keeps_crossing(self):
        with mock.patch.object(worker, 'immediate_contact', return_value=True) as probe:
            result = self.run_job(outage=True)
        probe.assert_not_called()
        self.assertEqual(self.events, ['HOLD','GUIDED','HOLD'])
        self.assertTrue(result['p1_confirmed'] and result['final_pose_stable'])

    def test_outage_hold_resume_same_job_and_complete(self):
        with mock.patch.object(worker, 'FiltroMovimento') as model:
            r = self.run_job()
            model.assert_not_called()
        self.assertEqual(self.events, ['HOLD','GUIDED','HOLD'])
        self.assertTrue(r['hold_confirmed'] and r['final_pose_stable'])
        self.assertLessEqual(r['distance'],.02)
        self.assertTrue(any(s.get('resume_count')==1 for s in self.reports))
        self.assertEqual(r['pose'], r['registered_pose'])
        self.assertFalse(r['motion_filter_active'])
        self.assertEqual(r['model_weight'], 0.)

    def test_manual_selection_unchecked_or_link_lost(self):
        for disabled in (False, None):
            with self.subTest(disabled=disabled):
                self.run_job(goal=.9, kind='xy', outage=False, selection=lambda t:True if t<102 else disabled)
                samples = [r for r in self.reports if 'pose' in r and not r.get('checking_final_hold')]
                self.assertTrue(any(r['motion_filter_active'] and r['model_weight']>0 for r in samples))
                self.assertTrue(any(not r['motion_filter_active'] and r.get('speed_command_m_s',0)>0
                                    for r in samples))
                for r in samples:
                    if not r['motion_filter_active']:
                        self.assertEqual(r['pose'], r['registered_pose'])
                        self.assertIsNone(r['model_innovation_m'])

    def test_link_lost_in_hold_and_passive_check(self):
        self.run_job(selection=lambda t:True if t<101.6 else None)
        resumed = next(i for i,r in enumerate(self.reports) if r.get('recovering') is False)
        self.assertFalse(any(r.get('motion_filter_active') for r in self.reports[:resumed]))
        self.assertFalse(any(r.get('motion_filter_active') for r in self.reports[resumed:]))
        with mock.patch.object(worker, 'FiltroMovimento') as model:
            r = self.run_job(passive=True, selection=lambda _:True)
            model.assert_not_called()
            self.assertEqual(r['pose'], r['registered_pose'])

    def test_parada_terminal_sem_retomada(self):
        r = self.run_job(goal=.012)
        self.assertEqual(self.events, ['HOLD'])
        self.assertLessEqual(r['distance'], .02)
        self.assertTrue(r['hold_confirmed'])

    def test_sem_confirmacao_da_cube_so_sai_comando_zero(self):
        import os
        self.require_lio_after = 104.
        with mock.patch.dict(os.environ, {'LIO_DOCK_GATE':'1'}), \
                mock.patch('externalnav_dock.DockSource') as gate:
            gate.return_value.ready.side_effect = lambda: worker.time.monotonic() >= 104.
            result = self.run_job(outage=False)
        self.assertTrue(any(r.get('externalnav_ready') is False for r in self.reports))
        self.assertTrue(any(r.get('externalnav_ready') and r.get('speed_command_m_s', 0.) > 0.
                            for r in self.reports))
        self.assertLessEqual(result['distance'], .02)
        self.assertEqual(self.events, ['HOLD'])

    def test_alerta_ekf_permite_confirmar_o_hold_final_pelo_lidar(self):
        import os
        with mock.patch.dict(os.environ, {'LIO_DOCK_GATE':'1'}), \
                mock.patch('externalnav_dock.DockSource') as gate:
            gate.return_value.ready.return_value = True
            result = self.run_job(intervention='ekf_critico',outage=False)
        self.assertLessEqual(result['distance'], .02)
        self.assertEqual(self.events, ['HOLD'])
        gate.return_value.publish_fix.assert_called()

    def test_operator_and_cancel_win(self):
        for intervention, modes in [('external',[]),('radio',['HOLD']),('disarm',['HOLD']),('cancel',['HOLD'])]:
            with self.subTest(intervention=intervention):
                with self.assertRaises(ValueError):
                    self.run_job(intervention=intervention)
                self.assertEqual(self.events,modes)

    def test_limite_de_entrada_em_hold(self):
        for distance in (.04105084035776363, .04534558393820036, .05):
            with self.subTest(distance=distance):
                accepted = self.run_job(goal=0., initial_side=distance, outage=False)
                self.assertTrue(accepted['final_pose_stable'])
                self.assertIn('5 cm', accepted['message'])
                self.assertAlmostEqual(accepted['distance'], distance)
                self.assertEqual(self.events, ['HOLD'])
        with self.assertRaisesRegex(ValueError, 'fora do raio de 5 cm'):
            self.run_job(goal=0., initial_side=.0501, outage=False)
        self.assertEqual(self.events, ['HOLD'])

    def test_plano_alcancado_fora_do_disco_interrompe_em_hold(self):
        with self.assertRaisesRegex(ValueError, 'fora do raio de 5 cm'):
            self.run_job(goal=.005, outage=False, intervention='erro_residual')
        self.assertEqual(self.events,['HOLD'])
        self.assertTrue(all(v==0. and w==0. for v,w in self.commands))

    def test_perda_de_lidar_apos_hold_nao_confirma_chegada(self):
        with self.assertRaisesRegex(ValueError, 'não confirmou repouso'):
            self.run_job(goal=.005, outage=False, intervention='perda_final')
        self.assertEqual(self.events,['HOLD'])

    def test_revalida_e_corrige_se_recuar_para_fora_dos_cinco_cm(self):
        result = self.run_job(goal=.36, outage=False, intervention='recuo_uma_vez')
        self.assertEqual(self.events,['HOLD','GUIDED','HOLD'])
        self.assertTrue(result['final_pose_stable'])
        self.assertLessEqual(result['distance'], .02)

    def test_recuo_repetido_termina_com_falha_em_hold(self):
        with self.assertRaisesRegex(ValueError, 'fora do raio de 5 cm'):
            self.run_job(goal=.36, outage=False, intervention='recuo_repetido')
        self.assertEqual(self.events,['HOLD','GUIDED','HOLD'])

    def test_repete_hold_e_confirma_pelo_heartbeat(self):
        r = self.run_job(goal=.005, outage=False, intervention='hold_ignorado')
        self.assertEqual(self.events,['HOLD','HOLD'])
        self.assertTrue(r['hold_confirmed'])

    def test_hold_recusado_nao_declara_chegada(self):
        with self.assertRaisesRegex((RuntimeError,ValueError),'HOLD|GUIDED'):
            self.run_job(goal=.005, outage=False, intervention='hold_recusado')
        self.assertTrue(all(mode=='HOLD' for mode in self.events))

    def test_chegada_sem_tolerancia_de_rumo(self):
        r = self.run_job(goal=.012, outage=False)
        self.assertEqual(self.events,['HOLD'])
        self.assertEqual(r['arrival_tolerance_m'],.05)

    def test_visual_seed_requires_lidar_agreement(self):
        rng=np.random.default_rng(5)
        p=rng.uniform(-1.5,1.5,(1200,3))
        a=p.copy(); a[:,0]=2
        b=p.copy(); b[:,1]=2
        cloud=np.vstack((a,b))
        prior=np.array([.12,-.04,.05])
        wall=dict(across=[0.,-1.,0.],up=[0.,0.,1.],center=[2.,0.,.4])
        c,s=math.cos(prior[2]), math.sin(prior[2])
        rot=np.array([[c,-s,0],[s,c,0],[0,0,1]])
        center=(wall['center']-np.r_[prior[:2],0])@rot
        normal=np.array([-1.,0.,0.])@rot
        seed=tag_seed(center, normal, wall)
        np.testing.assert_allclose(seed,prior,atol=1e-8)
        reg=Localizacao(transform(cloud,prior))
        pose,_,source=match_station(reg,cloud,[0,0,0,0],.4,[0,0,0,0],lambda:seed)
        self.assertEqual(source,'AprilTag + LiDAR')
        np.testing.assert_allclose(pose[:2],prior[:2],atol=.01)
        _,_,source=match_station(reg,cloud,[0,0,0,0],.4,[0,0,0,0],lambda:np.array([5.,5.,0]))
        self.assertEqual(source,'LiDAR')
        with self.assertRaises(ValueError):
            match_station(reg,cloud+10,[0,0,0,0],.4,[0,0,0,0],lambda:seed)

    def test_station_pixels_and_lidar_plane_seed_the_selected_wall(self):
        # Frontal tag on x=1 in the live scan. Its registered wall is on x=1.1.
        camera = dict(K=[[500,0,300],[0,500,300],[0,0,1]], D=[0]*5,
                      T_base_camera=[[0,0,1,0],[-1,0,0,0],[0,-1,0,0],[0,0,0,1]],
                      position_from_lidar_m=[0,0,0])
        meta=dict(tag_id=7, sign=-1, yaw=0., wall=dict(center=[1.1,0,0],across=[0,-1,0],up=[0,0,1]))
        node=mock.Mock()
        y,z=np.meshgrid(np.linspace(-.09,.09,15),np.linspace(-.09,.09,15))
        cloud=np.column_stack((np.ones(y.size),y.ravel(),z.ravel()))
        header=Msg(frame_id='docking_camera_optical',stamp=Msg(sec=100,nanosec=0))
        pixels=[Msg(x=x,y=y) for x,y in [(250,250),(350,250),(350,350),(250,350)]]
        with mock.patch('docking_apriltag.config.load',return_value={'camera':camera}), mock.patch('time.time',return_value=100):
            with station_camera(node,meta) as seed:
                _,topic,callback,_=node.create_subscription.call_args.args
                self.assertEqual(topic,'/docking/apriltag_7/pixels')
                callback(Msg(header=header,polygon=Msg(points=pixels)))
                np.testing.assert_allclose(seed(100.,[0,0,0,0],cloud,[0,0,0,1]),[.1,0,0],atol=1e-6)
                with self.assertRaisesRegex(ValueError,'imagem recente'):
                    seed(101.,[0,0,0,0],cloud,[0,0,0,1])
        node.destroy_subscription.assert_called_once()
