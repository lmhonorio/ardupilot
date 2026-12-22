import hashlib
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
import uuid

import numpy as np

from localizacao_xy import Localizacao, command, transform
import ordem_xy


class OrdemXY(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(180)
        u = rng.uniform(-2, 2, 2000)
        z = rng.uniform(0, 1.6, 2000)
        self.map = np.vstack((np.column_stack((u, np.full(len(u), 2.), z)),
                              np.column_stack((np.full(len(u), 2.), u, z))))
        self.meta = dict(version=1, frame='camera_init', collection=uuid.uuid4().hex,
                         id=uuid.uuid4().hex, stamp=time.time(), origin=[0,0,0],
                         goal=[1,0], pose=[0,0,0,0], sign=1, yaw=0, exclusion=0)

    def test_startup_publishes_active_limit_and_preserves_last_attempt(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(ordem_xy, 'ROOT', Path(tmp)):
            ordem_xy.publish_startup(.02)
            self.assertEqual(ordem_xy.status(), dict(state='livre',active_dock_tolerance_m=.02))
            ordem_xy.record('interrompida', kind='docking', arrival_tolerance_m=.02,
                            distance=.04534558, active_dock_tolerance_m=.02)
            before = ordem_xy.status()
            path = Path(tmp)/'status.json'
            stamp = path.stat().st_mtime_ns
            ordem_xy.publish_startup(.05)
            self.assertEqual(ordem_xy.status(), dict(before, active_dock_tolerance_m=.05))
            self.assertEqual(path.stat().st_mtime_ns, stamp)
            ordem_xy.record('executando',kind='docking')
            ordem_xy.publish_startup(.05)
            self.assertEqual(ordem_xy.status()['state'], 'interrompida')

    def test_floor_survives_wire_and_frame_change_without_filling_gaps(self):
        import cobertura
        cells = {(x,y) for x in range(-10,11) for y in range(-8,9) if x != 0}
        meta = dict(self.meta,floor_runs=cobertura.runs(cells))
        decoded, points = ordem_xy.decode(ordem_xy.encode(meta,self.map))
        self.assertEqual(cobertura.from_runs(decoded['floor_runs']),cells)
        np.testing.assert_allclose(points,self.map,atol=1e-6)
        rotated = cobertura.reframe(decoded['floor_runs'],[0,0],[[0,-1],[1,0]],offset=[.15,.30])
        self.assertEqual(cobertura.from_runs(rotated),{(y+1,2-x-1) for x,y in cells})
        self.assertFalse(cobertura.covered_segment(cells,[-1.,0.],[1.,0.],.3))
        self.assertTrue(cobertura.covered_segment(cells,[-.9,-.30],[-.9,.30],.3))

    def test_registered_order_checks_native_floor_and_preserves_unknown_gap(self):
        import cobertura
        cells = {(x,y) for x in range(-15,16) for y in range(-9,10) if x != 0}
        native = dict(center=[0.,0.,.5], across=[1.,0.,0.])
        local = dict(center=[1.,2.,.5], across=[0.,-1.,0.])
        saved = dict(self.meta, kind='mapa', floor_runs=cobertura.runs(cells))
        blob = ordem_xy.encode(saved,self.map)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'0.xy'
            path.write_bytes(blob)
            meta = dict(kind='docking',map_pose=[-.9,0.,0.,0.],pose=[1.,2.9,0.,0.],
                        wall=local,map_id=0,tag_id=0,reference_sha256=hashlib.sha256(blob).hexdigest())
            with patch.object(ordem_xy,'active_map',return_value=(0,path)), patch.object(
                    ordem_xy,'map_stations',return_value={'0':{'wall':native}}):
                check = ordem_xy.floor_segment_checker(meta,set())
                self.assertTrue(check([1.,2.9],[1.3,2.9],.30))
                self.assertFalse(check([1.,2.9],[1.,1.1],.30))
                with self.assertRaisesRegex(ValueError,'diverge'):
                    ordem_xy.floor_segment_checker(dict(meta, map_pose=[0.,0.,0.,0.]),set())

    def test_registro_corrige_pose_e_comando_converge(self):
        scan = transform(self.map, [.09, -.1, .04])
        pose, residual = Localizacao(self.map).match(scan, [.09,-.1,0,.04], 0)
        np.testing.assert_allclose(pose, [0,0,0,0], atol=.035)
        self.assertLess(residual,.035)
        for target in ([1,0], [-.8,.35], [.03,-.7]):
            p = list(pose)
            for _ in range(5000):
                v, w, dist = command(p, target)
                if v == w == 0:
                    break
                p[0] += .05*v*math.cos(p[3])
                p[1] += .05*v*math.sin(p[3])
                p[3] += .05*w
            self.assertLessEqual(dist,.02)

    def test_recusa_sem_sobreposicao_ou_so_piso(self):
        ref = Localizacao(self.map)
        with self.assertRaises(ValueError):
            ref.match(self.map+[6,6,0], [0,0,0,0], 0)
        flat = self.map.copy()
        flat[:, 2] = 0
        with self.assertRaises(ValueError):
            Localizacao(flat).match(flat, [0,0,0,0], 0)

    def test_web_salva_e_envia_nuvem_inteira(self):
        import json
        import threading
        from envio_xy import Envio
        from servidor import DISPLAY_LIMIT, Map, load_points, save_map

        with tempfile.TemporaryDirectory() as folder:
            pc, pi = Path(folder)/'pc', Path(folder)/'pi'
            pc.mkdir()
            pi.mkdir()
            with patch.object(threading.Thread, 'start'):
                client = Envio('rover@teste', pc)
            client.current = {'state': 'livre'}
            client.last_seen = time.monotonic()
            live = Map()
            live.pose = [0., 0., 0., 0.]
            live.updated = live.pose_time = time.monotonic()
            live.pose_stamp = time.time()
            live.cells = {k: [k*.1, 0., 0.] for k in range(DISPLAY_LIMIT + 1)}
            meta, points, track = client.prepare(live, [1., 0.], live.collection)
            def deliver(args, payload):
                return json.dumps(ordem_xy.receive(payload, args[-1])).encode()
            with patch.object(ordem_xy, 'ROOT', pi), patch.object(client, 'remote_command', deliver):
                client.deliver(meta, points, track, save_map)
            manifest, remote = ordem_xy.decode((pi/(meta['id']+'.xy')).read_bytes())
            self.assertEqual(len(remote), DISPLAY_LIMIT + 1)
            np.testing.assert_array_equal(remote, load_points(pc/(meta['map']+'.ply')))
            saved = json.loads((pc/(meta['map']+'.json')).read_text())
            self.assertEqual(saved['docking'], manifest)
            self.assertEqual(manifest['goal'], [1., 0.])

    def test_salvar_duas_estacoes_no_mesmo_mapa_e_atualizar_uma(self):
        from servidor import Map
        live = Map()
        key = 35
        with tempfile.TemporaryDirectory() as folder, patch.object(ordem_xy, 'ROOT', Path(folder)):
            for tag, xy in [(8, [1, 2]), (0, [3, 4]), (8, [5, 6])]:
                charge = dict(xy=xy, source='manual')
                stations = live.stations_with_destination(key, tag, charge, None)
                meta = dict(self.meta, map_id=key, kind='mapa', stable_seconds=10., goal=xy,
                            tag_id=tag, charging_point=charge, stations=stations)
                data = ordem_xy.encode(meta, self.map)
                ordem_xy.store_map(data, hashlib.sha256(data).hexdigest(), replace_wall=True)
                live.station_map_id, live.stations = key, stations
            active_key, path = ordem_xy.active_map()
            self.assertEqual(active_key, key)
            entries = ordem_xy.map_stations(ordem_xy.decode(path.read_bytes())[0])
            self.assertEqual({k:s['goal'] for k,s in entries.items()}, {'8':[5, 6], '0':[3, 4]})
            self.assertEqual(set(live.stations_with_destination(36, 4, charge, None)), {'4'})

    def test_entrega_atomica_unica_e_cancelamento(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(ordem_xy, 'ROOT', Path(folder)):
            payload = ordem_xy.encode(self.meta, self.map)
            digest = hashlib.sha256(payload).hexdigest()
            with self.assertRaises(ValueError):
                ordem_xy.receive(payload[:-100], digest)
            self.assertEqual(ordem_xy.status()['state'], 'livre')
            first = ordem_xy.receive(payload, digest)
            self.assertEqual(ordem_xy.receive(payload, digest), first)
            other = ordem_xy.encode(dict(self.meta, id=uuid.uuid4().hex), self.map)
            with self.assertRaisesRegex(ValueError, 'manobra'):
                ordem_xy.receive(other, hashlib.sha256(other).hexdigest())
            with self.assertRaises(ValueError):
                ordem_xy.cancel('outra')
            ordem_xy.cancel(first['id'])
            self.assertTrue((Path(folder)/(first['id']+'.cancel')).exists())
            _, restored = ordem_xy.decode((Path(folder)/(first['id']+'.xy')).read_bytes())
            np.testing.assert_array_equal(restored, self.map.astype('<f4'))

    def test_retry_autorizado_so_para_a_ordem_anterior(self):
        token = 'a' * 64
        def deliver(**kwargs):
            meta = dict(self.meta, id=uuid.uuid4().hex, mission_token=token)
            data = ordem_xy.encode(meta, self.map)
            return ordem_xy.receive(data, hashlib.sha256(data).hexdigest(), **kwargs)
        with tempfile.TemporaryDirectory() as folder, patch.object(ordem_xy, 'ROOT', Path(folder)):
            first = deliver()['id']
            permit = (token, first)
            with self.assertRaisesRegex(ValueError, 'manobra'):
                deliver(retry_claim=permit)
            ordem_xy.record('interrompida', id=first)
            with self.assertRaisesRegex(ValueError, 'já acionado'):
                deliver()
            second = deliver(retry_claim=permit)['id']
            ordem_xy.record('interrompida', id=second)
            with self.assertRaisesRegex(ValueError, 'ordem mudou'):
                deliver(retry_claim=permit)
            self.assertEqual((Path(folder)/'mission-claim').read_text(), token)
            self.assertEqual(ordem_xy.status()['id'], second)

    def test_cadastro_sem_movimento_e_ativacao_em_outra_origem(self):
        wall = dict(center=[2,0,.4], across=[0,-1,0], up=[0,0,1], width_m=1.,height_m=.8)
        meta = dict(self.meta, kind='mapa', map_id=0, stable_seconds=10, wall=wall)
        data = ordem_xy.encode(meta, self.map)
        digest = hashlib.sha256(data).hexdigest()
        with tempfile.TemporaryDirectory() as folder, patch.object(ordem_xy, 'ROOT', Path(folder)):
            ordem_xy.store_map(data, digest)
            self.assertEqual(ordem_xy.status()['state'], 'livre')
            # 90-degree session rotation plus translation and a vertical origin offset.
            live = dict(self.meta, id=uuid.uuid4().hex, pose=[4,5,1,math.pi/2],
                        collection=uuid.uuid4().hex, map_id=0, tag_id=0,
                        wall=dict(wall,center=[4,7,1.4],across=[1,0,0]))
            for bad in (dict(live,map_id=1),dict(live,tag_id=1),
                        dict(live,wall=dict(live['wall'],width_m=2.))):
                with self.assertRaises(ValueError):
                    ordem_xy.activate_saved(bad)
            self.assertEqual(ordem_xy.status()['state'], 'livre')
            reply = ordem_xy.activate_saved(live)
            command, cloud = ordem_xy.decode((Path(folder)/(reply['id']+'.xy')).read_bytes())
            np.testing.assert_allclose(command['goal'], [4,6.6])
            np.testing.assert_allclose(cloud, np.c_[4-self.map[:,1],5+self.map[:,0],1+self.map[:,2]], atol=1e-6)
            self.assertEqual(command['reference_sha256'], digest)
            prior_wall, prior_cloud = ordem_xy.previous_dock_geometry(0, digest)
            self.assertEqual(prior_wall, live['wall'])
            np.testing.assert_array_equal(prior_cloud, cloud)
            self.assertIsNone(ordem_xy.previous_dock_geometry(1, digest))
            self.assertIsNone(ordem_xy.previous_dock_geometry(0, '0'*64))
            with self.assertRaisesRegex(ValueError, 'mudou'):
                ordem_xy.prepared_reference(dict(live, reference_sha256='0'*64))
            np.testing.assert_allclose(command['approach_points'], [[4,3.6],[4,5.6],[4,6.6]])

            # A saved charging point follows the same rigid transform as the cloud.
            for gps in [dict(source='unavailable', latitude=None, longitude=None),
                        dict(source='mavros', latitude=-21., longitude=-43.)]:
                charge = dict(xy=[1.5,.2], gps=gps)
                data = ordem_xy.encode(dict(meta, charging_point=charge, goal=charge['xy']), self.map)
                ordem_xy.store_map(data, hashlib.sha256(data).hexdigest(), replace_wall=True)
                target, _ = ordem_xy.prepared_reference(live)
                np.testing.assert_allclose(target['goal'], [4.,6.5])
                self.assertIsNone(target['home_gps']['latitude'])
                for p, length in zip(target['approach_points'], [3,1,0]):
                    self.assertAlmostEqual(math.dist(p, target['goal']), length)
                    if length:
                        self.assertAlmostEqual(p[0], 4)
                        self.assertLess(p[1], target['goal'][1])

    def test_destino_e_controle_no_eixo_em_mapa_antigo(self):
        from localizacao_xy import Percurso, SaidaDock
        center = np.array([5., 3.])
        outward, across = np.array([.8,-.6]), np.array([.6,.8])
        wall = dict(center=[*center, .4], across=[*across,0.])
        for source, depth in [('apriltag', .4), ('manual', .37)]:
            old = (center + .37*outward - .10*across).tolist()
            meta = ordem_xy.station_geometry(dict(charging_point=dict(source=source, xy=old), wall=wall))
            for point, offset in zip(meta['approach_points'], [3.,1.,0.]):
                np.testing.assert_allclose(point, center+(depth+offset)*outward, atol=1e-12)
            entry = Percurso(meta['goal'], wall)
            reverse = SaidaDock(meta['goal'], wall)
            np.testing.assert_allclose(entry.arrival.goal, meta['goal'])
            np.testing.assert_allclose(reverse.charge, meta['goal'])
            np.testing.assert_allclose(reverse.points[-1], center+(depth+4.)*outward)
        np.testing.assert_allclose(Percurso(old, None).arrival.goal, old)

    def test_ajuste_da_estacao_gira_com_o_mapa_sem_deslocar_parede(self):
        from localizacao_xy import Percurso, SaidaDock
        wall = dict(center=[2.,0.,.4], across=[0.,-1.,0.], up=[0.,0.,1.],
                    width_m=1., height_m=.8, dock_right_m=.03, dock_standoff_m=.37)
        meta = dict(self.meta, kind='mapa', map_id=0, stable_seconds=10, wall=wall,
                    charging_point=dict(source='apriltag', xy=[1.6,0.]))
        saved = ordem_xy.station_geometry(meta)
        np.testing.assert_allclose(saved['goal'], [1.63, -.03])
        self.assertEqual(ordem_xy.station_geometry(saved), saved)
        data = ordem_xy.encode(saved, self.map)
        with tempfile.TemporaryDirectory() as folder, patch.object(ordem_xy, 'ROOT', Path(folder)):
            ordem_xy.store_map(data, hashlib.sha256(data).hexdigest())
            measured = dict(center=[4.,7.,1.4], across=[1.,0.,0.], up=[0.,0.,1.],
                            width_m=1., height_m=.8)
            request = dict(self.meta, map_id=0, tag_id=0, wall=measured, pose=[4,5,1,math.pi/2])
            cmd, cloud = ordem_xy.prepared_reference(request)
            self.assertEqual(cmd['wall']['center'], measured['center'])
            np.testing.assert_allclose(cloud, np.c_[4-self.map[:,1],5+self.map[:,0],1+self.map[:,2]], atol=1e-6)
            entry = Percurso(cmd['goal'],cmd['wall'])
            np.testing.assert_allclose(entry.points, [[4.03,3.63],[4.03,5.63],[4.03,6.63]])
            np.testing.assert_allclose(entry.points, cmd['approach_points'])
            np.testing.assert_allclose(entry.arrival.axis, [0.,1.], atol=1e-12)
            np.testing.assert_allclose(SaidaDock(cmd['goal'],cmd['wall']).charge,cmd['goal'])
        for invalid in (dict(dock_right_m=.5),dict(dock_standoff_m=-.01),dict(dock_right_m=math.nan)):
            with self.assertRaises(ValueError):
                ordem_xy.check_wall(dict(wall, **invalid))

    def test_atualizar_destino_da_tag_e_idempotente(self):
        wall = dict(center=[2.,0.,.4], across=[0.,-1.,0.])
        charge = dict(source='apriltag', xy=[1.5,0.], gps=dict(latitude=-22., longitude=-43.))
        current = ordem_xy.station_geometry(dict(wall=wall, goal=charge['xy'], charging_point=charge))
        np.testing.assert_allclose(current['goal'], [1.6,0.])
        self.assertIsNone(current['charging_point']['gps']['latitude'])
        self.assertEqual(ordem_xy.station_geometry(current),current)

    def test_docking_captures_line_before_p1_and_follows_it_to_hold(self):
        from collections import deque
        from localizacao_xy import Percurso
        for side in (-.21,.21):
            for heading in (0.,1.8,-3.12):
                axis=np.array([math.cos(heading),math.sin(heading)])
                left=np.array([-axis[1],axis[0]])
                goal=np.array([1.,-2.])
                wall=dict(center=[*(goal+.4*axis),.45],across=[*(-left),0.])
                route=Percurso(goal,wall,require_p1=True)
                xy=goal-2.97*axis+side*left
                yaw=heading+2.5
                delay=deque([(0.,0.)]*2)
                speed=turn=0.
                first_on_axis=None
                for tick in range(850):
                    v,w,d,done=route.step([*xy,0.,yaw],tick*.1)
                    if abs((xy-goal)@left)<.05 and first_on_axis is None:
                        first_on_axis=float((goal-xy)@axis)
                    if done:
                        break
                    delay.append((v,w))
                    v,w=delay.popleft()
                    speed+=.4*(v-speed)
                    turn+=.4*(w-turn)
                    yaw+=turn*.1
                    xy+=speed*.1*np.array([math.cos(yaw),math.sin(yaw)])
                self.assertTrue(done)
                self.assertIsNotNone(first_on_axis)
                self.assertGreater(first_on_axis,2.25)
                self.assertLessEqual(route.p1_error,.05)
                self.assertLessEqual(math.dist(xy,goal),.05)
                self.assertLess(abs(math.remainder(heading-yaw, math.tau)),math.radians(1.5))

    def test_axis_guidance_does_not_snap_to_p1_or_chase_lateral_noise_at_goal(self):
        from localizacao_xy import Percurso
        wall = dict(center=[.30,0.,.4],across=[0.,-1.,0.])
        for sign in (-1,1):
            route = Percurso([0.,0.],wall,require_p1=True)
            route.step([-1.01,.005*sign,0.,0.],0.)
            before = route.steering_error
            route.step([-.99,.005*sign,0.,0.],.15)
            self.assertEqual(route.index,2)
            self.assertAlmostEqual(before,route.steering_error,places=3)
            for i in range(12):
                pose = [-.19+.013*i,.005*sign*(-1)**i,0.,0.]
                v,w,_,done = route.step(pose,.25+.1*i)
                self.assertFalse(done)
                self.assertAlmostEqual(w,0.)
            # At four cm, a 5 mm translation must not outweigh six degrees of yaw.
            _,w,_,done = route.step([-.04,-.005*sign,0.,sign*math.radians(6.)],1.45)
            self.assertFalse(done)
            self.assertLess(sign*w,0.)

    def test_aligned_capture_stops_both_outputs_and_latches(self):
        from localizacao_xy import Percurso
        wall = dict(center=[.30,0.,.4],across=[0.,-1.,0.])
        route = Percurso([0.,0.],wall,require_p1=True)
        route.step([-1.01,0.,0.,0.],0.)
        route.step([-.99,0.,0.,0.],.15)
        for i in range(6):
            route.step([-.07+.006*i,.002,0.,.01],.25+.1*i)
        # At 18 mm the moving rover still has room before the new stop threshold.
        self.assertFalse(route.step([-.018,.002,0.,.01],.8)[3])
        for i,dist in enumerate((.011,.043,.08)):
            v,w,_,done = route.step([-dist,.002,0.,.01],.85+.1*i)
            self.assertTrue(done)
            self.assertEqual((v,w),(0.,0.))

    def test_missed_p1_stale_scan_and_new_start_beyond_p1_cannot_finish(self):
        from localizacao_xy import Percurso
        wall=dict(center=[.4,0.,.4],across=[0.,-1.,0.])
        for side,interval in ((.10,.1),(0.,1.)):
            route=Percurso([0.,0.],wall,require_p1=True)
            route.step([-1.02,side,0.,0.],1.)
            with self.assertRaisesRegex(ValueError,'P1'):
                route.step([-.98,side,0.,0.],1.+interval)
            self.assertIsNone(route.p1_error)
        with self.assertRaisesRegex(ValueError,'P1'):
            Percurso([0.,0.],wall,require_p1=True).step([-.50,0.,0.,0.],1.)

    def test_entrada_a_partir_de_varios_rumos(self):
        from localizacao_xy import Percurso
        for x,y,yaw in [(0.,0.,0.), (-1.6,.7,-1.), (-2.,1.,2.1), (-7.,.4,2.8), (-3.,0.,0.)]:
            with self.subTest(pose=(x,y,yaw)):
                pose = [x,y,0.,yaw]
                path = Percurso([0.,0.], dict(center=[.5,0.,.4], across=[0,-1,0]))
                visited = []
                first = 0 if x <= -3. or abs(y) > .30 else 2
                for tick in range(4000):
                    index = first if tick == 0 else path.index
                    v,w,d,done = path.step(pose, tick*.05)
                    if tick == 0:
                        self.assertEqual(path.index, first)
                    if path.index != index:
                        visited.append((index, math.dist(pose[:2], path.points[index])))
                    if done:
                        break
                    pose[0] += v*math.cos(pose[3])*.05
                    pose[1] += v*math.sin(pose[3])*.05
                    pose[3] += w*.05
                self.assertTrue(done)
                self.assertEqual([i for i, _ in visited], ([0] if first == 0 else []))
                self.assertTrue(all(d <= .20 for i,d in visited))
                # Braking is referenced to the station plane, also for an oblique arrival.
                self.assertTrue(-.05 <= pose[0] <= 0.)
                if first == 0 or y == 0.:
                    self.assertLessEqual(d,.05)
                else:
                    self.assertLess(abs(pose[1]),.03)
                if d > 0.:
                    bearing = math.atan2(-pose[1], -pose[0])
                    self.assertLessEqual(abs(math.remainder(bearing-pose[3],math.tau)), math.radians(3.))
        with self.assertRaisesRegex(ValueError, 'eixo'):
            Percurso([0.,0.], dict(center=[0.,0.,.4], across=[0,-1,0]))


    def test_escolha_de_p2_no_eixo_rotacionado_uma_vez(self):
        from localizacao_xy import Percurso
        wall = dict(center=[8.,3.,0.], across=[.6,.8,0.])
        outward, lateral = np.array([.8,-.6]), np.array([.6,.8])
        goal = np.array(wall['center'][:2]) + .5*outward + .2*lateral
        for offset, width, expected in [(.10,2.,0), (0.,2.,0), (-.10,2.,0), (-.8,.10,2)]:
            path = Percurso(goal, wall)
            p2 = np.array(path.points[0])
            # The lateral displacement keeps the rover outside the waypoint acceptance disk.
            pose = p2 + offset*outward + width*lateral
            path.step([*pose,0.,math.pi], 1.)
            self.assertEqual(path.index, expected)
            other_side = p2 + (-.2 if expected == 0 else .2)*outward + 2*lateral
            path.step([*other_side,0.,0.], 1.1)
            self.assertEqual(path.index, expected)

    def test_segue_segmento_desde_p2_com_atraso_e_desvio_lateral(self):
        from collections import deque
        from localizacao_xy import Percurso
        for heading in (0., 1.7, -3.12):
            axis = np.array([math.cos(heading), math.sin(heading)])
            left = np.array([-axis[1], axis[0]])
            goal = np.array([2., -4.])
            wall = dict(center=[*(goal+.2*axis), .4], across=[*(-left), 0.])
            for sign in (-1, 1):
                with self.subTest(heading=heading, sign=sign):
                    route = Percurso(goal, wall)
                    xy = goal - 3.03*axis + sign*.12*left
                    yaw = heading + sign*math.radians(3.)
                    delay = deque([(0., 0.)]*2)
                    speed = turn = 0.
                    p1_error = None
                    disturbed = False
                    for tick in range(650):
                        v,w,_,done = route.step([*xy,0.,yaw], tick*.2)
                        if route.index == 2:
                            bearing = math.atan2(goal[1]-xy[1],goal[0]-xy[0])
                            self.assertAlmostEqual(route.steering_error, math.remainder(bearing-yaw,math.tau))
                        if (xy-goal) @ axis >= -1. and p1_error is None:
                            p1_error = abs((xy-goal) @ left)
                        if not disturbed and (xy-goal) @ axis > -.8:
                            xy += sign*.035*left
                            disturbed = True
                        if done:
                            break
                        delay.append((v,w))
                        v,w = delay.popleft()
                        speed += .40*((v if v >= .024 else 0.) - speed)
                        turn += .40*((w if abs(w) >= (.009 if speed>.008 else .19) else 0.) - turn)
                        yaw += .2*turn
                        xy += .2*speed*np.array([math.cos(yaw),math.sin(yaw)])
                    self.assertTrue(done and disturbed)
                    self.assertIsNotNone(route.p2_heading_error_deg)
                    # From an offset of 12 cm at 3 m, direct aim leaves ~4 cm at P1.
                    self.assertLessEqual(p1_error,.12/3.+.005)
                    self.assertLessEqual(math.dist(xy,goal),.05)
                    self.assertLessEqual(abs(route.steering_error),math.radians(3.))

    def test_p1_e_referencia_sem_portao_de_passagem(self):
        from localizacao_xy import Percurso
        for side in (-.30,.30):
            route = Percurso([0.,0.], dict(center=[.2,0.,.4], across=[0.,-1.,0.]))
            for i,x in enumerate(np.arange(-1.01,-.69,.01)):
                yaw = math.atan2(-side,-x)
                v,w,d,done = route.step([x,side,0.,yaw],i*.2)
                self.assertEqual(route.index,2)
                self.assertEqual(route.stage,'segmento P2 → destino')
                self.assertGreater(v,0.)
                self.assertAlmostEqual(d,math.hypot(x,side))
                self.assertFalse(done)

    def test_velocidade_e_penalidade_de_rumo_apos_p2(self):
        from localizacao_xy import Percurso
        wall = dict(center=[.2, 0., .4], across=[0., -1., 0.])
        for x, expected in ((-2.,.12),(-1.2,.12),(-.7,.0975),(-.4,.075)):
            speeds = []
            for angle in (0.,2.,7.,12.,20.,45.):
                route = Percurso([0.,0.],wall)
                v,w,_,_ = route.step([x,0.,0.,math.radians(angle)],0.)
                speeds.append(v)
                self.assertLessEqual(abs(w),.45)
                if angle: self.assertLess(w,0.)
            self.assertAlmostEqual(speeds[0],expected)
            self.assertEqual(speeds,sorted(speeds,reverse=True))
            self.assertLess(speeds[3],.35*expected)
            self.assertEqual(speeds[-2:],[0.,0.])

    def test_prioriza_giro_na_pose_em_que_o_rover_travou(self):
        from localizacao_xy import Percurso
        wall = dict(center=[4.61902638, -.30728854, .14], across=[-.03241054, -.99947464, 0.])
        path = Percurso([4.41913145, -.30080643], wall)
        pose = [2.57048890, -.27348694, .01, -.35204162]
        v, w, distance, _ = path.step(pose, 0.)
        self.assertEqual(path.index, 2)
        self.assertAlmostEqual(distance, math.dist(pose[:2],path.points[-1]))
        self.assertLess(v,.01)
        self.assertGreater(w, .30)
        pose[3] -= math.radians(30.)
        self.assertEqual(path.step(pose,.1)[0],0.)
        pose[3] = math.atan2(path.points[-1][1]-pose[1],path.points[-1][0]-pose[0])
        self.assertAlmostEqual(path.step(pose,1.)[0],.12)

    def test_p2_exige_posicao_e_rumo_estavel_no_eixo(self):
        from localizacao_xy import Percurso
        # Face west; verify the shortest turn across +pi/-pi and re-entry after drifting away.
        wall = dict(center=[-.2, 0., .4], across=[0., 1., 0.])
        path = Percurso([0., 0.], wall)
        def sample(x, yaw, t):
            return path.step([x, 0., 0., math.radians(yaw)], t)
        for i in range(9):
            v, w, _, _ = sample(3.01, -168., i*.1)
            self.assertEqual(v, 0.)
            self.assertTrue(-.225 <= w < 0.)
        self.assertIsNone(path.p2_heading_error_deg)
        sample(3.01, -179.6, .9)
        sample(3.01, -179.6, 1.2)
        sample(3.22, -179.6, 1.3)
        self.assertFalse(path.aligning_p2)
        for t in (1.4, 1.7, 2.4, 2.6, 2.8):
            self.assertEqual(sample(3.01, -179.6, t)[:2], (0., 0.))
            self.assertEqual(path.stage, 'alinhar em P2')
        self.assertGreater(sample(3.01, -179.6, 3.)[0], 0.)
        self.assertEqual(path.index, 2)
        self.assertAlmostEqual(path.p2_heading_error_deg, -.4)

    def test_passagem_p2_p1_e_precisao_final(self):
        from localizacao_xy import Percurso
        path = Percurso([0.,0.],dict(center=[.2,0.,0.],across=[0.,-1.,0.]))
        for t in (0., .2, .4, .6):
            path.step([-3.17,0.,0.,math.radians(1.87)], t)
        self.assertEqual(path.index, 2)
        path.step([-1.16,0.,0.,0.], .8)
        self.assertEqual(path.index, 2)
        path.step([-1.14,0.,0.,0.], 1.)
        self.assertEqual(path.index, 2)
        for t in (1.2, 1.4, 1.6, 1.8, 2.):
            self.assertEqual(path.step([-.012,0.,0.,0.], t), (0., 0., .012, True))

    def test_entrada_quase_parada_a_14_mm(self):
        from localizacao_xy import Aproximacao
        ctrl = Aproximacao([0.,0.], [.2,0.], docking=True)
        for t in (0., .2):
            self.assertFalse(ctrl.step([-.014,0.,0.,0.], t)[3])
        self.assertEqual(ctrl.step([-.014,0.,0.,0.], .4), (0.,0.,.014,True))

    def test_pulso_calibrado_de_p2_e_frenagem(self):
        import json
        from localizacao_xy import Percurso, load_p2_calibration
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp)/'giro_p2.json'
            self.assertEqual(load_p2_calibration(cfg), {})
            cfg.write_text(json.dumps({'direita': {'comando_deg_s': 20.01, 'pulso_max_s': 2.5}}))
            with self.assertRaises(ValueError):
                load_p2_calibration(cfg)
            cfg.write_text(json.dumps({side: {'comando_deg_s': 20., 'pulso_max_s': 2.5}
                                       for side in ('direita', 'esquerda')}))
            wall = dict(center=[.2,0.,0.], across=[0.,-1.,0.])
            for yaw in (-18., -12., 12., 18.):
                path = Percurso([0.,0.],wall,p2_calibration=load_p2_calibration(cfg))
                pose = [-3.,0.,0.,math.radians(yaw)]
                self.assertEqual(path.step(pose,1.)[:2], (0.,0.))
                self.assertEqual(path.step(pose,1.2)[:2], (0.,math.copysign(math.radians(20.),-yaw)))
            path = Percurso([0.,0.],dict(center=[.2,0.,0.], across=[0.,-1.,0.]),
                            p2_calibration=load_p2_calibration(cfg))
        def point(stamp,yaw):
            return path.step([-3.,0.,0.,math.radians(yaw)],stamp)[:2]
        self.assertEqual(point(1.,12.),(0.,0.))
        self.assertEqual(point(1.2,12.),(0.,-math.radians(20.)))
        self.assertEqual(point(1.4,1.5),(0.,0.))
        for t in [1.6,1.8,2.,2.2,2.4,2.6]:
            self.assertEqual(point(t,.8),(0.,0.))
        self.assertGreater(point(2.8,.8)[0],0.)
        self.assertEqual(path.index,2)

    def test_p2_na_pose_da_interrupcao_com_atrito_e_ruido_de_registro(self):
        from collections import deque
        from localizacao_xy import Percurso
        wall = dict(center=[.2,0.,0.], across=[0.,-1.,0.])
        floor = math.radians(20.)
        for side in (-1, 1):
            for deadband, peak in ((19.,20.), (21.,22.), (23.,24.)):
                with self.subTest(side=side, deadband=deadband):
                    path = Percurso([0.,0.],wall,p2_calibration={i:(floor,2.5) for i in (-1,1)})
                    yaw = side*math.radians(10.17247)
                    delay = deque([0.]*2)
                    rate = max_command = 0.
                    for tick in range(150):
                        registered = yaw + (-1)**tick * math.radians(.24)
                        v,w,_,_ = path.step([-3.14,-.04,0.,registered], tick*.2, motion_yaw=yaw)
                        if path.index == 2:
                            break
                        self.assertEqual(v,0.)
                        max_command = max(max_command, abs(w))
                        delay.append(w)
                        applied = delay.popleft()
                        rate += .4*((.25*applied if abs(applied)>=math.radians(deadband) else 0.)-rate)
                        yaw += rate*.2
                    self.assertEqual(path.index,2)
                    self.assertAlmostEqual(math.degrees(max_command),peak)
                    self.assertLessEqual(abs(path.p2_heading_error_deg),10.)

    def test_p2_sem_resposta_limita_pulso_e_descarta_reforco_apos_lacuna(self):
        from localizacao_xy import Percurso
        floor = math.radians(20.)
        path = Percurso([0.,0.],dict(center=[.2,0.,0.], across=[0.,-1.,0.]),
                        p2_calibration={i:(floor,2.5) for i in (-1,1)})
        pose = [-3.14,0.,0.,math.radians(-12.)]
        peak = max(path.step(pose,tick*.2)[1] for tick in range(100))
        self.assertAlmostEqual(math.degrees(peak),24.)
        self.assertEqual(path.index,0)
        self.assertEqual(path.step(pose,23.)[:2],(0.,0.))
        self.assertAlmostEqual(path.step(pose,23.2)[1],floor)

    def test_alinha_em_p2_com_atrito_e_atraso_de_acionamento(self):
        from collections import deque
        from localizacao_xy import Percurso
        path = Percurso([0., 0.], dict(center=[.2, 0., .4], across=[0., -1., 0.]))
        dt, yaw, rate = .05, math.radians(19.), 0.
        pending = deque([0.] * 8)  # atraso de 0,4 s no atuador
        for tick in range(600):
            v, w, _, _ = path.step([-3., 0., 0., yaw], tick*dt)
            if path.index == 2:
                break
            self.assertEqual(v, 0.)
            self.assertLessEqual(abs(w), .225)
            pending.append(w)
            applied = pending.popleft()
            target = 1.5*applied if abs(applied) >= .06 else 0.
            rate += (target-rate)*dt/.65
            yaw += rate*dt
        self.assertEqual(path.index, 2)
        self.assertLessEqual(abs(math.degrees(yaw)), 10.)
        self.assertAlmostEqual(path.p2_heading_error_deg, -math.degrees(yaw))

    def test_ultima_perna_com_atrito_na_pose_que_parou_a_80_cm(self):
        from collections import deque
        from localizacao_xy import Aproximacao
        # Station axes, translated and rotated from the recorded FAST-LIO pose.
        dt = .2
        for side in (-1, 1):
            for delay, gain, rolling_deadband in [(0,1.,0.), (2,.75,.010), (3,1.25,.018)]:
                with self.subTest(side=side, delay=delay):
                    ctl = Aproximacao([0.,0.], [.20,0.], docking=True)
                    x, y, yaw = -.8004095, side*.0585618, side*math.radians(4.08)
                    pending = deque([(0.,0.)]*delay)
                    speed = turn = 0.
                    for tick in range(300):
                        v,w,dist,done = ctl.step([x,y,0.,yaw], tick*dt)
                        if tick == 0:
                            self.assertGreaterEqual(v,.03)
                            self.assertLess(side*w,0.)
                        if done:
                            break
                        self.assertTrue(0. <= v <= .12)
                        self.assertLessEqual(abs(w),.45)
                        self.assertLess(abs(y),.08)
                        pending.append((v,w))
                        v,w = pending.popleft()
                        speed += .35*((v if v >= .024 else 0.)-speed)
                        dead = rolling_deadband if speed > .008 else .19
                        turn += .35*((gain*w if abs(w)>=dead else 0.)-turn)
                        yaw += dt*turn
                        x += dt*speed*math.cos(yaw)
                        y += dt*speed*math.sin(yaw)
                    self.assertTrue(done)
                    self.assertLessEqual(dist,.05)
                    self.assertLessEqual(abs(math.remainder(math.atan2(-y,-x)-yaw,math.tau)),math.radians(3.))

    def test_recaptura_a_linha_sem_portao_de_erro_lateral(self):
        from localizacao_xy import Aproximacao
        for x,y,yaw in [(-.8,.15,5.), (-.8,.058,24.), (-.09,.04,7.)]:
            ctl = Aproximacao([0.,0.], [.20,0.], docking=True)
            v,w,_,done = ctl.step([x,y,0.,math.radians(yaw)], 0., speed_scale=.5)
            if abs(ctl.steering_error) >= math.radians(20.):
                self.assertEqual(v,0.)
            else:
                self.assertGreater(v,0.)
            self.assertLess(w, 0.)
            self.assertFalse(done)

    def test_rumo_ao_destino_na_pose_da_interrupcao_com_deriva_e_atraso(self):
        from collections import deque
        from localizacao_xy import Percurso
        goal = np.array([5.21839815,-3.35571753])
        p2 = np.array([3.16930308,-1.16455132])
        axis = (goal-p2)/np.linalg.norm(goal-p2)
        left = np.array([-axis[1],axis[0]])
        heading = math.atan2(axis[1],axis[0])
        wall = dict(center=[*(goal+.3*axis),0.], across=[*(-left),0.])
        recorded = np.array([4.86191175,-2.75077960])
        for sign in (-1,1):
            for delay, bias in ((0,0.),(3,.015),(5,.030)):
                with self.subTest(sign=sign, delay=delay):
                    route = Percurso(goal,wall,p2_calibration={i:(math.radians(20.),2.5) for i in (-1,1)})
                    xy = goal + ((recorded-goal)@axis)*axis + sign*((recorded-goal)@left)*left
                    yaw = heading + sign*(-.76614433-heading)
                    queue = deque([(0.,0.)]*delay)
                    speed = turn = 0.
                    for tick in range(300):
                        v,w,d,done = route.step([*xy,0.,yaw],tick*.1)
                        self.assertGreater((goal-xy)@axis,0.)
                        self.assertLessEqual(abs((xy-goal)@left),.155)
                        if done:
                            break
                        self.assertTrue(0. <= v <= .12)
                        self.assertLessEqual(abs(w),.45)
                        queue.append((v,w))
                        vc,wc = queue.popleft()
                        speed += .24*((vc if vc>=.024 else 0.)-speed)
                        measured = wc if abs(wc)>=(.018 if speed>.008 else .30) else 0.
                        turn += .23*(measured + (sign*bias if speed>.008 else 0.)-turn)
                        yaw += .1*turn
                        xy += .1*speed*np.array([math.cos(yaw),math.sin(yaw)])
                    self.assertTrue(done)
                    self.assertLessEqual(d,.05)
                    self.assertLessEqual(abs((xy-goal)@left),.016)
                    self.assertLessEqual(abs(route.steering_error),math.radians(3.))

    def test_pivo_libera_o_avanco_quando_o_destino_esta_a_frente(self):
        from localizacao_xy import Percurso
        route = Percurso([0.,0.],dict(center=[.3,0.,0.],across=[0.,-1.,0.]))
        pose = [-.69,.15,0.,math.radians(70.)]
        for tick in range(6):
            v,w,_,_ = route.step(pose,tick*.1)
        self.assertTrue(route.arrival.rejoining)
        self.assertEqual(v,0.)
        bearing = math.atan2(-pose[1],-pose[0])
        pose[3] = bearing+math.radians(15.)
        v,w,_,done = route.step(pose,.6)
        self.assertTrue(route.arrival.rejoining)
        self.assertEqual(v,0.)
        pose[3] = bearing+math.radians(6.)
        v,w,_,done = route.step(pose,.8)
        self.assertFalse(route.arrival.rejoining or done)
        self.assertGreaterEqual(v,.03)

    def test_pose_real_a_29_cm_com_atrito_no_giro_e_atraso(self):
        from collections import deque
        from localizacao_xy import Percurso
        for side in (-1,1):
            for delay, bias, friction in ((0,0.,.018),(3,.015,.06),(5,.03,.12),
                                           (4,.02,.26),(4,.02,.35)):
                with self.subTest(side=side,delay=delay,friction=friction):
                    path = Percurso([0.,0.],dict(center=[.3,0.,0.],across=[0.,-1.,0.]))
                    x, y, yaw = -.2495, side*.1551, side*math.radians(1.30)
                    queue = deque([(0.,0.)]*delay)
                    speed = rate = 0.
                    stopped = None
                    for tick in range(300):
                        v,w,d,brake = path.step([x,y,0.,yaw],tick*.1)
                        if tick == 0:
                            self.assertEqual(v,0.)
                            self.assertLess(side*w,-.40)
                        if brake and stopped is None:
                            stopped = tick
                            self.assertLessEqual(d,.05)
                        if stopped is not None:
                            self.assertEqual((v,w),(0.,0.))
                        queue.append((v,w))
                        vc,wc = queue.popleft()
                        speed += .24*((vc if vc >= .024 else 0.)-speed)
                        deadband = friction if speed>.008 else max(.30,friction)
                        turn = wc if abs(wc)>=deadband else 0.
                        rate += .23*(turn+(side*bias if speed>.008 else 0.)-rate)
                        yaw += .1*rate
                        x += .1*speed*math.cos(yaw)
                        y += .1*speed*math.sin(yaw)
                        self.assertLessEqual(x,0.)
                        if stopped is not None and tick-stopped >= 20:
                            break
                    self.assertIsNotNone(stopped)
                    self.assertLessEqual(math.hypot(x,y),.05)

    def test_entrada_lenta_com_atrito_e_inercia(self):
        from localizacao_xy import Percurso
        wall = dict(center=[.2, 0., .4], across=[0., -1., 0.])
        for deadband in (0., .012, .016, .020, .025, .030):
            with self.subTest(deadband=deadband):
                path = Percurso([0., 0.], wall)
                x, speed, dt = -1., 0., .05
                for tick in range(1800):
                    v, w, _, done = path.step([x, 0., 0., 0.], tick*dt)
                    self.assertGreaterEqual(v, 0.)
                    self.assertLessEqual(v, .12)
                    self.assertEqual(w, 0.)
                    speed += .2*((v if v >= deadband else 0.) - speed)
                    x += dt*speed
                    self.assertLessEqual(x, 0.)
                    if done:
                        break
                self.assertTrue(done)
                self.assertLessEqual(abs(x), .05)

    def test_sobrescrever_mapa_preserva_referencia_calibrada(self):
        wall = dict(center=[2,0,.4], across=[0,-1,0], up=[0,0,1], width_m=1., height_m=.8)
        original = dict(self.meta, kind='mapa', map_id=0, stable_seconds=10, wall=wall)
        old = ordem_xy.encode(original, self.map)
        new = ordem_xy.encode(dict(original, collection=uuid.uuid4().hex, wall=None), self.map + 1)
        old_hash, new_hash = (hashlib.sha256(data).hexdigest() for data in (old, new))
        with tempfile.TemporaryDirectory() as tmp, patch.object(ordem_xy, 'ROOT', Path(tmp)):
            folder = Path(tmp)/'mapas'
            ordem_xy.store_map(old, old_hash)
            with self.assertRaisesRegex(ValueError, 'parede cadastrada'):
                ordem_xy.store_map(new, new_hash)
            self.assertEqual((folder/'0.xy').read_bytes(), old)
            for _ in range(2):
                response = ordem_xy.store_map(new, new_hash, replace_wall=True)
                self.assertEqual(response, dict(map_id=0, sha256=new_hash, dock=False))
            self.assertEqual((folder/'0.xy').read_bytes(), new)
            self.assertEqual((folder/'anteriores'/f'0-{old_hash}.xy').read_bytes(), old)
            with self.assertRaisesRegex(ValueError, 'mapa 0 na Raspberry está salvo sem a parede'):
                ordem_xy.prepared_reference(dict(original, tag_id=0))
            self.assertEqual(ordem_xy.status()['state'], 'livre')

    def test_grava_recarga_no_pc_e_na_pi_e_preserva_em_ordem_xy(self):
        import json
        import threading
        from envio_xy import Envio
        from servidor import save_map

        with tempfile.TemporaryDirectory() as tmp, patch.object(threading.Thread, 'start'):
            folder = Path(tmp)
            pi = folder/'pi'
            pi.mkdir()
            client = Envio('rover@teste', folder)
            def remote(args, payload):
                if args[0] == 'cadastrar':
                    result = ordem_xy.store_map(payload, args[1], replace_wall=args[2:] == ['--substituir'])
                else:
                    self.assertEqual(args[0], 'receber')
                    result = ordem_xy.receive(payload, args[1])
                return json.dumps(result).encode()
            meta = dict(self.meta, map_id=0, stable_seconds=10)
            with patch.object(ordem_xy, 'ROOT', pi), patch.object(client, 'remote_command', remote):
                for xy, lat in [([1., 2.], -21.), ([2., 3.], -22.)]:
                    charge = dict(xy=xy, source='manual', gps=dict(latitude=lat, longitude=-43., datum='WGS84', source='manual'))
                    saved = dict(meta, charging_point=charge, goal=xy)
                    if lat == -22.:
                        saved['wall'] = dict(center=[3,3,.4], across=[0,-1,0], up=[0,0,1],
                                             width_m=1., height_m=.8)
                    client.deliver(saved, self.map, {}, save_map, archive_only=True)
                    local = json.loads((folder/(saved['map']+'.json')).read_text())['docking']
                    current = (pi/'mapas/0.xy').read_bytes()
                    target, _ = ordem_xy.decode(current)
                    self.assertEqual(local['charging_point'], charge)
                    self.assertEqual(target['charging_point'], charge)
                    self.assertEqual(target['goal'], xy)
                    expected = [[-1.,3.],[1.,3.],xy] if 'wall' in saved else [xy]
                    self.assertEqual(local['approach_points'], expected)
                    self.assertEqual(target['approach_points'], expected)
                self.assertEqual(ordem_xy.status()['state'], 'livre')
                client.deliver(dict(meta), self.map, {}, save_map)
                self.assertEqual((pi/'mapas/0.xy').read_bytes(), current)

    def test_frenagem_sem_girar_apos_cruzar(self):
        from localizacao_xy import Aproximacao
        for final, success in [(1.015,True),(1.021,False),(1.035,False),(1.08,False)]:
            control = Aproximacao([1.,0.], [1.5,0.,0.])
            control.step([0.,0.,0.,0.], 1.)
            self.assertGreater(control.step([.96,0.,0.,0.], 2.)[0],0.)
            for t in (2.1,2.4,2.7,3.0):
                self.assertEqual(control.step([final,0.,0.,0.], t)[:2],(0.,0.))
            if success:
                self.assertTrue(control.step([final,0.,0.,0.],3.2)[-1])
            else:
                with self.assertRaisesRegex(ValueError,'fora da tolerância'):
                    control.step([final,0.,0.,0.],3.2)

    def test_frenagem_trava_no_plano_com_erro_lateral_ou_de_rumo(self):
        from localizacao_xy import Aproximacao
        for x in (-.006, 0., .08):
            for side, yaw in ((-.16, -.8), (.035, .12), (.15, .48)):
                with self.subTest(x=x, side=side, yaw=yaw):
                    ctl = Aproximacao([0.,0.], [.3,0.], docking=True)
                    for i, pose_x in enumerate((x, -.11, .03)):
                        v, w, distance, done = ctl.step([pose_x,side,0.,yaw], i*.2)
                        self.assertEqual((v,w,done), (0.,0.,True))
                        self.assertAlmostEqual(distance,math.hypot(pose_x,side))

    def test_freia_antes_do_plano_incluindo_atraso_e_inercia_apos_hold(self):
        from collections import deque
        from localizacao_xy import Percurso
        dt = .05
        for delay, decel in ((.0,.5),(.35,.30),(.65,.20)):
            for start in (-.90, -.12):
                with self.subTest(delay=delay, decel=decel, start=start):
                    path = Percurso([0.,0.], dict(center=[.3,0.,0.],across=[0.,-1.,0.]))
                    x = start
                    speed = 0.
                    pending = deque([0.]*round(delay/dt))
                    braking_x = None
                    for i in range(1400):
                        v,w,_,done = path.step([x,0.,0.,0.],i*dt)
                        if done and braking_x is None:
                            braking_x = x
                        if braking_x is not None:
                            self.assertEqual((v,w,done), (0.,0.,True))
                        pending.append(v)
                        target = pending.popleft()
                        speed += min(.4*dt,max(-decel*dt,target-speed))
                        x += dt*speed
                        self.assertLessEqual(x,0.)
                        if done and not any(pending) and speed < .00001:
                            break
                    self.assertIsNotNone(braking_x)
                    self.assertGreater(x,-.06)
                    self.assertEqual(speed, 0.)

    def test_avanco_depois_de_p1_com_margem_para_tracao(self):
        from localizacao_xy import Percurso
        wall = dict(center=[.3,0.,0.],across=[0.,-1.,0.])
        speeds = [Percurso([0.,0.],wall).step([x,0.,0.,0.],0.)[0]
                  for x in (-1.01,-1.,-.95,-.8,-.75,-.6,-.4)]
        self.assertEqual(speeds,sorted(speeds,reverse=True))
        self.assertAlmostEqual(speeds[-1],.075)
        self.assertGreater(speeds[0],speeds[-1])

    def test_pose_da_parada_em_p2_agora_libera_segmento(self):
        from localizacao_xy import Percurso
        for degrees in (-10.,-4.17247,4.17247,10.):
            route = Percurso([0.,0.], dict(center=[.2,0.,0.],across=[0.,-1.,0.]))
            pose = [-3.14,-.04,0.,math.radians(degrees)]
            for tick in range(4):
                v,w,_,_ = route.step(pose,tick*.2)
                if tick < 3:
                    self.assertEqual((v,w),(0.,0.))
            self.assertEqual(route.index,2)
            self.assertGreater(v,0.)

    def test_parada_exige_janela_continua_dentro_do_disco(self):
        from localizacao_xy import ParadaXY
        check = ParadaXY()
        def sample(x, y, t):
            return check.observe((x,y), math.hypot(x,y), t)
        for t in (0., .4, .8):
            self.assertFalse(sample(.012,.016,t))  # exatamente 20 mm
        self.assertFalse(sample(.015,.015,1.))     # 21,2 mm no plano
        self.assertFalse(sample(.012,.016,1.2))
        self.assertFalse(sample(.012,.016,1.6))
        self.assertFalse(sample(.012,.016,2.3))    # lacuna de aquisição
        self.assertFalse(sample(.012,.016,2.8))
        self.assertTrue(sample(.012,.016,3.31))

    def test_retoma_avanco_quando_para_antes_e_sai_do_raio(self):
        from localizacao_xy import Aproximacao
        approach = Aproximacao([1.,0.], [1.5,0.])
        approach.step([.9,0.,0.,0.], 0.)
        self.assertEqual(approach.step([.991,0.,0.,0.], .1)[:2], (0.,0.))
        for i in range(1, 12):
            v, w, _, done = approach.step([.972,0.,0.,0.], .1+i*.1)
            self.assertFalse(done)
            self.assertEqual(w, 0.)
        self.assertGreater(v, 0.)

    def test_entrada_recupera_pose_da_interrupcao_com_atraso_e_ruido(self):
        from collections import deque
        from localizacao_xy import Aproximacao
        # Final pose and calibrated inward heading from the interrupted station-0 order.
        goal = np.array([5.149219188, 3.485996586])
        axis = np.array([.9953961614, .0958461362])
        heading = math.atan2(axis[1], axis[0])
        for dt in (.05, .10):
            for delay, tau, gain in [(0.,.15,1.), (.2,.45,1.3), (.4,.65,1.7), (.5,.8,2.)]:
                for noise in (0., .002):
                    with self.subTest(dt=dt, delay=delay, noise=noise):
                        rng = np.random.default_rng(118)
                        pose = np.array([4.884165468, 3.373101979, 0., -.323484341])
                        controller = Aproximacao(goal, goal+.5*axis)
                        queue = deque([(0.,0.)]*round(delay/dt))
                        speed = turn = 0.
                        for k in range(round(60/dt)):
                            measured = pose+rng.uniform(-noise,noise,4)*[1,1,0,3.]
                            v,w,_,done = controller.step(measured,k*dt)
                            if k == 0:
                                self.assertEqual(v, 0.)
                                self.assertGreater(w, 0.)
                            if done:
                                break
                            queue.append((v,w))
                            v,w = queue.popleft()
                            speed += (gain*v-speed)*dt/tau
                            turn += (gain*w-turn)*dt/tau
                            pose[:2] += dt*speed*np.array([math.cos(pose[3]), math.sin(pose[3])])
                            pose[3] += dt*turn
                        self.assertTrue(done)
                        self.assertLessEqual(math.dist(goal, pose[:2]), .020)
                        self.assertLessEqual(abs(math.degrees(heading-pose[3])), 2.)

    def test_rumo_no_destino_e_depois_do_hold(self):
        from localizacao_xy import Aproximacao, ParadaXY
        # Inward heading faces west. At +179/-179 the shortest correction is small.
        ctrl = Aproximacao([0.,0.], [-.5,0.])
        pose = [.007,0.,0.,math.radians(-173)]
        v,w,_,done = ctrl.step(pose, 0.)
        self.assertEqual(v,0.)
        self.assertLess(w,0.)
        self.assertFalse(done)
        for i in range(1,31):
            _,_,_,done = ctrl.step([.007,0.,0.,math.radians(179.5)], i*.05)
        self.assertTrue(done)
        check = ParadaXY()
        for i in range(5):
            self.assertFalse(check.observe([0.,0.], 0., i*.2, math.radians(4.)))
        with self.assertRaisesRegex(ValueError,'rumo'):
            check.observe([0.,0.], 0., 1.01, math.radians(4.))
        with self.assertRaisesRegex(ValueError,'Rumo'):
            Aproximacao([0.,0.], [-.5,0.]).step([0.,0.,0.,0.], 0.)

    def test_aproximacao_com_inercia_e_atraso(self):
        from collections import deque
        from localizacao_xy import Aproximacao
        dt = .05
        for delay, tau, gain in [(0.,.15,1.), (.2,.45,1.5), (.4,.5,1.7), (.5,.8,1.7), (.45,.7,2.)]:
            with self.subTest(delay=delay, tau=tau, gain=gain):
                control = Aproximacao([1.,0.], [1.5,0.,0.])
                queue = deque([(.12,0.)] * (round(delay/dt)+1))
                x, y, yaw, speed, turn = 0., .012, 0., .19, 0.
                for tick in range(1200):
                    v,w,d,done = control.step([x,y,0.,yaw], tick*dt)
                    if done:
                        break
                    queue.append((v,w))
                    target,rate = queue.popleft()
                    speed += (gain*target-speed)*dt/tau
                    turn += (rate-turn)*dt/tau
                    yaw += dt*turn
                    x += dt*speed*math.cos(yaw)
                    y += dt*speed*math.sin(yaw)
                self.assertTrue(done)
                self.assertLessEqual(d,.020)

    def test_chegada_com_zona_morta_na_tracao(self):
        from localizacao_xy import Aproximacao
        for wall in (None, [1.5,0.]):
            for deadband in (.008, .012, .016, .020):
                with self.subTest(wall=wall, deadband=deadband):
                    ctrl = Aproximacao([1.,0.], wall)
                    x = speed = 0.
                    for tick in range(1200):
                        v, _, _, done = ctrl.step([x,0.,0.,0.], tick*.05)
                        speed += .2*((v if v >= deadband else 0.)-speed)
                        x += .05*speed
                        if done:
                            break
                    self.assertTrue(done)
                    self.assertLessEqual(abs(1.-x), .020)

    def test_ruido_lateral_perto_do_destino(self):
        from localizacao_xy import Aproximacao
        control = Aproximacao([1.,0.], [1.5,0.,0.])
        for tick, y in enumerate([.015,-.015,.015,-.015]):
            v,w,_,_ = control.step([.974,y,0.,0.], tick*.1)
            self.assertLess(abs(w),.07)
            self.assertGreater(v,0.)

    def test_estabilidade_por_voxel_com_relogio_do_sensor(self):
        from types import SimpleNamespace as NS
        from servidor import Map
        live = Map(stable_seconds=10.)
        stamp = NS(sec=1,nanosec=0)
        scan = NS(header=NS(frame_id='camera_init',stamp=stamp))
        for t in range(1,13):
            stamp.sec = t
            points = [[1.,2.,.4]]
            if t<5 or t>9:
                points.append([3.,2.,.4])
            with patch('common.ros_cloud.cloud_xyz', return_value=np.array(points)):
                live.add(scan)
            self.assertEqual(len(live.snapshot()),int(t>11))
        live.reset(live.collection)
        self.assertFalse(live.pending or live.cells)

    def test_comando_missao_exige_item_final_tipo_timeout_e_id(self):
        from types import SimpleNamespace as Msg
        from missao_tag import marker
        item = dict(command=42702,frame=2,param1=42.,param2=0.,param3=0.,param4=0.,
                    x_lat=0.,y_long=0.,z_alt=0.)
        plan = Msg(current_seq=1,waypoints=[Msg(**dict(item,command=16)),Msg(**item)])
        self.assertEqual(marker(plan)[0],0)
        plan.current_seq=0
        self.assertIsNone(marker(plan))
        plan.current_seq=1
        for changes in (dict(command=16),dict(param1=0.),dict(param2=10.),dict(param3=-1.),
                        dict(param3=.5),dict(param3=1e7)):
            plan.waypoints[-1] = Msg(**dict(item,**changes))
            self.assertIsNone(marker(plan))

    def test_guided_enable_entrega_com_video_opcional(self):
        from types import SimpleNamespace as Msg
        from missao_tag import marker, matches_handoff
        wp = Msg(command=92, frame=2, param1=1.,param2=0.,param3=0.,param4=0.,
                 x_lat=0.,y_long=0.,z_alt=0.)
        plan = Msg(current_seq=1,waypoints=[Msg(**dict(vars(wp),command=16)),wp])
        key, token = marker(plan)
        self.assertIsNone(key)
        plan.waypoints[0].x_lat = -22.
        plan.waypoints[0].z_alt = 142.
        self.assertEqual(marker(plan)[1], token)
        self.assertTrue(matches_handoff(plan, dict(map_id=7,mission_token=token)))
        self.assertFalse(matches_handoff(plan, dict(map_id=7,mission_token='outra')))
        wp.param1=0.
        self.assertIsNone(marker(plan))
        wp.param1=1.
        plan.current_seq=0
        self.assertIsNone(marker(plan))
        plan.current_seq = 1
        plan.waypoints.append(Msg(**dict(vars(wp), command=2501)))
        self.assertIsNotNone(marker(plan))
        plan.current_seq = 2
        self.assertIsNone(marker(plan))
