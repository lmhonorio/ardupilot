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
            np.testing.assert_allclose(command['goal'], [4,6.5])
            np.testing.assert_allclose(cloud, np.c_[4-self.map[:,1],5+self.map[:,0],1+self.map[:,2]], atol=1e-6)
            self.assertEqual(command['reference_sha256'], digest)
            np.testing.assert_allclose(command['approach_points'], [[4,4.5],[4,5.5],[4,6.5]])

            # A saved charging point follows the same rigid transform as the cloud.
            for gps in [dict(source='unavailable', latitude=None, longitude=None),
                        dict(source='mavros', latitude=-21., longitude=-43.)]:
                charge = dict(xy=[1.5,.2], gps=gps)
                data = ordem_xy.encode(dict(meta, charging_point=charge, goal=charge['xy']), self.map)
                ordem_xy.store_map(data, hashlib.sha256(data).hexdigest(), replace_wall=True)
                target, _ = ordem_xy.prepared_reference(live)
                np.testing.assert_allclose(target['goal'], [4.,6.5])
                self.assertIsNone(target['home_gps']['latitude'])
                for p, length in zip(target['approach_points'], [2,1,0]):
                    self.assertAlmostEqual(math.dist(p, target['goal']), length)
                    if length:
                        self.assertAlmostEqual(p[0], 4)
                        self.assertLess(p[1], target['goal'][1])

    def test_destino_e_controle_no_eixo_em_mapa_antigo(self):
        from localizacao_xy import Percurso, SaidaDock
        center = np.array([5., 3.])
        outward, across = np.array([.8,-.6]), np.array([.6,.8])
        wall = dict(center=[*center, .4], across=[*across,0.])
        for source, depth in [('apriltag', .5), ('manual', .37)]:
            old = (center + .37*outward - .10*across).tolist()
            meta = ordem_xy.station_geometry(dict(charging_point=dict(source=source, xy=old), wall=wall))
            for point, offset in zip(meta['approach_points'], [2.,1.,0.]):
                np.testing.assert_allclose(point, center+(depth+offset)*outward, atol=1e-12)
            entry = Percurso(meta['goal'], wall)
            reverse = SaidaDock(meta['goal'], wall)
            np.testing.assert_allclose(entry.arrival.goal, meta['goal'])
            np.testing.assert_allclose(reverse.charge, meta['goal'])
            np.testing.assert_allclose(reverse.points[-1], center+(depth+3.)*outward)
        np.testing.assert_allclose(Percurso(old, None).arrival.goal, old)

    def test_entrada_a_partir_de_varios_rumos(self):
        from localizacao_xy import Percurso
        for x,y,yaw in [(0.,0.,0.), (-1.6,.7,-1.), (-2.,1.,2.1), (-7.,.4,2.8), (-3.,0.,0.)]:
            with self.subTest(pose=(x,y,yaw)):
                pose = [x,y,0.,yaw]
                path = Percurso([0.,0.], dict(center=[.5,0.,.4], across=[0,-1,0]))
                visited = []
                first = 0 if x < -2. else 1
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
                self.assertEqual([i for i, _ in visited], list(range(first,2)))
                self.assertTrue(all(d<=.12 for _,d in visited))
                self.assertLessEqual(d,.02)
        with self.assertRaisesRegex(ValueError, 'eixo'):
            Percurso([0.,0.], dict(center=[0.,0.,.4], across=[0,-1,0]))


    def test_escolha_de_p2_no_eixo_rotacionado_uma_vez(self):
        from localizacao_xy import Percurso
        wall = dict(center=[8.,3.,0.], across=[.6,.8,0.])
        outward, lateral = np.array([.8,-.6]), np.array([.6,.8])
        goal = np.array(wall['center'][:2]) + .5*outward + .2*lateral
        for offset, expected in [(.10,0), (0.,1), (-.10,1)]:
            path = Percurso(goal, wall)
            p2 = np.array(path.points[0])
            # The lateral displacement keeps the rover outside the waypoint acceptance disk.
            pose = p2 + offset*outward + 2*lateral
            path.step([*pose,0.,math.pi], 1.)
            self.assertEqual(path.index, expected)
            other_side = p2 + (-.2 if expected == 0 else .2)*outward + 2*lateral
            path.step([*other_side,0.,0.], 1.1)
            self.assertEqual(path.index, expected)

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
                    expected = [[0.,3.],[1.,3.],xy] if 'wall' in saved else [xy]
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

    def test_guided_enable_final_seleciona_estacao_pela_camera(self):
        from types import SimpleNamespace as Msg
        from missao_tag import marker, matches_handoff, visible_station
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
        self.assertEqual(visible_station({0:(7.,None,7.),7:(5.,None,9.1)},10.),7)
        self.assertIsNone(visible_station({0:(7.,None,7.)},10.))
        with self.assertRaisesRegex(ValueError,'Várias'):
            visible_station({0:(9.8,None,9.8),7:(9.9,None,9.9)},10.)

    def test_tag_congelada_exige_imobilidade_desde_a_imagem(self):
        from missao_tag import stationary_window
        scans = [(i/10.,None,[0.,0.,0.,0.],[0.,0.,0.,1.]) for i in range(41)]
        self.assertEqual(stationary_window(scans,1.,.5,4.1)[-1][0],4.)
        for invalid in (scans[7:],scans[:9]+scans[18:],
                        scans[:20]+[(2.,None,[.08,0.,0.,0.],scans[20][3])]+scans[21:],
                        scans[:20]+[(2.,None,scans[20][2],[0.,0.,.1,.994987])]+scans[21:]):
            with self.assertRaises(ValueError):
                stationary_window(invalid,1.,.5,4.1)
        with self.assertRaises(ValueError):
            stationary_window(scans,1.,.5,5.)
