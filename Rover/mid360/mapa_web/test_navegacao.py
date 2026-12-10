import math
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace as NS
import numpy as np
from navegacao import CELL, plan_route, route, steer
from servidor import Map, WEB_MAP_DEPTH_BELOW_LIDAR_M, WEB_MAP_MIN_RANGE_XY_M
from controle_web import Navigation, waypoint_gps


class Navegacao(unittest.TestCase):
    def setUp(self):
        x,y=np.mgrid[-20:41,-20:21]*CELL
        self.ground=np.column_stack([x.ravel()+.01,y.ravel()+.01,np.zeros(x.size)])
        self.wall=np.array([[1.51,y*CELL+.01,.3] for y in range(-4,5)])
        self.pose=[0.,0.,.4,0.]

    def test_desvio_e_bloqueio(self):
        points=np.vstack([self.ground,self.wall])
        path=route(points,self.pose,[3.,0.],.3,0.,.8)
        self.assertGreater(max(abs(p[1]) for p in path),.9)
        self.assertTrue(all(np.min(np.linalg.norm(self.wall[:,:2]-p,axis=1))>.3 for p in path))
        with self.assertRaises(ValueError):route(points,self.pose,[1.51,.01],.3,0.,.8)
        with self.assertRaises(ValueError):route(points,self.pose,[12.,0.],.3,0.,.8)

    def test_chegada_e_sentido(self):
        self.assertEqual(steer(self.pose,[],[.1,.1]),(0.,0.,True))
        v,w,done=steer(self.pose,[[0,0],[0,1]],[0,1])
        self.assertEqual(v,0)
        self.assertGreater(w,0)
        self.assertFalse(done)

    def test_ir_ao_ponto_direto_embarcado(self):
        from localizacao_xy import command
        self.assertEqual(command(self.pose, [1., 0.]), (.12, 0., 1.))
        self.assertEqual(command([0., 0., .4, math.pi/2], [1., 0.]), (0., -.45, 1.))
        self.assertEqual(command(self.pose, [.01, 0.]), (0., 0., .01))

    def test_wp_auto_xy_e_rumo_geografico(self):
        from missions.geometry import local_position
        geo = dict(lat=-21.7, lon=-43.3, heading=90.)
        # Map +Y is forward here, and the Cube faces east.
        pose = [5., 8., 100., math.pi/2]
        for goal, expected in [([5., 15.], (0., 7.)), ([2., 8.], (3., 0.))]:
            gps = waypoint_gps(goal, pose, geo)
            np.testing.assert_allclose(local_position(*gps, (geo['lat'], geo['lon'])),
                                       expected, atol=.001)
        with self.assertRaisesRegex(ValueError, '30 m'):
            waypoint_gps([50., 8.], pose, geo)

    def test_auto_usa_pose_da_hora_do_gps_sem_exigir_guided(self):
        live = Map()
        nav = Navigation(live, NS(navegar=False))
        stamp = time.monotonic()
        nav.clock = (stamp, 0., 0.)
        nav.geo_time = live.pose_stamp = live.pose_time = stamp
        live.pose = [1., 0., 0., math.pi/2]
        live.pose_samples.extend([(stamp-.4, self.pose), (stamp, live.pose)])
        nav.geo = dict(reason='', stamp=stamp-.4, lat=-21., lon=-43., heading=0.)
        self.assertFalse(nav.ready)
        self.assertEqual(nav.prepare_auto([3.,0.]), waypoint_gps([3.,0.], self.pose, nav.geo))
        with self.assertRaisesRegex(ValueError, 'Gravando'):
            nav.prepare_auto([4.,0.])
        nav.auto_busy = False
        nav.geo['stamp'] -= 2.
        with self.assertRaisesRegex(ValueError, 'contemporâneas'):
            nav.prepare_auto([4.,0.])
        nav.geo['reason'] = 'Saia de AUTO para editar a missão'
        with self.assertRaisesRegex(ValueError, 'Saia de AUTO'):
            nav.prepare_auto([4.,0.])

    def test_recarga_usa_tag_ou_marcacao_e_gps_contemporaneo(self):
        from missions.geometry import local_position
        live = Map()
        nav = Navigation(live, NS(navegar=False))
        stamp = time.monotonic()
        nav.clock = (stamp, 0., 0.)
        nav.geo_time = live.pose_stamp = live.pose_time = stamp
        live.pose = [3., 0., 0., 0.]
        live.pose_samples.extend([(stamp-.3, self.pose), (stamp, live.pose)])
        nav.geo = dict(mode='AUTO', reason='', lat=-21., lon=-43., heading=90., stamp=stamp-.3)
        live.tag_overlay = dict(id=0, collection=live.collection, destination=[5., 0., .2])
        charge = nav.charging_point(0, live.collection, None, None)
        self.assertEqual((charge['source'], charge['xy']), ('apriltag', [5., 0.]))
        gps = charge['gps']
        np.testing.assert_allclose(local_position(gps['latitude'], gps['longitude'], (-21.,-43.)),
                                   [0.,5.], atol=.001)
        self.assertIn('Saia de AUTO',nav.auto_wait_reason())
        with self.assertRaisesRegex(ValueError, 'desse ID'):
            nav.charging_point(1, live.collection, None, None)
        nav.geo['stamp'] -= 2
        missing = nav.charging_point(0, live.collection, None, None)
        self.assertEqual(missing['xy'], [5., 0.])
        self.assertEqual(missing['gps']['source'], 'unavailable')
        self.assertIsNone(missing['gps']['latitude'])
        self.assertIsNone(missing['gps']['longitude'])
        self.assertIn('contemporâneas', missing['gps']['reason'])
        manual = nav.charging_point(0, live.collection, [0., 0.], [-22., -44.])
        self.assertEqual(manual['xy'], [0., 0.])
        self.assertEqual(manual['gps'], dict(latitude=-22., longitude=-44., datum='WGS84', source='manual'))
        for xy, coords in [([True,0.], None), ([1.,2.],[0.,181.]), ([1.,2.],[float('nan'),0.])]:
            with self.assertRaises(ValueError):
                nav.charging_point(0, live.collection, xy, coords)

    def test_xy_com_origem_vertical_arbitraria(self):
        points = np.vstack([self.ground, self.wall])
        expected = route(points, self.pose, [3., 0.], .3, 0., .8)
        for shift in (-2.7, 0., 14.2):
            pose = [0., 0., self.pose[2]+shift, 0.]
            cloud = points + [0., 0., shift]
            self.assertEqual(route(cloud, pose, [3., 0.], .3), expected)
            with self.assertRaises(ValueError):
                route(cloud, pose, [1.51, .01], .3)
            with self.assertRaises(ValueError):
                route(cloud, pose, [12., 0.], .3)

    def test_parede_isolada_nao_e_piso(self):
        with self.assertRaisesRegex(ValueError, 'Piso plano'):
            route(np.repeat(self.wall, 50, axis=0), self.pose, [1., 0.], .6)

    def test_motivo_do_bloqueio(self):
        for x, direction in [(-.18, 'atrás'), (.18, 'à frente')]:
            cloud = np.vstack([self.ground, [x, 0., .2]])
            with self.assertRaisesRegex(ValueError, f'Início bloqueado.*0.18 m {direction}'):
                route(cloud, self.pose, [2., 0.], .6)
        with self.assertRaisesRegex(ValueError, 'Destino bloqueado por retorno'):
            route(np.vstack([self.ground, self.wall]), self.pose, [1.51, .01], .6)
        with self.assertRaisesRegex(ValueError, 'Destino sem piso observado'):
            route(self.ground, self.pose, [12., 0.], .6)

    def test_trilha(self):
        m=Map()
        p=NS(x=0,y=0,z=0)
        msg=NS(header=NS(frame_id='camera_init',stamp=NS(sec=1,nanosec=0)),
               pose=NS(pose=NS(position=p,orientation=NS(x=0,y=0,z=0,w=1))))
        m.odometry(msg)
        p.x=1
        msg.header.stamp.sec+=1
        m.odometry(msg)
        self.assertEqual(len(m.trail),2)
        msg.header.frame_id='map'
        p.x=99
        m.odometry(msg)
        self.assertEqual(m.pose[0],1)

    def test_mid360_invertido_com_braco_e_curva_esquerda(self):
        m = Map(lidar_origin=(.1, 0., 0.))
        header = NS(frame_id='camera_init', stamp=NS(sec=1, nanosec=0))
        # Left turn relative to the rover is negative yaw in the inverted IMU frame.
        q = NS(x=0., y=0., z=-math.sqrt(.5), w=math.sqrt(.5))
        msg = NS(header=header, pose=NS(pose=NS(position=NS(x=1., y=-2., z=0.), orientation=q)))
        m.odometry(msg)
        np.testing.assert_allclose(m.pose, [1., 2.1, 0., math.pi/2], atol=1e-6)
        with patch('common.ros_cloud.cloud_xyz', return_value=np.array([[1., -2., .4]])):
            m.add(msg)
        np.testing.assert_allclose(m.snapshot(), [[1., 2., -.4]])

    def test_circulo_de_40cm_acompanha_o_lidar_antes_da_estabilidade(self):
        m = Map(inverted=True, lidar_origin=(.25, 0., 0.), min_range_xy=WEB_MAP_MIN_RANGE_XY_M,
                keep_tag_scans=True, stable_seconds=1.)
        header = NS(frame_id='camera_init', stamp=NS(sec=0, nanosec=0))
        pos = NS(x=-.25, y=0., z=0.)  # The LiDAR center starts at (0, 0).
        odom = NS(header=header, pose=NS(pose=NS(position=pos, orientation=NS(x=0,y=0,z=0,w=1))))
        scan = NS(header=header)
        def observe(second, xyz):
            header.stamp.sec = second
            with patch('common.ros_cloud.cloud_xyz', return_value=np.array(xyz, dtype='f4')):
                return m.add(scan, odom)

        self.assertEqual(m.search_radius, .40)
        m.set_exclusion(.40)
        for second in (1, 2, 3):
            observe(second, [[.20, .30, -2.], [.399, 0., 0.], [.40, 0., 0.], [.45, .15, 0.]])
        np.testing.assert_allclose(sorted(m.snapshot().tolist()), [[.40, 0., 0.], [.45, -.15, 0.]])
        self.assertFalse(m.pending)
        self.assertEqual(len(m.tag_scans[-1][1]), 4)

        pos.x += .75
        for second in (4, 5, 6):
            observe(second, [[1., .2, -2.], [.40, 0., 0.], [0., 0., 0.]])
        self.assertFalse(m.pending)
        np.testing.assert_allclose(sorted(m.snapshot().tolist()), [[0., 0., 0.], [.40, 0., 0.], [.45, -.15, 0.]])
        header.stamp.sec += 1
        self.assertIsNone(m.add(scan))

    def test_corte_vertical_por_varredura(self):
        for inverted in (False, True):
            with self.subTest(inverted=inverted):
                m = Map(inverted=inverted, lidar_origin=(0., 0., .05),
                        max_depth_below_lidar=WEB_MAP_DEPTH_BELOW_LIDAR_M)
                sign = m.axis_sign
                header = NS(frame_id='camera_init', stamp=NS(sec=1, nanosec=0))
                pos = NS(x=0., y=0., z=sign * .55 - .05)
                odom = NS(header=header, pose=NS(pose=NS(position=pos,
                          orientation=NS(x=0., y=0., z=0., w=1.))))
                # Low point is farther away and in the same voxel as the boundary point.
                points = np.array([[1.09, 0., sign*.349], [1.01, 0., sign*.35],
                                   [2., 0., sign*.65]], dtype=np.float32)
                scan = NS(header=header)
                with patch('common.ros_cloud.cloud_xyz', return_value=points):
                    m.add(scan)
                    self.assertFalse(m.cells)
                    m.add(scan, odom)
                    np.testing.assert_allclose(m.snapshot(), [[1.01, 0., .35], [2., 0., .65]])
                    header.stamp.sec += 1
                    pos.z += sign
                    points[:, 0] += 5
                    m.add(scan, odom)
                    self.assertEqual((len(m.cells), m.cloud_stamp), (2, 2.))

    def test_nova_coleta(self):
        m = Map()
        primeira = m.collection
        msg = NS(header=NS(frame_id='camera_init', stamp=NS(sec=1, nanosec=0)),
                 pose=NS(pose=NS(position=NS(x=1, y=0, z=0), orientation=NS(x=0, y=0, z=0, w=1))))
        with patch('common.ros_cloud.cloud_xyz', return_value=np.array([[1., 2., 3.]])):
            m.add(msg)
            m.odometry(msg)
            m.full = True
            m.reset(primeira)
            m.add(msg)
            m.odometry(msg)
            self.assertFalse(m.full or m.cells or m.trail)
            self.assertIsNone(m.pose)
            self.assertIsNone(m.updated)
            msg.header.stamp.sec += 1
            m.add(msg)
            m.odometry(msg)
            with self.assertRaises(ValueError):
                m.reset(primeira)
            self.assertEqual((len(m.cells), len(m.trail)), (1, 1))

    def test_reconectar_preserva_ate_primeira_varredura_com_relogio_novo(self):
        m = Map(inverted=False, max_depth_below_lidar=WEB_MAP_DEPTH_BELOW_LIDAR_M)
        msg = NS(header=NS(frame_id='camera_init', stamp=NS(sec=100, nanosec=0)),
                 pose=NS(pose=NS(position=NS(x=1., y=0., z=0.), orientation=NS(x=0,y=0,z=0,w=1))))
        original = m.collection
        with patch('common.ros_cloud.cloud_xyz', return_value=np.array([[1., 0., 0.]])):
            m.odometry(msg)
            m.add(msg, msg)
        msg.header.stamp.sec = 1
        self.assertFalse(m.add(msg, start_collection=original))
        self.assertEqual(m.collection, original)
        np.testing.assert_allclose(m.snapshot(), [[1., 0., 0.]])
        with patch('common.ros_cloud.cloud_xyz', return_value=np.array([[2., 0., 0.]])):
            self.assertTrue(m.add(msg, msg, start_collection=original))
        m.odometry(msg)
        self.assertNotEqual(m.collection, original)
        self.assertEqual((m.cloud_stamp, m.pose_stamp), (1., 1.))
        np.testing.assert_allclose(m.snapshot(), [[2., 0., 0.]])

    def test_captura_da_estrutura_e_obstaculo_externo(self):
        m = Map(inverted=False, max_depth_below_lidar=WEB_MAP_DEPTH_BELOW_LIDAR_M)
        msg = NS(header=NS(frame_id='camera_init', stamp=NS(sec=1, nanosec=0)),
                 pose=NS(pose=NS(position=NS(x=0., y=0., z=.4), orientation=NS(x=0,y=0,z=0,w=1))))
        points = np.vstack([self.ground, [-.32,0.,.24], [.95,0.,.25]])
        def frame():
            msg.header.stamp.sec += 1
            m.odometry(msg)
            with patch('common.ros_cloud.cloud_xyz', return_value=points):
                m.add(msg, msg)
        frame()
        m.begin_capture()
        for _ in range(10):
            frame()
        self.assertAlmostEqual(m.finish_capture(), .32)
        def visible(pt):
            return np.any(np.isclose(m.snapshot(), pt).all(axis=1))
        self.assertFalse(visible([-.32,0.,.24]))
        self.assertTrue(visible([.95,0.,.25]))
        msg.pose.pose.position.x = 1.
        points = np.array([[.95,0.,.25],[.80,0.,.23]])
        frame()
        self.assertTrue(visible([.95,0.,.25]))
        self.assertFalse(visible([.80,0.,.23]))
        m.begin_capture()
        msg.pose.pose.position.x += .08
        frame()
        with self.assertRaisesRegex(ValueError, 'moveu'):
            m.finish_capture()
        self.assertAlmostEqual(m.exclusion, .32)
        with m.lock:
            m.set_exclusion(0.)
        self.assertTrue(visible([.80,0.,.23]))

    def test_piso_sem_estrutura_nao_gera_exclusao(self):
        m = Map()
        m.capture_frames = [(self.ground, np.linalg.norm(self.ground[:,:2], axis=1), self.pose)]*10
        m.capture_origin = self.pose
        with self.assertRaisesRegex(ValueError, 'Nenhum retorno'):
            m.finish_capture()
        self.assertEqual(m.exclusion, 0.)

    def test_raio_sessenta_centimetros(self):
        # This corridor is wide enough for a radius of 30 cm, but not 60 cm.
        x = np.arange(-10,30)*CELL+.01
        walls = np.array([[i,y,.3] for i in x for y in (-.50,.50)])
        points = np.vstack([self.ground, walls])
        self.assertTrue(route(points,self.pose,[3.,0.],.3,0.,.8))
        with self.assertRaises(ValueError):
            route(points,self.pose,[3.,0.],.60,0.,.8)

    def test_partida_reta_com_retorno_traseiro(self):
        for yaw in (0., math.pi/2, math.pi):
            heading = np.array([math.cos(yaw), math.sin(yaw)])
            pose = [.07, .07, .4, yaw]
            origin = np.array(pose[:2])
            goal = origin + 1.8*heading
            rear = [*(origin-.61*heading), .25]
            points = np.vstack([self.ground, rear])
            path, departing = plan_route(points, pose, goal, .6, allow_forward_departure=True)
            self.assertTrue(departing)
            np.testing.assert_allclose((path[1]-origin)/math.dist(origin,path[1]),heading,atol=1e-9)
            self.assertEqual(steer(pose,path,goal,forward_departure=departing), (.12,0.,False))
            with self.assertRaisesRegex(ValueError, 'Início bloqueado'):
                plan_route(points, pose, origin-1.8*heading, .6, allow_forward_departure=True)
            moved = [*(origin+.65*heading), .4, yaw]
            _, departing = plan_route(points, moved, goal, .6, allow_forward_departure=True)
            self.assertFalse(departing)

    def test_partida_protege_frente_lateral_destino_e_desconhecido(self):
        rear = [-.55,0.,.25]
        for other, goal in (([.55,0.,.2],[2.,0.]), ([0.,.5,.2],[2.,0.]),
                            ([2.,0.,.2],[2.,0.]), (rear,[12.,0.]), (rear,[0.,2.])):
            with self.assertRaises(ValueError):
                plan_route(np.vstack([self.ground,rear,other]), self.pose, goal, .6,
                           allow_forward_departure=True)
