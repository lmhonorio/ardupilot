import hashlib
import math
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from localizacao_xy import transform
from mapa_salvo import MapSelection, SavedViews
import ordem_xy as orders
from servidor import Map, save_map


class SavedViewsTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        rng = np.random.default_rng(52)
        walls = []
        for start, end in [((-5,-2),(5,-2)), ((-5,-2),(-5,3)), ((-5,3),(1,3)),
                           ((1,3),(1,5)), ((1,5),(4,5)), ((3,-2),(3,.8))]:
            xy = start + rng.random((3000,1))*(np.array(end)-start)
            walls.append(np.c_[xy,rng.uniform(-.1,1.1,len(xy))])
        self.points = np.vstack(walls).astype('f')
        folder = Path(self.temp.name)
        self.name = save_map(folder,self.points)
        self.live = Map()
        self.views = SavedViews(folder,self.live)

    def feed(self, ts, scan, raw):
        self.live.updated = time.monotonic()
        self.live.latest_scan = ts,scan,raw
        return self.views.locate(self.name)

    def test_pose_trail_stale_and_new_collection(self):
        pos = [0.,0.,0.,.4]
        self.live.trail=[[0,0,0],[1,0,0]]
        self.assertIsNone(self.feed(1,self.points,pos)['pose'])
        self.assertIsNone(self.feed(1,self.points,pos)['pose'])
        result = self.feed(2,self.points,pos)
        np.testing.assert_allclose(result['pose'],pos,atol=.015)
        np.testing.assert_allclose(result['trail'],self.live.trail,atol=.015)
        self.live.trail.clear()
        self.assertEqual(self.views.locate(self.name)['trail'],[])
        self.live.updated -= 10
        self.assertIsNone(self.views.locate(self.name)['pose'])
        self.live.reset(self.live.collection)
        self.assertIsNone(self.feed(1,self.points,pos)['pose'])

    def test_other_origin_and_heading(self):
        delta=[12.,-7.,math.radians(65)]
        wall = dict(center=[1.,2.,.5], across=[0.,-1.,0.], up=[0.,0.,1.], width_m=1., height_m=1.)
        meta = dict(wall=wall, goal=[.5,2.], map_id=0)
        (Path(self.temp.name)/(self.name+'.json')).write_text(json.dumps(dict(docking=meta)))
        scan=transform(self.points,delta)
        raw=[12.,-7.,0.,delta[2]]
        self.feed(1,scan,raw)
        result=self.feed(2,scan,raw)
        self.assertIsNotNone(result['pose'], result['message'])
        np.testing.assert_allclose(result['pose'], [0,0,0,0], atol=.045)
        cells, ref, _ = self.views.prepare_live(self.name,0,self.live.collection)
        original = self.live.collection
        self.live.cells[(0,0,0)] = [0.,0.,0.]
        self.live.use_reference(cells,ref)
        self.assertEqual(original,self.live.collection)
        expected = transform(np.array([[1.,2.,.5],[.7,2.,0.]]),delta)
        np.testing.assert_allclose(self.live.dock_wall(0)['center'],expected[0],atol=.05)
        np.testing.assert_allclose(ref['goal'],expected[1,:2],atol=.05)
        np.testing.assert_allclose(ref['wall']['across'],[math.sin(delta[2]),-math.cos(delta[2]),0],atol=.03)
        from scipy.spatial import cKDTree
        self.assertLess(cKDTree(scan).query(np.array(list(cells.values())))[0].max(),.06)
        self.assertEqual(len(self.live.snapshot()),len(cells)+1)
        self.assertEqual(self.live.snapshot()[0].tolist(),[0.,0.,0.])
        self.live.use_reference({(0,0,0):[.09,0,0]},dict(name='segundo'))
        np.testing.assert_array_equal(self.live.snapshot(),[[0.,0.,0.]])
        self.assertIsNone(self.live.dock_wall(0))
        self.live.reset(original)
        self.assertFalse(self.live.reference or self.live.reference_cells)

    def test_promote_requires_current_confirmed_fix_for_selection(self):
        pos = [0.,0.,0.,0.]
        self.feed(1,self.points,pos)
        with self.assertRaises(ValueError):
            self.views.prepare_live(self.name,0,self.live.collection)
        self.feed(2,self.points,pos)
        with self.assertRaises(ValueError):
            self.views.prepare_live(self.name,1,self.live.collection)
        with self.assertRaisesRegex(ValueError,'coleta mudou'):
            self.views.prepare_live(self.name,0,'old')
        self.live.updated -= 10
        with self.assertRaisesRegex(ValueError,'recentes'):
            self.views.prepare_live(self.name,0,self.live.collection)
        self.assertFalse(self.live.reference or self.live.reference_cells)

    def test_fix_por_tag_exige_tres_varreduras_e_pares_reciprocos(self):
        from mapa_salvo import SavedReference
        rng = np.random.default_rng(9)
        reference = SavedReference(self.points, {}, self.live)
        pos = [0., 0., 0., 0.]
        # Many returns lie outside the archived map. Only part of the field
        # of view contains known walls; a camera hint is available at rest.
        unknown = rng.uniform([7,-5,0], [12,5,1], (1250,3))
        for ts in (1,2,3):
            sample = np.vstack((self.points[rng.choice(len(self.points),500,replace=False)],unknown))
            if ts == 1:
                with self.assertRaisesRegex(ValueError, 'Cobertura insuficiente'):
                    reference.match(sample,pos)
                reference.visual_prior = True
            fix = reference.locate((ts,sample,pos),'test',[])
            self.assertEqual(fix['pose'] is not None,ts==3,fix['message'])
            repeat = reference.locate((ts,sample,pos),'test',[])
            self.assertEqual(fix,repeat)
        self.assertEqual(fix['source'],'apriltag_lidar')
        np.testing.assert_allclose(fix['pose'],pos,atol=.015)
        lost = reference.locate((4,unknown,pos),'test',[])
        self.assertIsNone(lost['pose'])
        self.assertFalse(reference.visual_prior)

    def test_semente_embarcada_exige_repouso_e_preserva_o_referencial(self):
        from mapa_salvo import SavedReference
        ref = SavedReference(self.points, {}, self.live)
        raw = [8., -4., .2, .7]
        target = [0., 0., 0., 0.]
        times = [1., 1.25, 1.5, 1.75, 2.]
        history = [(t,raw) for t in times]
        self.assertFalse(ref.suggest_camera_pose(2., raw, history[:1]+history[-1:], target))
        self.assertFalse(ref.suggest_camera_pose(2., raw, [(1.,[7.,-4.,.2,.7])]+history[1:], target))
        self.assertTrue(ref.suggest_camera_pose(2., raw, history, target))
        scan = transform(self.points, [raw[0],raw[1],raw[3]])
        scan[:,2] += raw[2]
        for stamp in (2.,2.2,2.4):
            fix = ref.locate((stamp,scan,raw),'teste',[])
            self.assertEqual(fix['pose'] is not None, stamp==2.4)
        np.testing.assert_allclose(fix['pose'], target, atol=.025)
        self.assertEqual(fix['source'], 'apriltag_lidar')
        origin,inverse = ref.inverse_frame()
        from localizacao_xy import Localizacao
        follower = Localizacao((self.points-origin) @ inverse)
        measured,_ = follower.track(scan,raw,.4,tag_registered=True)
        np.testing.assert_allclose(measured,raw,atol=.025)

    def test_distinguishes_repeated_walls_by_unmatched_returns(self):
        from mapa_salvo import SavedReference
        shift = np.array([15., 0., 0.])
        # The repeated bay fits many points almost exactly but lacks two walls.
        partial = self.points[self.points[:,0] < 2.]
        ref = SavedReference(np.vstack((partial,self.points+shift)),{},self.live)
        pos = [0.,0.,0.,0.]
        with patch.object(ref, 'seeds', return_value=[np.zeros(3),shift]):
            first = ref.locate((1.,self.points,pos),'new',[])
            self.assertIsNone(first['pose'])
            # An ambiguous second view must not confirm the first.
            tied = ref.locate((1.2,partial,pos),'new',[])
            self.assertIsNone(tied['pose'], tied)
            self.assertIn('ambígua',tied['message'])
            ref.last_search = -math.inf
            self.assertIsNone(ref.locate((2.,self.points,pos),'new',[])['pose'])
            fix = ref.locate((2.2,self.points[::2],pos),'new',[])
            np.testing.assert_allclose(fix['pose'],[15.,0.,0.,0.],atol=.03)

    def test_identical_bays_do_not_publish_a_pose(self):
        from mapa_salvo import SavedReference
        shift = np.array([15.,0.,0.])
        ref = SavedReference(np.vstack((self.points,self.points+shift)),{},self.live)
        with patch.object(ref, 'seeds', return_value=[np.zeros(3),shift]):
            for ts in (1.,1.2,1.4):
                result = ref.locate((ts,self.points,[0.,0.,0.,0.]),'new',[])
                self.assertIsNone(result['pose'])
                self.assertIn('ambígua',result['message'])

    def test_no_geometry_does_not_draw_pose(self):
        scan=np.zeros((60,3),dtype='f')
        for stamp in (1,2):
            self.assertIsNone(self.feed(stamp,scan,[0,0,0,0])['pose'])

    def test_selection_replaces_only_the_station_registry(self):
        folder = Path(self.temp.name)
        remote = folder/'pi'
        remote.mkdir()
        wall = dict(center=[2,0,.4], across=[0,-1,0], up=[0,0,1], width_m=1., height_m=.8)
        meta = dict(version=1, frame='camera_init', collection='a'*32, id='b'*32,
                    origin=[0,0,0], goal=[1,0], pose=[0,0,0,0], sign=-1, yaw=0,
                    stamp=time.time(), exclusion=0, stable_seconds=10, map_id=0, wall=wall)
        (folder/(self.name+'.json')).write_text(json.dumps(dict(docking=meta)))
        def send(args, data):
            self.assertEqual(args[0], 'selecionar-mapa')
            return json.dumps(orders.store_map(data, args[1], replace_wall=True, select=True))
        client = Mock()
        client.remote_command.side_effect = send
        with patch.object(orders,'ROOT',remote):
            selection = MapSelection(folder, client)
            try:
                selection.select(self.name)
                deadline = time.monotonic()+3
                while 'confirmado' not in selection.view()['message'] and time.monotonic()<deadline:
                    time.sleep(.01)
                self.assertIn('confirmado', selection.view()['message'])
                saved,cloud = orders.decode((remote/'mapas/0.xy').read_bytes())
                self.assertEqual(saved['map'], self.name)
                np.testing.assert_array_equal(cloud, self.points)
                self.assertEqual(orders.status()['state'], 'livre')
                self.assertEqual((remote/'referencia-dock-0').read_text(), 'mapa')
                orders.record('executando', id='z')
                with self.assertRaisesRegex(ValueError, 'manobra'):
                    send(*client.remote_command.call_args.args)
                selection.select('')
                self.assertEqual(selection.view()['name'], '')
            finally:
                selection.close()
                selection.worker.join(3)

    def test_nearest_uses_registered_pose_and_tag_with_distinct_map_id(self):
        from missao_tag import nearest_order, submit_nearest
        wall = dict(center=[1.3,0,.5], across=[0,-1,0], up=[0,0,1], width_m=1., height_m=1.)
        stations = {'71':dict(wall=wall, goal=[1.,0.]),
                    '8':dict(goal=[-3.,1.], charging_point=dict(xy=[-3.,1.]))}
        meta = dict(version=1, id='a'*32, collection='b'*32, frame='camera_init', kind='mapa',
                    pose=[0.,0.,0.,0.], yaw=0., origin=[0.,0.,0.], sign=1, exclusion=0.,
                    stamp=time.time(), map_id=23, stable_seconds=10., goal=[1,0], stations=stations)
        delta=[12., -7., math.radians(65.)]
        scan=transform(self.points,delta)
        class Sensor:
            @property
            def latest(self):
                return time.time(), scan, None
        root=Path(self.temp.name)
        with patch.object(orders,'ROOT',root), patch('common.ros_cloud.cloud_xyz',side_effect=lambda x:x):
            payload=orders.encode(meta,self.points)
            orders.store_map(payload, hashlib.sha256(payload).hexdigest(), replace_wall=True)
            for pose, tag in [([0.,0.],71), ([-2.6,1.],8)]:
                raw=transform(np.array([[*pose,0.]]),delta)[0].tolist()+[delta[2]]
                with patch.object(Map,'lidar_pose',return_value=raw):
                    candidate, pts=nearest_order(Sensor(),lambda:True)
                self.assertEqual((candidate['map_id'],candidate['tag_id']),(23,tag))
                goal=stations[str(tag)]['goal']
                np.testing.assert_allclose(candidate['goal'],transform(np.array([[*goal,0.]]),delta)[0,:2],atol=.06)
                self.assertEqual(len(candidate['approach_points']),3 if tag==71 else 1)
                self.assertEqual(orders.status()['state'],'livre')
            changed = orders.encode(dict(meta,id='c'*32),self.points)
            orders.store_map(changed,hashlib.sha256(changed).hexdigest(),select=True)
            with self.assertRaisesRegex(ValueError, 'mudou'):
                submit_nearest(candidate,pts)
