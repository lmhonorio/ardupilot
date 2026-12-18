import math
import unittest

import numpy as np

from cobertura import covered_segment, runs
from ordem_xy import docking_points
from previa_docking import live_layer, saved_route


class TestPrevia(unittest.TestCase):
    def setUp(self):
        wall = dict(center=[.4,0.,.5],across=[0.,-1.,0.],up=[0.,0.,1.],width_m=1.)
        self.station = dict(wall=wall,goal=[0.,0.],approach_points=docking_points([0.,0.],wall))
        self.pose = [-6.,0.,.55,0.]
        self.floor = {(x,y) for x in range(-50,10) for y in range(-18,19)}
        self.cloud = np.array([[0.,2.,.5]])
    def route(self):
        return saved_route(self.cloud,runs(self.floor),self.pose,self.station,.30)

    def test_direct_preserves_floor_and_p1_without_grid_detours(self):
        def direct():
            return saved_route(self.cloud,runs(self.floor),self.pose,self.station,.20,avoidance=False)
        self.cloud=np.array([[-4.5,0.,.4],[-1.1,0.,.4]])
        np.testing.assert_allclose(direct()['via'],[[-3.,0.],[-1.,0.]])
        self.assertEqual(direct()['goal'],[0.,0.])
        self.pose[0]=1.
        self.assertIn('atravessa a estação',direct()['blocked'])
        self.pose[0]=-1.8
        np.testing.assert_allclose(direct()['via'],[[-1.,0.]])
        self.floor={p for p in self.floor if p[0]!=-8}
        self.assertIn('piso desconhecido',direct()['blocked'])

    def test_narrow_band_keeps_survey_margin(self):
        # The unobserved strip starts 15 cm from the axis.
        floor = {p for p in self.floor if p[1] < 1}
        self.assertTrue(covered_segment(floor,self.pose[:2],self.station['goal'],.05))
        route = saved_route(self.cloud,runs(floor),self.pose,self.station,.05,avoidance=False)
        self.assertIn('piso desconhecido',route['blocked'])

    def test_proximity_stop_forward_only(self):
        from acesso_p2 import immediate_contact, protection_radius
        raw=[0.,0.,.55,0.]
        floor=np.array([[x,y,0.] for x in np.arange(-1.,1.,.15) for y in np.arange(-1.,1.,.15)])
        def contact(x,y):
            return immediate_contact(np.vstack([floor,[x,y,.4]]),raw,protection_radius(0.,docking=True))
        self.assertFalse(contact(.049,0.))
        self.assertTrue(contact(.051,0.))
        self.assertTrue(contact(.124,0.))
        self.assertFalse(contact(.126,0.))
        self.assertTrue(contact(.075,.049))
        self.assertFalse(contact(.075,.051))
        self.assertFalse(contact(.25,0.))
        self.assertFalse(contact(-.10,0.))
        self.assertFalse(contact(.30,0.))
        self.assertFalse(contact(0.,.10))
        raw[3]=math.pi/2
        self.assertTrue(contact(0.,.10))

    def test_map_detour_and_final_leg(self):
        self.cloud=np.array([[-4.5,0.,.4]])
        route=self.route()
        self.assertIsNone(route['blocked'])
        self.assertEqual(route['goal'],[0.,0.])
        self.assertGreater(len(route['via']),1)
        vertices=[route['start'],*route['via'],route['goal']]
        for a,b in zip(vertices,vertices[1:]):
            self.assertTrue(covered_segment(self.floor,a,b,.30))
            self.assertGreater(np.min(np.linalg.norm(np.linspace(a,b,100)-[-4.5,0.],axis=1)),.30)

    def test_unknown_strip_cannot_be_crossed(self):
        self.floor={p for p in self.floor if p[0]!=-29}
        route=self.route()
        self.assertIn('Dijkstra',route['blocked'])
        self.assertEqual(route['via'],[])
        self.assertIsNone(route['goal'])

    def test_stop_at_first_gap_or_obstacle_on_axis(self):
        original=self.floor
        for gap in (True,False):
            with self.subTest(gap=gap):
                self.floor={p for p in original if p[0]!=-8} if gap else original
                if not gap:
                    self.cloud=np.array([[-1.1,0.,.4]])
                route=self.route()
                self.assertIn('Eixo interrompido',route['partial'])
                self.assertIsNone(route['goal'])
                self.assertEqual(route['last'],'Limite do trecho livre')
                self.assertLess(route['via'][-1][0],-1.4)
    def test_start_inside_axis_and_transform_to_live(self):
        self.pose=[-1.8,0.,.55,0.]
        route=self.route()
        np.testing.assert_allclose(route['via'][-1],[-1.,0.])
        self.assertEqual(route['last'],'P1 obrigatório')
        live=live_layer(route,self.pose,[10.,20.,0.,math.pi/2])
        np.testing.assert_allclose(live['goal'],[10.,21.8])
        self.pose=[-.8,0.,.55,0.]
        self.assertIn('P1',self.route()['blocked'])
        self.floor=set()
        self.assertIsNotNone(self.route()['blocked'])
