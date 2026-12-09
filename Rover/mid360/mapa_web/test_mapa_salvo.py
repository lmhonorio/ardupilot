import math
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

from localizacao_xy import transform
from mapa_salvo import SavedViews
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
        scan=transform(self.points,delta)
        raw=[12.,-7.,0.,delta[2]]
        self.feed(1,scan,raw)
        result=self.feed(2,scan,raw)
        self.assertIsNotNone(result['pose'], result['message'])
        np.testing.assert_allclose(result['pose'], [0,0,0,0], atol=.045)

    def test_no_geometry_does_not_draw_pose(self):
        scan=np.zeros((60,3),dtype='f')
        for stamp in (1,2):
            self.assertIsNone(self.feed(stamp,scan,[0,0,0,0])['pose'])
