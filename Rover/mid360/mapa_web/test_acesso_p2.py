import math
import unittest

import numpy as np

from acesso_p2 import AcessoP2, clear_segment, first_axis_contact, ground_plane, obstacle_on_axis, protection_radius
from cobertura import covered_segment
from scipy.spatial import cKDTree
from localizacao_xy import Percurso
from navegacao import CELL


class TestAcessoP2(unittest.TestCase):
    def setUp(self):
        self.wall = dict(center=[.3,0.,.4], across=[0.,-1.,0.], up=[0.,0.,1.], width_m=1.)
        self.entry = Percurso([0.,0.], self.wall)
        x,y = np.mgrid[-55:50,-30:31]*CELL
        self.floor = np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])

        self.coverage = {(x,y) for x in range(-100,100) for y in range(-90,91)}

    def planner(self, pose, fixed=(), returns=()):
        cloud = np.vstack([self.floor,np.asarray(fixed).reshape(-1,3)])
        planner = AcessoP2(cloud,self.entry,self.wall,.4,self.coverage)
        actual = np.vstack([self.floor,np.asarray(returns).reshape(-1,3)])
        planner.observe(1.,actual,pose,[0.,0.,0.])
        return planner

    def test_first_visible_contact_before_mandatory_p1(self):
        lo=np.array([-50,-25])
        allowed=np.ones((70,50),dtype=bool)
        p2,p1=np.array([-3.,0.]),np.array([-1.,0.])
        start=np.array([-1.85,1.20])
        join=first_axis_contact(start,p2,p1,allowed,allowed,lo)
        np.testing.assert_allclose(join,[-1.85,0.])
        self.assertLess(math.dist(start,join),math.dist(start,p2))
        allowed[:,int(.6/CELL)-lo[1]]=False
        self.assertIsNone(first_axis_contact(start,p2,p1,allowed,allowed,lo))
        allowed[:]=True
        join=first_axis_contact(np.array([0.,1.2]),p2,p1,allowed,allowed,lo)
        self.assertLessEqual(join[0],p1[0]-.45+1e-9)

    def test_behind_station_follows_bypass_to_p2(self):
        pose = [3.,0.,.55,math.pi]
        self.entry.select_start(pose)
        self.assertEqual(self.entry.index,0)
        planner = self.planner(pose)
        _,_,d = planner.step(pose)
        self.assertGreater(d,6.)
        self.assertGreater(len(planner.path),1)
        np.testing.assert_allclose(planner.path[-1],self.entry.points[0])
        mask,_,lo = planner.grids(pose)
        self.assertFalse(clear_segment(mask,lo,pose[:2],planner.p2))
        vertices = [pose[:2],*planner.path]
        self.assertTrue(all(clear_segment(mask,lo,a,b) for a,b in zip(vertices,vertices[1:])))

    def test_docking_radius_and_close_live_obstacle(self):
        pose = [-6., 0., .55, 0.]
        planner = AcessoP2(np.vstack((self.floor, [-5.89,0.,.25])), self.entry, self.wall, 0.,self.coverage)
        self.assertEqual(planner.radius, .05)
        self.assertEqual(planner.floor_radius, .20)
        obstacle = [-5.85, 0., .25]
        planner.observe(1., np.vstack((self.floor, obstacle)), pose, [0.,0.,0.])
        self.assertTrue(np.any(np.all(np.isclose(planner.recent[-1][1], obstacle),axis=1)))
        with self.assertRaisesRegex(ValueError, 'Sem folga'):
            planner.step(pose)
        self.assertEqual(AcessoP2(self.floor, self.entry, self.wall, .45,self.coverage).radius, .45)

    def test_dock_wall_clearance_at_goal(self):
        radius = protection_radius(0., docking=True)
        self.assertEqual(radius, .05)
        self.assertEqual(protection_radius(0.), .30)
        self.assertEqual(protection_radius(.40, docking=True), .40)
        p1, goal = [-1., 0.], [0., 0.]
        self.assertIsNone(obstacle_on_axis(cKDTree([[.051, 0.]]), p1, goal, radius))
        for x in (.05, .049):
            self.assertIsNotNone(obstacle_on_axis(cKDTree([[x, 0.]]), p1, goal, radius))

    def test_drive_from_behind_to_p2_without_cutting_through_station(self):
        pose = np.array([2.4, .2, .55, math.pi])
        planner = self.planner(pose)
        self.entry.select_start(pose)
        dt = .4
        for tick in range(400):
            t = 2. + tick*dt
            planner.observe(t, self.floor, pose, [0., 0., 0.])
            v, w, _ = planner.step(pose)
            if math.dist(pose[:2], planner.p2) <= .18:
                break
            # Predict the centre of the chassis as a differential drive.
            mid_yaw = pose[3]+w*dt/2
            pose[:2] += v*dt*np.array([math.cos(mid_yaw), math.sin(mid_yaw)])
            pose[3] += w*dt
            nearest = np.clip(pose[:2], [-1., -.5], [.3, .5])
            self.assertGreater(math.dist(pose[:2], nearest), planner.radius)
        self.assertLessEqual(math.dist(pose[:2], planner.p2), .18)

    def test_unknown_strip_is_impassable_even_with_live_floor_and_walls(self):
        pose = [-7.,0.,.55,0.]
        mapped = {p for p in self.coverage if p[0] != -35}
        planner = AcessoP2(self.floor,self.entry,self.wall,.30,mapped)
        planner.observe(1.,self.floor,pose,[0.,0.,0.])
        with self.assertRaisesRegex(ValueError, 'Sem rota'):
            planner.step(pose)
        self.assertFalse(planner.path)

    def test_registered_floor_certifies_cells_at_p2_but_lidar_obstacle_still_blocks(self):
        pose = np.array([-3.,0.,.55,0.])
        native = lambda a,b,r: covered_segment(self.coverage,a,b,r)
        thin = {xy for xy in self.coverage if xy[1] >= 0}
        saved = np.array([[-6.,2.,.5],[-3.,2.,.5]])
        planner = AcessoP2(saved,self.entry,self.wall,.30,thin,native_floor=native)
        planner.observe(1.,self.floor,pose,[0.,0.,0.])
        allowed,_,lo = planner.grids(pose)
        self.assertTrue(allowed[tuple(np.floor(pose[:2]/CELL).astype(int)-lo)])
        planner.observe(1.2,np.vstack([self.floor,[-2.69,0.,.25]]),pose,[0.,0.,0.])
        with self.assertRaisesRegex(ValueError,'Sem folga'):
            planner.grids(pose)

    def test_legacy_map_has_no_traversable_floor(self):
        pose = [-6.,0.,.55,0.]
        planner = AcessoP2(self.floor,self.entry,self.wall,.30,set())
        planner.observe(1.,self.floor,pose,[0.,0.,0.])
        with self.assertRaisesRegex(ValueError,'desconhecido'):
            planner.step(pose)

    def test_tilt_and_blind_ring_with_mapped_floor(self):
        pose=np.array([-6.,0.,.57,0.])
        ground=self.floor.copy()
        ground[:,2]=.065*(ground[:,0]-pose[0])
        scan=ground[np.linalg.norm(ground[:,:2]-pose[:2],axis=1)>.57]
        np.testing.assert_allclose(ground_plane(scan,pose,.30),[.065,0.,0.],atol=.012)
        planner=AcessoP2(np.array([[-6.,2.,.5],[-3.,2.,.5]]),self.entry,self.wall,0.,self.coverage)
        planner.observe(1.,scan,pose,[0.,0.,0.])
        self.assertGreater(planner.step(pose)[0],0.)
        hit=pose[:2]+[planner.radius+.14,0.]
        for z in (.22,-.22):
            planner.reset()
            planner.observe(2.,np.vstack((scan,[*hit,z])),pose,[0.,0.,0.])
            with self.assertRaisesRegex(ValueError,'Sem folga'):
                planner.step(pose)

    def test_actual_disk_clearance_and_boundary(self):
        cells={(x,y) for x in range(-7,16) for y in range(-7,8)}
        cells.remove((2,3))  # near edge is y=.45
        self.assertTrue(covered_segment(cells,[0.,.14],[1.,.14],.30))
        self.assertFalse(covered_segment(cells,[0.,.15],[1.,.15],.30))
        self.assertFalse(covered_segment(cells,[.4,1.],[.4,-.5],0.))
        tree=cKDTree([[.5,.3],[1.,.25]])
        self.assertAlmostEqual(obstacle_on_axis(tree,[0.,0.],[1.,0.],.30),.5)
        self.assertIsNone(obstacle_on_axis(tree,[0.,-.1],[1.,-.1],.30))

    def test_direct_route_replans_for_new_lidar_obstacle(self):
        pose = [-6.,0.,.55,0.]
        planner = self.planner(pose)
        v,w,_ = planner.step(pose)
        self.assertGreater(v,0.)
        self.assertAlmostEqual(w,0.)
        self.assertEqual(planner.path,[[-3.,0.]])
        planner.observe(1.2,np.vstack((self.floor,[-4.5,0.,.25])),pose,[0.,0.,0.])
        planner.step(pose)
        self.assertGreater(len(planner.path),1)
        planner.observe(1.4,np.vstack((self.floor,[-3.,0.,.3],[-1.,0.,.25])),pose,[0.,0.,0.])
        planner.step(pose)
        self.assertTrue(planner.staging)
        self.assertGreater(math.dist(planner.path[-1], planner.p2), planner.radius)
        staging = planner.path[-1]
        stopped = [*staging, .55, 0.]
        for tick in range(10):
            planner.observe(2.+tick*.2, np.vstack((self.floor, [-3.,0.,.3],[-1.,0.,.25])), stopped, [0.,0.,0.])
            v,w,_ = planner.step(stopped)
            self.assertEqual((v,w), (0.,0.))
            self.assertTrue(planner.waiting)
        for tick in range(9):
            planner.observe(4.+tick*.2, self.floor, stopped, [0.,0.,0.])
        planner.step(stopped)
        self.assertFalse(planner.staging)
        np.testing.assert_allclose(planner.path[-1], planner.p2)

    def test_bypass_occupied_p2_and_rejoin_axis_before_p1(self):
        pose = np.array([-5.5, 0., .55, 0.])
        hit = [-3., 0., .3]
        planner = self.planner(pose, [hit])
        self.entry.select_start(pose)
        dt = .4
        for tick in range(500):
            ts = 2.+tick*dt
            if self.entry.index == 0:
                planner.observe(ts, np.vstack((self.floor,hit)), pose, [0.,0.,0.])
                v,w,_ = planner.step(pose)
                self.assertFalse(planner.staging)
                self.assertIsNotNone(planner.rejoin)
                self.assertAlmostEqual(planner.rejoin[1], 0.)
                self.assertGreater(planner.rejoin[0], planner.p2[0])
                self.assertLess(planner.rejoin[0], planner.p1[0])
                self.entry.alignment_target = planner.rejoin
            if self.entry.index != 0 or (len(planner.path)==1 and
                                          math.dist(pose[:2],self.entry.alignment_target)<=.18):
                v,w,_,done = self.entry.step(pose,ts,motion_yaw=pose[3])
                if done:
                    break
            mid_yaw = pose[3]+w*dt/2
            pose[:2] += v*dt*np.array([math.cos(mid_yaw),math.sin(mid_yaw)])
            pose[3] += w*dt
            self.assertGreater(math.dist(pose[:2], hit[:2]), planner.radius)
        self.assertEqual(self.entry.index,2)
        self.assertLessEqual(math.dist(pose[:2],self.entry.points[-1]), .05)

    def test_saved_blocker_needs_repeated_through_rays(self):
        pose = [-5., 0., .55, 0.]
        obstacle = np.array([-2.97, .04, .28])
        behind = np.array(pose[:3]) + 1.6*(obstacle-pose[:3])
        foreground = np.array(pose[:3]) + .8*(obstacle-pose[:3])
        planner = self.planner(pose, [obstacle, [-1.,0.,.25]])
        planner.step(pose)
        self.assertTrue(planner.staging)
        # Lack of returns and foreground occlusion must both preserve the saved hit.
        for i in range(6):
            cloud = np.vstack((self.floor, foreground, behind))
            planner.observe(1.2+i*.15, cloud, pose, [0.,0.,0.])
        planner.step(pose)
        self.assertTrue(planner.staging)
        for i in range(5):
            planner.observe(2.2+i*.15, np.vstack((self.floor,behind)), pose, [0.,0.,0.])
        # Older foreground returns still held by the rolling obstacle grid expire.
        for i in range(5):
            planner.observe(3.+i*.15, np.vstack((self.floor,behind)), pose, [0.,0.,0.])
        planner.step(pose)
        self.assertFalse(planner.staging)
        planner.observe(3.8, np.vstack((self.floor,obstacle)), pose, [0.,0.,0.])
        planner.step(pose)
        self.assertTrue(planner.staging)

    def test_obstacle_enclosing_goal_and_missing_floor(self):
        pose = [-6.,0.,.55,0.]
        barrier = [[-4.5,y,.25] for y in np.arange(-10,10,.12)]
        planner = self.planner(pose,barrier)
        planner.step(pose)
        self.assertFalse(planner.staging)
        self.assertTrue(any(abs(point[1]) > 10 for point in planner.path))
        # Enclose P2 and all nearby waiting spots.
        ring = [[-3.+2.6*math.cos(t), 2.6*math.sin(t), .25] for t in np.arange(0, 2*math.pi, .04)]
        planner = self.planner([-7.5,0.,.55,0.], ring)
        with self.assertRaisesRegex(ValueError, 'Sem rota'):
            planner.step([-7.5,0.,.55,0.])
        planner.reset()
        planner.observe(2.,np.array(barrier),pose,[0.,0.,0.])
        with self.assertRaisesRegex(ValueError,'Piso'):
            planner.step(pose)

    def test_join_final_only_inside_front_corridor(self):
        for pos,phase in [([-.7,.08],2), ([.32,0.],0), ([-.7,1.2],0), ([-3.1,0.],0)]:
            entry=Percurso([0.,0.],self.wall)
            entry.select_start([*pos,.55,0.])
            self.assertEqual(entry.index,phase)


if __name__ == '__main__':
    unittest.main()
