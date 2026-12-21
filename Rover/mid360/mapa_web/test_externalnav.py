import math
import unittest
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from fastlio_externalnav import Alignment, mav_pose


class ExternalNav(unittest.TestCase):
    def setUp(self):
        self.offset = np.array([.36, -.08, .2])
        self.mapper = Alignment(self.offset)
        self.raw_world = Rot.from_euler('xyz', [.1, -.08, 1.2])
        self.body = Rot.from_euler('z', .63)
        self.origin = np.array([4., -1., .2])

    def sample(self, stamp, d=(0.,0.,0.), yaw=0., armed=False, offset_ref=0., recovery=None):
        q = Rot.from_euler('z', yaw) * self.body
        raw = (self.raw_world.apply(np.array(d)+q.apply(self.offset)),
               self.raw_world*q*Rot.from_euler('x', math.pi))
        return self.mapper.advance(stamp, raw, (self.origin+offset_ref, self.body), armed, recovery=recovery)

    def test_recovery_requires_two_seconds_of_same_stationary_owner(self):
        self.align()
        for i in range(20):
            self.assertIsNone(self.sample(5.+i*.2,armed=True,recovery=(i//10,'job')))
        self.assertIsNotNone(self.sample(9.,armed=True,recovery=(1,'job')))
        self.mapper.reset()
        for i in range(30):
            self.assertIsNone(self.sample(10.+i*.2,(.01*i,0.,0.),armed=True,recovery=(2,'job')))
        for i in range(20):
            self.assertIsNone(self.sample(18.+i*.6,armed=True,recovery=(2,'job')))

    def align(self):
        for i in range(13):
            result = self.sample(.1*i)
        self.assertIsNotNone(result)
        return result

    def test_inverted_sensor_displacement_yaw_and_lever(self):
        xyz, q = self.align()
        np.testing.assert_allclose(xyz,self.origin)
        for i in range(1, 11):
            d = np.array([.02*i, -.01*i, .003*i])
            pos, rot = self.sample(1.2+.1*i, d, yaw=.04*i, armed=True, offset_ref=50.)
            np.testing.assert_allclose(pos, self.origin+d)
            self.assertLess((rot*(Rot.from_euler('z', .04*i)*self.body).inv()).magnitude(),1e-8)
        pos, cov = mav_pose(np.array([2.,3.,4.]), Rot.identity(), np.zeros((6,6)))
        np.testing.assert_allclose(pos, [3.,2.,-4.,0.,0.,math.pi/2], atol=1e-9)
        self.assertGreater(min(cov[i] for i in (0,6,11,15,18,20)), 0.)

    def test_armed_cannot_reanchor_after_loss_or_position_jump(self):
        self.align()
        self.assertIsNone(self.sample(1.3,(3.,0.,0.),armed=True))
        self.assertIsNone(self.sample(5.,armed=True))
        self.assertIsNone(self.sample(5.1))
        self.assertIsNone(self.sample(5.1))
        with self.assertRaises(ValueError):
            mav_pose(np.zeros(3),Rot.identity(), np.full(36,np.nan))

    def test_alignment_requires_stationary_lidar(self):
        for i in range(30):
            self.assertIsNone(self.sample(.1*i, (.02*i,0.,0.)))

    def test_velocidade_das_posicoes_em_ned_e_reset(self):
        from fastlio_externalnav import Velocity
        velocity = Velocity()
        for t in [1., 1.1, 1.31, 1.48]:
            v = velocity.observe(t,np.array([.3*t, -.16*t, .01*t]))
        self.assertAlmostEqual(v[0],1.24)
        np.testing.assert_allclose(v[1],[-.16,.3,-.01])
        self.assertIsNone(velocity.observe(4.,np.ones(3)))

    def test_confirmacao_da_cube_precisa_ser_recente(self):
        from unittest.mock import Mock, patch
        from types import SimpleNamespace
        import struct
        from externalnav_dock import DockSource
        node = Mock()
        source = DockSource(node)
        packet = struct.pack('<If10s', 10, 1., b'LIO_DOCK')
        frame = SimpleNamespace(msgid=251,sysid=source.sysid,compid=1,framing_status=1,
                                len=len(packet),payload64=struct.unpack('<QQQ',packet.ljust(24,b'\0')))
        with patch('externalnav_dock.time.monotonic',return_value=20.):
            self.assertFalse(source.ready())
            source.report(frame)
            self.assertTrue(source.ready())
        with patch('externalnav_dock.time.monotonic',return_value=22.):
            self.assertFalse(source.ready())
            frame.compid = 197
            source.report(frame)
            self.assertFalse(source.ready())

    def test_fix_reports_original_scan_in_cube_boot_time(self):
        from unittest.mock import Mock, patch
        from mavros.mavlink import convert_to_bytes
        from externalnav_dock import DockSource
        gate = DockSource(Mock())
        gate.clock_reference = (12., 7300)
        with patch('externalnav_dock.time.time',return_value=101.), \
                patch('externalnav_dock.time.monotonic',return_value=12.5):
            gate.publish_fix(100.8)
            msg = gate.codec.decode(convert_to_bytes(gate.out.publish.call_args.args[0]))
            self.assertEqual((msg.name, msg.value, msg.get_srcComponent()),('DOCK_FIX',1,195))
            self.assertLessEqual(abs(msg.time_boot_ms-7600),1)
            gate.publish_fix(100.)
            gate.clock_reference=None
            gate.publish_fix(100.95)
            self.assertEqual(gate.out.publish.call_count,1)
