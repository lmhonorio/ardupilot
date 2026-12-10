import math
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from filtro_movimento import FiltroColeta, FiltroMovimento
from localizacao_xy import Percurso
from servidor import Map


class FiltroTest(unittest.TestCase):
    def test_coleta_usa_somente_telemetria_contemporanea(self):
        f = FiltroColeta()
        raw = [1., 2., 3., 0.]
        f.record(10.2, 0., 0., 'HOLD')
        self.assertIsNone(f.pose(10., raw, None))
        self.assertEqual(f.pose(10.2, raw, None), raw)
        shifted = [1.05, 2., 3., 0.]
        self.assertAlmostEqual(f.pose(10.4, shifted, None)[0], 1.04)
        self.assertEqual(f.source, 'HOLD')
        self.assertIsNone(f.pose(11., shifted, None))
        f.record(11.1, 0., 0., 'GUIDED')
        self.assertEqual(f.pose(11.1, raw, None), raw)
        self.assertAlmostEqual(f.pose(11.3, shifted, None, 2.)[0], 1.0075)
        self.assertIsNone(f.pose(11.3, shifted, None))
        self.assertIsNone(f.pose(11.4, [4., 2., 3., 0.], None))
        self.assertIn('divergentes', f.message)

    def test_mapa_corrige_nuvem_pose_trilha_e_atitude_da_mesma_varredura(self):
        header = NS(frame_id='camera_init', stamp=NS(sec=1, nanosec=0))
        for sign in (-1, 1):
            original, trial = (Map(inverted=sign<0, keep_tag_scans=True, min_range_xy=.5)
                               for _ in range(2))
            odom = NS(header=header, pose=NS(pose=NS(position=NS(x=3., y=sign*2., z=0.),
                                                     orientation=NS(x=0., y=0., z=0., w=1.))))
            corrected = [3.05, 2.1, 0., math.pi/2]
            xyz = np.float32([[4.,sign*2.,sign*.2], [3.05,sign*2.,0.]])
            with patch('common.ros_cloud.cloud_xyz', return_value=xyz):
                original.odometry(odom)
                original.add(odom, odom)
                trial.add(odom, odom, corrected_pose=corrected)
                trial.odometry(odom, corrected)
            np.testing.assert_allclose(original.snapshot(), [[4.,2.,.2]])
            np.testing.assert_allclose(trial.snapshot(), [[3.05,3.1,.2]])
            self.assertEqual(trial.pose_at(1.), corrected)
            self.assertEqual(trial.trail, [corrected[:3]])
            np.testing.assert_allclose(trial.tag_scans[-1][3], [0.,0.,sign*math.sqrt(.5),math.sqrt(.5)])

    def test_pesos_e_frequencia(self):
        for distance, weight in ((2.99,.85),(3.,.2),(6.,.2)):
            for dt in (.1,.2):
                f = FiltroMovimento((distance,0.))
                f.observe(0., [0.,0.,0.,0.])
                for i in range(round(.2/dt)):
                    pose = f.observe((i+1)*dt, [-.04,0.,.5,0.])
                self.assertAlmostEqual(pose[0], -.04*(1.-weight))
                self.assertEqual(pose[2],.5)

    def test_comandos_no_instante_da_varredura_e_frenagem(self):
        for direction in (1.,-1.):
            f = FiltroMovimento((2.,0.))
            f.observe(0., [0.,0.,0.,0.])
            f.sent(.12,direction*.1,0.)
            f.sent(.32,0.,0.)
            self.assertEqual(f.observe(.1,[0.,0.,0.,0.])[0],0.)
            travel = .1*(.2-f.TAU_V*(1-math.exp(-.2/f.TAU_V)))
            pose = f.observe(.32,[direction*travel,0.,0.,0.])
            self.assertAlmostEqual(pose[0],direction*travel)
            initial_v = f.v
            coast = initial_v * f.TAU_V*(1-math.exp(-.2/f.TAU_V))
            pose = f.observe(.52,[direction*travel+coast,0.,0.,0.])
            self.assertAlmostEqual(pose[0],direction*travel+coast)

    def test_giro_com_atraso_e_cruzamento_de_pi(self):
        f = FiltroMovimento((0.,0.))
        start = math.pi-.005
        f.observe(2.,[0.,0.,0.,start])
        f.sent(2.,0.,.3)
        angle = .3*(.2-f.TAU_W*(1.-math.exp(-.2/f.TAU_W)))
        expected = math.remainder(start+angle,math.tau)
        self.assertAlmostEqual(f.observe(2.2,[0.,0.,0.,expected])[3],expected)
        self.assertGreater(f.w,0.)

    def test_salto_drift_em_repouso_e_lacuna(self):
        f = FiltroMovimento((2.,0.))
        f.observe(0.,[0.,0.,0.,0.])
        with self.assertRaisesRegex(ValueError,'divergentes'):
            f.observe(.2,[9.86,0.,0.,0.])
        self.assertEqual(f.observe(.4,[0.,0.,0.,0.])[0],0.)
        for i in range(1,5):
            f.observe(.4+i*.2,[.019*i,0.,0.,0.])
        with self.assertRaisesRegex(ValueError,'repouso'):
            f.observe(1.4,[.09,0.,0.,0.])
        with self.assertRaisesRegex(ValueError,'contínua'):
            f.observe(3.,[0.,0.,0.,0.])

    def test_comando_sem_renovacao_expira(self):
        f = FiltroMovimento((2.,0.))
        f.observe(0.,[0.,0.,0.,0.])
        f.sent(0.,.1,0.)
        for i in range(1,7):
            f.observe(i*.2,[.01*i,0.,0.,0.])
        self.assertAlmostEqual(f.v,.1*(1-math.exp(-.55/f.TAU_V))*math.exp(-.65/f.TAU_V))

    def test_entrada_com_modelo_diferente_do_veiculo_e_ruido(self):
        for gain in (.70,1.25):
            goal = [0.,0.]
            ctl = Percurso(goal,dict(center=[.3,0.,0.],across=[0.,-1.,0.]))
            f = FiltroMovimento(goal)
            x,y,yaw,speed,rate = -3.3,.03,0.,0.,0.
            weights = []
            for i in range(1500):
                dt = .2
                measured = [x+.002*math.sin(i),y+.002*math.cos(i),0.,yaw]
                pose = f.observe(i*dt,measured)
                v,w,_,done = ctl.step(pose,i*dt,motion_yaw=yaw)
                weights.append(f.model_weight)
                f.sent(i*dt,v,w)
                speed += .3*(gain*v-speed)
                rate += .35*(gain*w-rate)
                yaw += dt*rate
                x += dt*speed*math.cos(yaw)
                y += dt*speed*math.sin(yaw)
                if done and math.hypot(*measured[:2]) <= .05 and abs(yaw)<=math.radians(3):
                    break
            else:
                self.fail('Destino não confirmado pela medição independente')
            self.assertTrue(any(abs(k-.85)<1e-6 for k in weights))
            self.assertTrue(any(abs(k-.20)<1e-6 for k in weights))
            self.assertLessEqual(math.hypot(x,y),.05)
