import math
import cv2
import unittest
import numpy as np
from docking_apriltag.destino import ajuste_final, conferir_modo, dentro_da_tolerancia, objetivo, conferir_folga, plano_da_tag


class Destino(unittest.TestCase):
    def test_distancia_lidar_com_camera_deslocada(self):
        for camera_x in (.05,.12):
            T=np.array([[0.,0.,1.,camera_x],[-1.,0.,0.,.02],[0.,-1.,0.,.03],[0.,0.,0.,1.]])
            K=np.array([[700.,0,500],[0,700,500],[0,0,1]])
            camera=dict(T_base_camera=T,K=K,D=np.zeros(5))
            wall=.20
            corners=np.array([[wall,.08,.08],[wall,-.08,.08],[wall,-.08,-.08],[wall,.08,-.08]])
            optical=(corners-T[:3,3])@T[:3,:3]
            pixels=cv2.projectPoints(optical,np.zeros(3),np.zeros(3),K,None)[0]
            y,z=np.meshgrid(np.linspace(-.075,.075,12),np.linspace(-.075,.075,12))
            xyz=np.column_stack([np.full(y.size,wall),y.ravel(),z.ravel()])
            center,normal=plano_da_tag(xyz*[1.,-1.,-1.],pixels,camera,np.zeros(3))
            goal,_,gap,lateral,yaw=objetivo(center,normal,np.array([3.,5.,0.,math.pi/2]))
            self.assertAlmostEqual(gap,wall)
            np.testing.assert_allclose(goal,[3,5],atol=1e-7)
            self.assertTrue(dentro_da_tolerancia(gap,lateral,yaw))
            with self.assertRaises(ValueError):
                plano_da_tag(xyz[:3],pixels,camera,np.zeros(3))

    def test_obstaculo_no_alvo_e_vao_real(self):
        for width in (.50,2.):
            with self.assertRaisesRegex(ValueError,'inviável'):conferir_folga(width,.60)
        conferir_folga(.50,.10)

    def test_autoridade(self):
        for mode in ['MANUAL','AUTO','GUIDED','HOLD']:
            conferir_modo(mode,True,'preparo')
            conferir_modo(mode,True,'transicao',mode)
            for fase in ['preparo','transicao','controle']:
                with self.assertRaisesRegex(ValueError,'desarmado'):conferir_modo(mode,False,fase,mode)
        conferir_modo('GUIDED',True,'controle')
        with self.assertRaises(ValueError):conferir_modo('MANUAL',True,'controle')
        with self.assertRaises(ValueError):conferir_modo('HOLD',True,'transicao','MANUAL')

    def test_parada_e_excesso(self):
        self.assertTrue(dentro_da_tolerancia(.21,.01,.01))
        self.assertFalse(dentro_da_tolerancia(.24,0,0))
        v,w=ajuste_final(.30,.005,.01)
        self.assertGreater(v,0.)
        with self.assertRaises(ValueError):ajuste_final(.16,0.,0.)
        with self.assertRaises(ValueError):ajuste_final(.2,.06,0.)
