import math
from unittest import TestCase
from unittest.mock import Mock
import cv2
import numpy as np
from localizacao_apriltag import landmarks, visual_pose


class TestVisualMap(TestCase):
    def test_pose_do_lidar_com_montagem_deslocada_e_mapa_rotacionado(self):
        yaw = .65
        rot = lambda a: np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]])
        wall = dict(center=[4.,2.,.65], across=rot(yaw)@[0.,-1,0], up=[0,0,1], width_m=1., height_m=1.)
        wall['across'] = wall['across'].tolist()
        meta=dict(map_id=0,wall=wall,goal=(np.array(wall['center'][:2])-.3*rot(yaw)[:2,0]).tolist())
        config=dict(registry=[dict(apriltags=[dict(id=0,size_m=.16)])])
        mapped=landmarks(dict(docking=meta),config)
        ctr,axes,tag=mapped[0]
        body=rot(yaw+.12)
        mount=np.array([[0,0,1],[-1,0,0],[0,-1,0]])
        offset=np.array([.08,-.05,.17])
        position=ctr-axes@[1.45,.12,.22]
        R=(body@mount).T@axes@tag['T_station_tag'][:3,:3]
        t=(body@mount).T@(ctr-position-body@offset)
        detector=Mock(K=np.array([[900.,0,544],[0,900,544],[0,0,1]]),D=np.zeros(5),Tbc=np.eye(4))
        detector.Tbc[:3,:3]=mount
        square=.08*np.array([[-1,1,0],[1,1,0],[1,-1,0],[-1,-1,0]],float)
        px=cv2.projectPoints(square,cv2.Rodrigues(R)[0],t,detector.K,detector.D)[0].reshape(4,2)
        detector.detect.return_value={0:px,2:px*2}
        result=visual_pose(None,detector,mapped,dict(position_from_lidar_m=offset))
        np.testing.assert_allclose(result['pose'],[*position,yaw+.12],atol=1e-5)
        detector.detect.return_value={2:px}
        with self.assertRaisesRegex(ValueError,'sem posição cadastrada'):
            visual_pose(None,detector,mapped,dict(position_from_lidar_m=offset))
