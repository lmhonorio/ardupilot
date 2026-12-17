import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from destino_apriltag import escolher_tag
from medicao_final_dock import posicao_tag2, gravar_linha, medir_apos_hold


class MedicaoDockTest(unittest.TestCase):
    camera = dict(K=[[900., 0., 544.], [0., 900., 544.], [0., 0., 1.]],
                  D=[-.1, .05, 0., 0., 0.], max_frame_age_s=.5)

    def pixels(self):
        obj = .025*np.array([[-1.,1.,0.],[1.,1.,0.],[1.,-1.,0.],[-1.,-1.,0.]])
        return cv2.projectPoints(obj, np.array([2.91, .12, .05]), np.array([.08,-.03,.24]),
                                 np.array(self.camera['K']),np.array(self.camera['D']))[0].reshape(4,2)

    def test_prioridade_mapa_area_e_tag_isolada(self):
        small = self.pixels()
        found = {0: small, 9: 2*small, 2: 3*small}
        self.assertEqual(escolher_tag(found, {0}), 0)
        self.assertEqual(escolher_tag(found, {7}), 2)
        self.assertEqual(escolher_tag(found, {9, 0}), 9)
        self.assertEqual(escolher_tag(found, {2}), 2)
        self.assertEqual(escolher_tag({2: small}, set()), 2)
        self.assertIsNone(escolher_tag({}, {0}))

    def test_alcance_inclinado_com_distorcao(self):
        np.testing.assert_allclose(posicao_tag2(self.pixels(), self.camera), [.08,-.03,.24], atol=1e-6)
        with self.assertRaises(ValueError):
            posicao_tag2(self.pixels()*.05, self.camera)

    def test_registro_apos_hold(self):
        def stamp(ts):
            return SimpleNamespace(sec=int(ts), nanosec=int(ts%1*1e9))
        pixels = self.pixels()
        def subscribe(kind, topic, cb, qos):
            if topic.endswith('time_reference'):
                cb(SimpleNamespace(header=SimpleNamespace(stamp=stamp(time.time())), time_ref=stamp(1800000000.)))
            else:
                for i in range(3):
                    cb(SimpleNamespace(header=SimpleNamespace(frame_id='docking_camera_optical',stamp=stamp(time.time())),
                                       polygon=SimpleNamespace(points=[SimpleNamespace(x=x,y=y) for x,y in pixels])))
            return topic
        node = SimpleNamespace(create_subscription=subscribe, destroy_subscription=lambda sub: None)
        with TemporaryDirectory() as tmp, patch('medicao_final_dock.load',return_value=dict(camera=self.camera,validated=False)):
            log = Path(tmp)/'logsdedocking.txt'
            for job,hold in [('a',True),('b',False)]:
                row=medir_apos_hold(node,dict(id=job,tag_id=0),lambda:hold,log)
                gravar_linha(log,row)
            good, bad = [json.loads(line) for line in log.read_text().splitlines()]
            self.assertEqual(good['fonte_hora'],'Cube')
            self.assertFalse(good['calibracao_validada'])
            self.assertAlmostEqual(good['distancia_m'],math.hypot(.08,-.03,.24),places=4)
            self.assertEqual([good[k] for k in ('x_m', 'y_m', 'z_m')], [.08, -.03, .24])
            self.assertTrue(all(bad[k] is None for k in ('distancia_m', 'x_m', 'y_m', 'z_m')))
            self.assertIn('HOLD',bad['motivo'])
