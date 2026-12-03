import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from home_xy import HomeDestino, coordinates


class HomeTest(unittest.TestCase):
    def home(self, saved=None):
        node = Mock()
        obj = HomeDestino(node, {'goal':[3., 0.], 'home_gps':saved})
        obj.client.service_is_ready.return_value = True
        obj.client.call_async.return_value.done.return_value = False
        obj.alt = time.monotonic(), SimpleNamespace(data=123.)
        return obj

    def test_sem_referencia_e_amostra_dessincronizada(self):
        obj = self.home()
        pose = [0., 0., 0., 0.]
        self.assertIn('aguardando', obj.step(pose, 100.))
        fix = SimpleNamespace(status=SimpleNamespace(status=0), latitude=-22., longitude=-43.,
                              header=SimpleNamespace(stamp=SimpleNamespace(sec=100,nanosec=0)))
        obj.fix = time.monotonic(), fix
        obj.heading = time.monotonic(), SimpleNamespace(data=90.)
        obj.step(pose, 106.)
        obj.client.call_async.assert_not_called()
        obj.step(pose, 100.)
        req = obj.client.call_async.call_args.args[0]
        self.assertEqual(req.x, -220000000)
        self.assertGreater(req.y, -430000000)
        self.assertEqual((req.command, req.frame, req.z), (179,0,123.))
        obj.step(pose, 101.)
        obj.client.call_async.assert_called_once()

    def test_home_salvo_confirmado_pelo_vehicle(self):
        obj = self.home({'latitude':0., 'longitude':-43.})
        obj.step([1,1,0,0], 100.)
        self.assertEqual(obj.target, (0, -430000000))
        for lon in [-42.,-43.]:
            obj.echo = time.monotonic(), SimpleNamespace(geo=SimpleNamespace(latitude=0., longitude=lon))
            self.assertEqual('confirmado pela Cube' == obj.step([1,1,0,0], 101.), lon == -43.)
        self.assertIsNone(coordinates(0,0))
