import subprocess
import unittest
from unittest.mock import patch
from monitor_relogio import InputGate, supervise


class ClockJumpTest(unittest.TestCase):
    def test_reinicia_apenas_em_descontinuidade(self):
        for jump in (-5188., 5188., 60027.387, .02):
            with self.subTest(jump=jump), patch('monitor_relogio.clock_offset', side_effect=[10.,10.+jump]), \
                    patch('monitor_relogio.subprocess.Popen') as spawn, patch('monitor_relogio.signal.signal'):
                child = spawn.return_value
                child.wait.side_effect = [subprocess.TimeoutExpired('lio',.25), 0]
                status = supervise(['lio'])
                self.assertEqual(status, int(abs(jump)>1.))
                self.assertEqual(child.terminate.called, abs(jump)>1.)

    def test_sensor_precisa_de_cinco_varreduras(self):
        gate = InputGate()
        for i in range(5):
            t = 100. + i * .1
            self.assertEqual(gate.observe(t, t+.09, 1000, t+.1), i == 4)

    def test_descarta_sequencia_invalida(self):
        for bad in [(10.4, None, 100, 10.5), (10.4, 10.5, 0, 10.5),
                    (10.4, 10.5, 100, 48.4), (10.4, 10.49, 100, 9.),
                    (10.4, 9., 100, 10.5), (10.3, 10.5, 100, 10.5),
                    (10.4, 10.39, 100, 10.5), (11., 11.1, 100, 11.1)]:
            with self.subTest(sample=bad):
                gate = InputGate()
                for i in range(4):
                    t = 10. + .1*i
                    gate.observe(t, t+.1, 100, t+.11)
                self.assertFalse(gate.observe(*bad))
                self.assertLessEqual(gate.count, 1)

    def test_salto_durante_partida_exige_nova_sequencia(self):
        gate = InputGate()
        for t in (1., 1.1, 1.2, 1.3):
            gate.observe(t, t+.1, 100, t+.11)
        for i in range(5):
            t = 60028.787 + .1*i
            self.assertEqual(gate.observe(t, t+.1, 100, t+.11), i == 4)
