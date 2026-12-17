import subprocess
import unittest
from unittest.mock import patch
from monitor_relogio import supervise


class ClockJumpTest(unittest.TestCase):
    def test_reinicia_apenas_em_descontinuidade(self):
        for jump in (-5188., 5188., .02):
            with self.subTest(jump=jump), patch('monitor_relogio.clock_offset', side_effect=[10.,10.+jump]), \
                    patch('monitor_relogio.subprocess.Popen') as spawn, patch('monitor_relogio.signal.signal'):
                child = spawn.return_value
                child.wait.side_effect = [subprocess.TimeoutExpired('lio',.25), 0]
                status = supervise(['lio'])
                self.assertEqual(status, int(abs(jump)>1.))
                self.assertEqual(child.terminate.called, abs(jump)>1.)
