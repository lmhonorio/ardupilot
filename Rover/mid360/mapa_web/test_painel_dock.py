import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from painel_dock import LioPanel, guard_value


class PanelTest(unittest.TestCase):
    @patch('painel_dock.time.time')
    @patch('painel_dock.time.monotonic')
    def test_lio_rate_age_timeout_and_reset(self, clock, wall):
        panel = LioPanel()
        msg = SimpleNamespace(child_frame_id='body', header=SimpleNamespace(frame_id='camera_init'))
        self.assertEqual(panel.value(), -1)
        for i in range(11):
            clock.return_value = i/5.
            msg.header.stamp = SimpleNamespace(sec=100+i//5, nanosec=(i%5)*200000000)
            panel.observe(msg)
            panel.observe(msg)
        wall.return_value = 102.132
        self.assertEqual(panel.value(), (50 << 16) | 132)
        wall.return_value = 101.
        self.assertEqual(panel.value(), -2)
        clock.return_value = 4.
        panel.observe(msg)
        self.assertEqual(panel.value(), -1)
        msg.header.stamp.sec = 90
        wall.return_value = 90.04
        panel.observe(msg)
        self.assertEqual(panel.value(), 40)
        msg.child_frame_id = 'other'
        clock.return_value = 6.
        msg.header.stamp.sec = 92
        panel.observe(msg)
        self.assertEqual(panel.value(), -1)

    @patch('painel_dock.avoidance_enabled', return_value=False)
    def test_guard(self, _):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            status = root / 'status.json'
            job = 'a' * 32
            header = json.dumps(dict(id=job, exclusion=.08)).encode()
            (root / (job+'.xy')).write_bytes(header + b'\n\xff')
            current = dict(id=job, kind='docking', state='executando',
                           obstacle_avoidance=False, proximity_stop_enabled=True)
            def read(age=0):
                status.write_text(json.dumps(current))
                return guard_value(root, status.stat().st_mtime + age)
            self.assertEqual(read(), 8)
            current.update(proximity_stop_enabled=False)
            self.assertEqual(read(), 0x20008)
            current.update(obstacle_avoidance=True)
            self.assertEqual(read(), 0x10008)
            self.assertIsNone(read(3))
            current.update(state='interrompida')
            self.assertEqual(read(), 5)
            current.update(kind='saida', state='executando')
            self.assertEqual(read(), 5)
