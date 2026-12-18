import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from painel_dock import guard_value


class PanelTest(unittest.TestCase):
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
