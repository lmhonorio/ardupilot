import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import perfil_auto as profile


class PerfilAuto(unittest.TestCase):
    def test_ativacao_recuperacao_e_chegada(self):
        with tempfile.TemporaryDirectory() as directory, patch.multiple(profile,
                TARGET=Path(directory)/'alvo', JOURNAL=Path(directory)/'original',
                COMPLETED=Path(directory)/'concluido'):
            node = Mock()
            g = profile.Guard(node)
            g.state_time = time.monotonic()
            g.state = NS(mode='AUTO', armed=True, connected=True)
            target = dict(index=2, lat=-21., lon=-44.)
            profile.save(profile.TARGET, target)
            speed = NS(command=178, param2=.5)
            wp = NS(command=16, x_lat=-21., y_long=-44.)
            g.mission = NS(current_seq=1, waypoints=[None, speed, wp])
            g.rate = Mock(return_value=10.)
            g.set_rate = Mock()
            g.call = Mock()
            g.update()
            g.set_rate.assert_not_called()
            g.mission.current_seq = 2
            g.update()
            g.set_rate.assert_called_once_with(5.)
            self.assertEqual(g.call.call_args.args[1].param2, .5)
            g.update()
            g.set_rate.assert_called_once()
            # Recover with the FCU still using 5. The journal preserves the original 10.
            g.running = None
            g.rate.return_value = 5.
            g.update()
            g.set_rate.assert_called_with(5.)
            g.reached(NS(wp_seq=2))
            g.update()
            g.set_rate.assert_called_with(10.)
            self.assertFalse(profile.JOURNAL.exists())
            after_restart = profile.Guard(node)
            self.assertEqual(after_restart.done, target)
            after_restart.on_state(NS(mode='HOLD', armed=True, connected=True))
            self.assertIsNone(after_restart.done)
