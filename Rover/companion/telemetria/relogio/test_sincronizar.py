import json
import unittest
from unittest.mock import patch

import sincronizar as clock


class RelogioTest(unittest.TestCase):
    def test_consistencia_utc(self):
        s = clock.SECOND
        self.assertTrue(clock.stable([(10*s, s), (11*s, 2*s), (12*s, 3*s)]))
        self.assertFalse(clock.stable([(10*s, s), (10*s, 2*s), (11*s, 3*s)]))
        self.assertFalse(clock.stable([(10*s, s), (20*s, 2*s), (21*s, 3*s)]))
        self.assertFalse(clock.reference_ok(0))
        fast = clock.deque(maxlen=3)
        for index in range(5):
            clock.add_sample(fast, 10*s + index*s//4, index*s//4)
        self.assertTrue(clock.stable(fast))

    def test_verificar_e_ajustar(self):
        s = clock.SECOND
        utc = 1800000000 * s
        packet = json.dumps([utc, 100*s]).encode()
        with patch.object(clock.subprocess,'check_output',return_value=packet), \
                patch.object(clock.time,'monotonic_ns',return_value=101*s), \
                patch.object(clock.time,'time_ns',side_effect=[utc-10*s, utc-10*s, utc+s]), \
                patch.object(clock.time,'clock_settime_ns') as write:
            clock.sync_host(True)
            write.assert_not_called()
            clock.sync_host(False)
            write.assert_called_once_with(clock.time.CLOCK_REALTIME, utc+s)

    def test_rejeita_amostra_expirada(self):
        s = clock.SECOND
        packet=json.dumps([1800000000*s, 100*s]).encode()
        with patch.object(clock.subprocess,'check_output',return_value=packet), \
                patch.object(clock.time,'monotonic_ns',return_value=103*s), \
                patch.object(clock.time,'clock_settime_ns') as write:
            with self.assertRaisesRegex(ValueError,'expirada'):
                clock.sync_host(False)
            write.assert_not_called()
