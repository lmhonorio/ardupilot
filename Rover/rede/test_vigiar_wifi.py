import subprocess
import unittest
from unittest.mock import patch

import vigiar_wifi


class ListaDeRedes(unittest.TestCase):
    def test_preferida_na_ultima_linha_sem_flags(self):
        reply = ("network id / ssid / bssid / flags\n"
                 "0\tGrinADV\tany\t[CURRENT]\n"
                 "1\tRover_docker_1\tany\t\n")
        with patch("vigiar_wifi.subprocess.run", return_value=subprocess.CompletedProcess([], 0, reply)):
            self.assertEqual(vigiar_wifi.redes_configuradas(), {
                "GrinADV": ("0", "[CURRENT]"), "Rover_docker_1": ("1", "")})

    def test_associacao_sem_ipv4_precisa_de_recuperacao(self):
        with patch("vigiar_wifi.run", side_effect=['[{"gateway":"192.168.1.1"}]', '[{"addr_info":[]}]']):
            self.assertFalse(vigiar_wifi.gateway_ok())
