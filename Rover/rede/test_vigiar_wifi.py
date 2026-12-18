import subprocess
import unittest
from unittest.mock import patch

import vigiar_wifi


class ListaDeRedes(unittest.TestCase):
    def test_preferir_5ghz_somente_com_bom_sinal_no_mesmo_ssid(self):
        scan = ("bssid / frequency / signal level / flags / ssid\n"
                "ap24\t2427\t-35\t[ESS]\tRover\n"
                "ap5\t5200\t-60\t[ESS]\tRover\n"
                "ap5b\t5260\t-56\t[ESS]\tRover\n"
                "outro\t5200\t-32\t[ESS]\tOutra rede\n"
                "fraco\t5745\t-83\t[ESS]\tSomente longe\n")
        self.assertEqual(vigiar_wifi.candidato_5ghz("Rover", scan), "ap5b")
        self.assertIsNone(vigiar_wifi.candidato_5ghz("Somente longe", scan))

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
