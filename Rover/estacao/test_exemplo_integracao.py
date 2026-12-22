"""Testes sem serial, rede ou veículo. Execute em Rover/estacao."""
import json
from pathlib import Path
import unittest

from exemplo_integracao import ciclo, item, pacote


class Integracao(unittest.TestCase):
    def test_planos_qgc(self):
        for nome, criterio in (("tempo", {"segundos": 2}), ("tensao", {"volts": 11.5})):
            origem = Path(__file__).with_name("ciclo_" + nome + ".plan")
            plano = json.loads(origem.read_text(encoding="utf-8"))
            self.assertEqual(ciclo(1, **criterio), plano["mission"]["items"])

    def test_limites(self):
        for acao, minimo, maximo in [(42, -1, 2048), (43, -1, 2048),
                                     (44, 1, 65504), (45, 1, 100)]:
            for v in [minimo, maximo]:
                self.assertEqual(item(1, acao, v)["params"][2], v)
            for v in [minimo - 1, maximo + 1, 1.001, float("nan"), float("inf"), True]:
                with self.assertRaises(ValueError):
                    item(1, acao, v)

    def test_criterio_unico(self):
        for args in ({}, {"volts": 24, "segundos": 50}):
            with self.assertRaises(ValueError):
                ciclo(1, **args)

    def test_mavlink(self):
        from pymavlink.dialects.v20 import ardupilotmega as mav
        codec = mav.MAVLink(None)
        for criterio in ({"volts": 53.27}, {"segundos": 7201}):
            for seq, linha in enumerate(ciclo(10, 0, **criterio), 1):
                msg = codec.decode(bytearray(pacote(181, 1, seq, linha).pack(codec)))
                self.assertEqual((msg.target_system, msg.target_component, msg.seq,
                                  msg.frame, msg.command, msg.current, msg.autocontinue,
                                  msg.mission_type), (181, 1, seq, 2, 42702, 0, 1, 0))
                for i, v in enumerate(linha["params"][:4], 1):
                    self.assertAlmostEqual(getattr(msg, "param%d" % i), v, delta=.001)
                self.assertEqual((msg.x, msg.y, msg.z), (0, 0, 0))

    def test_pacote_invalido(self):
        linha = item(1, 42, 0)
        with self.assertRaises(ValueError):
            pacote(181, 1, 0, linha)
        linha["params"][3] = 0
        with self.assertRaises(ValueError):
            pacote(181, 1, 1, linha)


if __name__ == "__main__":
    unittest.main()
