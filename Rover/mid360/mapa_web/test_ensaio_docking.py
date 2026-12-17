import unittest

from ensaio_docking import physical_finish


class TestParadaDoEnsaio(unittest.TestCase):
    def setUp(self):
        self.stop = dict(state='interrompida', tag_id=0, hold_confirmed=True,
                         final_pose_stable=True, terminal_precision_miss=True)

    def test_entrada_imprecisa_confirmada_pode_sair(self):
        stop = dict(self.stop, kind='docking', distance=.082, heading_error_deg=4.1)
        self.assertTrue(physical_finish(stop, 'entrada', 0))
        for change in (dict(tag_id=1), dict(distance=.21), dict(terminal_precision_miss=False),
                       dict(hold_confirmed=False), dict(final_pose_stable=False)):
            self.assertFalse(physical_finish(dict(stop, **change), 'entrada', 0))

    def test_saida_fora_do_alvo_dentro_do_corredor(self):
        stop = dict(self.stop, kind='saida', leg_index=2, heading_error_deg=-2.3,
                    approach_points=[[1.,0.],[3.,0.],[4.,0.]], registered_pose=[4.18,.03,0,0])
        self.assertTrue(physical_finish(stop,'saída',0))
        for change in (dict(leg_index=1), dict(registered_pose=[4.51,0,0,0]),
                       dict(registered_pose=[4.1,.15,0,0]), dict(final_pose_stable=False)):
            self.assertFalse(physical_finish(dict(stop, **change),'saída',0))
