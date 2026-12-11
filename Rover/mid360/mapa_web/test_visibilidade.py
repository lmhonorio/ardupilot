"""Regressões da remoção de objetos móveis no mapa acumulado."""
from types import SimpleNamespace as NS
from unittest import TestCase, mock

import numpy as np

from servidor import Map
from visibilidade import FREE_SCANS, FREE_WINDOW_S


class Visibilidade(TestCase):
    def setUp(self):
        self.live = Map(inverted=False, min_range_xy=.4, free_scans=FREE_SCANS)
        self.second = 0
        self.old = np.array([2.05, .05, .05])
        self.wall = self.old * 2.03
        self.key = tuple(np.floor(self.old/.1).astype(int))

    def scan(self, points, *, stamp=None, origin=(0.,0.,0.), corrected=None, skew=0):
        self.second += 1
        t = self.second if stamp is None else stamp
        def header(sec):
            return NS(frame_id='camera_init',stamp=NS(sec=sec,nanosec=0))
        position = NS(x=origin[0], y=origin[1], z=origin[2])
        odom = NS(header=header(t+skew), pose=NS(pose=NS(position=position,
                      orientation=NS(x=0.,y=0.,z=0.,w=1.))))
        xyz = np.asarray(points,dtype=np.float32).reshape(-1,3)
        with mock.patch('common.ros_cloud.cloud_xyz',return_value=xyz):
            return self.live.add(NS(header=header(t)),odom,corrected_pose=corrected)

    def test_objeto_retirado_e_reingresso_passam_pelos_dois_filtros(self):
        self.live.stable_seconds = 10.
        for _ in range(12):
            self.scan([self.old])
        for _ in range(FREE_SCANS-1):
            self.scan([self.wall])
            self.assertIn(self.key,self.live.cells)
        self.scan([self.wall])
        self.assertNotIn(self.key,self.live.cells)
        self.assertNotIn(self.key,self.live.pending)
        self.assertEqual(self.live.removed_voxels,1)
        for _ in range(11):
            self.scan([self.old])
            self.assertNotIn(self.key,self.live.cells)
        self.scan([self.old])
        self.assertIn(self.key,self.live.cells)

    def test_obstrucao_preserva_parede_e_apaga_so_objeto_que_saiu(self):
        wall_key = tuple(np.floor(self.wall/.1).astype(int))
        self.scan([self.wall])
        for _ in range(15):
            self.scan([self.old])
        self.assertIn(wall_key,self.live.cells)
        for _ in range(FREE_SCANS):
            self.scan([self.wall])
        self.assertIn(wall_key,self.live.cells)
        self.assertNotIn(self.key,self.live.cells)

    def test_sem_visada_retorno_proximo_ou_perda_interrompem_sequencia(self):
        for why in ('hit','oculto','silhueta','sem eco','fora do alcance',
                    'mesmo voxel','sem sincronismo','lacuna'):
            with self.subTest(why=why):
                self.setUp()
                self.scan([self.old])
                for _ in range(FREE_SCANS-1):
                    self.scan([self.wall])
                self.assertEqual(len(self.live.free_observations[self.key]),FREE_SCANS-1)
                if why=='lacuna':
                    self.second += 4
                    self.scan([self.wall])
                    self.assertEqual(len(self.live.free_observations[self.key]),1)
                    continue
                lost = {'hit':[self.old], 'oculto':[self.old*.15,self.wall],
                        'silhueta':[self.old*.65+[0.,.017,0.],self.wall],
                        'sem eco':[],'fora do alcance':[self.old*1.045],
                        'mesmo voxel':[[2.099,.099,.099],self.wall],
                        'sem sincronismo':[self.wall]}[why]
                self.scan(lost,skew=1 if why=='sem sincronismo' else 0)
                self.assertNotIn(self.key,self.live.free_observations)
                self.scan([self.wall])
                self.assertIn(self.key,self.live.cells)

    def test_quatro_grupos_revisitados_em_varreduras_diferentes(self):
        # Three behind/left and one ahead. The fixed walls stay occluded until they leave.
        groups = np.array([[-2.05,.45,.25],[-2.05,1.45,.25],[-1.05,2.45,.25],
                           [2.05,.05,.25]])
        groups = np.vstack([groups,groups+[0.,0.,.20]])
        walls = groups * 2.
        def keys(pts):
            return {tuple(k) for k in np.floor(pts.astype(np.float32)/.1).astype(int)}
        self.scan(walls)
        for _ in range(12):
            self.scan(groups)
        self.assertTrue(keys(walls)|keys(groups) <= self.live.cells.keys())
        for _ in range(FREE_SCANS):
            for i in range(4):
                self.scan(walls[[i,i+4]])
        self.assertTrue(keys(walls) <= self.live.cells.keys())
        self.assertFalse(keys(groups) & self.live.cells.keys())

    def test_evidencia_expira_se_as_revisitas_estiverem_muito_espacadas(self):
        self.scan([self.old])
        for _ in range(FREE_SCANS-1):
            self.scan([self.wall])
        for _ in range(int(FREE_WINDOW_S)+1):
            self.scan([-self.wall])
        self.scan([self.wall])
        self.assertEqual(len(self.live.free_observations[self.key]),1)
        self.assertIn(self.key,self.live.cells)

    def test_janela_deslizante_descarta_so_os_votos_vencidos(self):
        self.scan([self.old])
        for second in range(2, int(FREE_WINDOW_S)+4):
            self.scan([self.wall] if second in (2,3,15,22) else [-self.wall])
        self.scan([self.wall])
        self.assertEqual(len(self.live.free_observations[self.key]),3)
        self.assertIn(self.key,self.live.cells)

    def test_feixe_que_passa_ao_lado_nao_apaga(self):
        for point, background in (([12.,.02,.02], [24.,.20,.04]),
                                  ([2.01,.099,.05], [4.02,.21,.10])):
            self.scan([point])
            key = tuple(np.floor(np.asarray(point,np.float32)/.1).astype(int))
            for _ in range(FREE_SCANS):
                self.scan([background])
            self.assertIn(key,self.live.cells)

    def test_echo_vizinho_protege_mesmo_com_raio_atras_em_outro_bin(self):
        self.scan([self.old])
        # A partial occluder returns in the neighbouring angular bin.
        for _ in range(FREE_SCANS+2):
            self.scan([self.old*.68+[0.,.019,0.],self.wall])
        self.assertIn(self.key,self.live.cells)
        self.assertFalse(self.live.free_observations.get(self.key))

    def test_referencia_ao_vivo_e_sensores_em_movimento(self):
        saved = {self.key:self.old.copy()}
        self.live.use_reference(saved,{})
        # Beam aligned only after applying the filtered pose and the new sensor origin.
        origin = np.array([1.,1.,.1])
        remote = origin + 2*(self.old-origin)
        translation = np.array([.5,-.5,0.])
        for _ in range(FREE_SCANS):
            self.scan([remote-translation],origin=origin-translation,corrected=[*origin,0.])
        self.assertNotIn(self.key,self.live.reference_cells)
        self.assertIn(self.key,saved)

    def test_repeticao_de_stamp_nao_conta_e_reset_limpa_o_historico(self):
        self.scan([self.old])
        self.scan([self.wall],stamp=2)
        for _ in range(FREE_SCANS):
            self.scan([self.wall],stamp=2)
        self.assertEqual(len(self.live.free_observations[self.key]),1)
        self.live.reset(self.live.collection)
        self.assertFalse(self.live.free_observations)
