"""Cadena de transformaciones homogéneas cámara → base → caja → TCP → IK."""
import unittest

import numpy as np

from irb120_vision import transformadas as T
from irb120_vision.pose_caja import ConfigAgarre
from test_camara_sim import camara


class Matrices(unittest.TestCase):
    def setUp(self):
        self.cam = camara()

    def test_inversa_y_centro_optico(self):
        Tcb, Tbc = T.T_cam_base(self.cam), T.T_base_cam(self.cam)
        np.testing.assert_allclose(Tcb @ Tbc, np.eye(4), atol=1e-9)
        np.testing.assert_allclose(Tbc[:3, 3], [538., 294., 941.], atol=1e-6)

    def test_pixel_a_base_y_vuelta(self):
        for p in ([505., 105., 345.], [480., 60., 295.], [530., 150., 320.]):
            uv = T.proyectar(self.cam, p)
            np.testing.assert_allclose(T.punto_en_plano(self.cam, uv, p[2]), p, atol=1e-6)

    def test_caja_y_agarre_relativo_constante(self):
        cfg = ConfigAgarre(inclinaciones_deg=(30.,), inclinar_sobre_dedos=True, desfase_dedos_mm=(-0.03, 1.71))
        rel = []
        for x, y in ((505., 105.), (495., 95.)):
            uv = T.proyectar(self.cam, [x, y, 345.])
            c = T.cadena(self.cam, uv, 345., 50., -30., cfg, (0., 0., 0., 0., 0., 0.))
            np.testing.assert_allclose(c['p_tapa'], [x, y, 345.], atol=1e-6)
            np.testing.assert_allclose(c['T_base_caja'][:3, 3], [x, y, 320.], atol=1e-6)
            self.assertIsNotNone(c['q'], c['motivo_ik'])
            self.assertLess(c['error_fk_mm'], 0.01)
            self.assertLess(c['error_fk_deg'], 0.01)
            rel.append(c['T_caja_tcp'])
        np.testing.assert_allclose(rel[0], rel[1], atol=1e-6)        # el agarre visto desde la caja no depende de dónde está

    def test_formato_latex(self):
        self.assertIn('\\begin{bmatrix}', T.latex(np.eye(4)))


if __name__ == '__main__':
    unittest.main()
