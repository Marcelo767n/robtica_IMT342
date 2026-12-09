"""Comprueba encuadre, proyección métrica y simetría del objetivo."""
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from irb120_vision.objetivo import LocalizadorTapa, altura_minima, estimar_tapa


class ObjetivoTest(unittest.TestCase):
    def test_montaje_utiliza_ambos_ejes_y_margen(self):
        tangentes = np.tan(np.deg2rad([60 / 2, 45 / 2]))
        self.assertAlmostEqual(altura_minima(300, 220, 20, tangentes), 313.847763, places=5)
        with self.assertRaises(ValueError):
            altura_minima(300, 220, -1, tangentes)

    def medir(self, lados):
        K = np.array([[890., 0, 320], [0, 883, 240], [0, 0, 1]])
        dist = np.array([-.10, .042, .001, 0., 0.])
        T = np.eye(4)
        T[:3, :3] = cv2.Rodrigues(np.array([.15, -.05, .09]))[0] @ np.diag([1, -1, -1])
        T[:3, 3] = [.25, -.17, .49]
        centro = (285., -150.)
        vertices = cv2.boxPoints((centro, lados, 31.))
        puntos = np.column_stack([vertices, np.full(4, 100)]) / 1000
        R = T[:3, :3].T
        rvec = cv2.Rodrigues(R)[0]
        pix, _ = cv2.projectPoints(puntos, rvec, -R @ T[:3, 3], K, dist)
        mascara = np.zeros((480,640), np.uint8)
        cv2.fillConvexPoly(mascara, pix.reshape(4,2).round().astype(np.int32), 255)
        res = estimar_tapa(mascara, K, dist, T, 100, lados, 2)
        datos = {'metodo': 'pnp', 'intrinsecos': {},
                 'envolvente_medida_mm': {'min': [200, -220, 0], 'max': [360, -80, 100]}}
        with patch('irb120_vision.objetivo.leer_extrinsecos', return_value=(datos, T)), \
                patch('irb120_vision.objetivo.leer_intrinsecos', return_value=(K, dist, [640, 480])):
            localizador = LocalizadorTapa('calibracion.yaml', 100, lados, 2)
        localizada = localizador.medir(mascara)
        np.testing.assert_allclose(localizada['T_base_camara'], T)
        np.testing.assert_allclose(localizada['centro_tapa_mm'], res['centro_tapa_mm'])
        self.assertEqual(localizada['unidad_traslacion_T'], 'm')
        with self.assertRaisesRegex(ValueError, 'resolución'):
            localizador.medir(mascara[:-1])
        np.testing.assert_allclose(res['centro_tapa_mm'], [*centro,100], atol=.6)
        self.assertGreater(res['rectangularidad'], .95)
        return res

    def test_rectangulo_proyectado(self):
        res = self.medir((82., 56.))
        self.assertAlmostEqual(res['yaw_eje_largo_mod_180_deg'], 31., delta=1.)

    def test_casi_cuadrado_no_inventa_yaw(self):
        self.assertIsNone(self.medir((70., 70.))['yaw_eje_largo_mod_180_deg'])
