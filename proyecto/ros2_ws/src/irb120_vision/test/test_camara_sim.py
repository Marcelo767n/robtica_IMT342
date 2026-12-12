"""Cámara simulada: cubos proyectados con un modelo de cámara conocido."""
import unittest

import cv2
import numpy as np

from irb120_vision import camara_sim as S
from irb120_vision.calib_robot import CamaraRobot, base_a_pixel


def camara():
    centro = np.array([538., 294., 941.])
    mira = np.array([505., 105., 300.])
    z = (mira - centro) / np.linalg.norm(mira - centro)
    x = np.cross(z, [0., 0., 1.]); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.vstack([x, y, z])
    rv, _ = cv2.Rodrigues(R)
    K = np.array([[750., 0, 320], [0, 750., 240], [0, 0, 1]])
    return CamaraRobot(K, np.zeros(5), rv, (-R @ centro).reshape(3, 1))


class CamaraSim(unittest.TestCase):
    def setUp(self):
        self.cam = camara()
        self.fondo = np.full((480, 640, 3), (90, 200, 180), np.uint8)

    def test_la_tapa_del_cubo_cae_donde_la_proyecta_la_camara(self):
        img = S.dibujar_caja(self.fondo.copy(), self.cam, 505., 105., -44., 'negro', 295.)
        u, v = np.round(base_a_pixel(self.cam, np.array([505., 105., 345.]))).astype(int)
        self.assertLess(int(img[v, u].max()), 40)
        oscuro = (cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) < 50).sum()
        self.assertGreater(oscuro, 2000)

    def test_el_inpaint_borra_la_caja(self):
        img = S.dibujar_caja(self.fondo.copy(), self.cam, 505., 105., 10., 'negro', 295.)
        poli = [[200, 150], [500, 150], [500, 420], [200, 420]]
        limpio = S.fondo_sin_caja(img, poli)
        self.assertLess((cv2.cvtColor(limpio, cv2.COLOR_BGR2GRAY) < 50).sum(), 50)

    def test_guion_y_lectura_de_cajas(self):
        cajas = [S.leer_caja('505,105,-44,negro'), S.leer_caja('500,107,3,blanco')]
        cuadros = S.guion_cuadros(self.fondo, self.cam, cajas, 295., vacios=2, llegada=3, quieta=4)
        self.assertEqual(len(cuadros), 2 * (2 + 3 + 4))
        with self.assertRaises(ValueError):
            S.leer_caja('1,2,3,rojo')


if __name__ == '__main__':
    unittest.main()
