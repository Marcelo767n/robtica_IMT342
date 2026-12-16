"""16/12: cuadrado de 50 x 50 encajado en la tapa, con una marca negra pegada al borde (como en la mesa) y con el costado negro a la vista."""
import math
import unittest

import cv2
import numpy as np

from irb120_vision import cuadrado_tapa as Q


class Cal:                              # 1,3 px/mm visto desde arriba
    def base_a_pixel(self, P):
        P = np.atleast_2d(np.asarray(P, float))
        return np.c_[(700. - P[:, 0]) * 1.3 + 100., P[:, 1] * 1.3 + 60.]


def mesa(x, y, g, lado=50., marca=False, costado=False):
    im = np.full((480, 640, 3), (150, 205, 225), np.uint8)
    c, s = math.cos(math.radians(g)), math.sin(math.radians(g))
    E = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * lado / 2.
    e = E @ np.array([[c, s], [-s, c]]) + [x, y]
    px = lambda p: np.rint(Cal().base_a_pixel(np.c_[p, np.zeros(len(p))]) * 16).astype(np.int32)
    if costado:
        cv2.fillConvexPoly(im, cv2.convexHull(px(np.vstack([e, e + [0., 9.]]))), (30, 30, 30), cv2.LINE_AA, 4)
    cv2.fillConvexPoly(im, px(e), (40, 40, 40), cv2.LINE_AA, 4)
    if marca:
        m = (e[2] + e[3]) / 2.
        cv2.circle(im, tuple(int(v) for v in Cal().base_a_pixel([[*m, 0.]])[0]), 5, (20, 20, 20), -1)
    return im


class Cuadrado(unittest.TestCase):
    def test_posicion_y_giro_aunque_haya_marca_o_costado(self):
        for g in (-30., 2., 9.7, 40.):
            for k in ({}, {'marca': True}, {'costado': abs(g) < 5}):
                r = Q.ajustar(mesa(541.3, 141.5, g, **k), Cal(), 50., 544., 139., g + 3., 385.)
                self.assertIsNotNone(r, (g, k))
                self.assertLess(math.hypot(r['x'] - 541.3, r['y'] - 141.5), .6, (g, k))
                self.assertLess(abs((r['yaw'] - g + 45) % 90 - 45), 1., (g, k))

    def test_otra_medida_o_nada_no_vale(self):
        self.assertIsNone(Q.ajustar(mesa(541., 141., 5., lado=42.), Cal(), 50., 541., 141., 5., 385.))
        self.assertIsNone(Q.ajustar(np.full((480, 640, 3), 200, np.uint8), Cal(), 50., 541., 141., 5., 385.))


if __name__ == '__main__':
    unittest.main()
