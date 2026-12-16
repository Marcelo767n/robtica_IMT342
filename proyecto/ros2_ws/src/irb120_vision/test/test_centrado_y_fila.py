"""16/12: puntas a lo largo del dedo, autocentrado y fila de cajas iguales (con la cámara calibrada y sin fotos: geometría proyectada)."""
import unittest
from unittest import mock

import cv2
import numpy as np

from irb120_control.panel.verificacion import fk_matriz
from irb120_vision import centrado as Z
from irb120_vision import fila_cajas as F
from irb120_vision import puntas_pinza as PP
from irb120_vision.calib_robot import CamaraRobot, base_a_pixel

CAM = CamaraRobot(np.array([[515., 0, 320], [0, 515., 240], [0, 0, 1.]]), np.zeros(5),
                  cv2.Rodrigues(np.array([[-1., 0, 0], [0, 1., 0], [0, 0, -1.]]))[0], np.array([[560.], [-200.], [776.]]))
Q = [7.7, 11.5, 15.2, -47.9, -16.6, 43.]


def puntas(dx=0., dy=0., giro=0.):
    T = fk_matriz(Q, 'brida')
    p = PP.puntas_3d(T[:3, 3] * 1000., T[:3, :3])
    g, c = np.radians(giro), p[:, :2].mean(0)
    p[:, :2] = (p[:, :2] - c) @ np.array([[np.cos(g), np.sin(g)], [-np.sin(g), np.cos(g)]]) + c + [dx, dy]
    return base_a_pixel(CAM, p)


class Centrado(unittest.TestCase):
    def medir(self, **k):
        from irb120_vision import dedos_imagen as D
        with mock.patch.object(PP, 'detectar', return_value=(puntas(**k), '')), mock.patch.object(D, 'medir', return_value=(None, '')):
            return Z.desvio(None, None, CAM, Q)

    def test_mide_el_corrimiento_y_el_giro(self):
        d, _ = self.medir(dx=3., dy=-2.)
        np.testing.assert_allclose(d, [3., -2., 0.], atol=0.05)
        d, _ = self.medir(giro=2.5)
        self.assertAlmostEqual(d[2], 2.5, delta=0.1)

    def test_lo_increible_no_corrige(self):
        self.assertIsNone(self.medir(dx=40.)[0])


class DedosEnLaImagen(unittest.TestCase):
    def foto(self, corrido=0., medio=31.5):
        T, im = fk_matriz(Q, 'brida'), np.full((480, 640, 3), (90, 190, 205), np.uint8)
        o, R = T[:3, 3] * 1000., T[:3, :3]
        for s in (-1, 1):
            P = [o + R @ np.array([x, corrido + s * medio + y, z]) for x in (-10, 10) for y in (-5.5, 5.5) for z in (95, 168)]
            cv2.fillConvexPoly(im, cv2.convexHull(np.rint(base_a_pixel(CAM, np.array(P))).astype(np.int32)), (190, 120, 20))
        return im

    def test_corrimiento_y_apertura(self):
        from irb120_vision import dedos_imagen as D
        a, b, c = (D.medir(self.foto(*k), CAM, Q)[0] for k in ((0., 31.5), (3., 31.5), (0., 27.)))
        self.assertAlmostEqual(b['corrido'] - a['corrido'], 3., delta=0.6)
        self.assertAlmostEqual(a['abre'] - c['abre'], 9., delta=1.2)
        self.assertIsNone(D.medir(np.zeros((480, 640, 3), np.uint8), CAM, Q)[0])


class Ajuste(unittest.TestCase):
    def test_recupera_la_camara_con_puntas_malas(self):
        rng, X, U = np.random.default_rng(1), [], []
        for x in (470, 505, 540):
            for y in (50, 100, 150):
                for z in (380, 430, 480):
                    R = cv2.Rodrigues(np.array([0., np.pi - np.radians(35), 0.]))[0]
                    p = PP.puntas_3d(np.array([x, y, z]) - R[:, 2] * 168., R)
                    X.append(p), U.append(base_a_pixel(CAM, p) + rng.normal(0, .5, (2, 2)))
        X, U = np.vstack(X), np.vstack(U)
        U[::11] += 25.
        cam, dentro = PP.ajustar(X, U)
        self.assertLess(np.linalg.norm(cam.centro_mm - CAM.centro_mm), 12.)
        self.assertFalse(dentro[::11].any())


class Fila(unittest.TestCase):
    AREA = 3600

    def probar(self, xs, neutro=True):
        m, pol = np.zeros((200, 400), np.uint8), np.ones((200, 400), bool)
        for x in xs:
            m[70:130, x:x + 60] = 255
        return F.quitar_las_de_atras(m, (m > 0) & neutro, pol, (1, 0), self.AREA)

    def columnas(self, m):
        xs = np.where(m.any(0))[0]
        return xs.min(), xs.max()

    def test_separadas_y_pegadas_queda_la_primera(self):
        for xs in ([100, 200], [100, 161], [40, 101, 162]):
            m, n = self.probar(xs)
            a, b = self.columnas(m)
            self.assertGreaterEqual(a, xs[-1] - 4)
            self.assertEqual(b, xs[-1] + 59)
            self.assertGreater(n, 3000)

    def test_una_sola_no_cambia_y_el_color_no_se_quita(self):
        self.assertEqual(self.probar([100])[1], 0)
        self.assertEqual(self.probar([100, 200], neutro=False)[1], 0)
