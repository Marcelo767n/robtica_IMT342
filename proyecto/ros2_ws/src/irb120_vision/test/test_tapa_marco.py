"""Medida de la tapa por su marco (tapa_marco): exactitud con verdad conocida y rechazos."""
import math
import unittest

import cv2
import numpy as np

from irb120_vision import tapa_marco as T
from irb120_vision.cinta_base import CalibracionCinta

Z = 345.


def calibracion():
    """Cámara inclinada a 595 mm sobre la cinta (parecida a la de la mesa)."""
    K = np.array([[740., 0, 320.], [0, 740., 240.], [0, 0, 1.]])
    C = np.array([530., 300., 850.])
    z = np.array([530., 110., 300.]) - C
    z /= np.linalg.norm(z)
    x = np.cross([0., 0, 1.], z)
    x /= np.linalg.norm(x)
    R = np.array([x, np.cross(z, x), z])
    uv = np.array([[0., 0], [640, 0], [640, 480], [0, 480]])
    d = np.c_[(uv - K[:2, 2]) / 740., np.ones(4)] @ R
    P = C + d * ((255. - C[2]) / d[:, 2])[:, None]
    H = cv2.getPerspectiveTransform(uv.astype(np.float32), P[:, :2].astype(np.float32))
    return CalibracionCinta('provisional', [640, 480], H.tolist(), 255., C.tolist(), False)


CAL = calibracion()


def cuadro(cx, cy, yaw, lado):
    a = math.radians(yaw)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return np.array([cx, cy]) + np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * lado / 2 @ R.T


def escena(cx=530., cy=110., yaw=20., lado=51., marco=4., z=Z, ruido=3., tapar=None):
    k = 4
    im = np.full((480 * k, 640 * k, 3), (90, 170, 190), np.uint8)

    def pinta(xy, alto, color):
        uv = CAL.base_a_pixel(np.c_[xy, np.full(len(xy), alto)])
        cv2.fillPoly(im, [np.rint((uv + .5) * k - .5).astype(np.int32)], color)
        return uv
    ext = cuadro(cx, cy, yaw, lado)
    b, t = (CAL.base_a_pixel(np.c_[ext, np.full(4, h)]) for h in (255., z))
    casco = cv2.convexHull(np.vstack([b, t]).astype(np.float32)).reshape(-1, 2)
    cv2.fillPoly(im, [np.rint((casco + .5) * k - .5).astype(np.int32)], (25, 25, 25))
    if marco:
        pinta(ext, z, (170, 180, 180))
        pinta(cuadro(cx, cy, yaw, lado - 2 * marco), z, (20, 20, 20))
    if tapar is not None:
        u, v = np.rint((t[0] * .5 + t[1] * .5) * k).astype(int)
        cv2.circle(im, (int(u), int(v)), tapar * k, (120, 150, 220), -1)
    im = cv2.resize(im, (640, 480), interpolation=cv2.INTER_AREA)
    im = np.clip(im + np.random.default_rng(3).normal(0, ruido, im.shape), 0, 255).astype(np.uint8)
    zona = np.zeros((480, 640), np.uint8)
    cv2.fillConvexPoly(zona, np.rint(casco).astype(np.int32), 255)
    return im, cv2.dilate(zona, np.ones((17, 17), np.uint8))


class Marco(unittest.TestCase):
    def test_exactitud_en_todos_los_giros(self):
        for yaw in range(-45, 46, 9):
            t = T.medir_tapa(*escena(yaw=yaw), CAL, Z, 'negro')
            self.assertTrue(t.valida, (yaw, t.motivos))
            self.assertLess(math.hypot(t.centro_mm[0] - 530., t.centro_mm[1] - 110.), 0.5, yaw)
            self.assertLess(abs((t.yaw_deg - yaw + 45) % 90 - 45), 0.6, yaw)
            self.assertLess(max(abs(v - 51.) for v in t.lados_mm), 1.0, (yaw, t.lados_mm))

    def test_sin_marco_no_inventa(self):
        t = T.medir_tapa(*escena(marco=0), CAL, Z, 'negro')
        self.assertFalse(t.valida)
        self.assertTrue(t.motivos)

    def test_un_dedo_sobre_el_marco_se_rechaza(self):
        t = T.medir_tapa(*escena(tapar=14), CAL, Z, 'negro')
        self.assertFalse(t.valida)

    def test_calibracion_que_no_corresponde_se_rechaza(self):
        # la cámara se movió: mismas imágenes con otra homografía → las esquinas dejan de ser rectas
        d = CAL.a_dict()
        H = np.array(d['H']) @ np.array([[1., .25, 0], [0, 1., 0], [0, 0, 1]])
        d['H'] = (H / H[2, 2]).tolist()
        t = T.medir_tapa(*escena(), CalibracionCinta.desde_dict(d), Z, 'negro')
        self.assertFalse(t.valida)


if __name__ == '__main__':
    unittest.main()
