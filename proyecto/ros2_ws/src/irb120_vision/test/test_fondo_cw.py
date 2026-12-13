"""Fondo de la CW vacía: la autocalibración no lo reemplaza; solo se invalida si la cámara se movió (13/12)."""
import unittest

import numpy as np

from irb120_vision.vista_cw import DESPLAZAMIENTO_FONDO_MAX_PX, desplazamiento_px, desplazamiento_xy, trasladar


def _escena(dx=0, dy=0):
    rng = np.random.default_rng(1)
    base = (rng.random((240, 320, 3)) * 255).astype(np.uint8)
    return np.roll(np.roll(base, dy, 0), dx, 1)


class TestDesplazamiento(unittest.TestCase):
    def test_misma_escena_es_cero(self):
        self.assertLess(desplazamiento_px(_escena(), _escena()), 0.5)

    def test_objeto_en_la_cw_no_cuenta_como_movimiento(self):
        b = _escena()
        b[100:160, 150:210] = 0          # un cubo negro dentro de la CW
        self.assertLess(desplazamiento_px(_escena(), b), DESPLAZAMIENTO_FONDO_MAX_PX)

    def test_camara_muy_movida(self):
        self.assertGreater(desplazamiento_px(_escena(), _escena(16, 10)), DESPLAZAMIENTO_FONDO_MAX_PX)

    def test_trasladar_alinea_el_fondo(self):
        a, b = _escena(), _escena(4, -3)
        d = desplazamiento_xy(a, b)
        self.assertAlmostEqual(d[0], 4, delta=0.3)
        self.assertAlmostEqual(d[1], -3, delta=0.3)
        t = trasladar(a, d)
        self.assertLess(desplazamiento_px(t, b), 0.5)
        self.assertLess(float(np.abs(t[20:-20, 20:-20].astype(int) - b[20:-20, 20:-20]).mean()), 3)

    def test_sin_fondo(self):
        self.assertIsNone(desplazamiento_px(None, _escena()))


if __name__ == '__main__':
    unittest.main()
