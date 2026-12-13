"""Fondo de la CW vacía: la autocalibración no lo reemplaza; solo se invalida si la cámara se movió (13/12)."""
import unittest

import numpy as np

from irb120_vision.vista_cw import DESPLAZAMIENTO_FONDO_MAX_PX, desplazamiento_px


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

    def test_camara_movida(self):
        self.assertGreater(desplazamiento_px(_escena(), _escena(8, 5)), DESPLAZAMIENTO_FONDO_MAX_PX)

    def test_sin_fondo(self):
        self.assertIsNone(desplazamiento_px(None, _escena()))


if __name__ == '__main__':
    unittest.main()
