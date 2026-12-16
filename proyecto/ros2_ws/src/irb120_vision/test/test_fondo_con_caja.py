"""15/12 22:00: el fondo se tomó con una caja negra en la CW y la siguiente salía «no seguro». presentacion.esperar_cw_vacia."""
import tempfile
import unittest
from pathlib import Path

import numpy as np

from irb120_vision import presentacion as P


class FondoConCaja(unittest.TestCase):
    def setUp(self):
        self.d = Path(tempfile.mkdtemp())
        (self.d / 'recuadro_cw.yaml').write_text('poligono_px:\n- [100, 100]\n- [400, 100]\n- [400, 300]\n- [100, 300]\n')
        self.vacia = np.full((480, 640, 3), 200, np.uint8)
        self.caja = self.vacia.copy()
        self.caja[150:240, 200:290] = 25

    def test_fraccion(self):
        self.assertLess(P.oscuro_en_cw(self.vacia, self.d), P.OSCURO_FRAC_MAX)
        self.assertGreater(P.oscuro_en_cw(self.caja, self.d), P.OSCURO_FRAC_MAX)

    def test_espera_hasta_vacia(self):
        fotos, avisos = [self.caja, self.caja, self.vacia], []
        ok = P.esperar_cw_vacia(self.d, avisos.append, foto=lambda: fotos.pop(0), espera_s=0.)
        self.assertTrue(ok)
        self.assertEqual(len(avisos), 1)

    def test_no_toma_fondo_si_sigue_ocupada(self):
        ok = P.esperar_cw_vacia(self.d, lambda t: None, foto=lambda: self.caja, espera_s=0., max_s=0.05)
        self.assertFalse(ok)


if __name__ == '__main__':
    unittest.main()
