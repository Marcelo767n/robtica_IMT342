import shutil
import tempfile
import unittest
from pathlib import Path

import yaml

from irb120_vision import guardar_postura as G
from irb120_vision.proponer_retiro import _buscar


class EscribirPostura(unittest.TestCase):
    def test_reemplaza_solo_la_postura_y_conserva_el_resto(self):
        orig = _buscar('irb120_control/config/celda_profinet.yaml')
        self.assertIsNotNone(orig)
        with tempfile.TemporaryDirectory() as d:
            ruta = Path(d) / 'celda.yaml'
            shutil.copy(orig, ruta)
            antes = yaml.safe_load(ruta.read_text())
            G.escribir_postura(ruta, 'dejar', [1, 2.5, -3, 4, 5, 6.25], 'prueba')
            despues = yaml.safe_load(ruta.read_text())
            texto = ruta.read_text()
            self.assertIn('dejar: [1.000, 2.500, -3.000, 4.000, 5.000, 6.250]   # prueba', texto)
            self.assertEqual(len(texto.splitlines()), len(orig.read_text().splitlines()))
            self.assertEqual(type(antes), type(despues))

    def test_sin_la_postura_falla(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = Path(d) / 'c.yaml'
            ruta.write_text('otra: 1\n')
            with self.assertRaises(ValueError):
                G.escribir_postura(ruta, 'dejar', [0] * 6, 'x')


if __name__ == '__main__':
    unittest.main()
