"""15/12 22:30: corrección fina del agarre desde el panel (irb120_vision.correccion)."""
import tempfile
import unittest
from pathlib import Path

from irb120_vision import correccion as K


class Correccion(unittest.TestCase):
    def setUp(self):
        self.d = Path(tempfile.mkdtemp())

    def test_sin_archivo_es_cero(self):
        self.assertEqual(K.leer(self.d), (0., 0.))

    def test_ajustar_y_aplicar(self):
        K.ajustar(self.d, dy=-1)
        K.ajustar(self.d, dy=-1)
        self.assertEqual(K.leer(self.d), (0., -2.))
        x, y, c = K.aplicar(self.d, 530., 100.)
        self.assertEqual((x, y), (530., 98.))
        self.assertIn('izquierda', K.texto(*c))

    def test_limites(self):
        with self.assertRaises(ValueError):
            K.ajustar(self.d, dy=K.PASO_MAX_MM + 1)
        for _ in range(20):
            K.ajustar(self.d, dx=5)
        self.assertEqual(K.leer(self.d)[0], K.MAX_MM)

    def test_archivo_roto_es_cero(self):
        (self.d / K.NOMBRE).write_text('x_mm: [')
        self.assertEqual(K.leer(self.d), (0., 0.))


if __name__ == '__main__':
    unittest.main()
