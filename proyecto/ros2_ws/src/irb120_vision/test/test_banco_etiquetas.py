"""Una evaluación sin etiqueta no puede aparecer como éxito 0/0."""
import tempfile
import unittest
from pathlib import Path
from argparse import Namespace
import cv2
import numpy as np
from irb120_vision.banco import ensayar


class TestBancoEtiquetas(unittest.TestCase):
    def test_rechaza_parada_sin_etiqueta(self):
        perfil = Path(__file__).resolve().parents[1] / 'config/vision_demo.yaml'
        with tempfile.TemporaryDirectory() as tmp:
            cv2.imwrite(str(Path(tmp) / '000.png'), np.zeros((20, 20, 3), np.uint8))
            with self.assertRaisesRegex(ValueError, 'Falta etiqueta'):
                ensayar(Namespace(perfil=perfil, rafaga=[tmp], evidencia=None))


if __name__ == '__main__':
    unittest.main()
