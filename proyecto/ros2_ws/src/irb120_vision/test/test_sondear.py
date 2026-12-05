import tempfile
import unittest
from argparse import Namespace
from pathlib import Path
from unittest.mock import patch
import numpy as np
from irb120_vision.banco import main, sondear


class CamaraFalsa:
    def isOpened(self): return True
    def get(self, prop): return 1.0
    def read(self): return True, np.full((4, 4, 3), 100, np.uint8)
    def release(self): self.cerrada = True


class SondearTest(unittest.TestCase):
    @patch('irb120_vision.banco.recibir_camara')
    @patch('irb120_vision.banco.sondear')
    def test_cli_termina_despues_del_sondeo(self, consultar, recibir):
        self.assertEqual(main(['sondear', '--dispositivo', '/dev/video4']), 0)
        consultar.assert_called_once()
        recibir.assert_not_called()

    @patch('irb120_vision.banco.cv2.VideoCapture')
    def test_fotograma_sin_sobrescribir(self, abrir):
        camara = CamaraFalsa(); abrir.return_value = camara
        with tempfile.TemporaryDirectory() as tmp:
            ruta = Path(tmp) / 'captura.png'
            args = Namespace(dispositivo='/dev/video0', fotograma=str(ruta))
            sondear(args)
            self.assertTrue(ruta.is_file())
            self.assertTrue(camara.cerrada)
            with self.assertRaisesRegex(ValueError, 'Ya existe'): sondear(args)
            self.assertEqual(abrir.call_count, 1)
            args.fotograma = str(Path(tmp) / 'ausente' / 'foto.png')
            with self.assertRaisesRegex(ValueError, 'carpeta'): sondear(args)
            self.assertEqual(abrir.call_count, 1)


if __name__ == '__main__': unittest.main()
