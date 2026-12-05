import struct
import unittest
from unittest.mock import patch

from irb120_vision.camara import (
    CamaraV4L2, CONTROLES_NATIVOS, FIJAR_CONTROL, aplicar_controles_nativos,
)


class ControlesV4L2Test(unittest.TestCase):
    valores = {'exposicion_auto': 1, 'ganancia_auto': 0, 'balance_auto': 0,
               'exposicion': 120, 'ganancia': 20}

    def test_fija_automatismos_antes_de_los_valores(self):
        efectivos = {}
        fijados = []
        def ioctl(fd, solicitud, datos):
            control, valor = struct.unpack('Ii', datos)
            if solicitud == FIJAR_CONTROL:
                fijados.append(control)
                efectivos[control] = valor
            return struct.pack('Ii', control, efectivos[control])
        with patch('irb120_vision.camara.os.open', return_value=7), \
                patch('irb120_vision.camara.os.close') as cerrar, \
                patch('irb120_vision.camara.fcntl.ioctl', side_effect=ioctl):
            aplicar_controles_nativos('/dev/video4', self.valores)
        cerrar.assert_called_once_with(7)
        self.assertEqual(fijados, list(CONTROLES_NATIVOS.values()))
        self.assertEqual(efectivos[CONTROLES_NATIVOS['exposicion']], 120)

    def test_rechaza_perfil_con_automatismo(self):
        with self.assertRaisesRegex(ValueError, 'automatismos'):
            CamaraV4L2({'dispositivo': '/dev/video4', 'resolucion_px': [640,480],
                        'fps': 30, 'controles_v4l2': {**self.valores, 'ganancia_auto': 1}})
