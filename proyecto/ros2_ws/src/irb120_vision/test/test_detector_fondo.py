"""DetectorCW con foto de fondo: lo blanco pequeño y fijo (sensor de CW) no se une con una caja blanca (12/12)."""
import unittest

import cv2
import numpy as np

from irb120_vision.detector_cw import DetectorCW, ParametrosCW

POL = [[0, 0], [200, 0], [200, 150], [0, 150]]


def params():
    return ParametrosCW(poligono_px=POL, area_min_px=2000, area_max_px=9000)


def escena(caja=None, sensor=True):
    img = np.full((160, 210, 3), (60, 150, 170), np.uint8)          # cinta amarillenta
    if sensor:
        cv2.rectangle(img, (0, 60), (24, 90), (245, 245, 245), -1)      # sensor blanco (~750 px) pegado al borde izquierdo
    if caja:
        x, y, color = caja
        cv2.rectangle(img, (x, y), (x + 55, y + 55), color, -1)
    return img


class FondoBlanco(unittest.TestCase):
    def test_caja_blanca_junto_al_sensor(self):
        img = escena((22, 50, (240, 240, 240)))                       # la caja toca el sensor
        self.assertEqual(DetectorCW(params()).procesar(img).clase, 'parcial')
        r = DetectorCW(params(), escena()).procesar(img)
        self.assertEqual((r.clase, r.motivo), ('blanco', 'ok'))

    def test_negra_igual_con_o_sin_fondo(self):
        img = escena((45, 60, (15, 15, 15)))
        self.assertEqual(DetectorCW(params(), escena()).procesar(img).clase, 'negro')

    def test_una_caja_blanca_en_el_fondo_no_se_excluye(self):
        fondo = escena((100, 30, (240, 240, 240)))                    # la referencia se tomó con una caja blanca
        r = DetectorCW(params(), fondo).procesar(escena((100, 30, (240, 240, 240))))
        self.assertEqual(r.clase, 'blanco')

    def test_cinta_vacia(self):
        self.assertEqual(DetectorCW(params(), escena()).procesar(escena()).clase, 'nada')


if __name__ == '__main__':
    unittest.main()
