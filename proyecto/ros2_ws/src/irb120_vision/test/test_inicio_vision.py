import unittest

import cv2
import numpy as np

from irb120_vision import inicio_vision as I


def _imagen(ids_pos, lado=60):
    img = np.full((480, 640, 3), 200, np.uint8)
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for i, (x, y) in ids_pos.items():
        m = cv2.aruco.generateImageMarker(dic, i, lado)
        img[y:y + lado, x:x + lado] = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
        cv2.rectangle(img, (x - 10, y - 10), (x + lado + 10, y + lado + 10), (255, 255, 255), 10)
    return img


class Revisar(unittest.TestCase):
    def test_tres_marcadores_repartidos(self):
        img = _imagen({0: (40, 40), 2: (520, 60), 4: (300, 380)})
        rev = I.revisar_aruco([img] * 4, registrados=(0, 2))
        self.assertEqual(sorted(rev['vistos']), [0, 2, 4])
        self.assertEqual(rev['registrados_vistos'], [0, 2])
        self.assertGreater(rev['reparto'], I.REPARTO_MIN)
        self.assertEqual(rev['avisos'], [])

    def test_juntos_y_chicos_avisa(self):
        img = _imagen({0: (100, 100), 2: (160, 100), 4: (130, 160)}, lado=22)
        rev = I.revisar_aruco([img] * 4)
        self.assertTrue(any('muy chico' in a for a in rev['avisos']) or len(rev['vistos']) < 3)


class Decidir(unittest.TestCase):
    def _rev(self, vistos, reg):
        return {'vistos': {i: ((0, 0), 50.) for i in vistos}, 'registrados_vistos': list(reg), 'avisos': [], 'reparto': .2}

    def test_registrados_preparar(self):
        self.assertEqual(I.decidir(self._rev([0, 2, 4], [0, 2, 4]), cola=False)[0], I.PREPARAR)

    def test_sin_registro_con_cola_recalibrar_y_sin_cola_falta(self):
        self.assertEqual(I.decidir(self._rev([0, 2, 4], []), cola=True)[0], I.RECALIBRAR)
        c, txt = I.decidir(self._rev([0, 2, 4], []), cola=False)
        self.assertEqual(c, I.FALTA)
        self.assertIn('cola', txt)

    def test_pocos_marcadores_falta(self):
        self.assertEqual(I.decidir(self._rev([5], []), cola=True)[0], I.FALTA)


if __name__ == '__main__':
    unittest.main()
