"""15/12: el pistón verde de la CW se corre unos píxeles después de empujar: no es un objeto, y no recorta la caja negra que lo tapa."""
import unittest

import cv2
import numpy as np

from irb120_vision.detector_cw import DetectorCW, ParametrosCW

VERDE, CINTA, NEGRO = (60, 150, 30), (90, 190, 205), (25, 28, 28)


def escena(dy=0, caja=None):
    im = np.full((480, 640, 3), CINTA, np.uint8)
    cv2.rectangle(im, (250, 290 + dy), (310, 400), VERDE, -1)
    if caja:
        cv2.rectangle(im, caja[:2], caja[2:], NEGRO, -1)
    return im


class Piston(unittest.TestCase):
    def _det(self, a):
        return DetectorCW(ParametrosCW(poligono_px=[[130, 170], [440, 170], [440, 330], [130, 330]], piston_verde_a=a, margen_px=70), escena(),
                          confiado=True)

    def test_piston_corrido_no_es_objeto(self):
        for dy in (-25, 25):
            self.assertNotEqual(self._det(0).procesar(escena(dy)).clase, 'nada')
            self.assertEqual(self._det(25).procesar(escena(dy)).clase, 'nada')

    def test_caja_negra_sobre_el_piston_no_se_recorta(self):
        con, sin = (self._det(a).procesar(escena(-10, (230, 200, 330, 300))) for a in (25, 0))
        self.assertEqual(con.clase, 'negro', con.motivo)
        self.assertLess(abs(con.centro[0] - 280) + abs(con.centro[1] - 250), 3)


class Cinta(unittest.TestCase):
    """La cinta avanza: otro tramo de madera, con otro tono."""

    def _det(self, v):
        return DetectorCW(ParametrosCW(poligono_px=[[130, 170], [440, 170], [440, 330], [130, 330]], cinta_croma_min=v, margen_px=70), escena(),
                          confiado=True)

    def _otra(self, caja=None, color=NEGRO):
        im = escena()
        cv2.rectangle(im, (320, 190), (425, 285), (20, 165, 215), -1)
        if caja:
            cv2.rectangle(im, caja[:2], caja[2:], color, -1)
        return im

    def test_otro_tramo_de_cinta_no_es_objeto(self):
        self.assertNotEqual(self._det(0).procesar(self._otra(), ).clase, 'nada')
        self.assertEqual(self._det(30).procesar(self._otra()).clase, 'nada')

    def test_brillo_irregular_junto_a_la_negra_no_cuenta_y_una_caja_blanca_si(self):
        rng = np.random.default_rng(1)
        im = self._otra((180, 195, 280, 285))
        manchas = cv2.resize((rng.random((14, 18)) > .5).astype(np.uint8), (105, 95), interpolation=cv2.INTER_NEAREST).astype(bool)
        im[190:285, 320:425][manchas] = (205, 235, 238)
        r = self._det(30).procesar(im)
        self.assertEqual(r.clase, 'negro', r.motivo)
        self.assertLess(r.primer_plano_px, 1.3 * r.area_px)
        im = self._otra((150, 195, 250, 285))
        cv2.rectangle(im, (315, 195), (415, 285), (225, 232, 232), -1)
        self.assertEqual(self._det(30).procesar(im).clase, 'no_seguro')

    def test_las_cajas_siguen_viendose_y_sin_primer_plano_de_mas(self):
        for color, clase in ((NEGRO, 'negro'), ((215, 225, 225), 'blanco')):
            r = self._det(30).procesar(self._otra((200, 195, 300, 285), color))
            self.assertEqual(r.clase, clase, r.motivo)
            self.assertLess(r.primer_plano_px, 1.2 * r.area_px)


if __name__ == '__main__':
    unittest.main()
