from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from irb120_vision.detector_cw import ParametrosCW
from irb120_vision.evaluar_cw import esperado, etiqueta_de, evaluar_rafaga, main

POL = [[100, 100], [400, 110], [400, 230], [100, 220]]
AMARILLO = (100, 185, 215)


def cuadro(color=None, rect=(200, 120, 80, 80)):
    img = np.full((300, 500, 3), AMARILLO, np.uint8)
    if color:
        x, y, w, h = rect
        img[y:y + h, x:x + w] = color
    return img


class EvaluarCwTest(unittest.TestCase):
    def test_etiquetas(self):
        self.assertEqual(etiqueta_de('2026-12-13_negro_centro'), 'negro_centro')
        self.assertEqual(etiqueta_de('2026-12-13_1530_vacia'), 'vacia')
        for nombre, esp in (('vacia', None), ('vacía_2', None), ('negro_centro', 'negro'), ('blanco_borde', 'blanco'),
                            ('rojo', 'no_seguro'), ('mano', 'no_seguro'), ('neg_mixto', 'no_seguro'), ('otro_color', 'no_seguro')):
            self.assertEqual(esperado(nombre), esp, nombre)

    def test_rafaga_quieta_sin_cambios(self):
        with TemporaryDirectory() as t:
            d = Path(t)
            for i in range(25):
                cv2.imwrite(str(d / f'cuadro_{i:05d}.png'), cuadro((15, 15, 15)))
            fs = sorted(d.glob('*.png'))
            r = evaluar_rafaga(fs, ParametrosCW(poligono_px=POL), cuadro())
            self.assertEqual((r['final'], r['cambios'], r['hasta_decidir'], r['clases']['negro']), ('negro', 0, 10, 25))

    def test_main_con_carpetas(self):
        with TemporaryDirectory() as t:
            base = Path(t)
            for nombre, color in (('2026-12-13_vacia', None), ('2026-12-13_negro_a', (15, 15, 15)), ('2026-12-13_rojo', (30, 30, 200))):
                (base / 'r' / nombre).mkdir(parents=True)
                for i in range(15):
                    cv2.imwrite(str(base / 'r' / nombre / f'cuadro_{i:05d}.png'), cuadro(color))
            (base / 'perfil.yaml').write_text('fotometria: {balance_bgr: null}\n', encoding='utf-8')
            poligono = ','.join(f'{x},{y}' for x, y in POL)
            self.assertEqual(main(['--perfil', str(base / 'perfil.yaml'), '--rafagas', str(base / 'r'), '--fondo', 'auto',
                                   '--poligono', poligono]), 0)


if __name__ == '__main__':
    unittest.main()


class EtiquetasTest(unittest.TestCase):
    def test_etiquetas_por_rangos(self):
        from irb120_vision.evaluar_cw import leer_etiquetas
        with TemporaryDirectory() as t:
            base = Path(t)
            (base / 'e.yaml').write_text('r1: [[0, 9, vacia], [20, 29, negro]]\n', encoding='utf-8')
            self.assertEqual(leer_etiquetas(base / 'e.yaml'), {'r1': [(0, 9, 'vacia'), (20, 29, 'negro')]})
            (base / 'm.yaml').write_text('r1: [[0, 9, raro]]\n', encoding='utf-8')
            with self.assertRaises(SystemExit):
                leer_etiquetas(base / 'm.yaml')
