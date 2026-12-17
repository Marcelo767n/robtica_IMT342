"""15/12: caja de 90 mm con la tapa negra y los costados claros (ráfaga real): se mide la tapa, no la silueta."""
import unittest
from pathlib import Path

import cv2
import numpy as np
import yaml

from irb120_vision import detector_cw as D
from irb120_vision.cinta_base import CalibracionCinta
from irb120_vision.pose_caja import Caja
from irb120_vision.pose_robusta import PoseRobusta

DATOS = Path(__file__).parent / 'datos' / 'tapa_negra'


@unittest.skipUnless((DATOS / 'fondo.png').is_file(), 'sin los cuadros reales')
class TapaNegra(unittest.TestCase):
    def setUp(self):
        self.cal = CalibracionCinta.cargar(DATOS / 'cinta_base.yaml')
        self.P = D.ParametrosCW(**yaml.safe_load((DATOS / 'cw.yaml').read_text()))
        self.fondo = cv2.imread(str(DATOS / 'fondo.png'))
        self.im = cv2.imread(str(DATOS / 'caja.png'))

    def _medir(self, alto, n=12):
        det = D.DetectorCW(self.P, self.fondo, confiado=True)
        pr, rng, ms = PoseRobusta(self.cal, [Caja('c', 50, 50, alto)], self.P, self.fondo), np.random.default_rng(0), []
        for _ in range(n):
            f = np.clip(self.im + rng.normal(0, 2, self.im.shape), 0, 255).astype(np.uint8)
            m, e = pr.paso(f, det.procesar(f), 1)
            ms.append(m)
        return ms, e

    def test_se_confirma_con_la_medida_de_la_tapa(self):
        ms, e = self._medir(90)
        self.assertLessEqual({m.origen for m in ms}, {'tapa', 'cuadrado'})         # 16/12: primero se prueba el cuadrado de 50
        self.assertTrue(e.confirmada, e.motivos)
        self.assertLess(abs(e.pose.centro_base_mm[0] - 564.) + abs(e.pose.centro_base_mm[1] - 97.), 2.5)

    def test_con_otra_altura_no_se_toma_por_la_caja(self):
        ms, _ = self._medir(50, n=2)                     # como si el catálogo fuera de cubos de 50: la tapa saldría de ~56 mm
        self.assertNotIn('tapa', {m.origen for m in ms})


if __name__ == '__main__':
    unittest.main()
