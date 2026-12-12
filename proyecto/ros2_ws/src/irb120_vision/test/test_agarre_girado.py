"""Agarre con la caja girada (12/12): dedos horizontales y paralelos a las caras; desfase de los dedos en la herramienta."""
import math
import unittest

import numpy as np

from irb120_vision import pose_caja as PC


def dedos(cfg, yaw, x=513.5, y=101.3, inc=30.):
    R = PC._rpy_a_R(*PC.orientacion_tcp(cfg, yaw, x, y, inc))
    return R, R[:, 1]


def dif_caras(f, yaw):
    return ((math.degrees(math.atan2(f[1], f[0])) - yaw) + 45) % 90 - 45


class InclinarSobreDedos(unittest.TestCase):
    def test_dedos_horizontales_y_paralelos_a_las_caras(self):
        cfg = PC.ConfigAgarre(inclinar_sobre_dedos=True)
        for yaw in (-44., -30., -1., 3., 15., 30., 44.):
            R, f = dedos(cfg, yaw)
            self.assertAlmostEqual(f[2], 0., places=6, msg=f'yaw {yaw}')
            self.assertAlmostEqual(dif_caras(f, yaw), 0., places=4, msg=f'yaw {yaw}')
            self.assertAlmostEqual(math.degrees(math.acos(-R[2, 2])), 30., places=4)
            self.assertGreater(R[:2, 2] @ np.array([513.5, 101.3]), 0., 'las puntas se inclinan hacia afuera de la base')

    def test_el_modo_anterior_desalinea_a_45_grados(self):
        R, f = dedos(PC.ConfigAgarre(), -44.)
        self.assertGreater(abs(f[2]), 0.3)             # un dedo bastante más bajo que el otro
        self.assertGreater(abs(dif_caras(f, -44.)), 3.)

    def test_con_la_caja_derecha_ambos_modos_coinciden(self):
        _, f0 = dedos(PC.ConfigAgarre(), -1., 525.8, 108.2)
        _, f1 = dedos(PC.ConfigAgarre(inclinar_sobre_dedos=True), -1., 525.8, 108.2)
        self.assertLess(math.degrees(math.acos(min(1., abs(float(f0 @ f1))))), 7.)

    def test_tipo_validado(self):
        with self.assertRaises(ValueError):
            PC.ConfigAgarre(inclinar_sobre_dedos='si')


class DesfaseDedos(unittest.TestCase):
    def test_el_medio_de_los_dedos_cae_sobre_la_caja(self):
        cfg = PC.ConfigAgarre(inclinar_sobre_dedos=True, desfase_dedos_mm=(-0.03, 1.71))
        for yaw in (-44., 3., 30.):
            rpy = PC.orientacion_tcp(cfg, yaw, 513.5, 101.3, 30.)
            x, y, z = PC.tcp_para_puntas(cfg, 513.5, 101.3, 320., rpy)
            R = PC._rpy_a_R(*rpy)
            medio = np.array([x, y, z]) + R @ np.array([-0.03, 1.71, cfg.punta_desde_brida_mm - PC.TCP_DESDE_BRIDA_MM])
            self.assertAlmostEqual(medio[0], 513.5, places=6)
            self.assertAlmostEqual(medio[1], 101.3, places=6)


if __name__ == '__main__':
    unittest.main()
