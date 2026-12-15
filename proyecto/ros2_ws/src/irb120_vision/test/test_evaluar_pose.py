"""evaluar_cw --pose y las degradaciones: ráfagas sintéticas en una carpeta temporal (sin salidas/, cámara ni ROS)."""
import contextlib
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np
import yaml

from irb120_vision import evaluar_cw as E
from test_cinta_base import calib_ideal
from test_pose_robusta import POLIGONO, escena, fondo_sintetico, planta_mm


class EvaluarPoseTest(unittest.TestCase):
    def preparar(self, d, n_caja=44):
        d = Path(d)
        fondo = fondo_sintetico()
        rng = np.random.default_rng(1)
        (d / 'rafagas' / '20261214_000000_vacia').mkdir(parents=True)
        for i in range(10):
            cv2.imwrite(str(d / 'rafagas' / '20261214_000000_vacia' / f'cuadro_{i:05d}.png'), np.clip(fondo.astype(np.float32) + rng.normal(0, 1.5, fondo.shape), 0, 255).astype(np.uint8))
        carpeta = d / 'rafagas' / '20261214_000100_negro_x'
        carpeta.mkdir(parents=True)
        poly = planta_mm('cuadrado', 50, 17, (352., 18.))
        for i in range(n_caja):
            cv2.imwrite(str(carpeta / f'cuadro_{i:05d}.png'), escena(fondo, poly, 90, rng))
        calib_ideal().guardar(d / 'cinta_base.yaml')
        (d / 'perfil.yaml').write_text(yaml.safe_dump({'fotometria': {'balance_bgr': None}}))
        (d / 'recuadro_cw.yaml').write_text(yaml.safe_dump({'poligono_px': POLIGONO, 'area_min_px': 1500, 'area_max_px': 30000}))
        return d

    def correr(self, d, *extra):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            codigo = E.main(['--perfil', str(d / 'perfil.yaml'), '--rafagas', str(d / 'rafagas'), '--fondo', 'auto', '--pose',
                             '--alto', '90', *extra])
        return codigo, out.getvalue()

    def test_tabla_pose_confirma_la_caja_sin_peligrosas(self):
        with TemporaryDirectory() as t:
            d = self.preparar(t)
            codigo, txt = self.correr(d)
            self.assertEqual(codigo, 0, txt)
            self.assertIn('CONFIRMADAS', txt)
            fila = next(l for l in txt.splitlines() if l.startswith('| negro_x'))
            c = [x.strip() for x in fila.strip('|').split('|')]
            self.assertGreaterEqual(int(c[4]), 1, fila)          # hay cuadros confirmados
            self.assertIn('PELIGROSAS 0', txt)

    def test_perturbaciones_no_dan_peligrosas(self):
        with TemporaryDirectory() as t:
            d = self.preparar(t, 36)
            codigo, txt = self.correr(d, '--perturbar')
            self.assertEqual(codigo, 0, txt)
            for p in ('brillo-30', 'ruido', 'desenfoque', 'tapado', 'desplazado'):
                self.assertIn(f'perturbación: {p}', txt)

    def test_perturbacion_cambia_el_cuadro_y_conserva_el_tipo(self):
        img = fondo_sintetico()
        rng = np.random.default_rng(0)
        for p in E.PERTURBACIONES:
            v = E.perturbacion(p, rng, (100, 100, 80, 80))(img)
            self.assertEqual((v.shape, v.dtype), (img.shape, img.dtype))
            if p != 'base':
                self.assertFalse(np.array_equal(v, img), p)

    def test_dispersion_trata_el_modulo_del_yaw(self):
        xs = [500.0, 500.1, 499.9, 500.0]
        yaws = [(44.8, 90), (-44.9, 90), (45.0, 90), (-45.0, 90)]
        d = E.dispersion(xs, xs, yaws)
        self.assertLess(d[2], 0.3)
        self.assertIsNone(E.dispersion([1, 2], [1, 2], [(0, 90), (1, 90)]))


if __name__ == '__main__':
    unittest.main()
