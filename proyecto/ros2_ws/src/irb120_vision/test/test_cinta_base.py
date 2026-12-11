from argparse import Namespace
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest

import cv2
import numpy as np
import yaml

from irb120_vision.cinta_base import (CalibracionCinta, CalibracionRechazada, DetectorMovimiento, agregar_punto, calibrar,
                                      calibrar_cinta, leer_puntos, mascara_exclusion, provisional)

Z_CINTA, Z_CAM, ALFA, S = 100., 550., 20., 0.75
ANCLA = (350., 0.)


def calib_ideal(**kw):
    return provisional([320, 240], ANCLA, S, ALFA, Z_CINTA, Z_CAM, **kw)


def pinhole(P, f=(Z_CAM - Z_CINTA) / S):
    """Proyección pinhole independiente de CalibracionCinta: cámara en (350, 0, Z_CAM) mirando hacia abajo."""
    a = math.radians(ALFA)
    M = np.array([[-math.cos(a), -math.sin(a)], [-math.sin(a), math.cos(a)]])  # (du, dv) → (dX, dY) para s = 1
    d = np.linalg.solve(M, (np.asarray(P[:2]) - ANCLA)) * f / (Z_CAM - P[2])
    return np.array([320., 240.]) + d


def puntos_ruidosos(n_aj=8, n_rs=3, sigma=0.3, seed=1):
    cal, rng = calib_ideal(), np.random.default_rng(seed)
    filas = []
    for i in range(n_aj + n_rs):
        u, v = rng.uniform(60, 580), rng.uniform(60, 420)
        X, Y = cal.pixel_a_base([u, v])
        X, Y = X + rng.normal(0, sigma), Y + rng.normal(0, sigma)
        filas.append((u, v, float(X), float(Y), 'ajuste' if i < n_aj else 'reserva'))
    return filas


class CalibracionTest(unittest.TestCase):
    def test_ida_y_vuelta_y_pinhole_independiente(self):
        cal = calib_ideal()
        rng = np.random.default_rng(0)
        xyz = np.c_[rng.uniform(250, 450, 50), rng.uniform(-100, 100, 50), rng.uniform(100, 250, 50)]
        uv = cal.base_a_pixel(xyz)
        self.assertEqual(uv.shape, (50, 2))
        for z in (100., 150., 225.):
            m = xyz[:, 2] == xyz[:, 2]
            back = cal.pixel_a_base(uv, xyz[:, 2])
            np.testing.assert_allclose(back, xyz[:, :2], atol=1e-6)
        for p in xyz[:10]:
            np.testing.assert_allclose(cal.base_a_pixel(p), pinhole(p), atol=1e-6)
        np.testing.assert_allclose(cal.pixel_a_base([320, 240]), ANCLA, atol=1e-9)

    def test_paralaje_aleja_los_puntos_altos_del_centro(self):
        cal = calib_ideal()
        bajo = cal.pixel_a_base([500, 100], 100.)
        alto = cal.pixel_a_base([500, 100], 150.)
        self.assertLess(np.linalg.norm(alto - ANCLA), np.linalg.norm(bajo - ANCLA))
        self.assertAlmostEqual(np.linalg.norm(alto - ANCLA) / np.linalg.norm(bajo - ANCLA), (Z_CAM - 150) / (Z_CAM - 100), places=9)

    def test_provisional_formula(self):
        cal = calib_ideal()
        a = math.radians(ALFA)
        u, v = 400., 300.
        esperado = [ANCLA[0] - S * ((u - 320) * math.cos(a) + (v - 240) * math.sin(a)),
                    ANCLA[1] + S * (-(u - 320) * math.sin(a) + (v - 240) * math.cos(a))]
        np.testing.assert_allclose(cal.pixel_a_base([u, v]), esperado, atol=1e-9)
        self.assertEqual(cal.estado, 'provisional')
        self.assertTrue(cal.camara_xy_supuesta)

    def test_calibrar_con_ruido_y_reservas(self):
        cal = calibrar(puntos_ruidosos(), Z_CINTA, Z_CAM)
        self.assertEqual(cal.estado, 'medida')
        self.assertEqual((cal.errores['n_ajuste'], cal.errores['n_reserva']), (8, 3))
        self.assertLess(cal.errores['reserva_mm_max'], 2.)
        self.assertTrue(cal.camara_xy_supuesta)
        ref = calib_ideal()
        np.testing.assert_allclose(cal.pixel_a_base([100, 400]), ref.pixel_a_base([100, 400]), atol=2.)
        c2 = calibrar(puntos_ruidosos(), Z_CINTA, Z_CAM, camara_xy_mm=[351, 2])
        self.assertFalse(c2.camara_xy_supuesta)
        self.assertEqual(list(c2.camara_mm), [351., 2., Z_CAM])

    def test_rechazos(self):
        lin = [(10 * i, 20 * i, 5. * i, 7. * i, 'ajuste') for i in range(1, 6)] + [(50, 60, 1, 1, 'reserva'), (70, 20, 2, 2, 'reserva')]
        with self.assertRaisesRegex(ValueError, 'colineales'):
            calibrar(lin, Z_CINTA, Z_CAM)
        p = puntos_ruidosos()
        with self.assertRaisesRegex(ValueError, 'al menos 4'):
            calibrar([f for f in p if f[4] == 'ajuste'][:3] + [f for f in p if f[4] == 'reserva'], Z_CINTA, Z_CAM)
        with self.assertRaisesRegex(ValueError, 'reserva'):
            calibrar([f for f in p if f[4] == 'ajuste'] + [p[-1]], Z_CINTA, Z_CAM)
        malos = p[:-3] + [(u, v, X + 15, Y, 'reserva') for u, v, X, Y, _ in p[-3:]]
        with self.assertRaises(CalibracionRechazada) as c:
            calibrar(malos, Z_CINTA, Z_CAM)
        self.assertEqual(len(c.exception.tabla), len(malos))
        with self.assertRaises(ValueError):
            calibrar(p[:-1] + [(1, 2, float('nan'), 3, 'reserva')], Z_CINTA, Z_CAM)
        with self.assertRaisesRegex(ValueError, 'camara_mm'):
            calibrar(p, Z_CINTA, Z_CINTA + 50)

    def test_archivo_y_validacion(self):
        with TemporaryDirectory() as d:
            ruta = Path(d) / 'cinta_base.yaml'
            cal = calibrar(puntos_ruidosos(), Z_CINTA, Z_CAM)
            cal.guardar(ruta)
            leida = CalibracionCinta.cargar(ruta)
            np.testing.assert_allclose(leida.H, cal.H)
            self.assertEqual(leida.errores['n_reserva'], 3)
            self.assertFalse(ruta.with_name(ruta.name + '.bak').exists())
            calib_ideal().guardar(ruta)
            self.assertTrue(ruta.with_name(ruta.name + '.bak').exists())
            self.assertEqual(CalibracionCinta.cargar(ruta).estado, 'provisional')
            datos = yaml.safe_load(ruta.read_text())
            for cambio in ({'estado': 'medida'}, {'H': [[1, 0, 0], [0, 1, 0], [0, 0, 0]]}, {'camara_mm': [0, 0, 150]},
                           {'H': [[1, 0, float('nan')], [0, 1, 0], [0, 0, 1]]}, {'resolucion_px': [0, 480]}, {'extra': 1}):
                ruta.write_text(yaml.safe_dump(dict(datos, **cambio)))
                with self.assertRaises(ValueError, msg=str(cambio)):
                    CalibracionCinta.cargar(ruta)

    def test_puntos_csv_y_cli(self):
        with TemporaryDirectory() as d:
            d = Path(d)
            perfil = d / 'mesa.yaml'
            perfil.write_text(yaml.safe_dump({'captura': {'origen': 'v4l2', 'fps': 30, 'resolucion_px': [640, 480]},
                                              'segmentacion': {}, 'fotometria': {}, 'lectura': {}}))
            for u, v, X, Y, uso in puntos_ruidosos():
                agregar_punto(d / 'puntos_cinta.csv', u, v, X, Y, uso)
            self.assertEqual(len(leer_puntos(d / 'puntos_cinta.csv')), 11)
            with self.assertRaises(ValueError):
                agregar_punto(d / 'puntos_cinta.csv', 1, 2, 3, 4, 'otro')
            img = d / 'ref.png'
            cv2.imwrite(str(img), np.zeros((480, 640, 3), np.uint8))
            args = Namespace(perfil=perfil, puntos=d / 'puntos_cinta.csv', provisional=None, z_cinta_mm=Z_CINTA, altura_camara_mm=Z_CAM,
                             camara_xy_mm=None, max_mm=5., salida=None, imagen=img)
            self.assertEqual(calibrar_cinta(args), 0)
            self.assertEqual(CalibracionCinta.cargar(d / 'cinta_base.yaml').estado, 'medida')
            self.assertTrue((d / 'referencia_camara.png').is_file())
            prov = d / 'prov.yaml'
            prov.write_text(yaml.safe_dump({'ancla_px': [320, 240], 'ancla_base_mm': [350, 0], 'mm_por_px': .75, 'angulo_cinta_deg': 20,
                                            'z_cinta_mm': 100, 'altura_camara_mm': 550}))
            args = Namespace(perfil=perfil, puntos=None, provisional=prov, z_cinta_mm=None, altura_camara_mm=None, camara_xy_mm=None,
                             max_mm=5., salida=d / 'otra.yaml', imagen=None)
            self.assertEqual(calibrar_cinta(args), 0)
            self.assertEqual(CalibracionCinta.cargar(d / 'otra.yaml').estado, 'provisional')


def textura(seed=3):
    r = np.random.default_rng(seed).integers(0, 255, (480, 640), dtype=np.uint8)
    return cv2.GaussianBlur(r, (0, 0), 3) * 3


class MovimientoTest(unittest.TestCase):
    def setUp(self):
        self.ref = np.clip(textura(), 0, 255).astype(np.uint8)
        self.pol = [[150, 200], [450, 200], [450, 320], [150, 320]]
        self.mask = mascara_exclusion(self.ref.shape, self.pol, 20)
        self.det = DetectorMovimiento(self.ref, self.mask)

    def desplazar(self, img, dx, dy):
        return cv2.warpAffine(img, np.float32([[1, 0, dx], [0, 1, dy]]), (640, 480), borderMode=cv2.BORDER_REFLECT)

    def test_quieta_y_movida(self):
        r = self.det.medir(self.ref)
        self.assertFalse(r.movida)
        self.assertLess(r.desplazamiento_px, .3)
        ruido = np.clip(self.ref.astype(int) + np.random.default_rng(0).integers(-4, 5, self.ref.shape), 0, 255).astype(np.uint8)
        self.assertFalse(self.det.medir(self.desplazar(ruido, 1, -1)).movida)
        r = self.det.medir(self.desplazar(self.ref, 6, -4))
        self.assertTrue(r.movida)
        self.assertAlmostEqual(r.dx, 6, delta=1)
        self.assertAlmostEqual(r.dy, -4, delta=1)
        self.assertGreater(r.respuesta, .05)

    def test_sin_textura_no_es_fiable(self):
        plana = np.full(self.ref.shape, 120, np.uint8)
        r = DetectorMovimiento(plana, self.mask).medir(plana)
        self.assertFalse(r.fiable)
        self.assertFalse(r.movida)

    def test_objeto_en_la_banda_no_cuenta(self):
        img = self.ref.copy()
        img[205:315, 200:300] = 255
        self.assertFalse(self.det.medir(img).movida)

    def test_costo_y_validacion(self):
        t = time.perf_counter()
        for _ in range(10):
            self.det.medir(self.ref)
        self.assertLess((time.perf_counter() - t) / 10, 0.03)
        print(f'movimiento: {(time.perf_counter() - t) * 100:.1f} ms por llamada')
        with self.assertRaises(ValueError):
            DetectorMovimiento(self.ref, np.full(self.ref.shape, 255, np.uint8))
        with self.assertRaises(ValueError):
            DetectorMovimiento(self.ref, self.mask[:100])


if __name__ == '__main__':
    unittest.main()
