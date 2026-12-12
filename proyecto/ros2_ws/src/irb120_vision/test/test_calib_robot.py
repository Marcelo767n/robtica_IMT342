"""Calibración cámara ↔ base con el robot como patrón (calib_robot): sintético, sin cámara ni ROS."""
import csv
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from irb120_vision import calib_robot as C
from irb120_vision.cinta_base import CalibracionCinta, CalibracionRechazada
from irb120_vision.toque_robot import CAMPOS

Z_CINTA = 300.
CENTRO = np.array([650., -50., 1000.])
Q_ABAJO = (0., 0., 1., 0.)          # tool0 con Z hacia abajo (giro de 180° en Y)


def camara_real(k1=-0.02):
    """Cámara verdadera: f = 600 px, centro (319.5, 239.5), mirando desde CENTRO al centro de la zona de trabajo."""
    z = np.array([450., 25., 375.]) - CENTRO
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.])
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(z, x), z])
    t = -R @ CENTRO
    return C.CamaraRobot(np.array([[600., 0, 319.5], [0, 600., 239.5], [0, 0, 1]]), np.array([k1, 0, 0, 0, 0.]),
                         cv2.Rodrigues(R)[0], t.reshape(3, 1))


def puntos_sinteticos(n=16, sigma=.5, seed=3, cam=None):
    rng = np.random.default_rng(seed)
    cam = cam or camara_real()
    xy = np.stack([rng.uniform(350, 550, n), rng.uniform(-100, 150, n)], 1)
    z = np.tile([300., 375., 450.], n)[:n]
    X = np.column_stack([xy, z])
    return X, C.base_a_pixel(cam, X) + rng.normal(0, sigma, (n, 2))


def fila_toque(et, xyz, punta_mm=168.):
    """Fila de toques_robot.csv cuya punta cae en xyz (pinza vertical: Z de la herramienta apunta hacia abajo)."""
    f = {k: '' for k in CAMPOS}
    f.update(etiqueta=et, punta_mm=punta_mm, brida_x=xyz[0], brida_y=xyz[1], brida_z=xyz[2] + punta_mm,
             qw=Q_ABAJO[0], qx=Q_ABAJO[1], qy=Q_ABAJO[2], qz=Q_ABAJO[3])
    return f


class TestMarcador(unittest.TestCase):
    def test_centro_marcador(self):
        f = fila_toque('cal01', [400, 10, 300])
        np.testing.assert_allclose(C.centro_marcador(f), [400, 10, 300], atol=1e-9)
        np.testing.assert_allclose(C.centro_marcador(f, 20), [400, 10, 280], atol=1e-9)    # +20 mm a lo largo de Z herramienta = hacia abajo

    def escena(self, color_bgr, blobs):
        img = np.full((480, 640, 3), (120, 160, 190), np.uint8)
        for (u, v, r, col) in blobs:
            cv2.circle(img, (u, v), r, col, -1)
        return img

    def test_detecta_disco_rojo(self):
        img = self.escena(None, [(300, 200, 9, (0, 0, 220))])
        det, motivo = C.detectar_marcador(img, 'rojo')
        self.assertIsNotNone(det, motivo)
        self.assertAlmostEqual(det[0], 300, delta=.6)
        self.assertAlmostEqual(det[1], 200, delta=.6)
        self.assertGreater(det[2], 200)

    def test_elige_el_mas_cercano_a_la_prediccion(self):
        img = self.escena(None, [(100, 100, 14, (0, 0, 220)), (300, 200, 8, (0, 0, 220))])
        self.assertAlmostEqual(C.detectar_marcador(img, 'rojo')[0][0], 100, delta=.6)                     # sin predicción: el mayor
        self.assertAlmostEqual(C.detectar_marcador(img, 'rojo', prediccion_uv=(295, 205))[0][0], 300, delta=.6)
        det, motivo = C.detectar_marcador(img, 'rojo', prediccion_uv=(500, 400))
        self.assertIsNone(det)
        self.assertIn('predicción', motivo)

    def test_sin_blob_y_hsv_explicito(self):
        img = self.escena(None, [(300, 200, 9, (0, 200, 0))])
        self.assertIsNone(C.detectar_marcador(img, 'rojo')[0])
        self.assertIsNotNone(C.detectar_marcador(img, 'verde')[0])
        self.assertIsNotNone(C.detectar_marcador(img, hsv=(50, 100, 100, 70, 255, 255))[0])
        with self.assertRaises(ValueError):
            C.detectar_marcador(img, 'violeta')


class TestCamara(unittest.TestCase):
    def test_recupera_centro_y_reserva(self):
        real = camara_real()
        X, uv = puntos_sinteticos()
        cam = C.ajustar_camara(X[np.arange(16) % 4 != 3], uv[np.arange(16) % 4 != 3])
        self.assertLess(np.linalg.norm(cam.centro_mm - CENTRO), 10.)
        self.assertLess(cam.rms_px, 1.)
        val = C.validar(cam, X[3::4], uv[3::4])
        print(f'\n[sintético] centro: error {np.linalg.norm(cam.centro_mm - CENTRO):.2f} mm, rms {cam.rms_px:.2f} px, '
              f'reserva XY medio {val["medio"]:.2f} / máx {val["max"]:.2f} mm, f={cam.K[0, 0]:.1f}, k1={cam.dist[0]:+.4f}')
        self.assertLess(val['max'], 2.)
        np.testing.assert_allclose(C.pixel_a_plano(cam, C.base_a_pixel(real, X[:3]), X[:3, 2]), X[:3, :2], atol=2.)

    def test_pocos_puntos_sin_distorsion(self):
        X, uv = puntos_sinteticos(n=8, sigma=.3)
        cam = C.ajustar_camara(X, uv)
        self.assertFalse(cam.k1_libre)
        self.assertEqual(cam.dist[0], 0.)

    def test_ida_y_vuelta(self):
        cam = camara_real()
        X = np.array([[400., 0., 300.], [500., 100., 420.]])
        np.testing.assert_allclose(C.pixel_a_plano(cam, C.base_a_pixel(cam, X), X[:, 2]), X[:, :2], atol=1e-3)

    def test_rechaza_pocos_y_coplanares(self):
        X, uv = puntos_sinteticos()
        with self.assertRaisesRegex(ValueError, 'faltan puntos'):
            C.ajustar_camara(X[:5], uv[:5])
        plano = X.copy()
        plano[:, 2] = 300.
        with self.assertRaisesRegex(ValueError, 'coplanares'):
            C.ajustar_camara(plano, uv)


class TestCinta(unittest.TestCase):
    def test_modelo_cinta_vs_completo_y_paralaje(self):
        X, uv = puntos_sinteticos()
        sel = np.arange(16) % 4 != 3
        cam = C.ajustar_camara(X[sel], uv[sel])
        cal = C.a_calibracion_cinta(cam, Z_CINTA, (X[sel], uv[sel]), (X[~sel], uv[~sel]), region_px=(120, 100, 520, 400))
        self.assertEqual(cal.estado, 'medida')
        self.assertFalse(cal.camara_xy_supuesta)
        print(f'[sintético] discrepancia cinta vs completo: {cal.discrepancia}, errores {cal.errores}')
        malla = C._cuadricula((120, 100, 520, 400), 6, 5)
        for z in (Z_CINTA, Z_CINTA + 50):
            dif = np.linalg.norm(cal.pixel_a_base(malla, z) - C.pixel_a_plano(cam, malla, z), axis=1)
            self.assertLess(dif.max(), 2., f'z={z}')
        # tapa de caja: el punto real a +50 mm se ve desplazado respecto del plano de la cinta
        p = np.array([450., 30., Z_CINTA + 50])
        uv_p = C.base_a_pixel(camara_real(), p)
        self.assertLess(np.linalg.norm(cal.pixel_a_base(uv_p, p[2]) - p[:2]), 3.)
        self.assertGreater(np.linalg.norm(cal.pixel_a_base(uv_p) - p[:2]), 3.)      # sin paralaje se equivoca

    def test_rechaza_reserva_mala(self):
        X, uv = puntos_sinteticos()
        sel = np.arange(16) % 4 != 3
        uv = uv.copy()
        uv[~sel] += 30.                                                       # reserva mal detectada
        cam = C.ajustar_camara(X[sel], uv[sel])
        with self.assertRaises(CalibracionRechazada) as cm:
            C.a_calibracion_cinta(cam, Z_CINTA, (X[sel], uv[sel]), (X[~sel], uv[~sel]))
        self.assertEqual(len(cm.exception.tabla), 16)

    def test_yaml_ida_y_vuelta(self):
        X, uv = puntos_sinteticos()
        sel = np.arange(16) % 4 != 3
        cam = C.ajustar_camara(X[sel], uv[sel])
        cal = C.a_calibracion_cinta(cam, Z_CINTA, (X[sel], uv[sel]), (X[~sel], uv[~sel]))
        with TemporaryDirectory() as d:
            cal.guardar(Path(d) / 'cinta_base.yaml')
            otra = CalibracionCinta.cargar(Path(d) / 'cinta_base.yaml')
            np.testing.assert_allclose(otra.pixel_a_base([300, 200]), cal.pixel_a_base([300, 200]), atol=1e-6)
            C.guardar_camara(cam, Path(d) / C.NOMBRE_CAMARA)
            np.testing.assert_allclose(C.cargar_camara(Path(d) / C.NOMBRE_CAMARA).centro_mm, cam.centro_mm, atol=1e-6)


def escribir_toques(carpeta, X, extra=()):
    with (carpeta / C.NOMBRE_TOQUES).open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=CAMPOS)
        w.writeheader()
        w.writerow(fila_toque('p1', [400, 0, 300]))                                        # no 'cal': se ignora
        for i, p in enumerate(X):
            w.writerow(fila_toque(f'cal{i + 1:02d}', p))
        for fila in extra:
            w.writerow(fila)


class CamaraFalsa:
    def __init__(self, cuadros):
        self.cuadros = iter(cuadros)

    def siguiente(self):
        return next(self.cuadros)


class TestResolver(unittest.TestCase):
    def test_resolver_extremo_a_extremo(self):
        X, uv = puntos_sinteticos()
        with TemporaryDirectory() as t:
            d = Path(t)
            escribir_toques(d, X)
            filas = [[f'cal{i + 1:02d}', f'{u:.2f}', f'{v:.2f}', 80, 1, ''] for i, (u, v) in enumerate(uv)]
            filas[5] = ['cal06', '', '', '', 0, 'sin marca']                                # ok=0 se ignora
            C._escribir_pixeles(d / C.NOMBRE_PIXELES, filas)
            cal, inf = C.resolver(d / C.NOMBRE_TOQUES, d / C.NOMBRE_PIXELES, Z_CINTA, reserva_cada=4)
            self.assertEqual(cal.estado, 'medida')
            self.assertEqual(cal.errores['n_ajuste'] + cal.errores['n_reserva'], 15)
            self.assertLess(cal.errores['reserva_mm_max'], 2.5)
            self.assertLess(np.linalg.norm(inf['camara'].centro_mm - CENTRO), 15.)
            self.assertIn('error_cinta_mm', inf['tabla'][0])
            with self.assertRaisesRegex(ValueError, 'hay'):
                C.resolver(d / C.NOMBRE_TOQUES, d / C.NOMBRE_PIXELES, Z_CINTA, reserva_cada=4, max_mm=5.) if False else \
                    C.resolver(d / C.NOMBRE_TOQUES, d / 'no_existe.csv', Z_CINTA)

    def test_reserva_por_etiqueta_r(self):
        X, uv = puntos_sinteticos()
        with TemporaryDirectory() as t:
            d = Path(t)
            escribir_toques(d, X)
            txt = (d / C.NOMBRE_TOQUES).read_text(encoding='utf-8')
            for n in (4, 8, 12):
                txt = txt.replace(f'cal{n:02d},', f'cal{n:02d}r,')
            (d / C.NOMBRE_TOQUES).write_text(txt, encoding='utf-8')
            C._escribir_pixeles(d / C.NOMBRE_PIXELES, [[f'cal{i + 1:02d}' + ('r' if i + 1 in (4, 8, 12) else ''), f'{u:.2f}', f'{v:.2f}', 80, 1, '']
                                                       for i, (u, v) in enumerate(uv)])
            cal, _ = C.resolver(d / C.NOMBRE_TOQUES, d / C.NOMBRE_PIXELES, Z_CINTA)
            self.assertEqual(cal.errores['n_reserva'], 3)

    def test_capturar_y_redetectar_con_camara_falsa(self):
        X, _ = puntos_sinteticos(n=3)
        cam = camara_real()
        uv = C.base_a_pixel(cam, X)
        cuadros = []
        for u, v in uv:
            img = np.full((480, 640, 3), (120, 160, 190), np.uint8)
            cv2.circle(img, (int(round(u)), int(round(v))), 8, (0, 0, 220), -1)
            cuadros += [img] * 7
        perfil = {'captura': {'resolucion_px': [640, 480]}, 'fotometria': {}}
        with TemporaryDirectory() as t:
            d = Path(t)
            escribir_toques(d, X)
            n = C.capturar(perfil, d, puntos=3, camara=CamaraFalsa(cuadros), incluir_existentes=True, espera_s=0, sondeo_s=0, imprimir=lambda *_: None)
            self.assertEqual(n, 3)
            pix = C.leer_pixeles(d / C.NOMBRE_PIXELES)
            self.assertEqual(set(pix), {'cal01', 'cal02', 'cal03'})
            self.assertAlmostEqual(float(pix['cal02']['u']), uv[1, 0], delta=1.)
            self.assertTrue((d / C.CARPETA_PNG / 'cal01.png').is_file())
            (d / C.NOMBRE_PIXELES).unlink()
            self.assertEqual(C.redetectar(perfil, d, imprimir=lambda *_: None), 3)
            self.assertEqual(len(C.leer_pixeles(d / C.NOMBRE_PIXELES)), 3)


if __name__ == '__main__':
    unittest.main()
