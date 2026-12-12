"""Recalibración con marcadores ArUco (aruco_cw): imágenes sintéticas con una cámara conocida, sin cámara ni ROS."""
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from irb120_vision import aruco_cw as A
from irb120_vision.calib_robot import CamaraRobot, base_a_pixel, guardar_camara, cargar_camara, pixel_a_plano

Z_CINTA = 295.
F = 755.
# id: (X, Y, Z del centro, inclinación en grados sobre el eje X)
POSES = {0: (455., 20., 295., 0), 1: (560., 30., 295., 0), 2: (455., 110., 310., 0), 3: (555., 120., 310., 0),
         4: (460., 190., 295., 0), 5: (560., 190., 295., 6.)}
MARGEN_MM = 12.5


def camara(centro, mira):
    z = np.asarray(mira, float) - centro
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.])
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(z, x), z])
    return CamaraRobot(np.array([[F, 0, 320.], [0, F, 240.], [0, 0, 1]]), np.zeros(5), cv2.Rodrigues(R)[0],
                       (-R @ np.asarray(centro, float)).reshape(3, 1))


def esquinas_3d(id_, lado=50.):
    """Esquinas verdaderas (sup-izq, sup-der, inf-der, inf-izq) del cuadro negro, en base_link."""
    x, y, z, tilt = POSES[id_]
    t = math.radians(tilt)
    ex, ey = np.array([1., 0, 0]), np.array([0, math.cos(t), math.sin(t)])
    h = lado / 2.
    return np.array([[x, y, z] + a * ex + b * ey for a, b in ((-h, h), (h, h), (h, -h), (-h, -h))])


def imagen(cam, ids=tuple(POSES), seed=1):
    """Escena 640x480 gris con los marcadores (borde blanco de 12,5 mm) proyectados por `cam`, con algo de desenfoque y ruido."""
    img = np.full((480, 640, 3), 110, np.uint8)
    lado_px, tex = 240, 360
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for i in ids:
        m = np.full((tex, tex), 255, np.uint8)
        o = (tex - lado_px) // 2
        m[o:o + lado_px, o:o + lado_px] = cv2.aruco.generateImageMarker(dic, i, lado_px)
        k = (50. + 2 * MARGEN_MM) / 50.                      # el cuadro negro es 50 mm: la textura completa mide 75 mm
        E = esquinas_3d(i)
        c = E.mean(0)
        ext = c + (E - c) * k                                # esquinas de la textura completa (mismo plano)
        dst = base_a_pixel(cam, ext).astype(np.float32)
        src = np.float32([[0, 0], [tex, 0], [tex, tex], [0, tex]])
        M = cv2.getPerspectiveTransform(src, dst)
        cv2.warpPerspective(cv2.cvtColor(m, cv2.COLOR_GRAY2BGR), M, (640, 480), img, cv2.INTER_LINEAR, cv2.BORDER_TRANSPARENT)
    img = cv2.GaussianBlur(img, (3, 3), .6).astype(float)
    img += np.random.default_rng(seed).normal(0, 2., img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


CAM0 = camara([538., 294., 941.], [500., 105., 300.])
CAM1 = camara([508., 334., 951.], [510., 95., 300.])           # movida ~50 mm y unos grados


class TestDeteccion(unittest.TestCase):
    def test_detecta_los_seis_con_esquinas_subpixel(self):
        det = A.detectar(imagen(CAM0))
        self.assertEqual(sorted(det), list(range(6)))
        for i, c in det.items():
            real = base_a_pixel(CAM0, esquinas_3d(i))
            self.assertLess(np.abs(c - real).max(), 1., f'marcador {i}')

    def test_ignora_ids_fuera_de_rango(self):
        dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        m = cv2.aruco.generateImageMarker(dic, 20, 120)
        img = np.full((200, 200, 3), 255, np.uint8)
        img[40:160, 40:160] = m[:, :, None]
        self.assertEqual(A.detectar(img), {})


class TestRegistro(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.marc, cls.inf = A.registrar(CAM0, [imagen(CAM0, seed=s) for s in range(3)])

    def test_esquinas_xy_solo_con_pnp(self):
        """Sin alturas conocidas la altura sale del tamaño impreso (±8 mm a 700 mm): el XY queda en pocos mm."""
        self.assertEqual(sorted(self.marc), list(range(6)))
        errs = {i: np.linalg.norm((E - esquinas_3d(i))[:, :2], axis=1).max() for i, E in self.marc.items()}
        print(f'\n  registro solo PnP: XY máx {max(errs.values()):.2f} mm, Z máx {max(abs((E - esquinas_3d(i))[:, 2]).max() for i, E in self.marc.items()):.1f} mm')
        self.assertLess(max(errs.values()), 5., errs)

    def test_esquinas_en_1p5_mm_con_alturas_conocidas(self):
        marc, _ = A.registrar(CAM0, [imagen(CAM0)], alturas={i: p[2] for i, p in POSES.items() if not p[3]})
        errs = {i: np.linalg.norm((E - esquinas_3d(i))[:, :2], axis=1).max() for i, E in marc.items() if not POSES[i][3]}
        print(f'\n  registro con alturas: XY máx {max(errs.values()):.2f} mm')
        self.assertLess(max(errs.values()), 1.5, errs)

    def test_informe_altura_inclinacion_y_lado(self):
        t = {r['id']: r for r in self.inf['tabla']}
        self.assertAlmostEqual(t[1]['altura_mm'], 295., delta=10.)
        self.assertAlmostEqual(t[2]['altura_mm'], 310., delta=12.)
        self.assertAlmostEqual(t[5]['inclinacion_deg'], 6., delta=3.)
        for r in t.values():
            self.assertAlmostEqual(r['lado_mm'], 50., delta=1.)

    def test_menos_de_3_marcadores_se_rechaza(self):
        with self.assertRaisesRegex(ValueError, 'al menos 3'):
            A.registrar(CAM0, [imagen(CAM0, ids=(0, 1))])

    def test_con_3_marcadores_registra_y_recalibra(self):
        m3, _ = A.registrar(CAM0, [imagen(CAM0, ids=(0, 2, 5))])
        self.assertEqual(sorted(m3), [0, 2, 5])

    def test_guardar_y_cargar(self):
        with TemporaryDirectory() as d:
            ruta = A.guardar_marcadores(self.marc, Path(d) / A.NOMBRE_MARCADORES, self.inf, CAM0)
            m2 = A.cargar_marcadores(ruta)
        for i, E in self.marc.items():
            np.testing.assert_allclose(m2[i], E, atol=1e-9)


class TestRecalibrar(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.marc = A.registrar(CAM0, [imagen(CAM0)])[0]
        cls.img1 = imagen(CAM1, seed=7)
        cls.cam, cls.inf = A.recalibrar(CAM0.K, cls.marc, cls.img1)

    def test_recupera_la_camara_movida(self):
        self.assertLess(np.linalg.norm(self.cam.centro_mm - CAM1.centro_mm), 10.)
        self.assertLess(self.inf['rms_px'], 1.)
        uv = np.stack(np.meshgrid(np.linspace(100, 540, 6), np.linspace(80, 400, 5)), -1).reshape(-1, 2)
        e = np.linalg.norm(pixel_a_plano(self.cam, uv, Z_CINTA) - pixel_a_plano(CAM1, uv, Z_CINTA), axis=1)
        self.assertLess(np.nanmax(e), 2.)
        print(f'\n  centro óptico: error {np.linalg.norm(self.cam.centro_mm - CAM1.centro_mm):.2f} mm; '
              f'píxel→base z=295: máx {np.nanmax(e):.2f} mm; rms {self.inf["rms_px"]:.2f} px; '
              f'dejando uno fuera: máx {max(t["error_centro_mm"] for t in self.inf["tabla"]):.2f} mm')

    def test_error_dejando_un_marcador_fuera(self):
        self.assertEqual(len(self.inf['tabla']), 6)
        for t in self.inf['tabla']:
            self.assertLess(t['error_centro_mm'], 3., t)

    def test_a_cinta(self):
        cal = A.a_cinta(self.cam, Z_CINTA, self.inf)
        self.assertEqual(cal.estado, 'medida')
        self.assertEqual(cal.errores['n_reserva'], 6)
        verdad = pixel_a_plano(CAM1, np.array([[320., 240.]]), Z_CINTA)[0]
        self.assertLess(np.linalg.norm(cal.pixel_a_base([320., 240.]) - verdad), 2.)

    def test_menos_de_3_marcadores_se_rechaza(self):
        with self.assertRaisesRegex(ValueError, 'al menos 3'):
            A.recalibrar(CAM0.K, self.marc, imagen(CAM1, ids=(0, 4)))

    def test_rms_alto_se_rechaza(self):
        with self.assertRaises(ValueError):
            A.recalibrar(CAM0.K, self.marc, self.img1, max_rms_px=1e-4)

    def test_marcador_movido_se_descarta(self):
        malo = dict(self.marc)
        malo[3] = malo[3] + np.array([40., 25., 0])
        cam, inf = A.recalibrar(CAM0.K, malo, self.img1)
        self.assertEqual(inf['descartados'], [3])                  # RANSAC lo deja fuera y la cámara sigue bien
        self.assertLess(np.linalg.norm(cam.centro_mm - CAM1.centro_mm), 10.)
        self.assertGreater(max(t['error_centro_mm'] for t in inf['tabla']), 20.)


if __name__ == '__main__':
    unittest.main()
