"""17/12: lo que falló en la presentación del 16/12 al moverse la cámara. Cámaras y mesa sintéticas; sin cámara, robot ni sesión real."""
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from irb120_vision import ajuste_vistas as V
from irb120_vision import aruco_cw as A
from irb120_vision import luz_aruco as LA
from irb120_vision import zona_cw as Z
from irb120_vision.autocalib_aruco import AutoCalibAruco
from irb120_vision.calib_robot import CamaraRobot, base_a_pixel
from irb120_vision.cinta_base import ResultadoMovimiento
from irb120_vision.detector_cw import DetectorCW, ParametrosCW
from irb120_vision.pose_caja import Caja

K = np.array([[530., 0, 320], [0, 530., 240], [0, 0, 1]])
LENTE = np.array([-.06, 0, 0, 0, 0])
ZONA = [[620., 90.], [620., 190.], [455., 185.], [455., 85.]]
CAJA = Caja('caja', 50., 50., 90.)
MADERA, PAPEL, NEGRO = (125, 240, 235), (185, 252, 235), (18, 28, 26)


def camara(x=535., y=245., z=700., giro=(0., 0., 0.), dist=LENTE):
    """Mirando hacia abajo, con la imagen girada como en la mesa (X de base hacia la izquierda, Y hacia abajo)."""
    R = cv2.Rodrigues(np.array(giro, float))[0] @ np.array([[-1., 0, 0], [0, .94, -.34], [0, -.34, -.94]])
    return CamaraRobot(K, np.asarray(dist, float), cv2.Rodrigues(R)[0], (-R @ np.array([x, y, z])).reshape(3, 1), (640, 480))


def marcadores():
    q = V.cuadrado(50.)
    M = {0: q + [330., 205., 140.], 1: q + [730., 260., 120.], 3: q + [655., -30., 140.], 5: q + [530., 18., 262.]}
    M[3] = M[3] + np.array([[0, 0, 0], [0, 0, 3.], [0, 0, 0], [0, 0, 2.]])            # papel doblado
    return M


def ver(cam, M, ruido=.12, semilla=0):
    rng = np.random.default_rng(semilla)
    return {i: base_a_pixel(cam, E) + rng.normal(0, ruido, (4, 2)) for i, E in M.items()}


VISTAS = [(555., 205., 776., (0, 0, 0)), (535., 250., 694., (.02, 0, 0)), (520., 233., 695., (0, .05, .05)), (545., 271., 694., (-.05, -.04, 0)),
          (557., 246., 694., (0, -.05, -.02)), (536., 267., 693., (.04, 0, .03)), (500., 240., 730., (0, .08, 0))]


class AjusteConVariasVistas(unittest.TestCase):
    def test_encuentra_la_lente_y_endereza_los_marcadores(self):
        M, cams = marcadores(), [camara(x, y, z, g) for x, y, z, g in VISTAS]
        rng = np.random.default_rng(3)
        malos = {i: E @ cv2.Rodrigues(rng.normal(0, .08, 3))[0].T + rng.normal(0, 4., 3) + [0, 0, 6.] for i, E in M.items()}
        puntas = rng.uniform([440, 60, 300], [620, 200, 480], (40, 3))
        K0 = np.diag([515., 515., 1.]) + [[0, 0, 320], [0, 0, 240], [0, 0, 0]]
        R = V.ajustar([ver(c, M, semilla=k) for k, c in enumerate(cams)], malos, K0, puntas=(0, puntas, base_a_pixel(cams[0], puntas) + rng.normal(0, .8, (40, 2))))
        self.assertLess(R['rms_px'], .25)
        otra = camara(528., 225., 715., (.03, .03, -.04))                                # una posición que el ajuste no vio
        det = ver(otra, M, semilla=99)
        ids = sorted(det)

        def error_cw(marc, K_, d):
            rv, tv, _ = A._pnp(K_, d, np.vstack([marc[i] for i in ids]), np.vstack([det[i] for i in ids]))
            from irb120_vision.calib_robot import pixel_a_plano
            P = np.c_[np.array(ZONA), np.full(4, 385.)]
            return np.linalg.norm(pixel_a_plano(CamaraRobot(K_, d, rv, tv, (640, 480)), base_a_pixel(otra, P), 385.) - P[:, :2], axis=1).max()
        self.assertLess(error_cw(R['marcadores'], R['K'], R['dist']), 1.5)
        self.assertGreater(error_cw(malos, K0, np.zeros(5)), 3.)

    def test_vistas_repetidas_no_cuentan(self):
        M = marcadores()
        vs = [ver(camara(), M, semilla=k) for k in range(5)] + [ver(camara(500.), M)]
        self.assertEqual(V.distintas(vs), [0, 5])

    def test_lente_va_y_vuelve_con_los_marcadores(self):
        with tempfile.TemporaryDirectory() as d:
            r = A.guardar_marcadores(marcadores(), Path(d) / 'm.yaml')
            self.assertIsNone(A.cargar_lente(r)[0])
            A.guardar_marcadores(marcadores(), r, lente=(K, LENTE, 'x'))
            np.testing.assert_allclose(A.cargar_lente(r)[0], K)
            np.testing.assert_allclose(A.cargar_lente(r)[1], LENTE)


class MarcadorMovido(unittest.TestCase):
    def test_se_encuentra_y_no_se_acusa_a_nadie_si_todos_cuadran(self):
        M, c = marcadores(), camara()
        self.assertIsNone(A.marcador_movido(K, LENTE, M, ver(c, M)))
        corrido = {**M, 1: M[1] + [12., 5., 0.]}
        self.assertEqual(A.marcador_movido(K, LENTE, M, ver(c, corrido)), 1)
        tres = ver(c, corrido)
        del tres[0]
        self.assertIsNone(A.marcador_movido(K, LENTE, M, tres))                          # con 3 no se puede saber


class Deriva(unittest.TestCase):
    def test_los_aruco_mandan_sobre_la_correlacion(self):
        M, c = marcadores(), camara()
        a = AutoCalibAruco('/tmp', M, K, LENTE, 295., (640, 480), rms_px=.2)
        self.assertIsNone(a.deriva_px(ver(c, M)))                                       # sin cámara en uso no opina
        a.cam = c
        self.assertLess(a.deriva_px(ver(c, M)), .4)
        self.assertGreater(a.deriva_px(ver(camara(x=538.), M)), 1.2)                     # 3 mm de cámara ya se notan
        mano = ResultadoMovimiento(40., 40., 0., .9, True)
        self.assertTrue(a.corregir(mano).movida)
        a.movida = False
        self.assertFalse(a.corregir(mano).movida)
        a.movida = True
        self.assertTrue(a.corregir(ResultadoMovimiento(0., 0., 0., .01, False, False)).movida)


def _cal(cam):
    inf = {'ids': [0], 'rms_px': .2}
    P = np.array([[500., 100, 295], [560, 100, 295], [560, 160, 295], [500, 160, 295]])
    inf['ajuste'] = inf['reserva'] = (P, base_a_pixel(cam, P), list('abcd'))
    return A.a_cinta(cam, 295., inf, zona_mm=ZONA)


class ZonaSigueALaCamara(unittest.TestCase):
    def test_homografia_exacta_en_la_cw_con_lente_con_distorsion(self):
        c = camara()
        P = np.array([[x, y, z] for x in (480., 530., 590.) for y in (100., 140., 180.) for z in (295., 385.)])
        self.assertLess(np.linalg.norm(_cal(c).pixel_a_base(base_a_pixel(c, P), P[:, 2]) - P[:, :2], axis=1).max(), .8)

    def test_recuadro_y_areas_cambian_con_la_camara(self):
        alta, baja = _cal(camara(z=780.)), _cal(camara(z=695.))
        a, b = Z.medidas_caja(alta, ZONA, CAJA), Z.medidas_caja(baja, ZONA, CAJA)
        self.assertGreater(b[1] / a[1], 1.35)                                           # la misma caja se ve mucho más grande
        self.assertNotEqual(Z.poligono(alta, ZONA), Z.poligono(baja, ZONA))
        np.testing.assert_allclose(Z.zona_de_poligono(baja, Z.poligono(baja, ZONA)), ZONA, atol=1.5)

    def test_cw_fuera_de_la_imagen_se_dice(self):
        with self.assertRaisesRegex(ValueError, 'fuera de la imagen'):
            Z.poligono(_cal(camara()), [[x + 400., y] for x, y in ZONA])


def mesa(cam, brillo=0.):
    """Mesa gris clara, cinta de madera (con un brillo que depende de la cámara) y marcadores."""
    img = np.full((480, 640, 3), (150, 205, 195), np.uint8)
    P = np.array([[800., 60, 295], [800, 200, 295], [430, 200, 295], [430, 60, 295]])
    cv2.fillPoly(img, [np.int32(base_a_pixel(cam, P))], MADERA)
    if brillo:
        m = cv2.GaussianBlur(cv2.circle(np.zeros((480, 640), np.float32), (int(320 + brillo), 250), 60, 1., -1), (0, 0), 25)[..., None]
        img = np.clip(img + m * np.array([12., 15., 20.]), 0, 255).astype(np.uint8)
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for i, E in marcadores().items():
        g = cv2.aruco.generateImageMarker(dic, i, 120)
        c = (E - E.mean(0)) * 1.3 + E.mean(0)
        cv2.fillPoly(img, [np.int32(base_a_pixel(cam, c))], PAPEL)
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [120, 0], [120, 120], [0, 120]]), np.float32(base_a_pixel(cam, E)))
        g3 = np.where(g[..., None] > 0, np.uint8(PAPEL), np.uint8(NEGRO))
        dentro = cv2.warpPerspective(np.full((120, 120), 255, np.uint8), H, (640, 480)) > 127
        img[dentro] = cv2.warpPerspective(g3, H, (640, 480))[dentro]
    return cv2.GaussianBlur(img, (3, 3), 0)


def con_caja(img, cam, color, x=530., y=135.):
    q = np.array([[-25, -25], [25, -25], [25, 25], [-25, 25]]) + [x, y]
    s = base_a_pixel(cam, np.vstack([np.c_[q, np.full(4, h)] for h in (295., 385.)]))
    return cv2.fillPoly(img.copy(), [cv2.convexHull(np.int32(s))], color)


class ColorConLaCamaraMovida(unittest.TestCase):
    """El fondo es de otra posición de la cámara y el brillo de la lámpara está en otro sitio."""

    def setUp(self):
        self.antes, self.ahora = camara(), camara(520., 233., 695., (0, .05, .05))
        self.f0, self.f1 = mesa(self.antes, -60.), mesa(self.ahora, 70.)
        self.c0, self.c1 = _cal(self.antes), _cal(self.ahora)
        self.blanco = LA.blanco_papel(self.f1, A.detectar(self.f1))
        self.p = Z.parametros(ParametrosCW(balance_bgr=[1.603, 1., 1.136], L_negro_max=42, croma_negro_max=35), self.c1, ZONA, CAJA)
        self.fondo = Z.llevar_fondo(self.f0, self.c0, self.c1)

    def clase(self, img, fondo=None):
        return DetectorCW(self.p, self.fondo if fondo is None else fondo, confiado=True, blanco_papel=self.blanco, aproximado=True).procesar(img).clase

    def test_papel_de_referencia(self):
        np.testing.assert_allclose(self.blanco, PAPEL, atol=6)

    def test_vacia_negra_y_blanca(self):
        self.assertEqual(self.clase(self.f1), 'nada')
        self.assertEqual(self.clase(con_caja(self.f1, self.ahora, NEGRO)), 'negro')
        self.assertEqual(self.clase(con_caja(self.f1, self.ahora, PAPEL)), 'blanco')

    def test_caja_de_color_sigue_siendo_no_segura(self):
        self.assertEqual(self.clase(con_caja(self.f1, self.ahora, (40, 40, 200))), 'no_seguro')

    def test_cw_vacia_sin_mirar_el_fondo(self):
        pol = self.p.poligono_px
        self.assertTrue(LA.cw_vacia(self.f1, self.blanco, pol))
        for color in (NEGRO, PAPEL, (40, 40, 200)):
            self.assertFalse(LA.cw_vacia(con_caja(self.f1, self.ahora, color), self.blanco, pol))


if __name__ == '__main__':
    unittest.main()
