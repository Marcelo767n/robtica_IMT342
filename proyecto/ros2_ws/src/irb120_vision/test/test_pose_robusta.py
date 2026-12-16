"""Pose robusta (pose_robusta.py), dibujo de la cara frontal (vista_cw.py) y medición (evaluar_cw.py). Sin salidas/, cámara ni ROS:
escena sintética con la cámara pinhole independiente de test_cinta_base."""
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest

import cv2
import numpy as np

from irb120_vision.cinta_base import calibrar
from irb120_vision.detector_cw import DetectorCW, ParametrosCW, VotoCW
from irb120_vision.pose_caja import Caja, ConfigAgarre, PoseCaja
from irb120_vision.pose_robusta import (ConfigRobusta, ConsensoPose, MedidaRobusta, MedidorPose, PoseRobusta, analizar_planta,
                                        cabe_en_pinza, medir_planta, retroproyectar)
from test_cinta_base import ALFA, ANCLA, Z_CAM, Z_CINTA, calib_ideal, pinhole, puntos_ruidosos

CAJA90 = Caja('caja_50x50x90', 50, 50, 90)
POLIGONO = [[120, 120], [520, 120], [520, 360], [120, 360]]


def planta_mm(forma, lado, giro, centro, ancho=None):
    ancho = ancho or lado
    if forma == 'cuadrado' or forma == 'rectangulo':
        p = [(-lado / 2, -ancho / 2), (lado / 2, -ancho / 2), (lado / 2, ancho / 2), (-lado / 2, ancho / 2)]
    elif forma == 'circulo':
        p = [(lado / 2 * math.cos(t), lado / 2 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 72, endpoint=False)]
    elif forma == 'hexagono':
        r = lado / math.sqrt(3)
        p = [(r * math.cos(t), r * math.sin(t)) for t in np.radians(np.arange(0, 360, 60))]
    else:
        r = lado / math.sqrt(3)
        p = [(r * math.cos(t), r * math.sin(t)) for t in np.radians((90, 210, 330))]
    a = math.radians(giro)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return np.asarray(p) @ R.T + np.asarray(centro)


def silueta_px(poly, alto):
    n = len(poly)
    P = np.vstack([np.c_[poly, np.full(n, Z_CINTA)], np.c_[poly, np.full(n, Z_CINTA + alto)]])
    return np.array([pinhole(p) for p in P])


def fondo_sintetico():
    tex = cv2.GaussianBlur(np.random.default_rng(3).integers(0, 255, (480, 640), dtype=np.uint8), (0, 0), 3).astype(np.int16) * 3
    return np.clip(np.array((100, 185, 215)) + ((tex - 128) // 8)[..., None], 0, 255).astype(np.uint8)


def escena(fondo, poly, alto, rng, ruido=1.5, color=(15, 15, 15)):
    img = fondo.copy()
    h = cv2.convexHull(silueta_px(poly, alto).astype(np.float32))
    cv2.fillConvexPoly(img, np.rint(h.reshape(-1, 2) * 16).astype(np.int32), color, cv2.LINE_AA, 4)
    img = cv2.GaussianBlur(img, (0, 0), 0.9)
    return np.clip(img.astype(np.float32) + rng.normal(0, ruido, img.shape), 0, 255).astype(np.uint8)


def params(**kw):
    return ParametrosCW(poligono_px=POLIGONO, area_min_px=1500, area_max_px=30000, **kw)


def wrap(a, m):
    return (a + m / 2) % m - m / 2


class PlantaTest(unittest.TestCase):
    def medir(self, forma, lado, giro, centro=(350., 20.), alto=90., ancho=None):
        cal = calib_ideal()
        poly = planta_mm(forma, lado, giro, centro, ancho)
        return medir_planta(cal, silueta_px(poly, alto), alto)

    def test_cuadrado_en_varios_giros_centro_yaw_y_ancho(self):
        for giro in (-45, -30, -10, 0, 5, 22, 40, 45):
            pl = self.medir('cuadrado', 50, giro)
            self.assertEqual(pl.forma, 'cuadrada', giro)
            self.assertLess(math.hypot(pl.centro_mm[0] - 350, pl.centro_mm[1] - 20), 1.0, giro)
            self.assertLess(abs(wrap(pl.yaw_deg - giro, 90)), 1.0, giro)
            self.assertAlmostEqual(pl.ancho_mm, 50, delta=1.5)
            self.assertEqual(pl.modulo_yaw, 90)

    def test_rectangulo_largo_ancho_y_modulo_180(self):
        pl = self.medir('rectangulo', 70, 25, ancho=50)
        self.assertEqual(pl.forma, 'rectangular')
        self.assertEqual(pl.modulo_yaw, 180)
        self.assertAlmostEqual(pl.largo_mm, 70, delta=1.5)
        self.assertAlmostEqual(pl.ancho_mm, 50, delta=1.5)
        self.assertLess(abs(wrap(pl.yaw_deg - 25, 180)), 1.0)

    def test_circulo_hexagono_y_triangulo(self):
        c = self.medir('circulo', 54, 0)
        self.assertEqual(c.forma, 'redonda')
        self.assertAlmostEqual(c.ancho_mm, 54, delta=1.5)
        self.assertTrue(c.entra, c.motivo)
        h = self.medir('hexagono', 52, 10)
        self.assertEqual(h.forma, 'poligonal')
        self.assertAlmostEqual(h.ancho_mm, 52, delta=1.5)
        t = self.medir('triangulo', 50, 0)
        self.assertFalse(t.entra)
        self.assertEqual(t.cierres, ())
        self.assertIn('sin agarre', t.motivo)

    def test_entra_o_no_con_la_incertidumbre(self):
        self.assertFalse(self.medir('cuadrado', 40, 0).entra)         # menos que la pinza cerrada + 1
        self.assertFalse(self.medir('cuadrado', 70, 0).entra)         # más que la pinza abierta - 2
        self.assertTrue(self.medir('cuadrado', 54, 0).entra)
        self.assertIn('mm', self.medir('cuadrado', 70, 0).motivo)

    def test_cabe_en_pinza_limites_e_incertidumbre(self):
        self.assertTrue(cabe_en_pinza(50., 0.)[0])                   # el cubo de 50 mm del catálogo sí cabe
        self.assertFalse(cabe_en_pinza(49.5, 0.)[0])
        self.assertTrue(cabe_en_pinza(58., 0.)[0])
        self.assertFalse(cabe_en_pinza(58.5, 0.)[0])
        self.assertTrue(cabe_en_pinza(54., 1.5)[0])
        ok, motivo = cabe_en_pinza(51., 1.5)                         # a menos de su incertidumbre del límite: NO cabe
        self.assertFalse(ok)
        self.assertIn('±', motivo)

    def test_planta_no_convexa_no_se_explica(self):
        cal = calib_ideal()
        poly = planta_mm('cuadrado', 50, 0, (350., 20.))
        sil = silueta_px(poly, 90)
        # silueta en L: se quita una esquina; la planta convexa retroproyectada no la explica
        h = cv2.convexHull(sil.astype(np.float32)).reshape(-1, 2)
        c = h.mean(0)
        hueco = np.array([c, c + [60, 0], c + [60, 60], c + [0, 60]])
        im = np.zeros((480, 640), np.uint8)
        cv2.fillConvexPoly(im, np.rint(h).astype(np.int32), 255)
        cv2.fillConvexPoly(im, np.rint(hueco).astype(np.int32), 0)
        cnt = max(cv2.findContours(im, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
        pl = medir_planta(cal, cnt, 90)
        self.assertLess(pl.iou, ConfigRobusta().iou_planta_min)

    def test_retroproyectar_devuelve_poligono_en_mm(self):
        cal = calib_ideal()
        p = retroproyectar(cal, silueta_px(planta_mm('cuadrado', 50, 0, (350., 20.)), 90), 90)
        self.assertGreaterEqual(len(p), 4)
        self.assertLess(abs(p.mean(0)[0] - 350), 1.5)


class ConsensoTest(unittest.TestCase):
    def medida(self, x, y, yaw, valida=True):
        p = PoseCaja('c', (50., 50., 90.), (x, y, 145.), 190., yaw, 90, 0.95, False, 'aristas')
        return MedidaRobusta(pose=p, motivos=[] if valida else ['dudosa'])

    def test_confirma_con_n_medidas_seguidas_y_da_la_mediana(self):
        c = ConsensoPose()
        rng = np.random.default_rng(0)
        est = None
        for k in range(10):
            est = c.actualizar(self.medida(500 + rng.normal(0, .1), 100 + rng.normal(0, .1), 12 + rng.normal(0, .2)), 1, 'k')
            self.assertEqual(est.confirmada, k == 9)
        self.assertAlmostEqual(est.pose.centro_base_mm[0], 500, delta=0.3)
        self.assertAlmostEqual(est.pose.yaw_deg, 12, delta=0.5)

    def test_una_medida_mala_reinicia(self):
        c = ConsensoPose()
        for _ in range(9):
            c.actualizar(self.medida(500, 100, 0), 1, 'k')
        est = c.actualizar(self.medida(500, 100, 0, valida=False), 1, 'k')
        self.assertFalse(est.confirmada)
        self.assertEqual(est.n, 0)
        for k in range(9):
            self.assertFalse(c.actualizar(self.medida(500, 100, 0), 1, 'k').confirmada)
        self.assertTrue(c.actualizar(self.medida(500, 100, 0), 1, 'k').confirmada)

    def test_salto_otra_pasada_y_calibracion_nueva_reinician(self):
        for cambio in ('salto', 'id', 'clave'):
            c = ConsensoPose()
            for _ in range(9):
                c.actualizar(self.medida(500, 100, 0), 1, 'k')
            est = c.actualizar(self.medida(503 if cambio == 'salto' else 500, 100, 0), 2 if cambio == 'id' else 1,
                               'otra' if cambio == 'clave' else 'k')
            self.assertFalse(est.confirmada, cambio)
            self.assertEqual(est.n, 1, cambio)

    def test_dispersion_grande_no_confirma(self):
        c = ConsensoPose()
        est = None
        for k in range(10):
            est = c.actualizar(self.medida(500 + 0.4 * k, 100, 0), 1, 'k')       # deriva lenta: sin saltos pero rango 3,6 mm
        self.assertFalse(est.confirmada)
        self.assertTrue(any('dispers' in m for m in est.motivos), est.motivos)

    def test_yaw_cerca_de_45_con_modulo_90(self):
        c = ConsensoPose()
        est = None
        for k in range(10):
            est = c.actualizar(self.medida(500, 100, 44.6 if k % 2 else -44.7), 1, 'k')
        self.assertTrue(est.confirmada, est.motivos)
        self.assertLess(abs(wrap(est.pose.yaw_deg - 45, 90)), 0.5)


class EscenaTest(unittest.TestCase):
    def setUp(self):
        self.cal = calib_ideal()
        self.fondo = fondo_sintetico()
        self.rng = np.random.default_rng(5)
        self.params = params()

    def deteccion(self, img, fondo=None):
        det = DetectorCW(self.params, self.fondo if fondo is None else fondo)
        for _ in range(2):
            r = det.procesar(img)
        return r

    def test_medida_de_un_cubo_50x50x90_error_pequeno_y_tiempo(self):
        med = MedidorPose(self.cal, [CAJA90], self.params, self.fondo)
        for giro in (-40, -12, 7, 33):
            poly = planta_mm('cuadrado', 50, giro, (352., 18.))
            img = escena(self.fondo, poly, 90, self.rng)
            r = self.deteccion(img)
            self.assertEqual(r.clase, 'negro', (giro, r.motivo))
            med.reiniciar()
            t = time.perf_counter()
            m = med.medir(img, r)
            ms = (time.perf_counter() - t) * 1e3
            self.assertTrue(m.valida, (giro, m.motivos))
            self.assertIn(m.origen, ('catalogo', 'tapa', 'cuadrado'))      # 15/12: la tapa se mide primero; abajo se exige la misma exactitud
            self.assertLess(math.hypot(m.pose.centro_base_mm[0] - 352, m.pose.centro_base_mm[1] - 18), 0.8, giro)
            self.assertLess(abs(wrap(m.pose.yaw_deg - giro, 90)), 1.0, giro)
            self.assertLess(ms, 100.,     # a 5 Hz hay 200 ms
                             f'{ms:.1f} ms')

    def test_otra_forma_sale_como_medida_propia_y_dice_si_entra(self):
        med = MedidorPose(self.cal, [CAJA90], self.params, self.fondo)
        poly = planta_mm('rectangulo', 70, 20, (352., 18.), ancho=54)
        img = escena(self.fondo, poly, 90, self.rng)
        m = med.medir(img, self.deteccion(img))
        self.assertEqual(m.origen, 'propia', m.motivos)
        self.assertTrue(m.valida, m.motivos)
        self.assertTrue(m.planta.entra)
        self.assertAlmostEqual(m.pose.dims_mm[1], 54, delta=1.5)
        self.assertAlmostEqual(m.pose.dims_mm[2], 90)
        self.assertEqual(m.pose.modulo_yaw, 180)

    def test_triangulo_no_da_pose_con_motivo(self):
        med = MedidorPose(self.cal, [CAJA90], self.params, self.fondo)
        img = escena(self.fondo, planta_mm('triangulo', 80, 10, (352., 18.)), 90, self.rng)
        r = self.deteccion(img)
        if r.clase in ('negro', 'blanco'):
            m = med.medir(img, r)
            self.assertIsNone(m.pose)
            self.assertTrue(any('sin agarre' in x for x in m.motivos), m.motivos)
        else:                                  # el relleno del triángulo (0,5) ya lo frena el detector: nunca llega a pose
            self.assertEqual((r.clase, r.motivo), ('no_seguro', 'relleno'))

    def test_sin_fondo_cuadro_repetido_e_iluminacion(self):
        poly = planta_mm('cuadrado', 50, 10, (352., 18.))
        img = escena(self.fondo, poly, 90, self.rng)
        r = self.deteccion(img)
        sin_fondo = MedidorPose(self.cal, [CAJA90], self.params, None).medir(img, r)
        self.assertTrue(any('fondo de referencia' in x for x in sin_fondo.motivos), sin_fondo.motivos)
        med = MedidorPose(self.cal, [CAJA90], self.params, self.fondo)
        self.assertTrue(med.medir(img, r).valida)
        self.assertTrue(any('repetido' in x for x in med.medir(img, r).motivos))       # el mismo cuadro dos veces
        med.reiniciar()
        oscura = np.clip(img.astype(np.float32) * 0.55, 0, 255).astype(np.uint8)
        self.assertTrue(any('iluminación' in x for x in med.medir(oscura, r).motivos))
        quemada = np.clip(img.astype(np.float32) * 1.9, 0, 255).astype(np.uint8)
        mq = med.medir(quemada, r).motivos
        self.assertTrue(any('iluminación' in x or 'quemada' in x for x in mq), mq)

    def test_borroso_y_caja_cortada_por_la_imagen(self):
        med = MedidorPose(self.cal, [CAJA90], self.params, self.fondo)
        img = escena(self.fondo, planta_mm('cuadrado', 50, 10, (352., 18.)), 90, self.rng)
        borrosa = cv2.GaussianBlur(img, (0, 0), 3.5)
        m = med.medir(borrosa, self.deteccion(borrosa))
        self.assertFalse(m.valida)
        self.assertTrue(any('borros' in x or 'bordes' in x for x in m.motivos), m.motivos)

    def test_consenso_completo_y_reinicios(self):
        pr = PoseRobusta(self.cal, [CAJA90], self.params, self.fondo)
        poly = planta_mm('cuadrado', 50, -20, (352., 18.))
        det, voto = DetectorCW(self.params, self.fondo), VotoCW(self.params)
        conf, ultimo = None, None
        for k in range(40):
            img = escena(self.fondo, poly, 90, self.rng)
            r = det.procesar(img)
            info = voto.actualizar(r)
            m, est = pr.paso(img, r, info['id'])
            if est.confirmada and conf is None:
                conf = k
            ultimo = est
        self.assertIsNotNone(conf)
        self.assertTrue(ultimo.confirmada)
        self.assertLess(math.hypot(ultimo.pose.centro_base_mm[0] - 352, ultimo.pose.centro_base_mm[1] - 18), 0.6)
        self.assertLess(abs(wrap(ultimo.pose.yaw_deg + 20, 90)), 0.8)
        # cambia la calibración: reinicia
        self.cal.fecha = 'otra'
        img = escena(self.fondo, poly, 90, self.rng)
        r = det.procesar(img)
        _, est = pr.paso(img, r, 1)
        self.assertFalse(est.confirmada)
        # cámara movida y otra clase: reinician
        _, est = pr.paso(img, r, 1, camara_movida=True)
        self.assertEqual(est.n, 0)

    def test_caja_blanca_con_las_mismas_garantias(self):
        med = MedidorPose(self.cal, [CAJA90], self.params, self.fondo)
        poly = planta_mm('cuadrado', 50, 15, (352., 18.))
        img = escena(self.fondo, poly, 90, self.rng, color=(235, 240, 240))
        r = self.deteccion(img)
        self.assertEqual(r.clase, 'blanco', r.motivo)
        m = med.medir(img, r)
        self.assertTrue(m.valida, m.motivos)
        self.assertLess(abs(wrap(m.pose.yaw_deg - 15, 90)), 1.0)

    def test_marco_sin_cierres_no_rompe_y_da_motivo(self):
        """15/12: tapa con marco pero sin dos caras paralelas: sin pose y con motivo (antes AttributeError y la vista se caía)."""
        med = MedidorPose(self.cal, [CAJA90], self.params, self.fondo)
        img = escena(self.fondo, planta_mm('cuadrado', 50, 15, (352., 18.)), 90, self.rng)

        def marco(m, *_):
            m.motivos.append('sin dirección de cierre medible')
            return True
        med._por_marco, med._por_tapa, med._por_cuadrado = marco, lambda *_: False, lambda *_: False      # sin la medida de la tapa, que ahora va primero
        m = med.medir(img, self.deteccion(img))
        self.assertIsNone(m.pose)
        self.assertFalse(m.valida)

    def test_sin_caja_no_hay_pose(self):
        med = MedidorPose(self.cal, [CAJA90], self.params, self.fondo)
        m = med.medir(self.fondo, self.deteccion(self.fondo))
        self.assertIsNone(m.pose)
        self.assertFalse(m.valida)


class DibujoTest(unittest.TestCase):
    def test_cara_frontal_tapa_y_lateral(self):
        from irb120_vision.vista_cw import cara_frontal
        cal = calib_ideal()
        pose = PoseCaja('c', (50., 50., 90.), (350., 20., Z_CINTA + 45), Z_CINTA + 90, 12., 90, 0.95, False)
        nombre, c3, px = cara_frontal(cal, pose)
        self.assertEqual(nombre, 'tapa')
        self.assertEqual(c3.shape, (4, 3))
        self.assertEqual(px.shape, (4, 2))
        np.testing.assert_allclose(c3[:, 2], Z_CINTA + 90)
        np.testing.assert_allclose(cal.base_a_pixel(c3), px, atol=1e-9)
        # prisma muy alto y fino lejos del eje óptico: una cara lateral mira más a la cámara que la tapa
        alto = cara_frontal(cal, PoseCaja('c', (10., 10., 380.), (150., -150., Z_CINTA + 190), Z_CINTA + 380, 0., 90, 1., False))
        self.assertTrue(alto[0].startswith('lateral'))
        self.assertEqual(alto[1].shape, (4, 3))
        # con una planta hexagonal hay una cara por arista
        hexa = planta_mm('hexagono', 50, 0, (350., 20.))
        n, c, _ = cara_frontal(cal, pose, hexa)
        self.assertIn(n.split()[0], ('tapa', 'lateral'))
        self.assertEqual(c.shape, (6, 3) if n == 'tapa' else (4, 3))

    def test_anotar_sin_pose_no_dibuja_caja_y_con_pose_si(self):
        from irb120_vision.vista_cw import anotar
        cal = calib_ideal()
        img = fondo_sintetico()
        estado = {'decision': 'negro'}
        sin = anotar(img, POLIGONO, None, estado, cal, None)
        pose = PoseCaja('c', (50., 50., 90.), (350., 20., Z_CINTA + 45), Z_CINTA + 90, 12., 90, 0.95, False)
        con = anotar(img, POLIGONO, None, estado, cal, pose, None, dict(confirmada=True, entra=True))
        pend = anotar(img, POLIGONO, None, estado, cal, pose, None, dict(confirmada=False, entra=False, motivo='demasiado ancha'))
        self.assertGreater(int(np.abs(con.astype(int) - sin.astype(int)).sum()), 5000)
        verde = lambda a: int(((a[..., 1] > 200) & (a[..., 0] < 120) & (a[..., 2] < 120)).sum())
        self.assertGreater(verde(con), verde(sin) + 20)
        self.assertGreater(verde(con), verde(pend))               # verde solo confirmada; ámbar si no
        self.assertEqual(con.shape, img.shape)

    def test_texto_largo_cabe_en_la_imagen(self):
        from irb120_vision.vista_cw import dibujar_cara
        cal = calib_ideal()
        v = fondo_sintetico()
        pose = PoseCaja('c', (50., 50., 90.), (350., 20., Z_CINTA + 45), Z_CINTA + 90, 12., 90, 0.95, False)
        dibujar_cara(v, cal, pose, False, None, False, 'motivo muy largo ' * 6, 'sin confirmar 3/10')


class SesionRobustaTest(unittest.TestCase):
    def test_estado_trae_cara_y_robusta_y_listo_solo_confirmada(self):
        from irb120_vision.vista_cw import SesionCW
        from test_pose_caja import IKFalso
        cal = calibrar(puntos_ruidosos(), Z_CINTA, Z_CAM, camara_xy_mm=ANCLA)
        fondo = fondo_sintetico()
        poly = planta_mm('cuadrado', 50, 12, (350., 20.))
        rng = np.random.default_rng(9)

        class Fuente:
            def siguiente(self_):
                time.sleep(0.01)
                return escena(fondo, poly, 90, rng)

            def cerrar(self_):
                pass
        with TemporaryDirectory() as d:
            ref = cv2.cvtColor(fondo, cv2.COLOR_BGR2GRAY)
            s = SesionCW(Fuente(), params(), d, cal, [CAJA90], ConfigAgarre(), ref, False, None, fondo)
            s.ik = IKFalso()
            hilo = threading.Thread(target=s.bucle, daemon=True)
            hilo.start()
            vio_pendiente = False
            try:
                t = time.monotonic()
                snap = None
                while time.monotonic() - t < 25:
                    snap = s.instantanea()
                    if snap['pose'] is not None and not snap['listo']:
                        vio_pendiente = vio_pendiente or any('consenso' in m for m in snap['motivos'])
                    if snap['listo'] or (snap['robusta'] is not None and snap['robusta'][1].confirmada):
                        break
                    time.sleep(0.1)
                est = s.estado()
            finally:
                s.parar.set()
                hilo.join(3)
        self.assertIsNotNone(snap['robusta'], snap['motivos'])
        self.assertTrue(snap['robusta'][1].confirmada, snap['motivos'])
        self.assertTrue(vio_pendiente)                            # antes de confirmar, `listo` estaba bloqueado por el consenso
        self.assertIsNotNone(est['cara'])
        self.assertEqual(set(est['cara']), {'nombre', 'centro', 'esquinas'})
        self.assertIsNotNone(est['robusta'])
        self.assertIn('pose', est)                                # las claves existentes siguen
        self.assertIn('motivos', est)


if __name__ == '__main__':
    unittest.main()
