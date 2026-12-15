import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest

import cv2
import numpy as np

from irb120_vision.cinta_base import ResultadoMovimiento, calibrar, leer_puntos
from irb120_vision.detector_cw import ParametrosCW, ResultadoCW
from irb120_vision.pose_caja import (Caja, ConfigAgarre, PoseCaja, SuavizadorPose, cajas_desde_perfil, esquinas_caja,
                                     estimar_pose, motivos_bloqueo, objetivo_agarre, orientacion_tcp)
from test_cinta_base import ALFA, ANCLA, Z_CAM, Z_CINTA, calib_ideal, pinhole, puntos_ruidosos

CUBO = Caja('cubo_50', 50, 50, 50)
CAJA_60 = Caja('caja_60x50x80', 60, 50, 80)


def esquinas_reales(centro_xy, yaw, dims):
    """Esquinas proyectadas con el pinhole independiente de CalibracionCinta."""
    l, a, h = dims
    t = math.radians(yaw)
    R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
    pts = []
    for z in (Z_CINTA, Z_CINTA + h):
        for sx in (-1, 1):
            for sy in (-1, 1):
                pts.append(pinhole([*(np.asarray(centro_xy) + R @ [sx * l / 2, sy * a / 2]), z]))
    return np.array(pts)


def renderizar(centro_xy, yaw, dims, solo_tapa=False, erosion=0):
    """ResultadoCW sintético con la silueta de la caja (tapa + caras laterales visibles, o solo tapa)."""
    p = esquinas_reales(centro_xy, yaw, dims)
    p = p[4:] if solo_tapa else p
    im = np.zeros((480, 640), np.uint8)
    cv2.fillConvexPoly(im, np.rint(cv2.convexHull(p.astype(np.float32)).reshape(-1, 2) * 16).astype(np.int32), 255, cv2.LINE_8, 4)
    if erosion:
        im = cv2.erode(im, np.ones((3, 3), np.uint8), iterations=erosion)
    cnt = max(cv2.findContours(im, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
    m = cv2.moments(cnt)
    return ResultadoCW('negro', 'ok', int(cv2.contourArea(cnt)), (m['m10'] / m['m00'], m['m01'] / m['m00']), cv2.minAreaRect(cnt), 1.,
                       10., 5., cnt)


def dif_yaw(a, b, mod):
    return abs((a - b + mod / 2) % mod - mod / 2)


class PoseTest(unittest.TestCase):
    def comprobar(self, centro, yaw, caja, cajas, tol_pos=1.5, **kw):
        cal = calib_ideal()
        t = time.perf_counter()
        pose = estimar_pose(renderizar(centro, yaw, caja.dims, **kw), cal, cajas)
        ms = (time.perf_counter() - t) * 1e3
        self.assertEqual(pose.nombre, caja.nombre)
        self.assertFalse(pose.tamano_estimado)
        err = np.hypot(pose.centro_base_mm[0] - centro[0], pose.centro_base_mm[1] - centro[1])
        self.assertLess(err, tol_pos, f'posición {centro} yaw {yaw}: {err:.2f} mm')
        self.assertLess(dif_yaw(pose.yaw_deg, yaw, pose.modulo_yaw), 3., f'yaw {yaw}: {pose.yaw_deg}')
        self.assertAlmostEqual(pose.centro_base_mm[2], Z_CINTA + caja.alto / 2)
        self.assertAlmostEqual(pose.z_tapa_mm, Z_CINTA + caja.alto)
        self.assertGreater(pose.iou, .9)
        return pose, ms

    def test_cubo_varias_posiciones_y_yaws(self):
        tiempos = []
        for centro in ((350, 0), (260, 90), (440, -110), (300, -120), (420, 120)):
            for yaw in (0, 17, -33, 41, -44.5):
                tiempos.append(self.comprobar(centro, yaw, CUBO, [CUBO])[1])
        print(f'estimar_pose: mediana {np.median(tiempos):.1f} ms, máx {max(tiempos):.1f} ms')
        self.assertLess(np.median(tiempos), 15.)

    def test_solo_tapa(self):
        for centro, yaw in (((350, 0), 20), ((280, 100), -25), ((430, -100), 5)):
            pose, _ = self.comprobar(centro, yaw, CUBO, [CUBO], solo_tapa=True)
            if centro != (350, 0):  # cerca del centro de la imagen ambas siluetas casi coinciden
                self.assertEqual(pose.hipotesis, 'tapa')

    def test_silueta_completa_lejos_del_centro(self):
        pose, _ = self.comprobar((440, -100), 10, CUBO, [CUBO])
        self.assertEqual(pose.hipotesis, 'completa')

    def test_caja_60x50x80(self):
        for centro, yaw in (((350, 0), 0), ((300, 80), 35), ((420, -90), -60), ((360, 40), 80)):
            pose, _ = self.comprobar(centro, yaw, CAJA_60, [CUBO, CAJA_60])
            self.assertEqual(pose.modulo_yaw, 180)

    def test_silueta_con_borde_erosionado(self):
        self.comprobar((330, 40), 22, CUBO, [CUBO], tol_pos=2., erosion=1)

    def test_tamano_estimado_si_no_coincide(self):
        pose = estimar_pose(renderizar((350, 0), 10, (90, 70, 50)), calib_ideal(), [CUBO])
        self.assertTrue(pose.tamano_estimado)
        self.assertEqual(pose.hipotesis, 'minarea')
        self.assertEqual(pose.dims_mm[2], 50)
        self.assertLess(pose.iou, .7)
        self.assertGreater(pose.dims_mm[0], 80)

    def test_errores(self):
        with self.assertRaises(ValueError):
            estimar_pose(ResultadoCW(), calib_ideal(), [CUBO])
        with self.assertRaises(ValueError):
            Caja('x', 50, 0, 50)

    def test_esquinas_coinciden_con_pinhole(self):
        np.testing.assert_allclose(esquinas_caja(calib_ideal(), (300, 50), 25, CUBO.dims), esquinas_reales((300, 50), 25, CUBO.dims), atol=1e-6)

    def test_catalogo_del_perfil(self):
        self.assertEqual(cajas_desde_perfil({})[0].dims, (50., 50., 50.))
        c = cajas_desde_perfil({'cajas': [{'nombre': 'a', 'dimensiones_mm': [60, 50, 80]}]})
        self.assertEqual(c[0].alto, 80)
        for malo in ([], [{'nombre': 'a', 'dimensiones_mm': [1, 2]}], [{'nombre': 'a', 'dimensiones_mm': [1, 2, float('nan')]}],
                     [{'nombre': 'a', 'dimensiones_mm': [1, 2, 3]}, {'nombre': 'a', 'dimensiones_mm': [1, 2, 3]}]):
            with self.assertRaises(ValueError):
                cajas_desde_perfil({'cajas': malo})


def pose_de(yaw=0., dims=(50., 50., 50.), xy=(300., 100.), iou=.95, estimado=False, mod=90):
    return PoseCaja('c', dims, (*xy, Z_CINTA + dims[2] / 2), Z_CINTA + dims[2], yaw, mod, iou, estimado)


class SuavizadorTest(unittest.TestCase):
    def test_mediana_y_reinicio(self):
        s = SuavizadorPose(3)
        s.actualizar(pose_de(10, xy=(300, 100)), 1)
        s.actualizar(pose_de(12, xy=(302, 100)), 1)
        p = s.actualizar(pose_de(80, xy=(310, 100)), 1)  # 80° ≡ −10° módulo 90: no debe romper la mediana
        self.assertEqual(p.centro_base_mm[0], 302.)
        self.assertLess(dif_yaw(p.yaw_deg, 10, 90), 3)
        p = s.actualizar(pose_de(40, xy=(500, 0)), 2)
        self.assertEqual(p.centro_base_mm[0], 500.)
        self.assertEqual(len(s.poses), 1)

    def test_yaw_en_el_corte_del_modulo(self):
        s = SuavizadorPose(5)
        for y in (44, -44, 45, -45, 43):
            p = s.actualizar(pose_de(y), 1)
        self.assertLess(dif_yaw(p.yaw_deg, 45, 90), 2)


class IKFalso:
    """Alcanza solo si la inclinación de la herramienta es suficiente y el yaw TCP queda en un semiplano."""

    def __init__(self, inclinacion_min=0., yaw_max=None, nunca=False):
        self.min, self.yaw_max, self.nunca, self.llamadas = inclinacion_min, yaw_max, nunca, []

    def __call__(self, pose):
        self.llamadas.append(pose)
        r, p, y = pose[3:]
        R = _Rz(y) @ _Ry(p) @ _Rx(r)
        z = R[:, 2]
        inclinada = math.degrees(math.acos(max(-1, min(1, -z[2]))))
        ok = not self.nunca and inclinada >= self.min - 1e-6 and (self.yaw_max is None or abs((y + 180) % 360 - 180) <= self.yaw_max)
        return ok, 'ok' if ok else 'fuera'


def _Rz(a):
    a = math.radians(a)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def _Ry(a):
    a = math.radians(a)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def _Rx(a):
    a = math.radians(a)
    return np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])


class AgarreTest(unittest.TestCase):
    def test_alturas_y_orientacion(self):
        ik = IKFalso()
        ag = objetivo_agarre(pose_de(20), ConfigAgarre(), ik)
        self.assertTrue(ag.alcanzable)
        # las puntas están 18 mm más allá del TCP (168 − 150): el TCP queda 18 mm más arriba
        self.assertAlmostEqual(ag.pose_aproximacion[2], Z_CINTA + 50 + 80 + 18)
        self.assertAlmostEqual(ag.pose_agarre[2], Z_CINTA + 50 - 25 + 18)
        np.testing.assert_allclose(ag.pose_agarre[:2], (300., 100.), atol=1e-6)
        self.assertEqual(ag.pose_agarre[3:], (180., 0., 20.))
        self.assertFalse(ag.z_limitada)
        self.assertTrue(ag.cabe_en_pinza)

    def test_equivalentes_de_yaw(self):
        # yaw 70° ≡ −20° (módulo 90): con el IK limitado a |yaw| ≤ 30 hay que usar el equivalente
        ag = objetivo_agarre(pose_de(70), ConfigAgarre(), IKFalso(yaw_max=30))
        self.assertTrue(ag.alcanzable)
        self.assertAlmostEqual(ag.yaw_tcp_deg, -20., places=4)
        # rectángulo módulo 180: 100° ≡ −80°; ningún equivalente cabe en ±30
        ag = objetivo_agarre(pose_de(100, dims=(60., 50., 80.), mod=180), ConfigAgarre(), IKFalso(yaw_max=30))
        self.assertFalse(ag.alcanzable)
        ag = objetivo_agarre(pose_de(170, dims=(60., 50., 80.), mod=180), ConfigAgarre(), IKFalso(yaw_max=30))
        self.assertAlmostEqual(ag.yaw_tcp_deg, -10., places=4)
        # el más cercano a la referencia gana cuando todos son alcanzables
        ag = objetivo_agarre(pose_de(80), ConfigAgarre(), IKFalso())
        self.assertAlmostEqual(ag.yaw_tcp_deg, -10., places=4)

    def test_inclinaciones_en_orden(self):
        ik = IKFalso(inclinacion_min=8)
        ag = objetivo_agarre(pose_de(0), ConfigAgarre(inclinaciones_deg=[0, 5, 10, 20]), ik)
        self.assertTrue(ag.alcanzable)
        self.assertEqual(ag.inclinacion_deg, 10.)
        ag = objetivo_agarre(pose_de(0), ConfigAgarre(), IKFalso(inclinacion_min=8))
        self.assertFalse(ag.alcanzable)
        self.assertFalse(ag.alcanzable_aprox)
        self.assertIn('no evaluada', ag.veredicto_agarre)

    def test_inclinacion_hacia_afuera(self):
        cfg = ConfigAgarre()
        for x, y in ((300, 100), (-200, 150), (0, 250)):
            r, p, yw = orientacion_tcp(cfg, 0., x, y, 15.)
            z = (_Rz(yw) @ _Ry(p) @ _Rx(r))[:, 2]
            radial = np.array([x, y]) / math.hypot(x, y)
            self.assertAlmostEqual(math.degrees(math.acos(-z[2])), 15., places=4)
            self.assertGreater(z[:2] @ radial, 0.2)
            self.assertAlmostEqual(abs(z[0] * radial[1] - z[1] * radial[0]), 0., places=6)

    def test_seguridad_z_minima(self):
        ag = objetivo_agarre(pose_de(0, dims=(50., 50., 30.)), ConfigAgarre(), IKFalso())
        self.assertAlmostEqual(ag.pose_agarre[2], Z_CINTA + 15. + 18.)  # 30 − 25 = 5 < holgura 15
        self.assertTrue(ag.z_limitada)
        ag = objetivo_agarre(pose_de(0), ConfigAgarre(profundidad_mm=60, holgura_cinta_mm=20), IKFalso())
        self.assertAlmostEqual(ag.pose_agarre[2], Z_CINTA + 20. + 18.)
        for ag in (objetivo_agarre(pose_de(0, dims=(50., 50., h)), ConfigAgarre(), IKFalso(nunca=True)) for h in (10., 20., 40., 80.)):
            self.assertGreaterEqual(ag.pose_agarre[2], Z_CINTA + 15. + 18. - 1e-6)

    def test_ninguna_punta_baja_de_la_holgura(self):
        for inc in (0., 15., 30., 45.):
            for yaw in (-40., 0., 25.):
                cfg = ConfigAgarre(inclinaciones_deg=[inc], profundidad_mm=60)
                ag = objetivo_agarre(pose_de(yaw), cfg, IKFalso())
                x, y, z, ro, pi, ya = ag.pose_agarre
                R = _Rz(ya) @ _Ry(pi) @ _Rx(ro)
                puntas = [np.array([x, y, z]) + R @ np.array([sx * 10., sy * 36.6, 18.]) for sx in (-1, 1) for sy in (-1, 1)]
                self.assertAlmostEqual(min(q[2] for q in puntas), Z_CINTA + 15., places=3)
                np.testing.assert_allclose(np.mean(puntas, 0)[:2], (300., 100.), atol=1e-3)   # centradas en la caja

    def test_cabe_en_la_pinza(self):
        for lado, esperado in ((49., False), (49.5, False), (49.99, False), (50., True), (58., True), (58.5, False), (60., False)):
            ag = objetivo_agarre(pose_de(dims=(70., lado, 50.), mod=180), ConfigAgarre(), IKFalso())
            self.assertEqual(ag.cabe_en_pinza, esperado, lado)
            self.assertEqual(ag.ancho_cierre_mm, lado)
        ag = objetivo_agarre(pose_de(dims=(50., 70., 50.), mod=180, yaw=10), ConfigAgarre(), IKFalso())
        self.assertAlmostEqual(abs(ag.yaw_tcp_deg), 80., places=4)  # el cierre queda sobre el lado menor

    def test_config_del_perfil(self):
        c = ConfigAgarre.desde_perfil({'agarre': {'aproximacion_mm': 100, 'inclinaciones_deg': [0, 10], 'pinza_abierta_mm': 62}})
        self.assertEqual((c.aproximacion_mm, c.inclinaciones_deg, c.pinza_abierta_mm), (100, (0., 10.), 62))
        self.assertEqual(ConfigAgarre.desde_perfil({}).rpy_deg, (180., 0., 0.))
        for malo in ({'x': 1}, {'aproximacion_mm': -1}, {'inclinaciones_deg': []}, {'rpy_deg': [1, 2]},
                     {'pinza_cerrada_mm': 59}, {'inclinaciones_deg': [90]}, {'profundidad_mm': float('nan')}):
            with self.assertRaises(ValueError, msg=str(malo)):
                ConfigAgarre.desde_perfil({'agarre': malo})


class BloqueoTest(unittest.TestCase):
    def setUp(self):
        from irb120_vision.cinta_base import calibrar
        from test_cinta_base import puntos_ruidosos
        self.prov, self.med = calib_ideal(), calibrar(puntos_ruidosos(), Z_CINTA, Z_CAM)
        self.pose = pose_de(10)
        self.ag = objetivo_agarre(self.pose, ConfigAgarre(), IKFalso())
        self.quieta = ResultadoMovimiento(.2, 0, 0, .5, False)

    def motivos(self, **kw):
        base = dict(calib=self.med, pose=self.pose, agarre=self.ag, clase='negro', detenido=True, edad_s=.2, movimiento=self.quieta)
        base.update(kw)
        return motivos_bloqueo(base.pop('calib'), base.pop('pose'), base.pop('agarre'), **base)

    def test_sin_bloqueos(self):
        self.assertEqual(self.motivos(), [])

    def test_provisional_y_simulado(self):
        self.assertTrue(any('provisional' in m for m in self.motivos(calib=self.prov)))
        self.assertEqual(self.motivos(calib=self.prov, simulado=True), [])

    def test_cada_motivo(self):
        casos = {
            'movida': dict(movimiento=ResultadoMovimiento(8., 8, 0, .5, True)),
            'sin verificar': dict(movimiento=None),
            'textura': dict(movimiento=ResultadoMovimiento(400., 0, 0, 0., False, False)),
            'color': dict(clase='blanco'),
            'detenido': dict(detenido=False),
            'vieja': dict(edad_s=1.5),
            'estimado': dict(pose=pose_de(estimado=True)),
            'IoU': dict(pose=pose_de(iou=.6)),
            'IK no disponible': dict(ik_disponible=False, agarre=None),
            'sin pose': dict(pose=None, agarre=None),
        }
        for clave, kw in casos.items():
            self.assertTrue(any(clave in m for m in self.motivos(**kw)), clave)
        self.assertTrue(any('no cabe' in m for m in self.motivos(
            agarre=objetivo_agarre(pose_de(dims=(45., 40., 50.), mod=180), ConfigAgarre(), IKFalso()))))  # ni el ancho ni el largo caben
        self.assertTrue(any('alcanzable' in m for m in self.motivos(agarre=objetivo_agarre(self.pose, ConfigAgarre(), IKFalso(nunca=True)))))


class FuenteFalsa:
    """Cámara sintética: cubo negro sobre fondo amarillo en la pose dada."""

    def __init__(self, centro=(350, 20), yaw=15):
        p = esquinas_reales(centro, yaw, CUBO.dims).astype(np.float32)
        tex = cv2.GaussianBlur(np.random.default_rng(3).integers(0, 255, (480, 640), dtype=np.uint8), (0, 0), 3).astype(np.int16) * 3
        self.img = np.clip(np.array((100, 185, 215)) + ((tex - 128) // 8)[..., None], 0, 255).astype(np.uint8)
        cv2.fillConvexPoly(self.img, np.rint(cv2.convexHull(p).reshape(-1, 2) * 16).astype(np.int32), (15, 15, 15), cv2.LINE_8, 4)

    def siguiente(self):
        time.sleep(0.01)
        return self.img.copy()

    def cerrar(self):
        pass


class SesionTest(unittest.TestCase):
    def sesion(self, d, calib, referencia=None, ik='falso', **kw):
        from irb120_vision.vista_cw import SesionCW
        params = ParametrosCW(poligono_px=[[100, 150], [540, 150], [540, 340], [100, 340]], area_min_px=1500, area_max_px=14000)
        s = SesionCW(FuenteFalsa(), params, d, calib, [CUBO], ConfigAgarre(), referencia, **kw)
        s.ik = IKFalso() if ik == 'falso' else None
        return s

    def correr(self, s, hasta, maximo=8.):
        hilo = threading.Thread(target=s.bucle, daemon=True)
        hilo.start()
        t = time.monotonic()
        try:
            while time.monotonic() - t < maximo:
                snap = s.instantanea()
                if hasta(snap):
                    return snap
                time.sleep(0.05)
            self.fail(f'no se cumplió la condición: {dict(s.instantanea())}')
        finally:
            s.parar.set()
            hilo.join(3)

    def test_pose_provisional_bloquea(self):
        with TemporaryDirectory() as d:
            s = self.sesion(d, calib_ideal())
            snap = self.correr(s, lambda n: n['pose'] is not None and n['decision'].get('detenido'))
            self.assertEqual(snap['decision']['decision'], 'negro')
            self.assertLess(np.hypot(snap['pose'].centro_base_mm[0] - 350, snap['pose'].centro_base_mm[1] - 20), 2.)
            self.assertTrue(snap['agarre'].alcanzable)
            self.assertFalse(snap['listo'])
            self.assertTrue(any('provisional' in m for m in snap['motivos']))
            self.assertEqual(snap['cuadro'].shape, (480, 640, 3))
            self.assertFalse(snap['cuadro'].flags.writeable)
            with self.assertRaises(TypeError):
                snap['pose'] = None
            self.assertGreater(snap['sello'], 0)
            self.assertTrue(json.dumps(s.estado()))

    def test_sin_bloqueos_con_calibracion_medida_y_referencia(self):
        with TemporaryDirectory() as d:
            ref = cv2.cvtColor(FuenteFalsa().img, cv2.COLOR_BGR2GRAY)
            # robusta=False: esta prueba es del camino de pose clásico; la pose robusta (consenso de 10 medidas, fondo) se prueba
            # en test_pose_robusta.py
            s = self.sesion(d, calibrar(puntos_ruidosos(), Z_CINTA, Z_CAM, camara_xy_mm=ANCLA), ref, robusta=False)
            snap = self.correr(s, lambda n: n['pose'] is not None and n['decision'].get('detenido') and n['movimiento'] is not None)
            self.assertEqual(snap['motivos'], (), snap['motivos'])
            self.assertTrue(snap['listo'])

    def test_sin_ik_bloquea_y_sin_calibracion(self):
        with TemporaryDirectory() as d:
            s = self.sesion(d, calib_ideal(), ik=None)
            snap = self.correr(s, lambda n: n['pose'] is not None)
            self.assertIsNone(snap['agarre'])
            self.assertTrue(any('IK no disponible' in m for m in snap['motivos']))
            s = self.sesion(d, None)
            snap = self.correr(s, lambda n: n['resultado'] is not None and n['resultado'].clase == 'negro')
            self.assertIsNone(snap['pose'])
            self.assertTrue(any('calibración' in m for m in snap['motivos']))

    def test_modo_puntos(self):
        with TemporaryDirectory() as d:
            s = self.sesion(d, None)
            s.dim = (640, 480)
            self.assertIn('añadido', s.manejar('/punto', {'u': ['100.5'], 'v': ['200'], 'x': ['300'], 'y': ['-20.5'], 'uso': ['ajuste']}))
            self.assertIn('No se añadió', s.manejar('/punto', {'u': ['100'], 'v': ['200'], 'x': ['300'], 'y': ['1'], 'uso': ['otro']}))
            self.assertIn('No se añadió', s.manejar('/punto', {'u': ['900'], 'v': ['200'], 'x': ['300'], 'y': ['1'], 'uso': ['reserva']}))
            self.assertEqual(leer_puntos(Path(d) / 'puntos_cinta.csv'), [(100.5, 200., 300., -20.5, 'ajuste')])
            self.assertEqual(s.estado()['puntos'], 1)


if __name__ == '__main__':
    unittest.main()
