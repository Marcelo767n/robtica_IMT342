"""Pruebas de la visión de seguimiento EGM: trayectoria simulada, caja, ArUco, calibración y fuentes (sin ROS ni cv2)."""
import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from irb120_control.vision import calibracion, fuentes, marcador
from irb120_control.vision.fuentes import CajaSegura, TrayectoriaSimulada
from irb120_control.vision.seguimiento import Nucleo


def cfg():
    return fuentes.cargar_config()


def alcanzable(xyz, rpy, margen=10.):
    """¿Hay alguna rama de la IK de Pieper del proyecto a ≥ `margen`° de todos los límites articulares?"""
    from irb120_control.panel.cinematica import solve_pose
    from irb120_control.rws_j6 import LIMITS
    r = solve_pose([v * 1000. for v in xyz] + list(rpy), [0, 0, 0, 0, 30, 0])
    return any(x['q'] and all(lo + margen <= v <= hi - margen for v, (lo, hi) in zip(x['q'], LIMITS))
               for x in r['ramas'])


class Reloj:
    def __init__(self):
        self.t = 10.

    def __call__(self):
        return self.t


class TestTrayectoria(unittest.TestCase):
    def setUp(self):
        self.cfg = cfg()
        self.caja = CajaSegura.desde_config(self.cfg['caja_segura'])
        self.rpy = self.cfg['orientacion_rpy_deg']

    def test_caja_respeta_altura_minima_del_proyecto(self):
        self.assertGreaterEqual(self.caja.z[0], .479)

    def test_formas_dentro_de_caja_y_alcanzables(self):
        s = self.cfg['simulado']
        for forma in fuentes.FORMAS:
            tr = TrayectoriaSimulada(self.caja, forma, s['centro'], s['periodo_s'], s['radio_m'], s['amplitud_m'], 3)
            previo = None
            for k in range(0, 121):                      # un periodo cada 0,1 s
                p = tr.punto(k * s['periodo_s'] / 120)
                self.assertTrue(self.caja.contiene(p), (forma, k, p))
                self.assertTrue(alcanzable(p, self.rpy), (forma, k, p))
                if previo:                               # suave: < 2 cm entre muestras de 0,1 s
                    self.assertLess(math.dist(p, previo), .02, (forma, k))
                previo = p

    def test_trayectoria_por_defecto_sin_recorte(self):
        """El círculo y el ocho por defecto caben en la caja SIN que el recorte los deforme."""
        s = self.cfg['simulado']
        for forma in ('circulo', 'ocho'):
            tr = TrayectoriaSimulada(self.caja, forma, s['centro'], s['periodo_s'], s['radio_m'], s['amplitud_m'])
            for k in range(100):
                t = k * s['periodo_s'] / 100
                w = 2 * math.pi * t / s['periodo_s']
                if forma == 'circulo':
                    esperado = (s['centro'][0] + s['radio_m'] * math.cos(w), s['centro'][1] + s['radio_m'] * math.sin(w),
                                s['centro'][2])
                else:
                    esperado = (s['centro'][0], s['centro'][1] + s['amplitud_m'][0] * math.sin(w),
                                s['centro'][2] + s['amplitud_m'][1] * math.sin(2 * w))
                self.assertLess(math.dist(tr.punto(t), esperado), 1e-9)

    def test_caja_completa_alcanzable(self):
        """Las esquinas y el centro de la caja segura son alcanzables con la orientación fija."""
        c = self.caja
        for x in c.x:
            for y in c.y:
                for z in c.z:
                    self.assertTrue(alcanzable((x, y, z), self.rpy), (x, y, z))

    def test_forma_invalida(self):
        with self.assertRaises(ValueError):
            TrayectoriaSimulada(self.caja, 'espiral')

    def test_orientacion_coincide_con_hito2(self):
        from irb120_control.panel.cinematica import kinematics
        np_, _, _, tr = kinematics()
        R = tr.rpy_to_matrix(*np_.deg2rad(self.rpy))
        self.assertTrue(np.allclose(R, fuentes.matriz_desde_rpy(*self.rpy), atol=1e-9))
        q = fuentes.cuaternion_desde_rpy(*self.rpy)
        self.assertTrue(np.allclose(tr.quaternion_to_matrix(*q), R, atol=1e-9))


class TestCaja(unittest.TestCase):
    def test_recorte(self):
        caja = CajaSegura((.3, .4), (-.1, .1), (.48, .56))
        self.assertEqual(caja.recortar((1, -1, 0)), (.4, -.1, .48))
        self.assertEqual(caja.recortar((.35, 0., .5)), (.35, 0., .5))
        for malo in ((math.nan, 0, .5), (0, math.inf, .5), (0, 0)):
            with self.assertRaises(ValueError):
                caja.recortar(malo)


class TestMarcador(unittest.TestCase):
    K = calibracion.matriz_k(600., 610., 320., 240.)

    def test_pose_plana_con_datos_sinteticos(self):
        R = fuentes.matriz_desde_rpy(200., -15., 20.)          # marcador inclinado
        t = np.array([.05, -.03, .6])
        px = marcador.proyectar(R, t, self.K, marcador.esquinas_marcador(.05))
        R2, t2 = marcador.pose_plana(px, self.K, .05)
        self.assertTrue(np.allclose(t2, t, atol=1e-6), t2)
        self.assertTrue(np.allclose(R2, R, atol=1e-5))

    def test_pose_marcador_sin_cv2_usa_numpy(self):
        R = np.eye(3)
        t = np.array([0., 0., .5])
        px = marcador.proyectar(R, t, self.K, marcador.esquinas_marcador(.04))
        _, t2 = marcador.pose_marcador(None, px, self.K, [], .04)
        self.assertTrue(np.allclose(t2, t, atol=1e-6))

    def test_objetivo_en_base_con_desfase_y_recorte(self):
        caja = CajaSegura((.3, .5), (-.2, .2), (.479, .6))
        T = np.eye(4)
        T[:3, :3] = fuentes.matriz_desde_rpy(0, 0, 90.)        # cámara girada 90° sobre z
        T[:3, 3] = [.4, 0., .3]
        obj, marca = marcador.objetivo_desde_pose(T, [.1, .0, .0], .15, caja)
        self.assertTrue(np.allclose(marca, [.4, .1, .3], atol=1e-9))
        self.assertTrue(np.allclose(obj, [.4, .1, .479], atol=1e-9))     # z .45 recortado a .479
        fuera, _ = marcador.objetivo_desde_pose(T, [5., 5., 5.], .15, caja)
        self.assertTrue(caja.contiene(fuera))

    def test_sin_cv2_no_falla_y_avisa(self):
        n = Nucleo(cfg(), 'marcador', usar_cv2=False)
        self.assertIsNone(n.paso())
        e = n.estado()
        self.assertEqual((e['fuente'], e['detectado'], e['hz']), ('marcador', False, 0.))
        self.assertIn('opencv', e['mensaje'].lower())
        self.assertIn('pip install', e['mensaje'])
        n.cerrar()


class TestCalibracion(unittest.TestCase):
    def test_kabsch_recupera_la_transformacion(self):
        gen = np.random.default_rng(0)
        T = np.eye(4)
        T[:3, :3] = fuentes.matriz_desde_rpy(10., -25., 130.)
        T[:3, 3] = [.3, -.1, .8]
        cam = gen.uniform(-.3, .3, (8, 3))
        base = cam @ T[:3, :3].T + T[:3, 3]
        est = calibracion.kabsch(cam, base)
        self.assertTrue(np.allclose(est, T, atol=1e-9))
        self.assertLess(calibracion.error_rms(est, cam, base), 1e-9)
        with self.assertRaises(ValueError):
            calibracion.kabsch(cam[:2], base[:2])

    def test_yaml_ida_y_vuelta(self):
        T = np.eye(4)
        T[:3, :3] = fuentes.matriz_desde_rpy(20., 30., -40.)
        T[:3, 3] = [.1, .2, .3]
        K = calibracion.matriz_k(500., 505., 300., 200.)
        with tempfile.TemporaryDirectory() as d:
            ruta = Path(d) / 'c.yaml'
            ruta.write_text(calibracion.volcar(T, K, [0.1, 0, 0, 0, 0]), encoding='utf-8')
            c = calibracion.cargar(ruta)
        self.assertTrue(c.calibrado)
        self.assertTrue(np.allclose(c.T_base_cam, T, atol=1e-9))
        self.assertTrue(np.allclose(c.K, K))

    def test_calcular_desde_puntos_y_plantilla_pendiente(self):
        pts = [{'cam': [0, 0, 0], 'base': [1, 0, 0]}, {'cam': [1, 0, 0], 'base': [1, 1, 0]},
               {'cam': [0, 1, 0], 'base': [0, 0, 0]}, {'cam': [0, 0, 1], 'base': [1, 0, 1]}]
        T, rms, _, _ = calibracion.calcular({'puntos': pts})
        self.assertLess(rms, 1e-9)
        self.assertTrue(np.allclose(T[:3, 3], [1, 0, 0], atol=1e-9))
        with self.assertRaises(ValueError):
            calibracion.calcular({'puntos': pts[:2]})
        self.assertIn('calibrado: false', calibracion.PLANTILLA)
        self.assertFalse(calibracion.cargar('calibracion_camara.yaml').calibrado)   # archivo del repo: PENDIENTE


class TestNucleo(unittest.TestCase):
    def test_simulado_publica_y_mide_tasa(self):
        reloj = Reloj()
        n = Nucleo(cfg(), 'simulado', reloj)
        for _ in range(31):
            salida = n.paso()
            reloj.t += 1 / 30
        (xyz, q) = salida
        self.assertTrue(n.caja.contiene(xyz))
        self.assertAlmostEqual(math.sqrt(sum(v * v for v in q)), 1., places=9)
        e = n.estado()
        self.assertTrue(e['detectado'])
        self.assertAlmostEqual(e['hz'], 30., delta=.1)
        json.dumps(e)

    def test_manual_retiene_y_recorta(self):
        n = Nucleo(cfg(), 'manual')
        self.assertIsNone(n.paso())
        self.assertFalse(n.estado()['detectado'])
        self.assertIsNone(n.punto_manual((.37, .05, .5)))
        self.assertEqual(n.paso()[0], (.37, .05, .5))
        self.assertEqual(n.paso()[0], (.37, .05, .5))                    # lo mantiene
        self.assertIn('recortado', n.punto_manual((2., 2., 0.)))
        self.assertTrue(n.caja.contiene(n.paso()[0]))
        self.assertIn('Marco', n.punto_manual((.37, 0, .5), 'map'))
        self.assertTrue(n.caja.contiene(n.paso()[0]))                    # el rechazado no cambia el punto
        self.assertIn('rechazado', n.punto_manual((math.nan, 0, .5)))

    def test_orden_cambia_fuente(self):
        n = Nucleo(cfg(), 'simulado')
        self.assertIn('manual', n.orden('{"accion":"fuente","valor":"manual"}'))
        self.assertEqual(n.estado()['fuente'], 'manual')
        self.assertIsNone(n.orden('{"accion":"velocidad","valor":10}'))
        self.assertIsNone(n.orden('no es json'))
        self.assertIn('desconocida', n.orden('{"accion":"fuente","valor":"radar"}'))
        self.assertEqual(n.fuente.nombre, 'manual')
        n.orden('{"accion":"fuente","valor":"simulado"}')
        self.assertIsNotNone(n.paso())


if __name__ == '__main__':
    unittest.main()
