"""Marcadores de RViz de la caja y la celda: geometría pura (sin ROS) y construcción de mensajes si ROS está."""
import math
import time
import unittest

import numpy as np

from irb120_vision import marcadores_cw as M
from irb120_vision.cinta_base import provisional
from irb120_vision.pose_caja import Agarre, PoseCaja

PERFIL_PX = {'cinta_px': [[0, 292], [528, 320], [528, 426], [0, 386]], 'cw_px': [395, 450],
             'recuadro_px': [[230, 303], [528, 318], [528, 426], [230, 400]]}


def calib():
    return provisional([528, 372], [430, 110], 1.10, 3.2, 300, 900, (640, 480))


def pose(yaw=8., nombre='cubo_50'):
    return PoseCaja(nombre, (50., 50., 50.), (450., 90., 325.), 350., yaw, 90, 0.95, False, 'completa')


def agarre(alcanzable=True, cabe=True):
    return Agarre((450., 90., 430., 180., 0., 8.), (450., 90., 325., 180., 0., 8.), alcanzable, alcanzable, 'ok', 'ok', cabe,
                  50., 0., 8.)


def inst(decision='negro', edad=0.1, ahora=100., p='defecto', ag='defecto', cal='provisional'):
    p = pose() if p == 'defecto' else p
    ag = agarre() if ag == 'defecto' else ag
    return {'pose': p, 'agarre': ag, 'decision': {'decision': decision}, 'calibracion': cal,
            'sello_pose': None if edad is None else ahora - edad}


def por_ns(marcas):
    return {(m.ns, m.id): m for m in marcas}


class TestCaja(unittest.TestCase):
    def test_cubo_con_dimensiones_y_pose_reales(self):
        m = por_ns(M.marcas_caja(inst(), 100.))[('caja', 0)]
        self.assertEqual(m.tipo, M.CUBE)
        np.testing.assert_allclose(m.pos, (0.45, 0.09, 0.325))
        np.testing.assert_allclose(m.escala, (0.05, 0.05, 0.05))
        self.assertAlmostEqual(math.degrees(2 * math.atan2(m.quat[2], m.quat[3])), 8., places=6)
        self.assertEqual(m.vida_s, M.VIDA_S)

    def test_colores_por_decision(self):
        col = lambda d: por_ns(M.marcas_caja(inst(d), 100.))[('caja', 0)].color
        self.assertAlmostEqual(col('negro')[0], 0.05)
        self.assertAlmostEqual(col('blanco')[0], 0.97)
        self.assertEqual(col('no_seguro')[:3], (1., 0.85, 0.05))
        self.assertLess(col(None)[3], 1.)

    def test_medida_vieja_es_gris_translucida_y_luego_se_borra(self):
        m = por_ns(M.marcas_caja(inst(edad=0.7), 100.))[('caja', 0)]
        self.assertEqual(m.color, M.GRIS_VIEJO)
        self.assertLess(m.color[3], 1.)
        borrar = M.marcas_caja(inst(edad=1.2), 100.)
        self.assertEqual([(k.accion, k.ns) for k in borrar], [(M.DELETEALL, '')])

    def test_sin_objeto_solo_delete(self):
        for i in (inst(p=None), inst(edad=None)):
            marcas = M.marcas_caja(i, 100.)
            self.assertEqual(len(marcas), 1)
            self.assertEqual(marcas[0].accion, M.DELETEALL)

    def test_aristas_contrastan(self):
        for dec, esperado in (('negro', 1.), ('blanco', 0.05), ('no_seguro', 0.05)):
            a = por_ns(M.marcas_caja(inst(dec), 100.))[('caja_aristas', 0)]
            self.assertEqual(a.tipo, M.LINE_LIST)
            self.assertEqual(len(a.puntos), 24)
            self.assertEqual(a.color[0], esperado)

    def test_aristas_dentro_del_cubo(self):
        a = por_ns(M.marcas_caja(inst(), 100.))[('caja_aristas', 0)]
        p = np.array(a.puntos)
        self.assertAlmostEqual(p[:, 2].min(), 0.30)
        self.assertAlmostEqual(p[:, 2].max(), 0.35)
        self.assertLessEqual(np.hypot(*(p[:, :2] - [0.45, 0.09]).T).max(), 0.05 / math.sqrt(2) + 1e-9)

    def test_texto(self):
        t = por_ns(M.marcas_caja(inst(), 100.))[('caja_texto', 0)].texto
        self.assertTrue(t.startswith('NEGRO · cubo_50\nX 450 Y 90 Z 325 mm · giro 8°'))
        self.assertIn('PROVISIONAL', t)
        self.assertNotIn('FUERA DE ALCANCE', t)
        t = por_ns(M.marcas_caja(inst(cal='medida', ag=agarre(False)), 100.))[('caja_texto', 0)].texto
        self.assertNotIn('PROVISIONAL', t)
        self.assertIn('FUERA DE ALCANCE', t)

    def test_flecha_y_pinza_estado(self):
        ok = por_ns(M.marcas_caja(inst(), 100.))
        self.assertEqual(ok[('agarre_flecha', 0)].puntos, [(0.45, 0.09, 0.43), (0.45, 0.09, 0.325)])
        self.assertEqual(ok[('pinza', 0)].color, M.VERDE)
        mal = por_ns(M.marcas_caja(inst(ag=agarre(False)), 100.))
        self.assertEqual(mal[('pinza', 0)].color, M.ROJO)
        nocabe = por_ns(M.marcas_caja(inst(ag=agarre(True, False)), 100.))
        self.assertEqual(nocabe[('pinza', 0)].color, M.ROJO)
        self.assertNotIn(('pinza', 0), por_ns(M.marcas_caja(inst(ag=None), 100.)))

    def test_pinza_geometria(self):
        pz = [m for m in M.pinza_marcas(agarre(), malla='')]     # esquemática: sin la malla del CAD
        self.assertEqual(len(pz), 3)
        placas = pz[:2]
        for m in placas:
            self.assertAlmostEqual(m.escala[2], 0.09)       # 90 mm de largo
            self.assertAlmostEqual(m.escala[1], 0.01)       # 10 mm de espesor
        # separación interior 60 mm: los centros distan 60 + 10 mm, en el plano horizontal (herramienta hacia abajo)
        d = np.array(placas[0].pos) - np.array(placas[1].pos)
        self.assertAlmostEqual(np.linalg.norm(d), 0.07)
        self.assertAlmostEqual(d[2], 0.)
        # las placas quedan POR ENCIMA del TCP (la herramienta apunta hacia abajo): z = 325 + 45 mm
        self.assertAlmostEqual(placas[0].pos[2], 0.325 + 0.045)
        # el cuerpo está más arriba que las placas
        self.assertGreater(pz[2].pos[2], placas[0].pos[2] + 0.04)

    def test_pinza_del_cad(self):
        m, = M.pinza_marcas(agarre(), malla='file:///x.stl')
        self.assertEqual((m.tipo, m.malla), (M.MALLA, 'file:///x.stl'))
        np.testing.assert_allclose(m.pos, (0.45, 0.09, 0.325 + 0.150), atol=1e-9)   # la brida, 150 mm sobre el TCP

    def test_todo_con_lifetime(self):
        for m in M.marcas_caja(inst(), 100.):
            self.assertEqual(m.vida_s, M.VIDA_S, m.ns)


class TestEscena(unittest.TestCase):
    def test_celda_completa(self):
        c = calib()
        m = por_ns(M.escena_celda(c, PERFIL_PX))
        cinta = m[('celda_cinta', 0)]
        self.assertEqual(cinta.tipo, M.CUBE)
        self.assertAlmostEqual(cinta.pos[2] + cinta.escala[2] / 2, 0.300)        # plano superior en z_cinta
        self.assertGreater(cinta.escala[0], 0.5)                                    # ~ 580 mm de largo
        self.assertGreater(cinta.escala[0], cinta.escala[1])
        self.assertEqual(cinta.color[:3], (0.95, 0.8, 0.1))
        mesa = m[('celda_mesa', 0)]
        self.assertLess(mesa.pos[2] + mesa.escala[2] / 2, 0.300)                    # debajo de la cinta
        self.assertGreater(mesa.color[0], 0.9)
        cw = m[('celda_cw', 0)]
        self.assertEqual(cw.tipo, M.CYLINDER)
        xy = c.pixel_a_base([395, 450])
        np.testing.assert_allclose(cw.pos[:2], np.array(xy) / 1000.)
        rec = m[('celda_recuadro', 0)]
        self.assertEqual(len(rec.puntos), 5)
        self.assertEqual(rec.puntos[0], rec.puntos[-1])
        self.assertGreater(rec.color[2], 0.9)                                       # azul
        cam = m[('celda_camara', 0)]
        np.testing.assert_allclose(cam.pos, np.array(c.camara_mm) / 1000.)
        campo = m[('celda_campo', 0)]
        self.assertEqual(len(campo.puntos), 8)                                      # 4 líneas de visión
        self.assertTrue(all(abs(campo.puntos[i][2] - 0.3) < 1e-9 for i in (1, 3, 5, 7)))

    def test_rotulo_provisional_y_medida(self):
        r = por_ns(M.escena_celda(calib(), PERFIL_PX))[('celda_rotulo', 0)]
        self.assertEqual(r.texto, 'CALIBRACIÓN PROVISIONAL · NO USAR CON EL ROBOT')
        self.assertEqual(r.color[:3], (1., 0.1, 0.1))
        c = calib()
        c.estado, c.fecha, c.errores = 'medida', '2026-12-10T10:00:00', {'reserva_mm_max': 2.34, 'n_reserva': 3}
        r = por_ns(M.escena_celda(c, PERFIL_PX))[('celda_rotulo', 0)]
        self.assertIn('MEDIDA', r.texto)
        self.assertIn('2026-12-10', r.texto)
        self.assertIn('2.3 mm', r.texto)
        self.assertGreater(r.color[1], r.color[0])

    def test_sin_celda_solo_recuadro_camara_rotulo(self):
        m = M.escena_celda(calib(), {'recuadro_px': PERFIL_PX['recuadro_px']})
        self.assertEqual({k.ns for k in m}, {'celda_recuadro', 'celda_camara', 'celda_camara_texto', 'celda_campo', 'celda_rotulo'})

    def test_celda_desde_perfil(self):
        d = M.celda_desde_perfil({'cw': {'poligono_px': PERFIL_PX['recuadro_px']}, 'celda': {'cinta_px': PERFIL_PX['cinta_px'], 'cw_px': [1, 2]}})
        self.assertEqual(set(d), {'cinta_px', 'cw_px', 'recuadro_px'})
        self.assertEqual(M.celda_desde_perfil({}), {})
        with self.assertRaises(ValueError):
            M.celda_desde_perfil({'celda': {'cinta_px': [[0, 0]]}})
        with self.assertRaises(ValueError):
            M.celda_desde_perfil({'celda': {'otra': 1}})


class TestTF(unittest.TestCase):
    def test_camara_mira_hacia_abajo_con_x_segun_u(self):
        c = calib()
        pos, q = M.tf_camara(c)
        np.testing.assert_allclose(pos, np.array(c.camara_mm) / 1000.)
        R = M.matriz_desde_cuaternion(q)
        np.testing.assert_allclose(R @ [0, 0, 1], [0, 0, -1], atol=1e-9)           # z de la cámara = −z base
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-9)
        self.assertAlmostEqual(np.linalg.det(R), 1.)
        u = M.direccion_u(c)
        np.testing.assert_allclose(R @ [1, 0, 0], [u[0], u[1], 0], atol=1e-9)
        self.assertLess(u[0], -0.99)                                                # +u apunta a −X en la provisional

    def test_cuaternion_ida_y_vuelta(self):
        rng = np.random.default_rng(1)
        for _ in range(30):
            q = rng.normal(size=4)
            q /= np.linalg.norm(q)
            R = M.matriz_desde_cuaternion(q)
            np.testing.assert_allclose(M.matriz_desde_cuaternion(M.cuaternion_desde_matriz(R)), R, atol=1e-9)

    def test_matriz_rpy_convencion_del_proyecto(self):
        R = M.matriz_rpy(180, 0, 0)
        np.testing.assert_allclose(R @ [0, 0, 1], [0, 0, -1], atol=1e-12)
        np.testing.assert_allclose(M.matriz_rpy(0, 0, 90) @ [1, 0, 0], [0, 1, 0], atol=1e-12)


class TestAruco(unittest.TestCase):
    E = {1: np.array([[500., 0, 295], [550, 0, 295], [550, -50, 295], [500, -50, 295]]),
         4: np.array([[600., 100, 300], [650, 100, 300], [650, 50, 310], [600, 50, 310]])}   # el 4 está inclinado

    def test_placas_en_las_esquinas_con_color_y_texto(self):
        marcas = M.marcas_aruco(self.E, usados=(1,))
        placa = {m.id: m for m in marcas if m.ns == 'aruco_placa'}
        self.assertEqual(sorted(placa), [1, 4])
        self.assertEqual(placa[1].tipo, M.TRIANGULOS)
        self.assertEqual(len(placa[1].puntos), 12)
        self.assertEqual(placa[1].color, M.ARUCO_VISTO)
        self.assertEqual(placa[4].color, M.ARUCO_NO_VISTO)
        for i, m in placa.items():       # los vértices son las esquinas (m) más 1 mm a lo sumo a lo largo de la normal
            P = np.array(m.puntos) * 1000.
            d = np.linalg.norm(P[:, None, :] - self.E[i][None], axis=2).min(1)
            self.assertLess(d.max(), M.ESPESOR_ARUCO_MM + 1e-6)
        textos = {m.id: m.texto for m in marcas if m.ns == 'aruco_id'}
        self.assertEqual(textos, {1: 'ID 1', 4: 'ID 4'})
        self.assertTrue(all(m.vida_s == 0. for m in marcas))

    def test_placa_inclinada_sigue_el_plano(self):
        P = np.array([m.puntos for m in M.marcas_aruco({4: self.E[4]}) if m.ns == 'aruco_placa'][0]) * 1000.
        n = M._normal_placa(self.E[4])
        self.assertGreater(n[2], 0.)
        np.testing.assert_allclose((P[:3] - self.E[4][:3]) @ n, M.ESPESOR_ARUCO_MM, atol=1e-6)

    def test_etiqueta_estado(self):
        t, c = M.etiqueta_aruco({'estado': 'ok', 'origen': 'aruco_auto', 'rms_px': .42, 'ultima': '2026-12-12T10:31:07'})
        self.assertEqual(t, 'ARUCO | origen aruco_auto | rms 0.42 px | 2026-12-12 10:31 | ok')
        self.assertEqual(c[1], .85)
        t, c = M.etiqueta_aruco({'estado': 'rechazada: rms alto', 'origen': 'robot', 'rms_px': None, 'ultima': None})
        self.assertIn('sin recalibrar', t)
        self.assertEqual(c[0], 1.)
        self.assertEqual(M.etiqueta_aruco({'estado': 'esperando marcadores'})[1][1], .5)

    def test_escena_aruco(self):
        marcas = M.escena_aruco(self.E, {'estado': 'ok', 'origen': 'robot', 'calibrados': [4]})
        self.assertEqual({m.ns for m in marcas}, {'aruco_placa', 'aruco_borde', 'aruco_id', 'aruco_estado'})
        verde = {m.id for m in marcas if m.ns == 'aruco_placa' and m.color == M.ARUCO_VISTO}
        self.assertEqual(verde, {4})
        self.assertEqual(M.escena_aruco({}, {}), [])
        self.assertTrue(all(k.accion == M.ADD for k in marcas))


class TestMensajes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import visualization_msgs.msg  # noqa: F401
            import tf2_msgs.msg  # noqa: F401
        except ImportError:
            raise unittest.SkipTest('ROS no disponible')

    def test_marker_array_y_delete(self):
        ma = M.a_marker_array(M.marcas_caja(inst(), 100.))
        cubo = next(m for m in ma.markers if m.ns == 'caja')
        self.assertEqual(cubo.header.frame_id, 'base_link')
        self.assertEqual(cubo.lifetime.sec, 1)
        self.assertAlmostEqual(cubo.scale.x, 0.05)
        borrar = M.a_marker_array(M.marcas_caja(inst(p=None), 100.))
        self.assertEqual([m.action for m in borrar.markers], [3])

    def test_tf_message(self):
        t = M.mensaje_tf(calib()).transforms[0]
        self.assertEqual((t.header.frame_id, t.child_frame_id), ('base_link', 'camara_cw'))
        self.assertAlmostEqual(t.transform.translation.z, 0.9)
        self.assertAlmostEqual(t.transform.rotation.x ** 2 + t.transform.rotation.y ** 2 + t.transform.rotation.z ** 2
                               + t.transform.rotation.w ** 2, 1.)

    def test_escena_con_aruco(self):
        E = TestAruco.E
        ma = M.marcadores_escena(calib(), PERFIL_PX, (E, {'estado': 'ok'}))
        ns = {m.ns for m in ma.markers}
        self.assertTrue({'celda_rotulo', 'aruco_placa', 'aruco_estado'} <= ns)
        self.assertEqual(M.TRIANGULOS, next(m.type for m in ma.markers if m.ns == 'aruco_placa'))

    def test_escena_array(self):
        ma = M.marcadores_escena(calib(), PERFIL_PX)
        self.assertTrue(all(m.action == 0 for m in ma.markers))
        self.assertIn('celda_rotulo', {m.ns for m in ma.markers})


if __name__ == '__main__':
    unittest.main()
