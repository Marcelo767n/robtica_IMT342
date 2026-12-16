"""Pinza «en C» (15/12): 75° con los dedos paralelos a las caras y entrada desde el robot, varilla de la guarda y ajuste
lateral guardado. Todo sin red ni robot (IK de producción y mover_cola.Simulado)."""
import contextlib
import io
import json
import math
import shutil
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from irb120_vision import ajuste_lateral as A
from irb120_vision import mover_cola as M
from irb120_vision import pose_caja as PC
from irb120_vision import proponer_retiro as P
from irb120_vision import varilla as V

PERFIL = Path(__file__).resolve().parents[4] / 'salidas/vision/sesion_cw/perfil.yaml'
CFG75 = PC.ConfigAgarre(inclinaciones_deg=(75.,), inclinar_sobre_dedos=True, desfase_dedos_mm=(-0.03, 1.71))
CELDA = {'pinza': {'senal': 'DO7', 'valor_cerrar': 1}, 'posturas': {'dejar': None, 'fuera_de_zona': None}}
SIEMPRE = lambda p: (True, None)


def pose(x, y, yaw):
    return PC.PoseCaja('caja', (50., 50., 90.), (x, y, 340.), 385., yaw, 90, 1., False)


def ang(v):
    return math.degrees(math.atan2(v[1], v[0]))


def dif(a, b):
    return abs((a - b + 180.) % 360. - 180.)


def entrada_deg(ag):
    z = PC._rpy_a_R(*ag.pose_agarre[3:])[:, 2]
    return ang(z)


class Perfil(unittest.TestCase):
    def test_perfil_real_solo_75(self):
        import yaml
        cfg = PC.ConfigAgarre.desde_perfil(yaml.safe_load(PERFIL.read_text(encoding='utf-8')))
        self.assertEqual(cfg.inclinaciones_deg, (75.,))

    def test_limite_80(self):
        PC.ConfigAgarre(inclinaciones_deg=[80])
        for malo in (81, -90):
            with self.assertRaises(ValueError):
                PC.ConfigAgarre(inclinaciones_deg=[malo])


class Giro75(unittest.TestCase):
    def test_barrido_giros_dedos_paralelos_y_entrada_radial(self):
        for x, y in ((520., 100.), (490., 70.), (550., 130.)):
            for yaw in range(-45, 50, 5):
                ag = PC.objetivo_agarre(pose(x, y, float(yaw)), CFG75, SIEMPRE)
                R = PC._rpy_a_R(*ag.pose_agarre[3:])
                yh = R[:, 1]
                self.assertLess(abs(yh[2]), 1e-5, (x, y, yaw))                        # dedos horizontales
                resto = min(dif(ang(yh), yaw + 90. * k) for k in range(4))
                self.assertLess(resto, 0.1, (x, y, yaw))                              # paralelos a una normal de la caja
                self.assertAlmostEqual(math.degrees(math.acos(-R[2, 2])), 75., delta=0.01)
                self.assertLessEqual(dif(entrada_deg(ag), ang((x, y))), 45. + 0.01, (x, y, yaw))
                self.assertEqual(ag.aviso, '')
                self.assertEqual(ag.inclinacion_deg, 75.)

    def test_180_misma_entrada_otro_j6_y_costado_ultimo_recurso_con_aviso(self):
        x, y, yaw = 520., 100., 30.
        vistos = []

        def rechaza_n(n):
            def r(p):
                if p[5] not in vistos:
                    vistos.append(p[5])
                return (vistos.index(p[5]) >= n), None
            return r
        vistos.clear()
        a0 = PC.objetivo_agarre(pose(x, y, yaw), CFG75, rechaza_n(0))
        vistos.clear()
        a1 = PC.objetivo_agarre(pose(x, y, yaw), CFG75, rechaza_n(1))
        self.assertAlmostEqual(dif(a0.yaw_tcp_deg, a1.yaw_tcp_deg), 180., delta=0.01)
        self.assertLess(dif(entrada_deg(a0), entrada_deg(a1)), 0.01)
        self.assertEqual(a1.aviso, '')
        vistos.clear()
        a2 = PC.objetivo_agarre(pose(x, y, yaw), CFG75, rechaza_n(2))
        self.assertAlmostEqual(dif(entrada_deg(a2), entrada_deg(a0)), 90., delta=0.5)
        self.assertIn('COSTADO', a2.aviso)

    def test_si_75_no_alcanza_se_rechaza_sin_otra_inclinacion(self):
        incs = set()

        def nunca(p):
            incs.add(round(math.degrees(math.acos(-PC._rpy_a_R(*p[3:])[2, 2]))))
            return False, 'sin IK'
        ag = PC.objetivo_agarre(pose(520., 100., 0.), CFG75, nunca)
        self.assertFalse(ag.alcanzable)
        self.assertEqual(incs, {75})

    def test_otras_inclinaciones_no_cambian_de_orden(self):
        cfg = PC.ConfigAgarre(inclinaciones_deg=(30.,), inclinar_sobre_dedos=True)
        visto = []
        PC.objetivo_agarre(pose(520., 100., 30.), cfg, lambda p: (visto.append(p[5]) or False, None))
        yaws = [v for v in visto[::2]]
        self.assertEqual(yaws, sorted(yaws, key=abs))

    def test_ik_real_verificacion_y_agarre_misma_postura_a_75(self):
        p60 = P.proponer(520., 100., 30., cfg=CFG75, celda=CELDA, aprox_mm=60., sello='V', avisos=[])
        giro = P._comun(520., 100., 30., cfg=CFG75, celda=CELDA, aprox_mm=25.)[3]
        qv = P._ultima_q = None
        inc, qv, qa, giro = P._comun(520., 100., 30., cfg=CFG75, celda=CELDA, aprox_mm=25.)
        self.assertEqual(inc, 75.)
        self.assertIsNone(M.validar(qa, qv))
        self.assertAlmostEqual(M.fk_punta(qa, 168.)[1], 75., delta=0.3)
        self.assertTrue(p60)


class Varilla(unittest.TestCase):
    def setUp(self):              # geometría con la varilla del 15/12; la posición real cambia al recalibrar
        from unittest import mock
        for n, v in (('VARILLA_A_MM', (435., -220.)), ('VARILLA_B_MM', (448., 144.))):
            p = mock.patch.object(V, n, v)
            p.start()
            self.addCleanup(p.stop)

    def test_distancia_a_la_caja_ancha_y_a_los_dedos(self):
        Rv = np.diag([1., -1., -1.])                                    # z de la brida hacia abajo
        x0 = 435. + 13. * 220. / 364.                                   # x de la varilla en y = 0
        self.assertAlmostEqual(V.distancia_pinza_varilla(Rv, [x0, 0., 500.], 510.), 10., delta=0.1)   # sobre la cara z 0-20
        self.assertEqual(V.distancia_pinza_varilla(Rv, [x0, 0., 500.], 490.), 0.)                   # la atraviesa
        x30 = 435. + 13. * 190. / 364.
        self.assertAlmostEqual(V.distancia_pinza_varilla(Rv, [x30, 0., 500.], 500. - 168. - 9.), 9., delta=0.1)   # bajo la punta
        self.assertEqual(V.distancia_pinza_varilla(Rv, [x30, 0., 500.], 500. - 120.), 0.)           # cruza un dedo (y = -30)
        # lado: la cara x = +22 de la caja z 20-60 queda a 5 mm de x0; la varilla (inclinada) se acerca más en y = -21,2: 4,24 mm
        self.assertAlmostEqual(V.distancia_pinza_varilla(Rv, [x0 - 27., 0., 500.], 500. - 40.), 5. - 21.2 * 13. / 364., delta=0.1)

    def test_recorrido_cruza_la_varilla_aunque_las_muestras_extremas_esten_lejos(self):
        fk = lambda q: (np.diag([1., -1., -1.]), np.array(q, float))
        h, _ = V.holgura_recorrido([[448., 0., 700.], [448., 0., 200.]], 400., fk=fk)
        self.assertLess(h, 1.)
        h, _ = V.holgura_recorrido([[448., 0., 700.], [448., 0., 600.]], 400., fk=fk)
        self.assertAlmostEqual(h, 32., delta=0.2)

    def _main(self, *extra, escribir=None):
        err = io.StringIO()
        args = ['--x', '520', '--y', '100', '--yaw', '30', '--perfil', str(PERFIL), *extra]
        if escribir:
            args += ['--escribir', str(escribir)]
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            r = P.main(args)
        return r, err.getvalue()

    def test_sin_altura_medida_con_holgura_estimada_suficiente_se_escribe_con_aviso(self):
        with tempfile.TemporaryDirectory() as d:
            cola = Path(d) / 'cola.jsonl'
            r, msg = self._main('--profundidad-mm', '40', escribir=cola)      # tapa a 385: la esquina baja queda sobre los 328 estimados
            self.assertEqual(r, 0, msg)
            self.assertIn('ESTIMADA', msg)
            self.assertGreater(len(cola.read_text().splitlines()), 10)

    def test_sin_altura_medida_y_holgura_estimada_corta_solo_se_escribe_la_verificacion(self):
        with tempfile.TemporaryDirectory() as d:
            cola = Path(d) / 'cola.jsonl'
            r, msg = self._main('--z-tapa', '305', escribir=cola)    # tapa más baja: la pinza baja hasta la varilla
            self.assertEqual(r, 1)
            self.assertIn('--varilla-z', msg)
            self.assertFalse(cola.exists())
            r, msg = self._main('--z-tapa', '305', '--aprox-mm', '60', '--solo-aprox', escribir=cola)
            self.assertEqual(r, 0, msg)
            self.assertIn('ESTIMADA', msg)
            self.assertEqual(len(cola.read_text().splitlines()), 1)

    def test_ensayo_imprime_las_bajadas_sin_altura_medida(self):
        r, msg = self._main()
        self.assertEqual(r, 0, msg)
        self.assertIn('ESTIMADA', msg)

    def test_con_altura_medida_imprime_holgura_y_rechaza_si_menos_de_5(self):
        r, msg = self._main('--varilla-z', '310')
        self.assertEqual(r, 0, msg)
        self.assertIn('holgura pinza–varilla (Z=310 medida)', msg)
        rechazos = [z for z in range(300, 420, 4) if self._main('--varilla-z', str(z))[0] == 1]
        self.assertTrue(rechazos, 'alguna altura de la varilla debe chocar con la pinza')
        self.assertIn('de la varilla', self._main('--varilla-z', str(rechazos[0]))[1])

    def test_sin_varilla_y_exclusion_mutua(self):
        r, msg = self._main('--sin-varilla', '--aprox-mm', '25')
        self.assertEqual(r, 0, msg)
        self.assertNotIn('ESTIMADA', msg)
        self.assertEqual(self._main('--sin-varilla', '--varilla-z', '300')[0], 1)

    def test_con_la_vertical_no_hace_falta_la_varilla(self):
        cfg_inc = ['--inclinacion', '30']
        r, msg = self._main(*cfg_inc, '--aprox-mm', '60', '--solo-aprox')
        self.assertEqual(r, 0, msg)
        self.assertNotIn('ESTIMADA', msg)


class Lateral(unittest.TestCase):
    def setUp(self):
        self.d = Path(tempfile.mkdtemp())
        self.perfil = self.d / 'perfil.yaml'
        shutil.copy(PERFIL, self.perfil)
        self.cola, self.res = self.d / M.COLA, self.d / M.RESULTADOS
        self.dormir, M.time.sleep = M.time.sleep, lambda _: None

    def tearDown(self):
        M.time.sleep = self.dormir
        shutil.rmtree(self.d, ignore_errors=True)

    def _verificacion(self, x, y, yaw, forzar180=False):
        """Pone al robot simulado en la verificación en alto (60 mm); → (robot, objetivo, cfg, giro)."""
        giro = None
        if forzar180:
            _, ag, _ = P._objetivo(x, y, yaw, CFG75, 60., z_cinta=295., z_tapa=385., lado=50., q_ref=P.Q_REFERENCIA)
            giro = (ag.yaw_tcp_deg + 180. + 180.) % 360. - 180.
        _, ag, obj = P._objetivo(x, y, yaw, CFG75, 60., z_cinta=295., z_tapa=385., lado=50., q_ref=P.Q_REFERENCIA, giro_tcp=giro)
        q = P._ik(obj['aprox'], P.Q_REFERENCIA, 'verif')
        robot = M.Simulado(P._redondear(q))
        M.responder(self.res, {'id': 'verif', 'resultado': 'llegada', 'hechos': [{'paso': 1, 'ejes': robot.q}]})
        return robot, ag, giro

    def _ejecutar_cola(self, robot):
        hechos = M.ids_con_resultado(self.res)
        for linea in self.cola.read_text().splitlines():
            p = json.loads(linea)
            if p['id'] in hechos:
                continue
            fila = M.ejecutar_secuencia(robot, p, self.d / 't.csv', self.res, 168., lambda _: 'si')
            M.responder(self.res, fila)

    def _mover(self, lado, mm, escribir=True):
        args = ['mover', f'--{lado}', str(mm), '--perfil', str(self.perfil), '--resultados', str(self.res)]
        if escribir:
            args += ['--escribir', str(self.cola)]
        err = io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            r = A.main(args)
        return r, err.getvalue()

    def _cmd(self, *args):
        err, out = io.StringIO(), io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(out):
            r = A.main([*args, '--perfil', str(self.perfil), '--resultados', str(self.res)])
        return r, err.getvalue() + out.getvalue()

    def _desplazamiento_siguiente_agarre(self, x, y, yaw, giro):
        """Cuánto se corre en base (xy) el TCP de la aproximación del próximo agarre por el ajuste guardado."""
        cfg0 = PC.ConfigAgarre(**{**CFG75.__dict__})
        cfg1 = P._aplicar_ajuste(SimpleNamespace(perfil=self.perfil), cfg0, [])
        t = [P._objetivo(x, y, yaw, c, 25., z_cinta=295., z_tapa=385., lado=50., q_ref=P.Q_REFERENCIA, giro_tcp=giro)[2]['aprox']
             for c in (cfg0, cfg1)]
        return np.array(t[1][:2]) - np.array(t[0][:2]), t

    def _prueba_ajuste(self, x, y, yaw, forzar180):
        robot, ag, giro = self._verificacion(x, y, yaw, forzar180)
        q0 = list(robot.q)
        p0 = A._fk_tcp(q0)[1]
        pedidos = [('izquierda', 2.), ('derecha', 0.5), ('izquierda', 1.5)]
        total = 2. - 0.5 + 1.5
        for lado, mm in pedidos:
            r, msg = self._mover(lado, mm)
            self.assertEqual(r, 0, msg)
            self._ejecutar_cola(robot)
        R, p1 = A._fk_tcp(robot.q)
        mov = (p1 - p0)[:2]
        self.assertAlmostEqual(np.linalg.norm(mov), total, delta=0.03)
        self.assertAlmostEqual(p1[2], p0[2], delta=0.02)                          # misma altura
        self.assertLess(np.abs(R - A._fk_tcp(q0)[0]).max(), 1e-4)                   # misma orientación
        e = A.direccion_entrada(R)
        self.assertLess(dif(ang(mov), ang(e) + 90.), 0.5)                           # izquierda = entrada + 90°
        r, msg = self._cmd('guardar')
        self.assertEqual(r, 0, msg)
        despl, _ = self._desplazamiento_siguiente_agarre(x, y, yaw, giro)
        np.testing.assert_allclose(despl, mov, atol=0.03)                           # el próximo agarre queda corrido lo medido
        return mov, e

    def test_ajuste_completo_varios_giros_y_candidato_de_180(self):
        casos = [(520., 100., yaw) for yaw in (-40., -10., 0., 25., 30., 44.)] + [(495., 75., 12.), (548., 128., -33.)]
        hechos = 0
        for x, y, yaw in casos:
            for f180 in (False, True):
                self.tearDown()
                self.setUp()
                try:
                    mov, e = self._prueba_ajuste(x, y, yaw, f180)
                except Exception as exc:
                    if f180 and isinstance(exc, P.ErrorPropuesta):
                        continue                                                      # el candidato de 180° puede no tener IK
                    raise
                hechos += 1
                self.assertGreater(mov @ np.array([-e[1], e[0]]), 0)
        self.assertGreater(hechos, 8)

    def test_el_desfase_es_de_la_herramienta_con_el_giro_de_180_el_efecto_en_el_mundo_se_invierte(self):
        # medido con un giro, el desfase es una propiedad de la pinza (y de la herramienta): con el giro opuesto (180°) la
        # misma pinza queda del otro lado, así que el TCP se corre lo MISMO en magnitud y al revés en el mundo
        x, y, yaw = 520., 100., 30.
        mov0, _ = self._prueba_ajuste(x, y, yaw, False)
        g180 = (P._objetivo(x, y, yaw, CFG75, 25., z_cinta=295., z_tapa=385., lado=50., q_ref=P.Q_REFERENCIA)[1].yaw_tcp_deg + 360.) % 360. - 180.
        despl, _ = self._desplazamiento_siguiente_agarre(x, y, yaw, g180)
        np.testing.assert_allclose(despl, -mov0, atol=0.03)

    def test_reglas_y_archivo(self):
        robot, _, _ = self._verificacion(520., 100., 30.)
        self.assertEqual(self._mover('izquierda', 3)[0], 1)                          # > 2 mm
        self.assertEqual(self._mover('izquierda', 0)[0], 1)
        r, msg = self._mover('derecha', 1, escribir=False)                           # ensayo: nada escrito
        self.assertEqual(r, 0, msg)
        self.assertFalse(self.cola.exists() or (self.d / A.ARCHIVO).exists())
        self.assertIn('izquierda = (', msg)
        # pendiente sin ejecutar: se niega a seguir y a guardar
        self.assertEqual(self._mover('izquierda', 1)[0], 0)
        r, msg = self._mover('izquierda', 1)
        self.assertEqual(r, 1)
        self.assertIn('«llegada»', msg)
        self.assertEqual(self._cmd('guardar')[0], 1)
        self._ejecutar_cola(robot)
        self.assertEqual(self._cmd('guardar')[0], 0)

    def test_tope_de_8_mm_acumulados(self):
        robot, _, _ = self._verificacion(520., 100., 30.)
        for _ in range(4):
            self.assertEqual(self._mover('derecha', 2)[0], 0)
            self._ejecutar_cola(robot)
        r, msg = self._mover('derecha', 0.5)
        self.assertEqual(r, 1)
        self.assertIn('8', msg)
        self.assertEqual(self._mover('izquierda', 2)[0], 0)                          # hacia el otro lado sí

    def test_solo_en_alto(self):
        robot, _, _ = self._verificacion(520., 100., 30.)
        _, _, obj = P._objetivo(520., 100., 30., CFG75, 25., z_cinta=255., z_tapa=345., lado=50., q_ref=robot.q)
        M.responder(self.res, {'id': 'bajo', 'resultado': 'llegada', 'hechos': [{'paso': 1, 'ejes': P._redondear(P._ik(obj['aprox'], robot.q, 'x'))}]})
        r, msg = self._mover('izquierda', 1)
        self.assertEqual(r, 1)
        self.assertIn('solo en alto', msg)

    def test_guardar_ver_borrar_y_respaldo(self):
        robot, _, _ = self._verificacion(520., 100., 30.)
        self.assertEqual(self._cmd('guardar')[0], 1)                                  # nada pendiente
        self._mover('izquierda', 2)
        self._ejecutar_cola(robot)
        self.assertIn('pendiente', self._cmd('ver')[1])
        self.assertEqual(self._cmd('borrar')[0], 0)
        self.assertIsNone(A.cargar(self.d / A.ARCHIVO)['pendiente'])
        self._mover('izquierda', 2)
        self._ejecutar_cola(robot)
        self.assertEqual(self._cmd('guardar')[0], 0)
        v1 = A.desfase_definitivo(self.d / A.ARCHIVO, 75.)
        self.assertIsNotNone(v1)
        self._mover('izquierda', 1)
        self._ejecutar_cola(robot)
        self.assertEqual(self._cmd('guardar')[0], 0)
        self.assertTrue((self.d / (A.ARCHIVO + '.bak')).exists())
        self.assertAlmostEqual(A.desfase_definitivo(self.d / A.ARCHIVO, 75.), v1 + (v1 / 2.), places=5)   # se suma al definitivo
        self.assertEqual(self._cmd('borrar', '--inclinacion', '75')[0], 0)
        self.assertIsNone(A.desfase_definitivo(self.d / A.ARCHIVO, 75.))

    def test_proponer_retiro_avisa_sin_ajuste_y_dice_cual_usa(self):
        cfg = PC.ConfigAgarre(inclinaciones_deg=(75.,), inclinar_sobre_dedos=True, desfase_dedos_mm=(0., 1.71))
        avisos = []
        P._aplicar_ajuste(SimpleNamespace(perfil=self.perfil), cfg, avisos)
        self.assertTrue(any('1,71' in a and '30°' in a and '75°' in a for a in avisos), avisos)
        A.guardar_archivo(self.d / A.ARCHIVO, {'pendiente': None, 'definitivo': {'75': {'desfase_y_mm': -1.25, 'fecha': 'x'}}})
        avisos, err = [], io.StringIO()
        with contextlib.redirect_stderr(err):
            cfg2 = P._aplicar_ajuste(SimpleNamespace(perfil=self.perfil), cfg, avisos)
        self.assertEqual(avisos, [])
        self.assertAlmostEqual(cfg2.desfase_dedos_mm[1], 0.46)
        self.assertIn('-1.250', err.getvalue())


class Planta(unittest.TestCase):
    def test_criterio_unico_de_cabe(self):
        cfg = PC.ConfigAgarre()
        for ancho, esperado in ((49., False), (49.9, False), (50., True), (58., True), (58.1, False)):
            ok, motivo = PC.cabe_en_pinza(cfg, ancho)
            self.assertEqual(ok, esperado, ancho)
            self.assertEqual(bool(motivo), not esperado)

    def _ag(self, largo, ancho, yaw=20.):
        p = PC.PoseCaja('caja', (largo, ancho, 90.), (520., 100., 340.), 385., yaw, 90 if largo == ancho else 180, 1., False)
        return PC.objetivo_agarre(p, CFG75, SIEMPRE)

    def test_cierra_sobre_el_ancho_y_si_no_cabe_sobre_el_largo(self):
        ag = self._ag(70., 50.)
        self.assertTrue(ag.cabe_en_pinza)
        self.assertEqual(ag.ancho_cierre_mm, 50.)
        y = PC._rpy_a_R(*ag.pose_agarre[3:])[:, 1]
        self.assertLess(dif(ang(y) % 180., (20. + 90.) % 180.), 0.1)               # dedos perpendiculares al eje largo
        ag = self._ag(50., 70.)                                                    # el ancho (70) no cabe: se cierra sobre el largo
        self.assertTrue(ag.cabe_en_pinza)
        self.assertEqual(ag.ancho_cierre_mm, 50.)
        y = PC._rpy_a_R(*ag.pose_agarre[3:])[:, 1]
        self.assertLess(dif(ang(y) % 180., 20.), 0.1)                              # dedos a lo largo del eje largo
        ag = self._ag(70., 80.)
        self.assertFalse(ag.cabe_en_pinza)
        self.assertIn('ancho', ag.motivo_cabe)
        self.assertIn('largo', ag.motivo_cabe)

    def _main(self, *extra):
        err = io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            r = P.main(['--x', '520', '--y', '100', '--yaw', '30', '--perfil', str(PERFIL), '--sin-varilla', *extra])
        return r, err.getvalue()

    def test_main_tapa_del_perfil_largo_ancho_y_rechazo(self):
        r, msg = self._main()
        self.assertEqual(r, 0, msg)
        self.assertIn('tapa a Z=385 mm (cinta 295 + alto 90', msg)
        r, msg = self._main('--largo', '70', '--ancho', '50')
        self.assertEqual(r, 0, msg)
        self.assertIn('70 × 50', msg)
        r, msg = self._main('--largo', '70', '--ancho', '80')
        self.assertEqual(r, 1)
        self.assertIn('no cabe en la pinza', msg)
        r, msg = self._main('--z-tapa', '345')
        self.assertIn('tapa a Z=345 mm (--z-tapa)', msg)


class BarridoTapa385(unittest.TestCase):
    """15/12: con la tapa a 385 el barrido completo (verificación 60, agarre 25, devolver) pierde 20 de 192 combinaciones si
    solo se prueba el primer giro: la bajada salta 178° de J4/J6 (J4 llega a su límite); el giro de 180° las resuelve."""

    def test_casos_que_antes_fallaban_se_resuelven_con_el_giro_de_180(self):
        for x, y, yaw in ((490., 70., 5.), (510., 100., 15.), (530., 130., 10.)):
            kw = dict(z_cinta=295., z_tapa=385., largo=50., ancho=50.)
            inc, qv, qa, giro = P._comun(x, y, yaw, cfg=CFG75, celda=CELDA, aprox_mm=25., **kw)
            primero = P._objetivo(x, y, yaw, CFG75, 60., q_ref=P.Q_REFERENCIA, **kw)[1].yaw_tcp_deg
            self.assertAlmostEqual(dif(giro, primero), 180., delta=0.01, msg=(x, y, yaw))
            props = P.proponer(x, y, yaw, cfg=CFG75, celda=CELDA, aprox_mm=25., q_previa=qv, giro_tcp=giro, devolver=True,
                               sello='B', avisos=[], **kw)
            self.assertEqual(props[-1]['id'].split('_', 2)[2], 'subir_vacia')
            self.assertGreater(V.holgura_recorrido(V.qs_de_propuestas(props, qv), V.VARILLA_Z_ESTIMADA_MM)[0], 20.)


class RecorridoCompleto(unittest.TestCase):
    def test_devolver_con_la_pinza_en_c_y_la_varilla_medida(self):
        d = Path(tempfile.mkdtemp())
        dormir, M.time.sleep = M.time.sleep, lambda _: None
        try:
            inc, qv, qa, giro = P._comun(520., 100., 30., cfg=CFG75, celda=CELDA, aprox_mm=25.)
            props = P.proponer(520., 100., 30., cfg=CFG75, celda=CELDA, aprox_mm=25., q_previa=qv, giro_tcp=giro, devolver=True,
                               sello='C', avisos=[])
            self.assertEqual([p['id'].split('_', 2)[2] for p in props][-3:], ['devolver', 'soltar', 'subir_vacia'])
            r = M.Simulado(qv)
            for p in props:
                if 'partida' in p:
                    self.assertEqual(p['partida'], P._redondear(r.joints()[0]), p['id'])
                fila = M.ejecutar_secuencia(r, p, d / 't.csv', d / 'r.jsonl', 168., lambda _: 'si')
                self.assertEqual(fila['resultado'], 'llegada', p['id'])
            h, _ = V.holgura_recorrido(V.qs_de_propuestas(props, qv), 310.)
            self.assertGreater(h, V.HOLGURA_MIN_MM)
        finally:
            M.time.sleep = dormir
            shutil.rmtree(d, ignore_errors=True)


if __name__ == '__main__':
    unittest.main()
