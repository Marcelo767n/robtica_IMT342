"""17/12: el brazo vuelve a medir y lo intenta otra vez hasta que la caja esté agarrada. Robot ficticio de la cola; la cámara se finge."""
import shutil
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from irb120_vision import agarre_visto as G
from irb120_vision import centrado as Z
from irb120_vision import ciclo_demo as C
from irb120_vision import mover_cola as M
from irb120_vision import puente_plc as PP
from irb120_vision.proponer_retiro import _buscar

SESION = _buscar('salidas/vision/sesion_cw')
CAJA = (531., 96., 2.)


class Cierre(unittest.TestCase):
    def test_vacia_o_con_caja(self):
        self.assertTrue(G.vacia(8.5))           # 17/12 en la mesa, sin caja
        self.assertFalse(G.vacia(4.6))          # 17/12 en la mesa, con la caja
        self.assertIsNone(G.vacia(None))

    def test_necesita_dos_fotos(self):
        from irb120_vision import dedos_imagen as D
        with mock.patch.object(D, 'medir', side_effect=[({'abre': -16.6}, ''), (None, 'x'), (None, 'x')]):
            self.assertIsNone(G.cierre_mm([1, 2, 3], None, None))
        with mock.patch.object(D, 'medir', side_effect=[({'abre': -16.6}, ''), ({'abre': -16.4}, ''), (None, 'x')]):
            self.assertAlmostEqual(G.cierre_mm([1, 2, 3], None, None), 10.4)


class CamaraMoviendose(unittest.TestCase):
    def test_ni_color_ni_pose_mientras_se_ubica(self):
        d = {'acomodando': True, 'decision': 'no_seguro', 'clase': 'no_seguro', 'motivo': 'mezcla'}
        self.assertIsNone(PP.interpretar_color(d)[0])
        self.assertIsNone(C.interpretar_pose({**d, 'decision': 'negro', 'clase': 'negro'})[0])
        self.assertEqual(PP.interpretar_color({**d, 'acomodando': False})[0], 'no_seguro')


class DondeQuedo(unittest.TestCase):
    """18/12: con la pinza encima la pose casi nunca se confirma; vale si varias medidas sueltas coinciden."""
    def mirar(self, poses, **k):
        import itertools
        it = itertools.cycle(poses)
        est = lambda: {'clase': 'negro', 'pose': dict(zip(('x', 'y', 'yaw', 'nombre'), (*next(it), 'caja_50x50x90')))}
        with mock.patch.object(C, 'LEER', lambda: (None, '')), mock.patch.object(C, 'ESTADO', est):
            return C.donde_quedo(540., (128., 146.), dormir=lambda _: None, max_s=.3, **k)

    def test_medidas_que_coinciden(self):
        x, y, g = self.mirar([(540 + .1 * k, 129 - .1 * k, 89. if k % 2 else -1.) for k in range(9)])
        self.assertLess(abs(y - 128.7), .5)
        self.assertLess(abs((g + 45) % 90 - 45), 3.)

    def test_caja_quieta_valores_repetidos(self):
        self.assertEqual(self.mirar([(540., 128., 1.)] * 9), (540., 128., 1.))

    def test_el_mismo_mensaje_no_cuenta_dos_veces(self):
        d = {'clase': 'negro', 'pose': {'x': 540., 'y': 128., 'yaw': 1., 'nombre': 'caja_50x50x90'}}
        with mock.patch.object(C, 'LEER', lambda: (None, '')), mock.patch.object(C, 'ESTADO', lambda: d):
            self.assertIsNone(C.donde_quedo(540., (128., 146.), dormir=lambda _: None, max_s=.2))

    def test_dispersas_o_lejos_no_valen(self):
        self.assertIsNone(self.mirar([(540., 128. + 5 * (k % 2), 0.) for k in range(8)]))
        self.assertIsNone(self.mirar([(560. + .01 * k, 128., 0.) for k in range(9)]))


class SeCayo(unittest.TestCase):
    def test_caja_caida_en_otro_sitio_de_la_cw(self):
        """18/12 18:53: cayó 32 mm más allá, sin pose confirmada, y se dio por entregada."""
        for clase, espera in (('negro', True), ('nada', False)):
            with mock.patch.object(C, 'LEER', lambda: (None, '')), mock.patch.object(C, 'ESTADO', lambda: {'clase': clase}), \
                    mock.patch.dict(M.ROBOT_ACTUAL, {'simulado': False}):
                self.assertEqual(C.sigue_en_la_cw((548., 139.), lambda _: None), espera)


@unittest.skipIf(SESION is None, 'sin la sesión de la visión')
class Insistir(unittest.TestCase):
    def test_profundidad_copiada_de_otro_proceso(self):
        """18/12: en la celda ROS 2 lo elegido vuelve copiado (calculo.py). Con la caja lejos del pistón daba IndexError (mesa 17/12 19:14)."""
        import copy
        real = C._elegir_profundidad
        with mock.patch.object(C, '_elegir_profundidad', lambda *a: copy.deepcopy(real(*a))):
            res = self.correr([(True, '')])
        self.assertEqual(res[0][0], 'ok', res)

    def correr(self, agarro, centrar=None, sigue=(False,) * 9, leer=CAJA, caja=CAJA, **kw):
        """→ (resultado, robot, textos, veces que se cerró la pinza, llamadas a al_salir)."""
        d, dichos, cierres, salio = Path(tempfile.mkdtemp()), [], [], []
        for n in ('perfil.yaml', 'cinta_base.yaml', 'camara_robot.yaml', 'recuadro_cw.yaml'):
            shutil.copy(SESION / n, d)
        r = M.Simulado([0.] * 6)
        threading.Thread(target=M.bucle, args=(r, d, 168.), kwargs={'entrada': lambda _: 'si', 'periodo': .02}, daemon=True).start()
        time.sleep(.3)
        escribir = C._escribir

        def anotar(carpeta, props):
            cierres.extend(1 for p in props for s in p.get('secuencia', []) if (s.get('pinza') or {}).get('valor') == 1)
            return escribir(carpeta, props)
        parches = [mock.patch.dict(M.ROBOT_ACTUAL, {'simulado': False}), mock.patch.object(C, 'FOTO', lambda: np.zeros((480, 640, 3), np.uint8)),
                   mock.patch.object(Z, 'desvio', lambda *a: ((0., 0., 0.), 'fijo')), mock.patch.object(C, 'revisar_piston', lambda *a, **k: ''),
                   mock.patch.object(C, 'LEER', lambda: (leer, 'negro')), mock.patch.object(C, '_agarro', mock.Mock(side_effect=agarro)),
                   mock.patch.object(C, 'sigue_en_la_cw', mock.Mock(side_effect=sigue)), mock.patch.object(C, '_escribir', anotar)]
        if centrar is not None:
            real, pasos = C.centrar, iter(centrar)
            parches.append(mock.patch.object(C, 'centrar', lambda *a, **k: next(pasos, None) or real(*a, **k)))
        for p in parches:
            p.start()
        try:
            res = C.retirar(d, d / 'perfil.yaml', caja, imprimir=dichos.append, apertura=lambda *a, **k: '', al_salir=lambda: salio.append(1), **kw)
        finally:
            for p in parches:
                p.stop()
        return res, r, dichos, len(cierres), len(salio)

    def test_cierra_en_el_aire_y_a_la_segunda_la_agarra(self):
        res, r, dichos, cierres, salio = self.correr([(False, 'los dedos se cerraron 10,4 mm'), (True, 'se cerraron 2,5 mm')])
        self.assertEqual(res[0], 'ok', dichos)
        self.assertEqual((cierres, salio), (2, 1))
        self.assertEqual([round(v, 2) for v in r.q], [0.] * 6)
        self.assertTrue(any('Intento 2' in t for t in dichos), dichos)
        self.assertTrue(any('caja agarrada' in t for t in dichos), dichos)

    def test_si_la_caja_no_se_aparto_se_agarra_donde_esta(self):
        caja = (543.5, 146.1, -4.1)                       # contra el pistón: se intenta apartar, pero la cámara la ve en el mismo sitio
        res, r, dichos, cierres, _ = self.correr([(True, '')], leer=caja, caja=caja)
        self.assertEqual(res[0], 'ok', dichos)
        self.assertTrue(any('se corrió 0 de' in t for t in dichos), dichos)
        self.assertEqual(cierres, 3)                      # dos veces intenta apartarla y, como sigue ahí, se la lleva de arriba
        self.assertTrue(any('se puede caer' in t for t in dichos), dichos)

    def test_si_no_ve_donde_quedo_no_baja_a_ciegas(self):
        """18/12 10:16: se agarraba «donde debía quedar» y un dedo cayó sobre la caja."""
        caja = (543.5, 146.1, -4.1)
        with mock.patch.object(C, 'donde_quedo', lambda **k: None):
            res, r, dichos, cierres, _ = self.correr([(True, '')], leer=caja, caja=caja, reintentos=0)
        self.assertEqual(res[0], 'fallo', dichos)
        self.assertIn('a ciegas', res[1])
        self.assertEqual(cierres, 1)                      # solo la sujeción de arriba
        self.assertEqual([round(v, 2) for v in r.q], [0.] * 6)

    def test_alza_la_caja_antes_de_correrla(self):
        """18/12: arrastrándola se inclinaba y volvía a su sitio. Se corre con la pinza ALZAR_MM más arriba y se suelta a la altura del agarre."""
        plan = {}
        real = C.plan_apartar
        with mock.patch.object(C, 'plan_apartar', lambda *a: plan.setdefault('p', real(*a))):
            self.correr([(True, '')], leer=(543.5, 128., -4.1), caja=(543.5, 146.1, -4.1))
        sec = plan['p'][0][0]
        i, j = [k for k, x in enumerate(sec) if 'pinza' in x]
        P = [M.fk_punta(x['q'], C.PUNTA_MM)[0] for x in sec if 'q' in x]
        antes, con = P[i - 1], P[i:j - 1]
        self.assertAlmostEqual(max(p[2] for p in con) - antes[2], C.ALZAR_MM, delta=.6)
        self.assertAlmostEqual(con[-1][2], antes[2], delta=.6)
        self.assertTrue(all(p[2] > antes[2] + C.ALZAR_MM - 1. for p in con if 2. < antes[1] - p[1] < 14.))

    @mock.patch.object(C, 'APARTAR', False)
    def test_contra_el_piston_directo_y_reintenta(self):
        """18/12: sin apartar: se levanta de una; si se suelta, vuelve a cero, mide y lo intenta otra vez."""
        caja = (536.6, 152.6, 4.6)
        res, r, dichos, cierres, salio = self.correr([(False, 'se cerraron 7,1 mm'), (True, '')], leer=caja, caja=caja)
        self.assertEqual(res[0], 'ok', dichos)
        self.assertEqual((cierres, salio), (2, 1))
        self.assertFalse(any('se corre' in t for t in dichos), dichos)

    def test_apartada_se_agarra_honda(self):
        """18/12: la cámara la ve lejos del pistón: el agarre que se la lleva es el hondo, no el de arriba."""
        caja, pedidos = (536.6, 152.6, 4.6), []
        real = C.generar
        with mock.patch.object(C, 'generar', lambda a: pedidos.append(list(a)) or real(a)):
            res, r, dichos, cierres, _ = self.correr([(True, '')], leer=(536.6, 128., 4.6), caja=caja)
        self.assertEqual(res[0], 'ok', dichos)
        self.assertEqual(cierres, 2)
        ult = pedidos[-1]
        self.assertGreaterEqual(float(ult[ult.index('--profundidad-mm') + 1]), 47.)
        x, y = (float(ult[ult.index(k) + 1]) for k in ('--x', '--y'))
        self.assertAlmostEqual(np.hypot(x - 536.6, y - 128.), np.hypot(C.METER_MM, C.LATERAL_MM), delta=.2)       # corrida respecto de lo que midió la cámara
        self.assertLess(y, 128. - .9 * C.LATERAL_MM)       # hacia -Y: arriba en la imagen

    def test_vuelve_a_cero_desde_media_bajada(self):
        """18/12 19:05: Stop con la caja entre los dedos abiertos: sube recto y va a cero. Con la pinza cerrada, no."""
        q = [14.309, 13.550, 28.956, 2.514, -28.027, -1.944]
        for cerrada in (False, True):
            d, r = Path(tempfile.mkdtemp()), M.Simulado(list(q))
            shutil.copy(SESION / 'perfil.yaml', d)
            threading.Thread(target=M.bucle, args=(r, d, 168.), kwargs={'entrada': lambda _: 'si', 'periodo': .02}, daemon=True).start()
            with mock.patch.object(C, 'pinza_cerrada', lambda *_: cerrada):
                m = C.volver_a_cero(d, imprimir=lambda *_: None, z_min=C.Z_ENTRE_DEDOS_MM)
            fin = r.joints()[0]
            if cerrada:
                self.assertIn('cerrada', m)
                self.assertLess(max(abs(a - b) for a, b in zip(fin, q)), .01)
                continue
            self.assertEqual(m, '')
            self.assertLess(max(abs(v) for v in fin), .1)
            import json
            f = [json.loads(x) for x in (d / M.RESULTADOS).read_text().splitlines()]
            pts = [h['punta'] for x in f for h in x.get('hechos', []) if 'punta' in h]
            for x, y, z in [p for p in pts if p[2] < 400.]:                      # mientras sale de la caja, recto hacia arriba
                self.assertLess(np.hypot(x - 549.2, y - 135.), 3.)

    def test_solo_hondo_pide_separarla_y_luego_agarra(self):
        """18/12: modo solo robot: si la caja no se deja alejar del pistón no se la lleva de arriba; cuando la separan, la toma de abajo con los dedos metidos."""
        sitios, pedidos, real = [(536.6, 152.6, 4.6), (536., 122., 2.)], [], C.generar
        with mock.patch.object(C, 'SOLO_HONDO', True), mock.patch.object(C, 'ESTABLE_AUTO_S', .1), \
                mock.patch.object(C, '_esperar_movida', lambda *a, **k: sitios[1]), \
                mock.patch.object(C, 'generar', lambda a: pedidos.append(list(a)) or real(a)):
            res, r, dichos, cierres, _ = self.correr([(True, '')], leer=sitios[0], caja=sitios[0])
        self.assertEqual((res[0], cierres), ('ok', 3), dichos)       # dos intentos de alejarla y el agarre bueno
        self.assertEqual(sum('NO SE AGARRA' in t for t in dichos), 1)
        ult = pedidos[-1]
        self.assertAlmostEqual(float(ult[ult.index('--y') + 1]), 122. - C.LATERAL_MM, delta=.5)
        self.assertGreaterEqual(float(ult[ult.index('--profundidad-mm') + 1]) if '--profundidad-mm' in ult else 60., 47.)

    def test_sin_centrar_vuelve_a_medir(self):
        res, _, dichos, cierres, _ = self.correr([(True, '')], centrar=[('fallo', 'NO se baja: la pinza sigue corrida', [])])
        self.assertEqual(res[0], 'ok', dichos)
        self.assertEqual(cierres, 1)                     # en el primer intento no bajó

    def test_caja_que_sigue_en_la_cw_no_avisa_al_plc(self):
        res, _, dichos, cierres, salio = self.correr([(None, 'no se ven')] * 2, sigue=(True, False))
        self.assertEqual(res[0], 'ok', dichos)
        self.assertEqual((cierres, salio), (2, 1))       # RB_RetiroCompleto solo cuando de verdad salió

    def test_se_rinde_y_deja_el_brazo_en_el_reposo(self):
        res, r, dichos, cierres, salio = self.correr([(False, 'vacía')] * 9, reintentos=2)
        self.assertEqual((res[0], cierres, salio), ('fallo', 3, 0))
        self.assertIn('van 3 intentos', res[1])
        self.assertEqual([round(v, 2) for v in r.q], [0.] * 6)

    def test_emergencia_o_sin_tiempo_del_plc_no_reintenta(self):
        res, _, _, cierres, _ = self.correr([(False, 'vacía')] * 9, seguir=lambda: 'emergencia')
        self.assertEqual((res[0], cierres), ('fallo', 1))
        self.assertIn('emergencia', res[1])
        res, _, _, cierres, _ = self.correr([(False, 'vacía')] * 9, limite_s=0.)
        self.assertEqual((res[0], cierres), ('fallo', 1))
        self.assertIn('el PLC no espera', res[1])


if __name__ == '__main__':
    unittest.main()
