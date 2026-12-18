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
        self.assertEqual(cierres, 2)                      # la sujeción de arriba y el agarre: los dos en la caja, no 20 mm al costado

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
