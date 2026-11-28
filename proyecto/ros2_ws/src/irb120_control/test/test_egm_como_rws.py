"""EGM «igual que RWS»: con EGM activo, Enviar y las trayectorias del panel salen por EGM (MoverEgm). Sin ROS ni red.

El robot falso sigue al instante cada objetivo publicado en /irb120/egm/objetivo_q (publicar_q → medida).
"""
import json
from pathlib import Path
import sys
import threading
import time
import unittest

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[3] / 'src/irb120_conexion')]
import numpy as np

from irb120_control.egm.mover_egm import MoverEgm, camino_lineal, perfil
from irb120_control.panel.cinematica import kinematics
from irb120_control.panel.estado import Panel
from irb120_control.panel.ordenes import Ordenes
from irb120_control.panel.simulado import SimulatedMover
from irb120_control.rws_j6 import Refused

REPOSO = [0., 0., 0., 0., 30., 0.]


def orden(ordenes, accion, **extra):
    ordenes.atender(json.dumps({'id': 1, 'accion': accion, **extra}))
    return ordenes.respuesta


def esperar(cond, segundos=30.):
    fin = time.monotonic() + segundos
    while time.monotonic() < fin:
        if cond():
            return True
        time.sleep(.02)
    return False


class RelojFalso:
    def __init__(self):
        self.t = 0.

    def __call__(self):
        return self.t

    def dormir(self, d):
        self.t += d


def mover_instantaneo(reloj=None, retraso=None):
    """MoverEgm sobre un SimulatedMover cuyo «robot EGM» llega al instante a cada objetivo publicado."""
    reloj = reloj or RelojFalso()
    publicados, ordenes = [], []
    interno = SimulatedMover()

    def publicar_q(q):
        publicados.append(list(q))
        m.medida(q if retraso is None else retraso(q))
    m = MoverEgm(interno, publicar_q, ordenes.append, reloj=reloj, sleep=reloj.dormir)
    m.medida(REPOSO)
    return m, publicados, ordenes, interno


class MoverEgmTests(unittest.TestCase):
    def test_perfil_suave(self):
        self.assertEqual((perfil(-1), perfil(0), perfil(1), perfil(2)), (0., 0., 1., 1.))
        self.assertAlmostEqual(perfil(.5), .5)

    def test_send_articular_llega_y_devuelve_como_rws(self):
        m, pub, ords, interno = mover_instantaneo()
        destino = [10., -5., 5., 0., 40., 20.]
        r = m.send([destino, [9e9] * 6], echo=lambda *_: None)
        self.assertEqual(r['code'], 2)
        self.assertLessEqual(r['max_error_deg'], .02)
        np.testing.assert_allclose(r['joints_deg'], destino, atol=1e-9)
        self.assertIn({'accion': 'soltar'}, ords)
        self.assertGreater(len(pub), 10)                       # zanahoria a 50 Hz, no un salto
        pasos = np.max(np.abs(np.diff(np.array(pub), axis=0)), axis=1)
        self.assertLess(pasos.max(), 2.)                        # nunca más de 2° entre objetivos consecutivos
        self.assertEqual(interno.q, destino)                   # el robot ficticio del panel sigue a la medida EGM

    def test_send_sin_medida_rechaza(self):
        reloj = RelojFalso()
        m = MoverEgm(SimulatedMover(), lambda q: None, lambda c: None, reloj=reloj, sleep=reloj.dormir)
        with self.assertRaises(Refused):
            m.send([REPOSO, [9e9] * 6], echo=lambda *_: None)

    def test_medida_caducada_rechaza(self):
        m, *_ = mover_instantaneo()
        m.reloj.t += 1.
        with self.assertRaises(Refused):
            m.joints()

    def test_limites_se_verifican(self):
        m, *_ = mover_instantaneo()
        with self.assertRaises(Refused):
            m.send([[200., 0., 0., 0., 30., 0.], [9e9] * 6], echo=lambda *_: None)

    def test_cancelar_frena_donde_esta(self):
        m, pub, *_ = mover_instantaneo()
        m.cancel.set()
        with self.assertRaises(Refused):
            m.send([[20., 0., 0., 0., 30., 0.], [9e9] * 6], echo=lambda *_: None)
        self.assertEqual(pub[-1], REPOSO)                      # el objetivo pasó a ser la postura actual

    def test_velocidad_se_traduce_al_limitador(self):
        m, _, ords, interno = mover_instantaneo()
        m.set_speed(50)
        self.assertEqual(interno.pct, 50)
        self.assertEqual(ords[-1], {'accion': 'velocidad', 'valor': 50.})   # misma escala que el panel
        m.set_speed(100)
        self.assertEqual(ords[-1]['valor'], 100.)

    def test_no_llega_devuelve_error_para_que_move_tramo_decida(self):
        m, *_ = mover_instantaneo(retraso=lambda q: [v - .3 for v in q])
        r = m.send([[5., 0., 0., 0., 30., 0.], [9e9] * 6], echo=lambda *_: None)
        self.assertAlmostEqual(r['max_error_deg'], .3, places=6)     # pequeño: move_tramo corrige

    def test_lejos_del_destino_rechaza(self):
        m, *_ = mover_instantaneo(retraso=lambda q: [v - 2. for v in q])
        with self.assertRaises(Refused) as ctx:
            m.send([[5., 0., 0., 0., 30., 0.], [9e9] * 6], echo=lambda *_: None)
        self.assertIn('no llegó', str(ctx.exception))

    def test_movimiento_largo_al_60_no_se_escapa_ni_se_retiene(self):
        """Caso del 28/11: J1 48°, J3 −53°… al 60 %. Antes la zanahoria se adelantaba > 40° y el nodo retenía."""
        reloj = RelojFalso()
        interno = SimulatedMover()
        estado = {'q': list(REPOSO)}
        adelantos = []

        def robot_con_limite(q):        # sigue al objetivo a 36 °/s como máximo (el limitador del nodo)
            paso = 36. * .02
            estado['q'] = [a + max(-paso, min(paso, b - a)) for a, b in zip(estado['q'], q)]
            adelantos.append(max(abs(a - b) for a, b in zip(q, estado['q'])))
            m.medida(estado['q'])
        m = MoverEgm(interno, robot_con_limite, lambda c: None, reloj=reloj, sleep=reloj.dormir)
        m.pct = 60
        m.medida(REPOSO)
        destino = [48.35, 40.41, -53.06, -46.51, 63.12, 54.82]
        r = m.send([destino, [9e9] * 6], echo=lambda *_: None)
        self.assertLessEqual(r['max_error_deg'], .02)
        self.assertLess(max(adelantos), 40.)            # nunca dispararía la regla de «salto» del nodo
        self.assertLessEqual(max(adelantos), 5. + .72 + 1e-9)

    def test_robot_que_no_sigue_rechaza_con_motivo(self):
        reloj = RelojFalso()
        m = MoverEgm(SimulatedMover(), lambda q: m.medida(REPOSO), lambda c: None, reloj=reloj, sleep=reloj.dormir)
        m.medida(REPOSO)                                 # el robot se queda quieto (retenido)
        with self.assertRaises(Refused) as ctx:
            m.send([[40., 0., 0., 0., 30., 0.], [9e9] * 6], echo=lambda *_: None)
        self.assertIn('no sigue la consigna', str(ctx.exception))

    def test_listo_solo_mira_lo_que_importa_a_egm(self):
        m, _, _, interno = mover_instantaneo()
        interno.ready = lambda st: ['RAPID detenido: PP to Routine → ServidorPC, Start y pulsar «Iniciar»',
                                    'ServidorPC no está activo (rbActivo=0): arrancarlo',
                                    'motores motoroff: mantener el habilitador (manual) o Motors On (AUTO)']
        self.assertEqual(m.ready({}), ['motores motoroff: mantener el habilitador (manual) o Motors On (AUTO)'])

    def test_camino_lineal_es_recto(self):
        np_, dh, _, transforms = kinematics()
        q0 = [0., 10., 10., 0., 50., 0.]
        T0 = dh.forward_kinematics(np.deg2rad(q0))
        x, y, z, w = transforms.matrix_to_quaternion(T0[:3, :3])
        p1 = T0[:3, 3] * 1000. + np.array([0., 80., -40.])
        camino = camino_lineal(q0, [*p1, w, x, y, z], 20)
        puntos = np.array([dh.forward_kinematics(np.deg2rad(q))[:3, 3] * 1000. for q in camino])
        np.testing.assert_allclose(puntos[-1], p1, atol=1e-3)
        d = (p1 - T0[:3, 3] * 1000.) / np.linalg.norm(p1 - T0[:3, 3] * 1000.)
        rel = puntos - T0[:3, 3] * 1000.
        fuera = np.linalg.norm(rel - np.outer(rel @ d, d), axis=1)
        self.assertLess(fuera.max(), 1e-3)                     # todos los puntos sobre la recta (mm)
        saltos = np.max(np.abs(np.diff(np.array([q0] + camino), axis=0)))
        self.assertLess(saltos, 5.)                            # sin cambios de rama


class PanelEnEgmTests(unittest.TestCase):
    def setUp(self):
        self.panel = Panel(SimulatedMover(), simulated=True)
        self.o = Ordenes(self.panel)
        self.publicados = []

        def publicar_q(q):   # robot EGM ideal: llega al instante
            self.publicados.append(list(q))
            self.panel.egm.medida(q)
        self.panel.egm.publicar_q = publicar_q
        self.panel.egm.publicar_orden = lambda c: None
        self.panel.poll()
        self.parar = threading.Event()

        def medido_50hz():   # como irb120_egm: la medida EGM llega siempre, haya objetivo o no
            while not self.parar.wait(.02):
                if self.panel.egm.activo and hasattr(self.panel.mover, 'interno'):
                    self.panel.egm.medida(self.panel.mover.interno.q)
        self.hilo = threading.Thread(target=medido_50hz, daemon=True)
        self.hilo.start()

    def tearDown(self):
        self.parar.set()
        self.hilo.join(1.)
        self.panel.cancel.set()
        if self.panel.worker is not None:
            self.panel.worker.join(5.)

    def activar(self):
        self.assertTrue(orden(self.o, 'egm_iniciar')['ok'])
        self.panel.egm.medida(self.panel.mover.interno.q)

    def test_activar_cambia_el_mover_y_desactivar_lo_restaura(self):
        interno = self.panel.mover
        self.activar()
        self.assertIsInstance(self.panel.mover, MoverEgm)
        self.assertEqual(json.loads(self.o.estado())['egm']['modo'], 'egm')
        self.assertIn('EGM', orden(self.o, 'terminar')['error'])
        self.assertTrue(orden(self.o, 'egm_detener')['ok'])
        self.assertIs(self.panel.mover, interno)
        self.assertEqual(json.loads(self.o.estado())['egm']['modo'], 'rws')

    def test_enviar_sale_por_egm(self):
        self.activar()
        destino = [15., 0., 0., 0., 30., 10.]
        r = orden(self.o, 'enviar', q=destino)
        self.assertTrue(r['ok'], r)
        self.assertTrue(esperar(lambda: not self.panel.busy))
        self.assertTrue(self.publicados, 'no se publicó ningún objetivo EGM')
        np.testing.assert_allclose(self.panel.fresh_measurement(), destino, atol=.02)
        self.assertTrue(any('LLEGADA' in l for l in self.panel.log), list(self.panel.log)[-5:])

    def test_trayectoria_vistosa_sale_por_egm(self):
        self.activar()
        self.panel.set_speed(40)          # al 100 % el planificador rechaza el saludo por par en J3
        r = orden(self.o, 'trayectoria_ejecutar', archivo='10_saludo.json')
        self.assertTrue(r['ok'], r)
        self.assertTrue(esperar(lambda: self.panel.ejecutor.estado()['fase'] in ('terminada', 'error', 'cancelada'), 120.))
        estado = self.panel.ejecutor.estado()
        self.assertEqual(estado['fase'], 'terminada', estado.get('mensaje'))
        self.assertGreater(len(self.publicados), 50)

    def test_sin_egm_nada_cambia(self):
        self.assertNotIsInstance(self.panel.mover, MoverEgm)
        r = orden(self.o, 'enviar', q=[2., 0., 0., 0., 30., 0.])
        self.assertTrue(r['ok'], r)
        self.assertTrue(esperar(lambda: not self.panel.busy))
        self.assertEqual(self.publicados, [])


if __name__ == '__main__':
    unittest.main()
