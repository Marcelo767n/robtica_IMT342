"""Análisis de egm-verificar, estado del IRC5 en el protocolo y sincronización nodo ↔ panel. Sin ROS ni red."""
import math
from pathlib import Path
import sys
import unittest

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[3] / 'src/irb120_conexion')]
from irb120_control.egm.servidor import CAMPOS_REGISTRO, _estadistica
from irb120_control.egm.verificar import analizar, texto_resumen
from irb120_control.protocolo import estado_irc5, pb


def grabacion(n=2000, periodo=.004, amplitud=2., mci='MCI_RUNNING', motores='MOTORS_ON', saltar=(), retenido=False,
              mover=True):
    muestras, seq = [], 0
    for k in range(n):
        seq += 1 + (5 if k in saltar else 0)
        t = k * periodo
        q = [0., 0., 0., 0., 30., amplitud * math.sin(2 * math.pi * t / 4.) if mover else 0.]
        muestras.append((t, seq, q, q, q, mci, motores, 'RAPID_RUNNING', retenido))
    return muestras


class AnalisisTests(unittest.TestCase):
    def test_confirmado(self):
        r = analizar(CAMPOS_REGISTRO, grabacion(), 5, 2.)
        self.assertTrue(r['confirmado'], r['motivos'])
        self.assertAlmostEqual(r['hz'], 250., delta=1.)
        self.assertEqual(r['perdidos'], 0)
        self.assertIn('EGM confirmado', texto_resumen(r))

    def test_lento_no_es_egm(self):
        r = analizar(CAMPOS_REGISTRO, grabacion(n=300, periodo=.1), 5, 2.)
        self.assertFalse(r['confirmado'])
        self.assertTrue(any('Hz' in m for m in r['motivos']))

    def test_sin_guiado_del_irc5(self):
        r = analizar(CAMPOS_REGISTRO, grabacion(mci='MCI_STOPPED'), 5, 2.)
        self.assertFalse(r['confirmado'])
        self.assertTrue(any('MCI_RUNNING' in m for m in r['motivos']))

    def test_motores_apagados_y_eje_quieto(self):
        r = analizar(CAMPOS_REGISTRO, grabacion(motores='MOTORS_OFF', mover=False), 5, 2.)
        self.assertFalse(r['confirmado'])
        self.assertEqual(len(r['motivos']), 2)
        self.assertIn('NO confirmado', texto_resumen(r))

    def test_perdidos_y_retenido(self):
        r = analizar(CAMPOS_REGISTRO, grabacion(saltar={10, 20}, retenido=True), 5, 2.)
        self.assertEqual(r['perdidos'], 10)
        self.assertFalse(r['confirmado'])

    def test_casi_sin_paquetes(self):
        self.assertFalse(analizar(CAMPOS_REGISTRO, grabacion(n=3), 5, 2.)['confirmado'])

    def test_estadistica_periodo(self):
        e = _estadistica([4.] * 99 + [9.])
        self.assertEqual((e['media'], e['max']), (4.05, 9.))
        self.assertIsNone(_estadistica([]))


class Irc5Tests(unittest.TestCase):
    def test_estado_irc5_legible(self):
        m = pb.EgmRobot()
        m.header.seqno, m.header.tm = 7, 99
        m.motorState.state = pb.EgmMotorState.MOTORS_ON
        m.mciState.state = pb.EgmMCIState.MCI_RUNNING
        m.rapidExecState.state = pb.EgmRapidCtrlExecState.RAPID_RUNNING
        m.utilizationRate, m.mciConvergenceMet = 12.5, True
        d = estado_irc5(m)
        self.assertEqual((d['seqno'], d['motorState'], d['mciState'], d['rapidExecState']),
                         (7, 'MOTORS_ON', 'MCI_RUNNING', 'RAPID_RUNNING'))
        self.assertEqual((d['utilizationRate'], d['mciConvergenceMet']), (12.5, True))


class SincronizarPanelTests(unittest.TestCase):
    def nodo(self):
        from irb120_control.egm import config as cfgmod
        from irb120_control.egm.nodo_egm import Egm
        enviados = []
        e = Egm(cfgmod.cargar(None, simulado=True), transporte=None, enviar_panel=enviados.append)
        return e, enviados

    def test_repite_egm_iniciar_hasta_que_el_panel_confirma(self):
        e, enviados = self.nodo()
        e.servidor.poner_activo(True)
        e.sincronizar_panel({'activo': False}, 10.)
        e.sincronizar_panel({'activo': False}, 11.)     # < 2 s: no repite
        e.sincronizar_panel({'activo': False}, 12.5)
        self.assertEqual(enviados, ['egm_iniciar', 'egm_iniciar'])
        e.sincronizar_panel({'activo': True}, 13.)
        e.sincronizar_panel({'activo': True}, 20.)
        self.assertEqual(len(enviados), 2)

    def test_si_el_panel_desactiva_el_nodo_tambien(self):
        e, enviados = self.nodo()
        e.servidor.poner_activo(True)
        e.sincronizar_panel({'activo': True}, 1.)
        e.sincronizar_panel({'activo': False}, 2.)
        self.assertFalse(e.servidor.activo)
        self.assertEqual(enviados, [])

    def test_inactivo_no_pide_nada(self):
        e, enviados = self.nodo()
        e.sincronizar_panel({'activo': False}, 100.)
        self.assertEqual(enviados, [])

    def test_grabar_registro(self):
        e, _ = self.nodo()
        self.assertIsNone(e.servidor.grabar(True))
        self.assertEqual(e.servidor.grabar(False), [])
        self.assertIsNone(e.servidor.registro)


if __name__ == '__main__':
    unittest.main()
