"""Modo EGM de seguimiento: limitador, objetivo, servidor, IRC5 simulado y módulo RAPID. Sin ROS ni robot."""
from pathlib import Path
import sys
import threading
import time
import unittest

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[3] / 'src/irb120_conexion')]
from irb120_control.egm import config as cfgmod
from irb120_control.egm.limitador import Limitador
from irb120_control.egm.objetivo import Objetivo
from irb120_control.egm.servidor import Servidor
from irb120_control.egm.sim_irc5 import SimIrc5
from irb120_control.panel.cinematica import pose_of
from irb120_control.protocolo import Feedback
from irb120_control.supervisor import Rejected

Q0 = np.array([0., 0., 0., 0., 30., 0.])
Q1 = np.array([10., 10., 0., 0., 30., 0.])


def cfg(**extra):
    c = cfgmod.cargar(simulado=True)
    c.update(extra)
    return c


def alto(q):
    return 600.


class LimitadorTests(unittest.TestCase):
    def test_velocidad_y_aceleracion_acotadas(self):
        lim = Limitador(cfg(), altura=alto)
        lim.reiniciar(Q0)
        medido, q_prev, v_prev, pico = Q0.copy(), Q0.copy(), np.zeros(6), 0.
        for _ in range(2500):                      # 10 s: al 10 % (6 °/s) recorre los 20°
            s = lim.paso(medido, Q0 + [20, 0, 0, 0, 0, 0], .004)
            v = (s.q - q_prev) / .004
            self.assertTrue(np.all(np.abs(v) <= lim.vel_max + 1e-6))
            self.assertTrue(np.all(np.abs(v - v_prev) <= lim.acc_max * .004 + 1e-6))
            q_prev, v_prev, medido, pico = s.q, v, s.q, max(pico, abs(v[0]))
        self.assertGreater(pico, .9 * lim.vel_max)
        self.assertAlmostEqual(q_prev[0], 20., delta=.05)

    def test_velocidad_pct_escala_y_tope(self):
        lim = Limitador(cfg(), altura=alto)              # misma escala que el panel: 100 % = 60 °/s
        self.assertEqual(lim.poner_velocidad(80), 80)
        self.assertAlmostEqual(lim.vel_max, 48.)
        tope = Limitador(cfg(velocidad_tope_pct=30.), altura=alto)
        self.assertEqual(tope.poner_velocidad(80), 30)
        with self.assertRaises(ValueError):
            lim.poner_velocidad(0)

    def test_limites_con_margen_de_10(self):
        lim = Limitador(cfg(salto_max_deg=400), altura=alto)
        self.assertTrue(np.all(lim.hi <= np.array([155, 100, 60, 150, 110, 390])))
        lim.reiniciar([150, 0, 0, 0, 30, 0])
        s = lim.paso([150, 0, 0, 0, 30, 0], [200, 0, 0, 0, 30, 0], .004)
        for _ in range(2000):
            s = lim.paso(s.q, [200, 0, 0, 0, 30, 0], .004)
        self.assertLessEqual(s.q[0], 155.0 + 1e-9)

    def test_altura_minima_del_tcp(self):
        lim = Limitador(cfg(altura_min_mm=500), altura=lambda q: 600. + (q[1] - 0) * -10.)   # baja al subir J2
        lim.reiniciar(Q0)
        medido = Q0
        for _ in range(3000):
            s = lim.paso(medido, [0, 30, 0, 0, 30, 0], .004)
            medido = s.q
        self.assertLessEqual(s.q[1], 10.2)       # 600 - 10*q1 >= 500
        self.assertEqual(s.motivo, 'altura')

    def test_salto_excesivo_retiene(self):
        lim = Limitador(cfg(), altura=alto)
        s = lim.paso(Q0, Q0 + 90, .004)
        self.assertTrue(s.retenido)
        self.assertEqual(s.motivo, 'salto')
        np.testing.assert_allclose(s.q, Q0)

    def test_sin_objetivo_y_no_finito_retienen(self):
        lim = Limitador(cfg(), altura=alto)
        self.assertEqual(lim.paso(Q0, None, .004).motivo, 'sin_objetivo')
        self.assertEqual(lim.paso(Q0, [np.nan] * 6, .004).motivo, 'no_finito')

    def test_error_de_seguimiento_retiene(self):
        lim = Limitador(cfg(error_seguimiento_max_deg=1.), altura=alto)
        s = Q0
        for _ in range(500):
            s = lim.paso(Q0, Q0 + [5, 0, 0, 0, 0, 0], .004)   # el robot no se mueve
            if s.retenido:
                break
        self.assertEqual(s.motivo, 'seguimiento')

    def test_config_rechaza_margen_menor_de_10(self):
        import tempfile
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
            f.write('egm: {margen_limites_deg: 5}\n')
        with self.assertRaises(ValueError):
            cfgmod.cargar(f.name)


class ObjetivoTests(unittest.TestCase):
    def pose_m(self, q):
        x, y, z, r, p, yw = pose_of(q, 'tcp')
        from irb120_control.panel.cinematica import kinematics
        _, _, _, tr = kinematics()
        m = tr.pose_from_xyz_rpy_deg(x / 1000, y / 1000, z / 1000, r, p, yw)
        return (x / 1000, y / 1000, z / 1000), tr.matrix_to_quaternion(m[:3, :3])

    def test_ik_elige_la_rama_cercana_a_lo_medido(self):
        q = [10., 20., -10., 15., 40., 5.]
        xyz, quat = self.pose_m(q)
        obj = Objetivo()
        self.assertEqual(obj.poner_pose('base_link', xyz, quat, [8., 18., -8., 14., 38., 4.]), '')
        got, motivo = obj.actual()
        np.testing.assert_allclose(got, q, atol=1e-3)

    def test_objetivo_caduca_a_los_03_s(self):
        t = [0.]
        obj = Objetivo(.3, reloj=lambda: t[0])
        obj.poner_q([0, 0, 0, 0, 30, 0])
        self.assertEqual(obj.actual()[1], '')
        t[0] = .31
        self.assertEqual(obj.actual(), (None, 'objetivo_obsoleto'))

    def test_inalcanzable_y_marco_invalido(self):
        obj = Objetivo()
        self.assertEqual(obj.poner_pose('base_link', (1.5, 0, 0.5), (0, 0, 0, 1), [0, 0, 0, 0, 30, 0]), 'inalcanzable')
        self.assertEqual(obj.actual(), (None, 'inalcanzable'))
        self.assertTrue(obj.poner_pose('map', (.3, 0, .5), (0, 0, 0, 1), [0, 0, 0, 0, 30, 0]).startswith('pose_invalida'))

    def test_objetivo_articular(self):
        obj = Objetivo()
        self.assertEqual(obj.poner_q([1, 2, 3, 4, 5, 6]), '')
        self.assertEqual(obj.actual()[0], [1, 2, 3, 4, 5, 6])
        self.assertEqual(obj.poner_q([1, 2]), 'q_invalido')


class TransporteFalso:
    def __init__(self, paquetes):
        self.paquetes, self.enviados = list(paquetes), []

    def receive(self, timeout=.01):
        return self.paquetes.pop(0) if self.paquetes else None

    def send(self, q):
        self.enviados.append(np.array(q))


def fb(seq, q, sano=True):
    return Feedback(np.array(q, dtype=float), seq, sano, time.monotonic(), True)


class ServidorTests(unittest.TestCase):
    def montar(self, paquetes, **extra):
        c = cfg(**extra)
        t = TransporteFalso(paquetes)
        lim = Limitador(c, altura=alto)
        obj = Objetivo(c['objetivo_vigencia_s'])
        return Servidor(t, lim, obj, c), t, obj

    def test_sin_activar_responde_la_postura_medida(self):
        s, t, obj = self.montar([fb(0, Q0)])
        obj.poner_q(Q1)
        self.assertTrue(s.paso())
        np.testing.assert_allclose(t.enviados[0], Q0)
        self.assertEqual(s.instantanea()['motivo_retencion'], 'inactivo')

    def test_retenido_manual_hasta_soltar(self):
        s, t, obj = self.montar([fb(0, Q0), fb(1, Q0), fb(2, Q0)])
        s.poner_activo(True)
        obj.poner_q(Q1)
        s.paso()
        self.assertEqual(s.instantanea()['motivo_retencion'], 'retenido_manual')
        s.poner_retenido(False)
        s.paso(); s.paso()
        self.assertFalse(s.instantanea()['retenido'])
        self.assertGreater(t.enviados[-1][0], 0.)

    def test_sin_objetivo_fresco_retiene_con_motivo(self):
        s, t, obj = self.montar([fb(0, Q0)], iniciar_retenido=False)
        s.poner_activo(True)
        s.paso()
        st = s.instantanea()
        self.assertTrue(st['retenido'])
        self.assertEqual(st['motivo_retencion'], 'sin_objetivo')
        np.testing.assert_allclose(t.enviados[0], Q0)

    def test_perdidos_por_hueco_de_secuencia_y_robot_no_listo(self):
        s, t, obj = self.montar([fb(0, Q0), fb(3, Q0, sano=False)], iniciar_retenido=False)
        s.poner_activo(True)
        obj.poner_q(Q1)
        s.paso(); s.paso()
        st = s.instantanea()
        self.assertEqual(st['perdidos'], 2)
        self.assertEqual(st['motivo_retencion'], 'robot_no_listo')
        self.assertEqual(st['paquetes'], 2)

    def test_cola_atrasada_cuenta_como_perdido(self):
        class Malo(TransporteFalso):
            def receive(self, timeout=.01):
                raise Rejected('Cola EGM atrasada')
        s = Servidor(Malo([]), Limitador(cfg(), altura=alto), Objetivo(), cfg())
        self.assertFalse(s.paso())
        self.assertEqual(s.instantanea()['perdidos'], 1)

    def test_sin_enlace(self):
        s, _, _ = self.montar([])
        st = s.instantanea()
        self.assertFalse(st['enlace'])
        self.assertEqual(st['motivo_retencion'], 'sin_enlace')


class SimIrc5Tests(unittest.TestCase):
    def test_solo_loopback_y_dinamica_de_primer_orden(self):
        with self.assertRaises(ValueError):
            SimIrc5(('192.168.125.1', 6510))
        import socket
        pc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        pc.bind(('127.0.0.1', 0))
        pc.settimeout(.5)
        sim = SimIrc5(pc.getsockname(), q=Q0, periodo=.004, tau=.05)
        sim.start()
        self.addCleanup(sim.close)
        self.addCleanup(pc.close)
        from irb120_control.protocolo import pb
        data, addr = pc.recvfrom(4096)
        m = pb.EgmRobot(); m.ParseFromString(data)
        np.testing.assert_allclose(list(m.feedBack.joints.joints), Q0)
        cmd = pb.EgmSensor(); cmd.header.seqno = 0; cmd.header.mtype = pb.EgmHeader.MSGTYPE_CORRECTION
        cmd.planned.joints.joints.extend((Q0 + [10, 0, 0, 0, 0, 0]).tolist())
        for _ in range(12):       # ≈ 1 tau (0,05 s)
            pc.sendto(cmd.SerializeToString(), addr)
            time.sleep(.004)
        self.assertTrue(2. < sim.q[0] < 9.5, sim.q[0])    # sigue, pero con retardo


class ModuloRapidTests(unittest.TestCase):
    def test_longitud_y_simbolos(self):
        ruta = Path(__file__).resolve().parents[1] / 'rapid/egm/LabEgm.mod'
        texto = ruta.read_text(encoding='utf-8')
        self.assertLessEqual(len(texto), 4900)
        for simbolo in ('MODULE LabEgm', 'PERS bool pcEgmPedir', 'PERS num rbEgmEstado', 'PERS num rbEgmCiclos',
                        'PROC ServidorEgm', 'EGMReset', 'EGMGetId', 'EGMSetupUC ROB_1', '\\Joint', 'EGMActJoint',
                        '\\SampleRate:=4', '\\MaxPosDeviation', '\\MaxSpeedDeviation', 'EGMRunJoint', 'EGM_STOP_HOLD',
                        '\\CondTime', '\\RampInTime:=0.05', '\\RampOutTime:=0.1', 'ERR_UDPUC_COMM', 'ENDMODULE'):
            self.assertIn(simbolo, texto)
        self.assertEqual(texto.count('PROC '), texto.count('ENDPROC'))
        self.assertTrue(texto.rstrip().endswith('ENDMODULE'))


if __name__ == '__main__':
    unittest.main()
