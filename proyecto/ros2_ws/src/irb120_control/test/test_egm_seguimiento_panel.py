"""Órdenes egm_iniciar / egm_detener del panel con un robot falso, sin ROS ni red."""
import inspect
import json
from pathlib import Path
import sys
import unittest

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[3] / 'src/irb120_conexion')]
from irb120_control.panel.estado import ACTIONS, Panel
from irb120_control.panel.ordenes import Ordenes
from irb120_control.panel.simulado import SimulatedMover
from irb120_control.rws_j6 import Refused
from irb120_control.rws_mover import Mover


class MoverFalso(SimulatedMover):
    """Como el simulado pero con el estado de un IRC5 en AUTO con RAPID parado."""
    def __init__(self):
        super().__init__()
        self.estado = {'execution': 'stopped', 'ctrlstate': 'motoron', 'opmode': 'AUTO'}
        self.log = None
        self.llamadas = []

    def status(self):
        return {**super().status(), **self.estado}

    def finish(self):
        self.llamadas.append('pcFin')
        self.estado['execution'] = 'stopped'

    def start_server(self, echo=print, modulo='LabJointRws', rutina='ServidorPC'):
        self.llamadas.append(('start_server', modulo, rutina))


class RwsFalso:
    MODULO, RUTINA = 'LabEgm', 'ServidorEgm'

    def __init__(self, modulo='ausente'):
        self.modulo, self.llamadas = modulo, []

    def estado_modulo(self, mover):
        return self.modulo

    def instalar_modulo(self, mover, directorio, echo=print):
        self.llamadas.append('instalar')
        self.modulo = 'instalado'

    def escribir_pedir(self, mover, valor):
        self.llamadas.append(('pedir', valor))

    def detener_rapid(self, mover):
        self.llamadas.append('stop')

    def poner_pp(self, mover, modulo, rutina, echo=print):
        self.llamadas.append(('pp', modulo, rutina))

    def esperar_parado(self, mover, segundos=10.):
        self.llamadas.append('esperar')

    def estado_rapid(self, mover):
        return 1


def orden(ordenes, accion, **extra):
    ordenes.atender(json.dumps({'id': 1, 'accion': accion, **extra}))
    return ordenes.respuesta


class PanelEgmTests(unittest.TestCase):
    def test_acciones_registradas_y_firma_compatible(self):
        self.assertIn('egm_iniciar', ACTIONS)
        self.assertIn('egm_detener', ACTIONS)
        firma = inspect.signature(Mover.start_server).parameters
        self.assertEqual(firma['modulo'].default, 'LabJointRws')
        self.assertEqual(firma['rutina'].default, 'ServidorPC')

    def test_simulado_cambia_el_estado_y_solo_rechaza_terminar(self):
        panel = Panel(SimulatedMover(), simulated=True)
        o = Ordenes(panel)
        self.assertTrue(orden(o, 'egm_iniciar')['ok'])
        self.assertTrue(json.loads(o.estado())['egm']['activo'])
        r = orden(o, 'terminar')          # con EGM activo ServidorPC no corre; mover/trayectorias sí (por EGM)
        self.assertFalse(r['ok'])
        self.assertIn('EGM', r['error'])
        self.assertTrue(orden(o, 'egm_detener')['ok'])
        self.assertFalse(json.loads(o.estado())['egm']['activo'])
        self.assertNotIn('EGM', orden(o, 'cancelar')['error'] or '')

    def test_real_instala_pide_pone_pp_y_arranca_en_labegm(self):
        mover, rws = MoverFalso(), RwsFalso()
        panel = Panel(mover, simulated=False)
        panel.egm.rws = rws
        r = orden(Ordenes(panel), 'egm_iniciar')
        self.assertTrue(r['ok'], r)
        self.assertEqual(rws.llamadas, ['instalar', ('pedir', True)])
        self.assertEqual(mover.llamadas, [('start_server', 'LabEgm', 'ServidorEgm')])
        self.assertIn('EGM', orden(Ordenes(panel), 'terminar')['error'])
        self.assertEqual(type(panel.mover).__name__, 'MoverEgm')   # Mover y Trayectorias salen por EGM

    def test_real_no_reinstala_y_termina_servidorpc_antes(self):
        mover, rws = MoverFalso(), RwsFalso('instalado')
        mover.estado['execution'] = 'running'
        panel = Panel(mover, simulated=False)
        panel.egm.rws = rws
        self.assertTrue(orden(Ordenes(panel), 'egm_iniciar')['ok'])
        self.assertNotIn('instalar', rws.llamadas)
        self.assertEqual(mover.llamadas[0], 'pcFin')
        self.assertIn('esperar', rws.llamadas)

    def test_real_requiere_auto(self):
        mover = MoverFalso()
        mover.estado['opmode'] = 'MANR'
        panel = Panel(mover, simulated=False)
        panel.egm.rws = RwsFalso()
        r = orden(Ordenes(panel), 'egm_iniciar')
        self.assertFalse(r['ok'])
        self.assertIn('AUTO', r['error'])
        self.assertFalse(panel.egm.activo)

    def test_manual_reducido_deja_pp_y_no_arranca(self):
        mover, rws = MoverFalso(), RwsFalso('instalado')
        mover.estado['opmode'] = 'MANR'
        panel = Panel(mover, simulated=False)
        panel.egm.rws = rws
        r = orden(Ordenes(panel), 'egm_iniciar')
        self.assertTrue(r['ok'], r)
        self.assertEqual(rws.llamadas, [('pedir', True), ('pp', 'LabEgm', 'ServidorEgm')])
        self.assertEqual(mover.llamadas, [])            # en manual arranca el operador con el habilitador
        self.assertTrue(any('habilitador' in l for l in panel.log))

    def test_manual_100_rechazado(self):
        mover = MoverFalso()
        mover.estado['opmode'] = 'MANF'
        panel = Panel(mover, simulated=False)
        panel.egm.rws = RwsFalso('instalado')
        r = orden(Ordenes(panel), 'egm_iniciar')
        self.assertFalse(r['ok'])
        self.assertFalse(panel.egm.activo)

    def test_detener_restaura_servidorpc(self):
        mover, rws = MoverFalso(), RwsFalso('instalado')
        panel = Panel(mover, simulated=False)
        panel.egm.rws = rws
        o = Ordenes(panel)
        orden(o, 'egm_iniciar')
        rws.llamadas.clear()
        self.assertTrue(orden(o, 'egm_detener')['ok'])
        self.assertEqual(rws.llamadas, [('pedir', False), 'stop', ('pp', 'LabJointRws', 'ServidorPC')])
        self.assertFalse(panel.egm.activo)
        panel.poll()
        self.assertNotIn('EGM', (orden(o, 'cancelar')['error'] or ''))   # ya no se rechaza por EGM

    def test_fallo_al_arrancar_suelta_pcegmpedir(self):
        mover, rws = MoverFalso(), RwsFalso('instalado')

        def mal(*a, **k):
            raise Refused('Motores motoroff')
        mover.start_server = mal
        panel = Panel(mover, simulated=False)
        panel.egm.rws = rws
        self.assertFalse(orden(Ordenes(panel), 'egm_iniciar')['ok'])
        self.assertEqual(rws.llamadas[-1], ('pedir', False))
        self.assertFalse(panel.egm.activo)


if __name__ == '__main__':
    unittest.main()
