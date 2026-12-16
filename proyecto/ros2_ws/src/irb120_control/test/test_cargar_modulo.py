"""Carga de LabJointRws por RWS contra un IRC5 simulado."""
import unittest

from test_rws_mover import Abb, MODULE_PATH, Response
from irb120_control import cargar_modulo as K
from irb120_control.rws_j6 import Client, MASTERSHIP, Refused


class Irc5(Abb):
    def __init__(self, modulos=('Module1', 'user'), roto=False):
        super().__init__('AUTO')
        self.ctrl, self.execution, self.modules, self.roto, self.hecho = 'motoroff', 'stopped', list(modulos), roto, []

    def get(self, url, **kw):
        if url.endswith(MODULE_PATH) and (self.roto or 'LabJointRws' not in self.modules):
            return Response([{'code': '-1073414146', 'msg': 'Internal error'}], status=500)
        return super().get(url, **kw)

    def request(self, metodo, url, params=None, data=None, **kw):
        ruta = url.replace('http://127.0.0.1', '')
        self.hecho.append((metodo, ruta, (params or {}).get('action')))
        if metodo == 'PUT':
            self.archivo = data.decode()
            return Response(status=201)
        if ruta == MASTERSHIP:
            return Response(status=204)
        assert ruta == '/rw/rapid/tasks/T_ROB1' and data['modulepath'] == 'HOME:/' + K.ARCHIVO
        if 'LabJointRws' in self.modules and data['replace'] != 'true':
            return Response([{'code': '1', 'msg': 'exists'}], status=400)
        self.modules = sorted({*self.modules, 'LabJointRws'}); self.source, self.roto = self.archivo, False
        return Response(status=204)


def correr(abb, resp='SI'):
    return K.cargar(Client(abb, 'http://127.0.0.1', 1.), lambda _: resp, lambda *_: None)


class Cargar(unittest.TestCase):
    def test_si_falta_se_carga_y_no_toca_los_demas(self):
        a = Irc5()
        self.assertEqual(correr(a), 'servidor_v4_auto')
        self.assertEqual(a.modules, ['LabJointRws', 'Module1', 'user'])
        self.assertEqual([h[2] for h in a.hecho], [None, 'request', 'loadmod', 'release'])

    def test_si_ya_esta_no_escribe(self):
        a = Irc5(('LabJointRws', 'Module1')); a.source = K.texto_v4_auto()
        self.assertEqual(correr(a), 'servidor_v4_auto')
        self.assertEqual(a.hecho, [])

    def test_ilegible_pregunta_antes(self):
        a = Irc5(('LabJointRws', 'Module1'), roto=True)
        with self.assertRaises(Refused):
            correr(a, 'no')
        self.assertEqual(a.hecho, [])
        self.assertEqual(correr(a), 'servidor_v4_auto')

    def test_motores_rapid_o_manual_no_escribe(self):
        for k, v in (('ctrl', 'motoron'), ('execution', 'running'), ('mode', 'MANR')):
            a = Irc5(); setattr(a, k, v)
            with self.assertRaises(Refused):
                correr(a)
            self.assertEqual(a.hecho, [])


if __name__ == '__main__':
    unittest.main()
