"""15/12: con los motores apagados la cola espera Motors On en vez de cerrarse con un error."""
import threading
import unittest
from unittest.mock import patch

from irb120_vision import mover_cola as M


class MotoresApagados(unittest.TestCase):
    def _correr(self, encienden_en):
        pasos = []

        class Mover:
            lock = threading.RLock()
            n = 0

            def status(self):
                self.n += 1
                on = encienden_en is not None and self.n > encienden_en
                return {'opmode': 'AUTO', 'execution': 'stopped', 'ctrlstate': 'motoron' if on else 'motoroff'}

            def start_server(self, echo=print):
                pasos.append('start')
        r = M.Real.__new__(M.Real)
        r.m = Mover()
        r.problemas = lambda: []
        with patch.object(M.time, 'sleep', lambda _: None), patch('builtins.print'):
            r.arrancar_si_hace_falta(lambda _: 'si')
        return pasos

    def test_espera_y_arranca(self):
        self.assertEqual(self._correr(3), ['start'])

    def test_sin_motores_no_arranca_ni_falla(self):
        self.assertEqual(self._correr(None), [])


class Selector(unittest.TestCase):
    def test_lee_el_selector_con_el_cliente_real(self):
        import json
        from types import SimpleNamespace
        from irb120_control.rws_mover import Mover
        pedidos = []

        class Sesion:
            def get(self, url, **k):
                pedidos.append(url)
                t = json.dumps({'_embedded': {'_state': [{'_type': 'pnl-speedratio', '_title': 'pnl-speedratio', 'speedratio': '40'}]}})
                return SimpleNamespace(status_code=200, text=t)
        m = Mover.__new__(Mover)
        m.session, m.base, m.timeout, m.extra_reads, m.lock = Sesion(), 'http://x', 1, set(), threading.RLock()
        r = M.Real.__new__(M.Real)
        r.m = m
        self.assertEqual(r.selector_velocidad(), 40)
        self.assertEqual(pedidos, ['http://x/rw/panel/speedratio'])


if __name__ == '__main__':
    unittest.main()
