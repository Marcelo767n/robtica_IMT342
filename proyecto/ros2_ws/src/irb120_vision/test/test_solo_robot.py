"""18/12: el modo sin PLC. No hay a quién hacer esperar: sin límite para volver a medir, y una falla del robot sí detiene."""
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from irb120_vision import ciclo_demo as C

try:
    from irb120_vision.celda_ros import nodo_ciclo as NC
except ImportError:
    NC = None


@unittest.skipIf(NC is None, 'sin ROS 2')
class SoloRobot(unittest.TestCase):
    def correr(self, retirar, selector=100):
        dichos = []
        n = SimpleNamespace(datos={'robot': {'selector': selector}}, carpeta='/tmp', pose=lambda: ((536., 120., 0.), 'ok'),
                            parado=SimpleNamespace(is_set=lambda: False), decir=dichos.append)
        with mock.patch.multiple(C, REMEDIR_MAX_S=C.REMEDIR_MAX_S, APARTAR_OTRA_MAX_S=C.APARTAR_OTRA_MAX_S, revisar_inicio=lambda *a, **k: '',
                                 pinza_cerrada=lambda *_: False, esperar_pose=lambda *a, **k: (536., 120., 0.), retirar=retirar):
            r = NC.solo_robot(n, 'perfil')
            return r, dichos, C.REMEDIR_MAX_S

    def test_sigue_caja_tras_caja_y_para_con_un_error(self):
        salidas = [('ok', ''), ('ok', ''), ('fallo', 'interrumpida')]
        r, dichos, limite = self.correr(lambda *a, **k: salidas.pop(0))
        self.assertEqual((r, salidas, limite), ('fallo', [], None))
        self.assertEqual(sum('EN EL RECIPIENTE' in t for t in dichos), 2)
        self.assertIn('DETENIDO', dichos[-1])

    def test_avisa_el_selector_bajo(self):
        self.assertTrue(any('selector' in t for t in self.correr(lambda *a, **k: ('fallo', ''), 25)[1]))
        self.assertFalse(any('selector' in t for t in self.correr(lambda *a, **k: ('fallo', ''))[1]))


class _Futuro:
    def __init__(self, valor=None):
        self.valor = valor

    def result(self):
        return self.valor

    def add_done_callback(self, f):
        if self.valor is not None:
            f(self)


@unittest.skipIf(NC is None, 'sin ROS 2')
class RespuestaPerdida(unittest.TestCase):
    def una(self, resultado):
        with tempfile.TemporaryDirectory() as d:
            NC.M.responder(Path(d) / NC.M.RESULTADOS, {'id': 'otra', 'resultado': 'error'})
            NC.M.responder(Path(d) / NC.M.RESULTADOS, {'id': 'x1', 'resultado': resultado})
            meta = SimpleNamespace(accepted=True, get_result_async=lambda: _Futuro())          # el resultado no llega nunca
            cli = SimpleNamespace(wait_for_server=lambda **_: True, server_is_ready=lambda: True, send_goal_async=lambda *a, **k: _Futuro(meta))
            n, sale = SimpleNamespace(carpeta=Path(d), cli=cli, fresco=lambda _: True, decir=lambda _: None, orden='x'), []
            h = threading.Thread(target=lambda: sale.append(NC.NodoCiclo._una(n, {'id': 'x1'})), daemon=True)
            h.start()
            h.join(5.)
            return sale

    def test_sigue_con_el_resultado_del_registro(self):
        self.assertEqual(self.una('llegada'), [True])
        self.assertEqual(self.una('error'), [False])


if __name__ == '__main__':
    unittest.main()
