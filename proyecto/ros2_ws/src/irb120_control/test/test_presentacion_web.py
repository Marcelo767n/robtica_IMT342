import unittest
from unittest import mock

from irb120_control.tablero import presentacion_web as PW


class _Serv:
    def __init__(self, estados=()):
        self._e = list(estados)

    def estado(self):
        return self._e


class _Control:
    def __init__(self, items=None, estados=()):
        self._items = items or [{'id': 'ip', 'titulo': 'IP', 'estado': 'ok', 'texto': '', 'ayuda': '', 'comando': ''},
                                {'id': 'ping_30', 'titulo': 'PLC', 'estado': 'error', 'texto': '', 'ayuda': '', 'comando': ''}]
        self.servicios = _Serv(estados)

    def diagnostico(self):
        return {'items': self._items}


ROBOT_OK = [PW._item('rws', 'RWS', 'ok', ''), PW._item('rapid', 'RAPID', 'aviso', 'detenido')]


class Verificar(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(PW, 'otros_procesos', return_value=[])
        p.start()
        self.addCleanup(p.stop)

    def test_todo_bien_puede_y_el_plc_es_solo_aviso(self):
        with mock.patch.object(PW, 'estado_robot', return_value=ROBOT_OK):
            items, puede = PW.verificar(_Control(), 'x', True)
        self.assertTrue(puede)
        self.assertEqual(next(i for i in items if i['id'] == 'ping_30')['estado'], 'aviso')

    def test_sin_clave_o_sin_confirmar_no_puede(self):
        with mock.patch.object(PW, 'estado_robot', return_value=ROBOT_OK):
            self.assertFalse(PW.verificar(_Control(), '', True)[1])
            self.assertFalse(PW.verificar(_Control(), 'x', False)[1])

    def test_vision_en_marcha_u_otra_terminal_no_puede(self):
        with mock.patch.object(PW, 'estado_robot', return_value=ROBOT_OK):
            c = _Control(estados=[{'id': 'vision_cw', 'nombre': 'Visión CW', 'estado': 'corriendo'}])
            self.assertFalse(PW.verificar(c, 'x', True)[1])
            with mock.patch.object(PW, 'otros_procesos', return_value=['123 python -m irb120_vision.mover_cola']):
                self.assertFalse(PW.verificar(_Control(), 'x', True)[1])

    def test_robot_con_error_no_puede(self):
        with mock.patch.object(PW, 'estado_robot', return_value=[PW._item('modo', 'Llave', 'error', 'MANR')]):
            self.assertFalse(PW.verificar(_Control(), 'x', True)[1])


if __name__ == '__main__':
    unittest.main()
