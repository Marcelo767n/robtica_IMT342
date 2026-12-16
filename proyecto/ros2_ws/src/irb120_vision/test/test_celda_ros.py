"""16/12: nodos ROS 2 de la celda. Lo que no necesita ROS en marcha se prueba siempre; los nodos, si está compilada la acción."""
import tempfile
import unittest
from pathlib import Path

from irb120_vision import mover_cola as M

try:
    import rclpy  # noqa: F401
    from irb120_vision.celda_ros import nodo_robot as NR
except ImportError:
    NR = None


@unittest.skipIf(NR is None, 'sin ROS 2 o sin compilar irb120_celda_msgs')
class Atender(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.TemporaryDirectory()
        self.robot, self.hechos = M.Simulado([0.] * 6), set()

    def tearDown(self):
        self.d.cleanup()

    def mandar(self, orden):
        return NR.atender(self.robot, Path(self.d.name), orden, 168., self.hechos)

    def test_leer_mover_y_pinza_quedan_registrados(self):
        self.assertEqual(self.mandar({'id': 'a', 'leer': 'a'})['resultado'], 'leido')
        self.assertEqual(self.mandar({'id': 'b', 'z_min': 300, 'secuencia': [{'q': [5., 0, 0, 0, 0, 0]}]})['resultado'], 'llegada')
        f = self.mandar({'id': 'c', 'pinza': {'senal': 'DO7', 'valor': 1}})
        self.assertEqual((f['resultado'], f['leido'], self.robot.do7), ('escrita', 1, 1))
        self.assertEqual(M.ids_con_resultado(Path(self.d.name) / M.RESULTADOS), {'a', 'b', 'c'})

    def test_los_frenos_de_la_cola_siguen(self):
        malas = [{'id': '1', 'z_min': 300, 'secuencia': [{'q': [60., 0, 0, 0, 0, 0]}]},                      # salto
                 {'id': '2', 'z_min': 900, 'secuencia': [{'q': [5., 0, 0, 0, 0, 0]}]},                       # piso
                 {'id': '3', 'z_min': 300, 'partida': [9.] * 6, 'secuencia': [{'q': [5., 0, 0, 0, 0, 0]}]},  # no está ahí
                 {'id': '4', 'pinza': {'senal': 'XX', 'valor': 1}}, {'id': '5'}, {'leer': 'x'}]
        for d in malas:
            self.assertEqual(self.mandar(d)['resultado'], 'rechazada', d)
        self.assertEqual(self.robot.q, [0.] * 6)

    def test_id_repetido_no_se_ejecuta_dos_veces(self):
        d = {'id': 'x', 'z_min': 300, 'secuencia': [{'q': [5., 0, 0, 0, 0, 0]}]}
        self.mandar(d)
        self.robot.q = [0.] * 6
        self.assertEqual(self.mandar(d)['resultado'], 'rechazada')
        self.assertEqual(self.robot.q, [0.] * 6)


if __name__ == '__main__':
    unittest.main()
