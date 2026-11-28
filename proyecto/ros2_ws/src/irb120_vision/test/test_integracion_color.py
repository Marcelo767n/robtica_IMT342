"""Contrato del adaptador, la reproducción y el paso de imagen sin iniciar DDS."""
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from irb120_vision.perfil import cargar
from irb120_vision.reproductor import Reproductor

try:
    from irb120_vision.fuente_ros import FuenteVision, _procesar
    from irb120_vision.imagen_ros import codificar, decodificar, marco_reproduccion
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import Image
except ModuleNotFoundError as exc:
    if exc.name not in ('rclpy', 'diagnostic_msgs', 'sensor_msgs', 'builtin_interfaces'):
        raise
    FuenteVision = None


PERFIL = Path(__file__).resolve().parents[1] / 'config' / 'vision_demo.yaml'


class ReproduccionTest(unittest.TestCase):
    def test_secuencias_distintas_duplicado_cancelacion_e_identificador_reciclado(self):
        perfil, base = cargar(PERFIL)
        reproductor = Reproductor(perfil['captura'], base)
        reproductor.solicitar(1, 'inicio')
        primero = reproductor.siguiente()
        reproductor.solicitar(1, 'inicio')
        self.assertFalse(np.array_equal(primero, reproductor.siguiente()))

        reproductor.cancelar()
        reproductor.solicitar(1, 'inicio')
        self.assertIsNone(reproductor.siguiente())
        reproductor.solicitar(4, 'inicio')
        np.testing.assert_array_equal(primero, reproductor.siguiente())

        reproductor.solicitar(1, 'reinicio')
        np.testing.assert_array_equal(primero, reproductor.siguiente())
        reproductor.solicitar(2, 'reinicio')
        self.assertFalse(np.array_equal(primero, reproductor.siguiente()))

    def test_identificador_no_configurado_no_emite(self):
        perfil, base = cargar(PERFIL)
        reproductor = Reproductor({**perfil['captura'], 'repetir_secuencias': False}, base)
        reproductor.solicitar(10, 'inicio')
        self.assertIsNone(reproductor.siguiente())


@unittest.skipIf(FuenteVision is None, 'se requieren tipos de mensajes de ROS 2')
class VisionRosTest(unittest.TestCase):
    def test_step_con_relleno_y_rechazo_de_datos_truncados(self):
        msg = Image(height=2, width=2, encoding='bgr8', step=8, data=bytes(range(16)))
        bgr = decodificar(msg)
        np.testing.assert_array_equal(bgr, [[[0, 1, 2], [3, 4, 5]], [[8, 9, 10], [11, 12, 13]]])
        salida = codificar(bgr, Time(sec=2), 'cw')
        self.assertEqual(salida.step, 6)
        np.testing.assert_array_equal(decodificar(salida), bgr)
        msg.data = bytes(range(15))
        with self.assertRaises(ValueError):
            decodificar(msg)

    def setUp(self):
        self.nodo = Mock()
        self.nodo.create_publisher.side_effect = (Mock(), Mock())
        reloj = self.nodo.get_clock()
        reloj.now.return_value = SimpleNamespace(nanoseconds=5_200_000_000, to_msg=Time)
        self.fuente = FuenteVision(self.nodo, PERFIL)
        self.addCleanup(self.fuente.cerrar)

    def test_duplicado_cancelacion_y_reinicio_rechazan_resultado_tardio(self):
        fuente = self.fuente
        fuente.solicitar(1, 10., 'inicio')
        anterior, vence = fuente.lectura, fuente.vence
        fuente.solicitar(1, 11., 'inicio')
        self.assertIs(fuente.lectura, anterior)
        self.assertEqual(fuente.vence, vence)

        fuente.cancelar('otra')
        self.assertIs(fuente.lectura, anterior)
        fuente.cancelar('inicio')
        fuente.solicitar(1, 11., 'inicio')
        self.assertIsNone(fuente.lectura)
        self.assertIsNone(fuente.consultar(11.))

        fuente.solicitar(1, 12., 'reinicio')
        resultado_tardio = Future()
        resultado_tardio.set_result((None, {'id': 1, 'resultado': 'blanco'}))
        fuente.trabajo = (anterior, None, resultado_tardio)
        self.assertIsNone(fuente.consultar(12.1))
        self.assertIsNot(fuente.lectura, anterior)
        self.assertEqual(fuente.pendiente, 1)

    def test_plazo_conserva_motivo_del_ultimo_cuadro(self):
        fuente = self.fuente
        fuente.solicitar(1, 10., 'inicio')
        fuente.lectura.motivo = 'sin_caja'
        observado = Future()
        observado.set_result((None, None))
        fuente.trabajo = (fuente.lectura, None, observado)
        fuente._publicar_evidencia = Mock()
        fuente._diagnostico = Mock()

        resultado = fuente.consultar(fuente.vence + .1)
        self.assertEqual(resultado['resultado'], 'no_seguro')
        self.assertEqual(fuente._diagnostico.call_args.args[0], 'plazo_vencido: sin_caja')
        fuente.solicitar(1, 20., 'inicio')
        self.assertEqual(fuente.consultar(20.), resultado)

    def test_cuadro_antiguo_y_cuadro_de_otra_sesion_se_descartan(self):
        fuente = self.fuente
        fuente.solicitar(1, 10., 'inicio')
        bgr = np.zeros((2, 2, 3), np.uint8)
        fuente._imagen(codificar(bgr, Time(sec=5), marco_reproduccion('inicio', 1)))
        self.assertIsNone(fuente.trabajo)
        self.nodo.get_clock().now.return_value.nanoseconds = 5_250_000_000
        sello = Time(sec=5, nanosec=230_000_000)
        fuente._imagen(codificar(bgr, sello, marco_reproduccion('otra', 1)))
        self.assertIsNone(fuente.trabajo)

    def test_suscriptor_recibe_roi_y_pixeles_usados_sin_alterar_el_color(self):
        fuente = self.fuente
        fuente.pub_img.get_subscription_count.return_value = 1
        fuente.solicitar(1, 10., 'inicio')
        perfil, base = cargar(PERFIL)
        reproductor = Reproductor(perfil['captura'], base)
        reproductor.solicitar(1, 'inicio')
        resultado = None
        for indice in range(perfil['lectura']['cuadros']):
            bgr = reproductor.siguiente()
            msg = codificar(bgr, Time(sec=6, nanosec=indice), marco_reproduccion('inicio', 1))
            lectura = fuente.lectura
            cuadro, respuesta = _procesar(lectura, msg, 6 + indice * .001, 10.)
            futuro = Future()
            futuro.set_result((cuadro, respuesta))
            fuente.trabajo = (lectura, msg, futuro)
            resultado = fuente.consultar(10.)
        self.assertEqual(resultado['resultado'], 'negro')
        anotada = fuente.pub_img.publish.call_args.args[0]
        vista = decodificar(anotada)
        alto, ancho = bgr.shape[:2]
        self.assertEqual(tuple(vista[int(.1 * alto), int(.1 * ancho)]), (230, 170, 40))
        ys, xs = np.where(lectura.mediciones[-1].mascara_util)
        self.assertTrue(np.any(vista[ys, xs] != bgr[ys, xs]))
        self.assertEqual(anotada.header.stamp, msg.header.stamp)
