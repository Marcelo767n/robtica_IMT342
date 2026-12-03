"""Publica imágenes de una cámara V4L2 o de ráfagas locales de ensayo."""
import argparse
import json
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from irb120_vision.camara import CamaraV4L2
from irb120_vision.imagen_ros import (
    QOS_IMAGEN, TOPICO_IMAGEN, TOPICO_SOLICITUD, codificar, marco_reproduccion,
)
from irb120_vision.perfil import cargar
from irb120_vision.reproductor import Reproductor


class Captura(Node):
    def __init__(self, perfil, base):
        params = perfil['captura']
        self.reproduccion = params['origen'] == 'reproduccion'
        self.fuente = Reproductor(params, base) if self.reproduccion else CamaraV4L2(params)
        super().__init__('irb120_vision_captura')
        self.frame_id = 'cw_camera'
        self.reintentar = 0.
        self.puede_emitir = 0.
        self.pub = self.create_publisher(Image, TOPICO_IMAGEN, QOS_IMAGEN)
        if self.reproduccion:
            self.create_subscription(String, TOPICO_SOLICITUD, self._solicitud, 10)
        self.create_timer(1. / params['fps'], self._tic)

    def _solicitud(self, msg):
        try:
            datos = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(datos, dict):
            return
        if datos.get('cancelar'):
            sesion = datos.get('sesion', '')
            if self.fuente.clave is None or self.fuente.clave[0] == sesion:
                self.fuente.cancelar()
            return
        ident, sesion = datos.get('id'), datos.get('sesion', '')
        if type(ident) is int and ident > 0 and isinstance(sesion, str):
            if self.fuente.clave != (sesion, ident):
                self.puede_emitir = time.monotonic() + .1
            self.fuente.solicitar(ident, sesion)
            self.frame_id = marco_reproduccion(sesion, ident)

    def _tic(self):
        if time.monotonic() < max(self.reintentar, self.puede_emitir):
            return
        if self.reproduccion and self.pub.get_subscription_count() == 0:
            return
        try:
            # Un sello anterior a read descarta una captura que empezó antes de la solicitud.
            sello = self.get_clock().now().to_msg()
            imagen = self.fuente.siguiente()
            if imagen is not None:
                self.pub.publish(codificar(imagen, sello, self.frame_id))
        except (RuntimeError, cv2.error) as exc:
            self.get_logger().error(f'Captura CW: {exc}. Se reintentará en 2 s.')
            self.reintentar = time.monotonic() + 2.

    def cerrar(self):
        if not self.reproduccion:
            self.fuente.cerrar()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--perfil', required=True)
    origen = parser.add_mutually_exclusive_group()
    origen.add_argument('--solo-reproduccion', action='store_true')
    origen.add_argument('--solo-v4l2', action='store_true')
    parser.add_argument('--comprobar-v4l2', action='store_true',
                        help='Abre la cámara y muestra los controles efectivos sin iniciar ROS')
    parser.add_argument('--validar-perfil', action='store_true')
    args, resto = parser.parse_known_args(argv)
    try:
        perfil, base = cargar(args.perfil)
        if args.solo_reproduccion and perfil['captura']['origen'] != 'reproduccion':
            raise ValueError('la celda simulada requiere un perfil de reproducción')
        if args.solo_v4l2 and perfil['captura']['origen'] != 'v4l2':
            raise ValueError('la celda física requiere un perfil V4L2')
        if args.comprobar_v4l2:
            if perfil['captura']['origen'] != 'v4l2':
                raise ValueError('la comprobación requiere un perfil V4L2')
            camara = CamaraV4L2(perfil['captura'])
            try:
                camara.siguiente()
                print(json.dumps(camara.efectivos, ensure_ascii=False, indent=2))
            finally:
                camara.cerrar()
            return
        if args.validar_perfil:
            from irb120_vision.fuente_ros import preparar
            preparar(perfil, base)
            if perfil['captura']['origen'] == 'reproduccion':
                Reproductor(perfil['captura'], base)
            else:
                CamaraV4L2(perfil['captura'])
            return
    except (OSError, ValueError, RuntimeError, cv2.error) as exc:
        parser.error(str(exc))
    rclpy.init(args=resto)
    nodo = None
    try:
        nodo = Captura(perfil, base)
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if nodo is not None:
            nodo.cerrar()
            nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
