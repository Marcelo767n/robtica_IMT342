"""Nodo ROS 2 `celda_vision`: la cámara y la vista CW (la misma página :8091), publicada en tópicos.

Publica /celda/vision/estado (JSON, 10 Hz), /celda/caja (PoseStamped en base_link, solo con la pose confirmada) y /celda/vision/imagen
(JPEG del cuadro CRUDO, 10 Hz). Servicios std_srvs/Trigger: /celda/vision/fondo (CW vacía) y /celda/vision/aruco (recalibrar).
Abre la cámara cuando /celda/vision/abrir (retenido) vale «si»: antes la puede estar usando la calibración."""
import argparse
import math
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger

from irb120_vision.celda_ros import comun as C


class NodoVision(Node):
    def __init__(self):
        super().__init__('celda_vision')
        self.sesion, self.abrir = None, threading.Event()
        self.pub, self.pub_caja = self.create_publisher(C.String, C.VISION_ESTADO, 10), self.create_publisher(PoseStamped, C.CAJA, 10)
        self.pub_img = self.create_publisher(CompressedImage, C.VISION_IMAGEN, C.IMAGEN)
        self.create_subscription(C.String, C.VISION_ABRIR, lambda m: self.abrir.set() if m.data == 'si' else None, C.RETENIDO)
        self.create_service(Trigger, C.VISION_FONDO, self._fondo)
        self.create_service(Trigger, C.VISION_ARUCO, self._aruco)
        self.create_timer(0.1, self._publicar)

    def estado(self):
        return None if self.sesion is None else self.sesion.estado()

    def _publicar(self):
        d = self.estado()
        if d is None:
            return
        self.pub.publish(C.texto({k: v for k, v in d.items() if k != 'token'} | {'t': time.time()}))
        p = d.get('pose')
        if p and (d.get('robusta') or {}).get('confirmada'):
            m = PoseStamped()
            m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'base_link'
            m.pose.position.x, m.pose.position.y, m.pose.position.z = p['x'] / 1000., p['y'] / 1000., p['z'] / 1000.
            m.pose.orientation.z, m.pose.orientation.w = math.sin(math.radians(p['yaw']) / 2), math.cos(math.radians(p['yaw']) / 2)
            self.pub_caja.publish(m)
        self._imagen()

    def _imagen(self):
        if self.sesion is None:
            return
        import cv2
        with self.sesion.cond:
            crudo = self.sesion.crudo
        if crudo is None:
            return
        ok, jpg = cv2.imencode('.jpg', crudo, [cv2.IMWRITE_JPEG_QUALITY, 95])
        if ok:
            m = CompressedImage(format='jpeg', data=jpg.tobytes())
            m.header.stamp = self.get_clock().now().to_msg()
            self.pub_img.publish(m)

    def _fondo(self, _, r):
        r.message = 'la cámara todavía no está abierta' if self.sesion is None else str(self.sesion.capturar_fondo())
        r.success = 'guardado' in r.message.lower()
        return r

    def _aruco(self, _, r):
        s = self.sesion
        r.message = 'la cámara todavía no está abierta' if s is None else str(s.manejar('/recalibrar_aruco', {}))
        r.success = s is not None and s.autocalib is not None
        return r


class VisionSimulada(NodoVision):
    """Sin cámara: caja fija; negra y blanca alternadas, una por cada aviso «caja en lectura» del PLC simulado."""

    def __init__(self, pose=(543., 145., 2.7)):
        super().__init__()
        self.pose, self.n, self.antes = pose, 1, 0
        self.create_subscription(C.String, C.PLC_ENTRADA, self._plc, 10)

    def _plc(self, msg):
        v = (C.leer(msg).get('senales') or {}).get('PLC_CajaEnLectura', 0)
        self.n += bool(v and not self.antes)
        self.antes = v

    def estado(self):
        clase = 'negro' if self.n <= 2 or self.n % 2 == 0 else 'blanco'
        x, y, yaw = self.pose
        return {'clase': clase, 'decision': clase, 'motivo': 'ok (simulado)', 'robusta': {'confirmada': True},
                'pose': {'nombre': 'caja_50x50x90', 'x': x, 'y': y, 'z': 340., 'yaw': yaw, 'dims': [50., 50., 90.]}, 'agarre': {'cabe': True},
                'calibracion': 'simulada', 'activo': True}

    def _fondo(self, _, r):
        r.success, r.message = True, 'Fondo guardado (simulado)'
        return r


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--puerto', type=int, default=8091)
    ap.add_argument('--simulado', action='store_true')
    ap.add_argument('--abrir-ya', action='store_true', help='no espera a /celda/vision/abrir')
    ap.add_argument('--pose-fija', type=float, nargs=3, default=(543., 145., 2.7), metavar=('X', 'Y', 'YAW'))
    a, resto = ap.parse_known_args(argv)
    rclpy.init(args=resto)
    if a.simulado:
        C.girar(VisionSimulada(tuple(a.pose_fija)))
        return 0
    nodo = NodoVision()
    threading.Thread(target=C.girar, args=(nodo,), daemon=True).start()
    try:
        while rclpy.ok() and not a.abrir_ya and not nodo.abrir.wait(0.5):
            pass
        if rclpy.ok():
            from irb120_vision.vista_cw import vista_cw
            nodo.get_logger().info('Abriendo la cámara')
            vista_cw(argparse.Namespace(perfil=a.perfil, puerto=a.puerto, video=None, rafaga=None, balance=None, calibracion=None, rviz=False,
                                        dominio=None, simulado=False, sin_autocalib=False, al_crear=lambda s: setattr(nodo, 'sesion', s)))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
