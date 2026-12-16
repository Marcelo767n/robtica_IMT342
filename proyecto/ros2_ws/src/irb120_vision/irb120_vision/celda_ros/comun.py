"""Nombres, calidad de servicio y arranque comunes a los nodos de la celda."""
import json
import signal
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

VISION_ESTADO, VISION_IMAGEN, CAJA = '/celda/vision/estado', '/celda/vision/imagen', '/celda/caja'
VISION_ABRIR, VISION_FONDO, VISION_ARUCO = '/celda/vision/abrir', '/celda/vision/fondo', '/celda/vision/aruco'
ROBOT_ESTADO, MOVER, JUNTAS, JUNTAS_PANEL = '/celda/robot/estado', '/celda/mover', '/joint_states', '/irb120/control/medido/joint_states'
PLC_ENTRADA, PLC_SALIDA = '/plc/entrada', '/plc/salida'
CICLO_ESTADO, CICLO_PARAR = '/celda/estado', '/celda/parar'
NOMBRES = [f'joint_{i}' for i in range(1, 7)]
RETENIDO = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
IMAGEN = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def texto(d):
    return String(data=json.dumps(d, ensure_ascii=False, default=float))


def leer(msg):
    try:
        d = json.loads(msg.data)
    except ValueError:
        return {}
    return d if isinstance(d, dict) else {}


def girar(nodo):
    """Atiende el nodo hasta Ctrl-C, SIGTERM o el apagado de ROS.
    Un solo hilo a propósito (16/12): el MultiThreadedExecutor de rclpy gira en vacío y dejaba sin turno a los demás hilos hasta 1,7 s (el
    enlace con el PLC se caía). Regla: ningún callback tarda; lo largo va en un hilo propio."""
    ej = SingleThreadedExecutor()
    ej.add_node(nodo)
    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
    try:
        ej.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                     # RCLError por apagarse en mitad de una espera: es un cierre normal
        if rclpy.ok():
            raise
