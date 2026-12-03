"""Mensajes BGR8 con paso de fila explícito y QoS de una imagen."""
import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

TOPICO_IMAGEN = '/irb120/vision/image_raw'
TOPICO_SOLICITUD = '/irb120/celda/color_solicitud'
QOS_IMAGEN = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def codificar(bgr, sello, frame_id):
    alto, ancho = bgr.shape[:2]
    msg = Image(height=alto, width=ancho, encoding='bgr8', step=ancho * 3,
                data=bgr.tobytes())
    msg.header.stamp = sello
    msg.header.frame_id = frame_id
    return msg


def decodificar(msg):
    if (msg.encoding != 'bgr8' or msg.height <= 0 or msg.width <= 0
            or msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step):
        raise ValueError('imagen BGR8 incompatible')
    filas = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    return filas[:, :msg.width * 3].reshape(msg.height, msg.width, 3)


def marco_reproduccion(sesion, ident):
    return f'cw_demo/{sesion}/{ident}'
