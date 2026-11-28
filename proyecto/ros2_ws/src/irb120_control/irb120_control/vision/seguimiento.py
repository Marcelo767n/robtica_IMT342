"""Nodo ROS 2 `irb120_vision_seguimiento`: fuente del objetivo del modo EGM.

  python -m irb120_control.vision.seguimiento [--fuente simulado|marcador|manual] [--config F.yaml] [--hz 30]
                                              [--forma circulo|ocho|aleatorio]

Publica  /irb120/egm/objetivo_pose (PoseStamped, base_link, m)  a `hz` (solo si hay objetivo: sin detección no se
                                                                  publica y el nodo EGM retiene por antigüedad)
         /irb120/vision/estado (String JSON {fuente, detectado, hz, pose, mensaje})
         /irb120/vision/imagen (Image BGR anotada; solo con la cámara y si alguien la escucha)
Escucha  /irb120/egm/orden {"accion":"fuente","valor":"simulado|marcador|manual"}
         /irb120/vision/objetivo_manual (PoseStamped) y /clicked_point (PointStamped, «Publish Point» de RViz)
La orientación es siempre la fija de la configuración (herramienta hacia abajo); toda posición se recorta a la caja
segura. Toda la lógica está en `Nucleo` (sin ROS), probada sin cámara ni robot."""
import argparse
import json
import math
import sys
import time

from irb120_control.vision import fuentes
from irb120_control.vision.fuentes import CajaSegura, FuenteManual, FuenteSimulada, MedidorHz

ESTADO, IMAGEN = '/irb120/vision/estado', '/irb120/vision/imagen'
OBJETIVO, ORDEN = '/irb120/egm/objetivo_pose', '/irb120/egm/orden'
PUNTO_RVIZ = '/clicked_point'
MARCOS_VALIDOS = ('base_link', '')     # sin TF: otro marco se rechaza


class Nucleo:
    """Fuente activa, medidor de tasa y estado. Sin ROS: el nodo solo le pasa mensajes y publica lo que devuelve."""

    def __init__(self, cfg, fuente=None, reloj=time.monotonic, usar_cv2=True):
        self.cfg, self.reloj, self.usar_cv2 = cfg, reloj, usar_cv2
        self.caja = CajaSegura.desde_config(cfg['caja_segura'])
        self.rpy = tuple(float(v) for v in cfg['orientacion_rpy_deg'])
        self.cuaternion = fuentes.cuaternion_desde_rpy(*self.rpy)
        self.manual = FuenteManual(self.caja)
        self.medidor = MedidorHz()
        self.fuente = None
        self.mensaje_cambio = ''
        self.ultima = fuentes.Muestra()
        self.cambiar_fuente(fuente or cfg['fuente'])

    def _crear(self, nombre):
        if nombre == 'simulado':
            return FuenteSimulada(self.cfg, self.caja, self.reloj)
        if nombre == 'manual':
            return self.manual
        from irb120_control.vision.marcador import FuenteMarcador
        return FuenteMarcador(self.cfg, self.caja, self.reloj, usar_cv2=self.usar_cv2)

    def cambiar_fuente(self, nombre):
        """True si se cambió; False (y deja la actual) si el nombre no existe."""
        if nombre not in fuentes.FUENTES:
            self.mensaje_cambio = f'Fuente desconocida «{nombre}»: usar {", ".join(fuentes.FUENTES)}.'
            return False
        if self.fuente is not None and self.fuente.nombre == nombre:
            return True
        anterior = self.fuente
        self.fuente = self._crear(nombre)
        if anterior is not None and anterior is not self.manual:
            anterior.cerrar()
        self.medidor = MedidorHz()
        self.ultima = fuentes.Muestra()
        self.mensaje_cambio = f'Fuente: {nombre}.'
        return True

    def orden(self, texto):
        """Procesa un mensaje de /irb120/egm/orden; solo atiende «fuente». Devuelve el texto del efecto o None."""
        try:
            d = json.loads(texto)
        except (TypeError, ValueError):
            return None
        if not isinstance(d, dict) or d.get('accion') != 'fuente':
            return None
        self.cambiar_fuente(str(d.get('valor')))
        return self.mensaje_cambio

    def punto_manual(self, xyz, marco='base_link'):
        """Punto manual recibido. Devuelve un aviso (str) si se rechazó o se recortó; None si se aceptó tal cual."""
        if marco not in MARCOS_VALIDOS:
            return f'Marco «{marco}» no admitido: el punto debe venir en base_link (sin TF).'
        try:
            recortado = self.manual.fijar(tuple(xyz))
        except ValueError as exc:
            return f'Punto manual rechazado: {exc}'
        return 'Punto manual recortado a la caja segura.' if recortado else None

    def paso(self):
        """Una lectura de la fuente: devuelve (xyz, cuaternión) para publicar, o None si no hay objetivo."""
        self.ultima = self.fuente.leer()
        if self.ultima.xyz is None or not self.ultima.detectado:
            return None
        self.medidor.marcar(self.reloj())
        return self.ultima.xyz, self.cuaternion

    def estado(self):
        m = self.ultima
        pose = None if m.xyz is None else {'xyz_m': [round(v, 4) for v in m.xyz],
                                           'rpy_deg': [round(v, 2) for v in self.rpy]}
        activo = m.detectado and m.xyz is not None
        return {'fuente': self.fuente.nombre, 'detectado': bool(m.detectado),
                'hz': round(self.medidor.hz() if activo else 0., 1), 'pose': pose,
                'mensaje': m.mensaje or self.mensaje_cambio}

    def cerrar(self):
        self.fuente.cerrar()


def argumentos(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--fuente', choices=fuentes.FUENTES, help='fuente inicial (por defecto la del YAML)')
    ap.add_argument('--config', help='YAML de configuración (por defecto config/vision_seguimiento.yaml)')
    ap.add_argument('--hz', type=float, help='tasa de publicación del objetivo')
    ap.add_argument('--forma', choices=fuentes.FORMAS, help='forma de la trayectoria simulada')
    return ap.parse_args(argv)


def configuracion(args):
    cfg = fuentes.cargar_config(args.config)
    if args.hz is not None:
        if not (math.isfinite(args.hz) and 1. <= args.hz <= 250.):
            raise SystemExit('--hz debe estar entre 1 y 250.')
        cfg['hz'] = args.hz
    if args.forma:
        cfg['simulado']['forma'] = args.forma
    return cfg


def main(argv=None):
    args = argumentos(argv)
    cfg = configuracion(args)
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from geometry_msgs.msg import PointStamped, PoseStamped
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    class NodoVision(Node):
        def __init__(self):
            super().__init__('irb120_vision_seguimiento')
            self.nucleo = Nucleo(cfg, args.fuente)
            self.pub_pose = self.create_publisher(PoseStamped, OBJETIVO, 10)
            self.pub_estado = self.create_publisher(String, ESTADO, 10)
            self.pub_imagen = self.create_publisher(Image, IMAGEN, 1)
            self.create_subscription(String, ORDEN, self._orden, 10)
            self.create_subscription(PoseStamped, cfg['manual']['topico'], self._manual_pose, 10)
            self.create_subscription(PointStamped, PUNTO_RVIZ, self._manual_punto, 10)
            self.create_timer(1. / cfg['hz'], self._tic)
            self.create_timer(1. / cfg['hz_estado'], self._publicar_estado)
            self.get_logger().info(f'Visión de seguimiento: fuente «{self.nucleo.fuente.nombre}» a {cfg["hz"]:g} Hz, '
                                   f'caja segura {self.nucleo.caja}.')

        def _orden(self, msg):
            efecto = self.nucleo.orden(msg.data)
            if efecto:
                self.get_logger().info(efecto)

        def _manual_aviso(self, aviso):
            if aviso:
                self.get_logger().warn(aviso)

        def _manual_pose(self, msg):
            p = msg.pose.position
            self._manual_aviso(self.nucleo.punto_manual((p.x, p.y, p.z), msg.header.frame_id))

        def _manual_punto(self, msg):
            self._manual_aviso(self.nucleo.punto_manual((msg.point.x, msg.point.y, msg.point.z), msg.header.frame_id))

        def _tic(self):
            salida = self.nucleo.paso()
            imagen = self.nucleo.ultima.imagen
            if imagen is not None and cfg['marcador']['publicar_imagen'] and self.pub_imagen.get_subscription_count():
                self._publicar_imagen(imagen)
            if salida is None:
                return
            (x, y, z), (qx, qy, qz, qw) = salida
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
            msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
            msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
            self.pub_pose.publish(msg)

        def _publicar_imagen(self, imagen):
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camara'
            msg.height, msg.width = int(imagen.shape[0]), int(imagen.shape[1])
            msg.encoding, msg.step = 'bgr8', int(imagen.shape[1] * 3)
            msg.data = imagen.tobytes()
            self.pub_imagen.publish(msg)

        def _publicar_estado(self):
            self.pub_estado.publish(String(data=json.dumps(self.nucleo.estado(), ensure_ascii=False)))

    rclpy.init()
    nodo = NodoVision()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.nucleo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
