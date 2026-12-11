"""Puente de la sesión del detector CW hacia RViz (nodo rclpy en un hilo propio, 10 Hz).

Publica /irb120/vision/objeto (caja detectada), /irb120/vision/escena (celda, una vez, TRANSIENT_LOCAL),
/irb120/vision/imagen_anotada (≤ 8 Hz), y la TF estática base_link → camara_cw en /irb120/control/tf_static.
«Enviar al buzón» publica UNA PoseStamped de aproximación en /irb120/trayectoria/punto_externo; el panel la
verifica y la deja en su buzón: este nodo nunca mueve el robot ni envía nada por su cuenta.

rclpy se importa al crear el puente: sin --rviz el detector no necesita ROS.
"""
import os
import threading
import time

from .marcadores_cw import (TOPICO_ESCENA, TOPICO_IMAGEN_ANOTADA, TOPICO_OBJETO, TOPICO_TF_STATIC, MARCO_CAMARA,
                            celda_desde_perfil, marcadores_caja, marcadores_escena, mensaje_tf)

PERIODO_S = 0.1
PERIODO_IMAGEN_S = 0.125          # ≤ 8 Hz
ANTIDOBLE_CLIC_S = 2.
DOMINIO_SIMULADO, DOMINIO_REAL = 121, 120
TOPICO_PUNTO = '/irb120/trayectoria/punto_externo'


def _mensaje_pose_defecto(xyz_mm, rpy_deg):
    """PoseStamped con la misma convención que publicar_punto.mensaje_pose."""
    from irb120_control.panel.cinematica import kinematics
    from irb120_control.vision.publicar_punto import mensaje_pose
    return mensaje_pose(xyz_mm, rpy_deg, kinematics()[3])


class PuenteRviz:
    def __init__(self, sesion, dominio, calib, perfil, anotar=None, mensaje_pose=None):
        os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import Image
        from tf2_msgs.msg import TFMessage
        from visualization_msgs.msg import MarkerArray
        from .imagen_ros import QOS_IMAGEN

        if not isinstance(dominio, int) or not 0 <= dominio <= 166:
            raise ValueError('dominio ROS fuera de rango')
        if calib is None:
            raise ValueError('RViz necesita una calibración de cinta (cinta_base.yaml)')
        self.sesion, self.dominio, self.calib, self.perfil = sesion, dominio, calib, perfil
        self._anotar = anotar or self._anotar_defecto
        self._mensaje_pose = mensaje_pose or _mensaje_pose_defecto
        self._rclpy = rclpy
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=dominio)
        self.nodo = rclpy.create_node('irb120_vision_rviz', context=self.ctx)
        latch = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST,
                           reliability=ReliabilityPolicy.RELIABLE)
        self.pub_objeto = self.nodo.create_publisher(
            MarkerArray, TOPICO_OBJETO, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.pub_escena = self.nodo.create_publisher(MarkerArray, TOPICO_ESCENA, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_tf = self.nodo.create_publisher(TFMessage, TOPICO_TF_STATIC, latch)
        self.pub_imagen = self.nodo.create_publisher(Image, TOPICO_IMAGEN_ANOTADA, QOS_IMAGEN)
        self.pub_punto = self.nodo.create_publisher(PoseStamped, TOPICO_PUNTO, 10)
        self.celda_px = celda_desde_perfil(perfil, getattr(getattr(sesion, 'params', None), 'poligono_px', None))
        self._ultimo_envio, self._ultima_imagen, self._sello_imagen = -1e9, 0., None
        self._aviso = False
        self.publicados = {'objeto': 0, 'imagen': 0}
        self.ejecutor = SingleThreadedExecutor(context=self.ctx)
        self.ejecutor.add_node(self.nodo)
        self.hilo = threading.Thread(target=self._girar, daemon=True, name='puente_rviz')
        self._cerrado = False
        self._publicar_estatico()
        self.nodo.create_timer(PERIODO_S, self._tick)
        sesion.enviador = self.enviar

    # --- ciclo de vida -------------------------------------------------------------
    def iniciar(self):
        self.hilo.start()
        return self

    def _girar(self):
        try:
            self.ejecutor.spin()
        except Exception:   # el contexto se cerró: salida normal
            pass

    def cerrar(self):
        if self._cerrado:
            return
        self._cerrado = True
        try:
            self.sesion.enviador = None
        except Exception:
            pass
        self.ejecutor.shutdown()
        if self.hilo.is_alive():
            self.hilo.join(timeout=3)
        self.nodo.destroy_node()
        self.ctx.try_shutdown()

    def __enter__(self):
        return self.iniciar()

    def __exit__(self, *a):
        self.cerrar()

    # --- publicación -----------------------------------------------------------------
    def _publicar_estatico(self):
        self.pub_tf.publish(mensaje_tf(self.calib, self.nodo.get_clock().now().to_msg()))
        self.pub_escena.publish(marcadores_escena(self.calib, self.celda_px))

    def _anotar_defecto(self, inst):
        from .vista_cw import anotar
        cuadro = inst['cuadro']
        pol = getattr(getattr(self.sesion, 'params', None), 'poligono_px', None)
        lut = getattr(getattr(self.sesion, 'detector', None), 'lut', None)
        return anotar(cuadro, pol, inst['resultado'], inst['decision'], self.calib, inst['pose'], lut)

    def _tick(self):
        try:
            inst = self.sesion.instantanea()
            ahora = time.monotonic()
            self.pub_objeto.publish(marcadores_caja(inst, ahora))
            self.publicados['objeto'] += 1
            if inst.get('cuadro') is not None and inst.get('sello') != self._sello_imagen and ahora - self._ultima_imagen >= PERIODO_IMAGEN_S:
                from .imagen_ros import codificar
                self._ultima_imagen, self._sello_imagen = ahora, inst.get('sello')
                self.pub_imagen.publish(codificar(self._anotar(inst), self.nodo.get_clock().now().to_msg(), MARCO_CAMARA))
                self.publicados['imagen'] += 1
        except Exception as exc:   # un fallo puntual no debe matar el puente
            if not self._aviso:
                self._aviso = True
                self.nodo.get_logger().error(f'puente RViz: {exc!r}')

    # --- envío al buzón --------------------------------------------------------------
    def enviar(self):
        """Publica UNA PoseStamped de aproximación si no hay bloqueos. Devuelve el texto para el operador."""
        ahora = time.monotonic()
        if ahora - self._ultimo_envio < ANTIDOBLE_CLIC_S:
            return 'Espera: ya se envió hace menos de 2 s'
        inst = self.sesion.instantanea()
        motivos = list(inst['motivos'])
        if self.dominio == DOMINIO_REAL and self.calib.estado != 'medida' and 'calibración provisional (no medida)' not in motivos:
            motivos.append('dominio real (120): se exige calibración medida')
        if motivos:
            return 'NO enviado, BLOQUEADO: ' + '; '.join(motivos)
        ag = inst['agarre']
        if ag is None:
            return 'NO enviado: sin objetivo de agarre'
        if self.pub_punto.get_subscription_count() == 0:
            return (f'NO enviado: nadie escucha {TOPICO_PUNTO} en el dominio {self.dominio} '
                    '(¿está abierto el panel? ./brazo.sh sesion --simulado)')
        x, y, z, roll, pitch, yaw = ag.pose_aproximacion
        mensaje = self._mensaje_pose((x, y, z), (roll, pitch, yaw))
        mensaje.header.stamp = self.nodo.get_clock().now().to_msg()
        self.pub_punto.publish(mensaje)
        self._ultimo_envio = ahora
        return (f'Enviado al buzón (aproximación) X {x:.0f} Y {y:.0f} Z {z:.0f} mm, yaw {yaw:.0f}°: '
                'el panel lo verifica; el robot NO se mueve hasta que lo ordenes allí')
