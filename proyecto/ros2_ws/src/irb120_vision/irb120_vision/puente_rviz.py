"""Puente de la sesión del detector CW hacia RViz (nodo rclpy en un hilo propio, 10 Hz).

Publica /irb120/vision/lectura (JSON, 10 Hz: la lectura que usa la celda para decidir el color y el retiro; ver
`lectura_dict`), /irb120/vision/objeto (caja detectada), /irb120/vision/escena (celda, una vez, TRANSIENT_LOCAL),
/irb120/vision/imagen_anotada (≤ 8 Hz), y la TF estática base_link → camara_cw en /irb120/control/tf_static.
«Confirmar retiro» publica {"accion":"confirmar_retiro"} en /irb120/celda/orden (la celda solo lo acepta si está
esperando la confirmación de UN retiro). «Enviar al buzón» publica UNA PoseStamped de aproximación en /irb120/trayectoria/punto_externo; el panel la
verifica y la deja en su buzón: este nodo nunca mueve el robot ni envía nada por su cuenta.

rclpy se importa al crear el puente: sin --rviz el detector no necesita ROS.
"""
import json
import math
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
TOPICO_LECTURA = '/irb120/vision/lectura'
TOPICO_ORDEN_CELDA, TOPICO_ESTADO_CELDA = '/irb120/celda/orden', '/irb120/celda/estado'


def _f(v, d=1):
    return None if v is None else round(float(v), d)


def _lista(v, d=1):
    return [round(float(x), d) for x in v]


def lectura_dict(inst, ahora, seq):
    """Lectura de visión para la celda (JSON-serializable) a partir de `SesionCW.instantanea()`.

    `ahora` es time.monotonic() de quien publica y `seq` el contador de publicaciones. `edad_s` es la edad del último
    cuadro: si la cámara murió o no hay cuadros nuevos CRECE y la fuente de color descarta la lectura (None = sin
    cuadros). `cuadro` identifica el cuadro (la fuente no cuenta dos veces el mismo). `confianza`: 1 con decisión
    negro/blanco estable que coincide con el cuadro actual, 0,5 con decisión pero el cuadro actual no coincide, 0 sin
    decisión o no_seguro (no hay una probabilidad medida: no se inventa una)."""
    dec, res = inst.get('decision') or {}, inst.get('resultado')
    decision, clase = dec.get('decision'), None if res is None else res.clase
    sello, pose, ag, mov = inst.get('sello'), inst.get('pose'), inst.get('agarre'), inst.get('movimiento')
    edad = None if sello is None else max(0., ahora - sello)
    if decision in ('negro', 'blanco'):
        confianza = 1. if clase == decision else .5
    else:
        confianza = 0.
    return {
        'seq': int(seq), 'decision': decision, 'clase': clase, 'motivo': None if res is None else res.motivo,
        'id_pasada': dec.get('id'), 'detenido': bool(dec.get('detenido')), 'confianza': confianza,
        'calibracion': inst.get('calibracion'), 'camara_movida': None if mov is None else bool(mov.movida),
        'simulado': bool(inst.get('simulado')), 'edad_s': _f(edad, 3), 'cuadro': None if sello is None else round(float(sello), 6),
        'listo': bool(inst.get('listo')), 'motivos': [str(m) for m in inst.get('motivos', ())],
        'pose': None if pose is None else {
            'nombre': pose.nombre, 'centro': _lista(pose.centro_base_mm), 'z_tapa': _f(pose.z_tapa_mm), 'yaw': _f(pose.yaw_deg),
            'dims': _lista(pose.dims_mm), 'iou': _f(pose.iou, 3), 'estimado': bool(pose.tamano_estimado)},
        'agarre': None if ag is None else {
            'aprox': _lista(ag.pose_aproximacion, 3), 'agarre': _lista(ag.pose_agarre, 3),
            'inclinacion': _f(ag.inclinacion_deg), 'alcanzable': bool(ag.alcanzable), 'cabe': bool(ag.cabe_en_pinza)}}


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
        from std_msgs.msg import String
        self._String = String
        self.pub_lectura = self.nodo.create_publisher(String, TOPICO_LECTURA, 10)
        self.pub_orden = self.nodo.create_publisher(String, TOPICO_ORDEN_CELDA, 10)
        self.nodo.create_subscription(String, TOPICO_ESTADO_CELDA, self._estado_celda, 10)
        self._seq, self._ultima_confirmacion = 0, -1e9
        self.celda_estado, self._t_celda = None, None
        self.celda_px = celda_desde_perfil(perfil, getattr(getattr(sesion, 'params', None), 'poligono_px', None))
        self._ultimo_envio, self._ultima_imagen, self._sello_imagen = -1e9, 0., None
        self._aviso = False
        self.publicados = {'objeto': 0, 'imagen': 0}
        self.ejecutor = SingleThreadedExecutor(context=self.ctx)
        self.ejecutor.add_node(self.nodo)
        self.hilo = threading.Thread(target=self._girar, daemon=True, name='puente_rviz')
        self._cerrado = False
        self._clave_aruco = self._datos_aruco()[1]
        self._publicar_estatico()
        self.nodo.create_timer(PERIODO_S, self._tick)
        sesion.enviador = self.enviar
        sesion.confirmador = self.confirmar_retiro
        sesion.celda = self.estado_celda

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
            self.sesion.enviador = self.sesion.confirmador = self.sesion.celda = None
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
    def _datos_aruco(self):
        """((marcadores, estado) o None, clave que cambia cuando hay que redibujar los ArUco de la escena)."""
        datos = getattr(self.sesion, 'datos_aruco', lambda: None)()
        if not datos:
            return None, None
        e = datos[1]
        return datos, (e.get('estado'), e.get('ultima'), tuple(e.get('calibrados') or ()))

    def _publicar_estatico(self):
        self.pub_tf.publish(mensaje_tf(self.calib, self.nodo.get_clock().now().to_msg()))
        self.pub_escena.publish(marcadores_escena(self.calib, self.celda_px, self._datos_aruco()[0]))

    def actualizar_calibracion(self, calib):
        """La sesión cambió de calibración (recalibración con ArUco): TF y escena nuevas."""
        self.calib = calib
        self._clave_aruco = self._datos_aruco()[1]
        self._publicar_estatico()

    def _anotar_defecto(self, inst):
        from .vista_cw import anotar
        cuadro = inst['cuadro']
        pol = getattr(getattr(self.sesion, 'params', None), 'poligono_px', None)
        lut = getattr(getattr(self.sesion, 'detector', None), 'lut', None)
        return anotar(cuadro, pol, inst['resultado'], inst['decision'], self.calib, inst['pose'], lut)

    def _estado_celda(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            self.celda_estado, self._t_celda = d, time.monotonic()

    def estado_celda(self):
        """{fase, espera_confirmacion, detalle} de la celda si su estado es reciente (< 2 s); si no, None."""
        d = self.celda_estado
        if d is None or time.monotonic() - self._t_celda > 2.:
            return None
        return {'fase': d.get('fase'), 'espera_confirmacion': bool(d.get('espera_confirmacion')), 'detalle': d.get('detalle')}

    def _tick(self):
        try:
            inst = self.sesion.instantanea()
            ahora = time.monotonic()
            clave = self._datos_aruco()[1]
            if clave != self._clave_aruco:
                self._clave_aruco = clave
                self._publicar_estatico()
            self._seq += 1
            self.pub_lectura.publish(self._String(data=json.dumps(lectura_dict(inst, ahora, self._seq))))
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

    # --- confirmación del retiro -----------------------------------------------------
    def confirmar_retiro(self):
        """Publica «confirmar_retiro» solo si la celda dice que espera la confirmación de un retiro."""
        ahora = time.monotonic()
        if ahora - self._ultima_confirmacion < ANTIDOBLE_CLIC_S:
            return 'Espera: ya se confirmó hace menos de 2 s'
        c = self.estado_celda()
        if c is None:
            return 'NO confirmado: no llega el estado de la celda (¿está `brazo celda` en marcha, dominio %d?)' % self.dominio
        if not c['espera_confirmacion']:
            return f'NO confirmado: la celda no espera ninguna confirmación (fase «{c["fase"]}»)'
        if self.pub_orden.get_subscription_count() == 0:
            return f'NO confirmado: nadie escucha {TOPICO_ORDEN_CELDA}'
        self.pub_orden.publish(self._String(data=json.dumps({'accion': 'confirmar_retiro'})))
        self._ultima_confirmacion = ahora
        return 'Retiro CONFIRMADO: la celda moverá el brazo para retirar la caja negra'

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
