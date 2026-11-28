"""Nodo ROS 2 del panel: posturas medida/objetivo para RViz y tópicos del panel de RViz.

Publica  /irb120/control/{medido,objetivo}/joint_states  (sensor_msgs/JointState, radianes, 10 Hz)
         /irb120/control/tf_static  base_link → medido/base_link y objetivo/base_link
         /irb120/panel/estado       (std_msgs/String JSON, 4 Hz y tras cada orden)
Escucha  /irb120/panel/orden        (std_msgs/String JSON, ver ordenes.py)
         /irb120/trayectoria/punto_externo  (geometry_msgs/PoseStamped, visión → buzón de puntos)
Modo EGM (docs/EGM_SEGUIMIENTO.md): con EGM activo publica /irb120/egm/objetivo_q y /irb120/egm/orden
(el movimiento del panel sale por EGM) y escucha /irb120/egm/medido/joint_states; el gemelo «medido»
se publica entonces a 50 Hz con la medida EGM.

punto_externo: frame_id 'base_link' (otro marco se rechaza: sin TF por ahora), posición en metros y cuaternión.
La pose es la del TCP DEL PROYECTO (150 mm sobre z de la brida), no la de tool0: así el nodo de visión pide
«lleva la punta de la herramienta aquí». Debe ser alcanzable por IK; si no, se registra como rechazada
(estado['buzon_rechazados']) y no entra al buzón. Origen del punto: 'vision'.
"""
import json
import math

from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from irb120_control.panel.cinematica import pose_desde_cuaternion
from irb120_control.panel.despacho import Despachador
from irb120_control.panel.ordenes import Ordenes
from irb120_control.rws_j6 import Refused

STATE_TOPIC = '/irb120/panel/estado'
ORDER_TOPIC = '/irb120/panel/orden'
POINT_TOPIC = '/irb120/trayectoria/punto_externo'
EGM_Q_TOPIC, EGM_ORDEN_TOPIC = '/irb120/egm/objetivo_q', '/irb120/egm/orden'
EGM_MEDIDO_TOPIC = '/irb120/egm/medido/joint_states'
NOMBRES = [f'joint_{i + 1}' for i in range(6)]
TF_REMAP = ['--ros-args', '-r', '/tf:=/irb120/control/tf', '-r', '/tf_static:=/irb120/control/tf_static']


def crear_nodo():
    return Node('irb120_panel_rws', cli_args=TF_REMAP, use_global_arguments=False)


class PuenteRos:
    def __init__(self, node, panel):
        self.node, self.panel = node, panel
        self.ordenes = Ordenes(panel)
        self.despacho = Despachador(self.ordenes, self.publish_state)
        self.static = StaticTransformBroadcaster(node)
        anchors = []
        for prefix in ('medido/', 'objetivo/'):
            anchor = TransformStamped()
            anchor.header.stamp = node.get_clock().now().to_msg()
            anchor.header.frame_id, anchor.child_frame_id = 'base_link', prefix + 'base_link'
            anchor.transform.rotation.w = 1.
            anchors.append(anchor)
        self.static.sendTransform(anchors)
        self.measured_pub = node.create_publisher(JointState, '/irb120/control/medido/joint_states', 10)
        self.target_pub = node.create_publisher(JointState, '/irb120/control/objetivo/joint_states', 10)
        self.state_pub = node.create_publisher(String, STATE_TOPIC, 10)
        node.create_subscription(String, ORDER_TOPIC, self.on_order, 10)
        node.create_subscription(PoseStamped, POINT_TOPIC, self.on_point, 10)
        self.egm_q_pub = node.create_publisher(JointState, EGM_Q_TOPIC, 10)
        self.egm_orden_pub = node.create_publisher(String, EGM_ORDEN_TOPIC, 10)
        node.create_subscription(JointState, EGM_MEDIDO_TOPIC, self.on_egm_medido, 10)
        panel.egm.publicar_q, panel.egm.publicar_orden = self.publicar_egm_q, self.publicar_egm_orden
        self._tic = 0
        node.create_timer(.02, self.publish_joints)   # 50 Hz con EGM activo; 10 Hz (1 de cada 5) sin EGM
        node.create_timer(.25, self.publish_state)

    def publicar_egm_q(self, q_deg):
        message = JointState()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name = NOMBRES
        message.position = [math.radians(v) for v in q_deg]
        self.egm_q_pub.publish(message)

    def publicar_egm_orden(self, cuerpo):
        self.egm_orden_pub.publish(String(data=json.dumps(cuerpo)))

    def on_egm_medido(self, message):
        if len(message.position) == 6:
            self.panel.egm.medida([math.degrees(v) for v in message.position])

    def on_order(self, message):
        self.despacho.atender(message.data)   # 'trayectoria' y 'vista_previa' en un hilo aparte

    def on_point(self, message):
        p, q = message.pose.position, message.pose.orientation
        try:
            pose = pose_desde_cuaternion(message.header.frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        except Refused as exc:
            self.panel.buzon.rechazar('vision', str(exc))
            self.panel.say(f'Buzón: punto de vision rechazado: {exc}')
            return
        try:
            self.panel.punto_externo(pose, origen='vision')   # el rechazo ya queda registrado
        except Refused:
            pass

    def publish_state(self):
        self.state_pub.publish(String(data=self.ordenes.estado()))

    def publish_joints(self):
        self._tic += 1
        if not self.panel.egm.activo and self._tic % 5:
            return
        stamp = self.node.get_clock().now().to_msg()
        for publisher, q in ((self.measured_pub, self.panel.fresh_measurement()),
                             (self.target_pub, self.panel.target_copy())):
            if q is None:
                continue
            message = JointState()
            message.header.stamp = stamp
            message.name = [f'joint_{i + 1}' for i in range(6)]
            message.position = [math.radians(v) for v in q]
            publisher.publish(message)
