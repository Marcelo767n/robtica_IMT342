"""Nodo ROS 2 `irb120_egm`: puente entre los tópicos EGM y el servidor UDP de 4 ms. Contrato: docs/EGM_SEGUIMIENTO.md.

Escucha  /irb120/egm/objetivo_pose (PoseStamped, base_link, m)   /irb120/egm/objetivo_q (JointState, rad)
         /irb120/egm/orden (String JSON: activar|desactivar|retener|soltar|velocidad|fuente)
         /irb120/panel/estado (para leer estado['egm'])
Publica  /irb120/egm/estado (String JSON, 10 Hz)   /irb120/egm/medido/joint_states (JointState rad, 50 Hz)
         /irb120/panel/orden (egm_iniciar / egm_detener al activar / desactivar)
El UDP (servidor.py) corre en un hilo propio, aparte del ejecutor de rclpy.
  python -m irb120_control.egm.nodo_egm [--simulado] [--activar] [--soltar] [--config F.yaml]
"""
import argparse
import json
import math
import random
import signal
import threading
import time

from irb120_control.egm import config as cfgmod
from irb120_control.egm.limitador import Limitador
from irb120_control.egm.objetivo import Objetivo
from irb120_control.egm.servidor import Servidor

ESTADO, MEDIDO, ORDEN = '/irb120/egm/estado', '/irb120/egm/medido/joint_states', '/irb120/egm/orden'
POSE, Q, PANEL_ORDEN, PANEL_ESTADO = ('/irb120/egm/objetivo_pose', '/irb120/egm/objetivo_q',
                                      '/irb120/panel/orden', '/irb120/panel/estado')
REPOSO = [0., 0., 0., 0., 30., 0.]


class Egm:
    """Lógica del nodo sin ROS (se prueba sola): órdenes, estado y hilo UDP."""

    def __init__(self, cfg, transporte, enviar_panel):
        self.cfg, self.enviar_panel = cfg, enviar_panel
        self.limitador = Limitador(cfg)
        self.objetivo = Objetivo(cfg['objetivo_vigencia_s'])
        self.servidor = Servidor(transporte, self.limitador, self.objetivo, cfg)
        self.fuente, self.rapid = 'desconocida', 'espera'
        self.panel_activo = None          # estado['egm']['activo'] del panel (None: aún no se sabe)
        self._ultimo_pedido = -1e9
        self.parar = threading.Event()
        self.hilo = threading.Thread(target=self.servidor.correr, args=(self.parar,), daemon=True, name='egm-udp')

    def arrancar(self):
        self.hilo.start()

    def cerrar(self):
        self.parar.set()
        self.hilo.join(timeout=1.)

    def orden(self, cuerpo):
        accion, valor = cuerpo.get('accion'), cuerpo.get('valor')
        if accion == 'activar':
            self.servidor.poner_activo(True)
            self._ultimo_pedido = time.monotonic()
            self.enviar_panel('egm_iniciar')
        elif accion == 'desactivar':
            self.servidor.poner_activo(False)
            self.panel_activo = None
            self.enviar_panel('egm_detener')
        elif accion == 'retener':
            self.servidor.poner_retenido(True)
        elif accion == 'soltar':
            self.servidor.poner_retenido(False)
        elif accion == 'velocidad':
            self.limitador.poner_velocidad(valor)
        elif accion == 'fuente':
            self.fuente = str(valor)
        elif accion == 'registrar':
            self._registrar(valor)
        else:
            raise ValueError(f'Orden EGM desconocida: {accion}')

    def sincronizar_panel(self, egm_panel, ahora):
        """El panel es quien cambia de mover: si el nodo está activo y el panel aún no (orden perdida porque el
        panel arrancó después), se repite «egm_iniciar» cada 2 s; si el panel desactivó EGM, el nodo también."""
        activo_panel = bool((egm_panel or {}).get('activo'))
        antes, self.panel_activo = self.panel_activo, activo_panel
        if self.servidor.activo and not activo_panel:
            if antes is True:                         # el panel lo desactivó (botón o error): seguirlo
                self.servidor.poner_activo(False)
            elif ahora - self._ultimo_pedido > 2.:
                self._ultimo_pedido = ahora
                self.enviar_panel('egm_iniciar')

    def _registrar(self, ruta):
        """«registrar» con una ruta: empieza a grabar cada paquete; con null: para y escribe el JSON en la ruta."""
        if ruta:
            self._ruta_registro = str(ruta)
            self.servidor.grabar(True)
            return
        datos = self.servidor.grabar(False)
        ruta, self._ruta_registro = getattr(self, '_ruta_registro', None), None
        if ruta:
            from irb120_control.egm.servidor import CAMPOS_REGISTRO
            with open(ruta, 'w', encoding='utf-8') as f:
                json.dump({'campos': CAMPOS_REGISTRO, 'muestras': datos}, f)

    def pose(self, frame_id, xyz, quat):
        q_ref = self.servidor.instantanea()['q_medido'] or REPOSO
        return self.objetivo.poner_pose(frame_id, xyz, quat, q_ref)

    def estado(self):
        s = self.servidor.instantanea()
        edad = self.objetivo.edad_s()
        s.update(velocidad_pct=self.limitador.pct, fuente=self.fuente, rapid=self.rapid,
                 objetivo_edad_s=None if edad is None else round(edad, 3))
        return s

    def estado_json(self):
        return json.dumps(_finito(self.estado()), ensure_ascii=False, allow_nan=False)


def _finito(valor):
    if isinstance(valor, float):
        return valor if math.isfinite(valor) else None
    if isinstance(valor, dict):
        return {k: _finito(v) for k, v in valor.items()}
    if isinstance(valor, (list, tuple)):
        return [_finito(v) for v in valor]
    return valor


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--simulado', action='store_true', help='IRC5 simulado en 127.0.0.1')
    parser.add_argument('--config', help='YAML adicional')
    parser.add_argument('--activar', action='store_true', help='enviar «activar» al arrancar (demo simulada)')
    parser.add_argument('--soltar', action='store_true', help='empezar sin retención manual (demo simulada)')
    args = parser.parse_args(argv)
    cfg = cfgmod.cargar(args.config, simulado=args.simulado or None)
    if args.soltar:
        cfg['iniciar_retenido'] = False
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from irb120_control.protocolo import EGMTransport
    transporte = EGMTransport(cfg['ip_escucha'], int(cfg['puerto']), cfg['ip_controlador'])
    rclpy.init(args=[])
    nodo = rclpy.create_node('irb120_egm')
    pub_panel = nodo.create_publisher(String, PANEL_ORDEN, 10)

    def enviar_panel(accion):
        if not rclpy.ok():                     # ROS ya cerrado (Ctrl-C): no hay a quién avisar
            return
        try:
            pub_panel.publish(String(data=json.dumps({'id': random.randint(1, 10 ** 6), 'accion': accion})))
            nodo.get_logger().info(f'Orden al panel: {accion}')
        except Exception as exc:               # contexto inválido al apagar
            print(f'No se pudo avisar al panel ({accion}): {exc}', flush=True)

    egm = Egm(cfg, transporte, enviar_panel)
    pub_estado = nodo.create_publisher(String, ESTADO, 10)
    pub_medido = nodo.create_publisher(JointState, MEDIDO, 10)

    def on_orden(m):
        try:
            egm.orden(json.loads(m.data))
        except (ValueError, TypeError, AttributeError) as exc:
            nodo.get_logger().warning(f'Orden EGM rechazada: {exc}')

    def on_pose(m):
        p, q = m.pose.position, m.pose.orientation
        motivo = egm.pose(m.header.frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        if motivo:
            nodo.get_logger().warning(f'Objetivo no usable: {motivo}', throttle_duration_sec=2.)

    def on_q(m):
        egm.objetivo.poner_q([math.degrees(v) for v in m.position])

    def on_panel(m):
        try:
            estado_egm = json.loads(m.data).get('egm', {})
        except (ValueError, AttributeError):
            return
        egm.rapid = estado_egm.get('rapid', egm.rapid)
        egm.sincronizar_panel(estado_egm, time.monotonic())

    nodo.create_subscription(String, ORDEN, on_orden, 10)
    nodo.create_subscription(PoseStamped, POSE, on_pose, 10)
    nodo.create_subscription(JointState, Q, on_q, 10)
    nodo.create_subscription(String, PANEL_ESTADO, on_panel, 10)
    nodo.create_timer(1. / cfg['estado_hz'], lambda: pub_estado.publish(String(data=egm.estado_json())))

    def publicar_medido():
        q = egm.servidor.instantanea()['q_medido']
        if q is None:
            return
        msg = JointState()
        msg.header.stamp = nodo.get_clock().now().to_msg()
        msg.name = [f'joint_{i + 1}' for i in range(6)]
        msg.position = [math.radians(v) for v in q]
        pub_medido.publish(msg)
    nodo.create_timer(1. / cfg['medido_hz'], publicar_medido)

    def interrumpir(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrumpir)
    egm.arrancar()
    nodo.get_logger().info(f"irb120_egm: UDP {cfg['ip_escucha']}:{cfg['puerto']} (controlador {cfg['ip_controlador']}"
                           f"{', SIMULADO' if cfg['simulado'] else ''}); velocidad {egm.limitador.pct:g} %.")
    inicio = time.monotonic()
    pendiente = args.activar
    try:
        while rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=.05)
            if pendiente and time.monotonic() - inicio > 2.:   # dar tiempo al descubrimiento DDS del panel
                pendiente = False
                egm.orden({'accion': 'activar'})
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if egm.servidor.activo:   # dejar el robot sin EGM: el panel vuelve el PP a ServidorPC
            egm.orden({'accion': 'desactivar'})
            fin = time.monotonic() + .5
            while rclpy.ok() and time.monotonic() < fin:
                rclpy.spin_once(nodo, timeout_sec=.05)
        egm.cerrar()
        transporte.close()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
