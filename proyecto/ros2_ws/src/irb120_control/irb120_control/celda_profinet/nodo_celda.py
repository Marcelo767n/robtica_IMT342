"""Nodo ROS 2 `irb120_celda_robot`: envoltorio de la máquina de estados del lado robot (maquina.py).

Escucha  /irb120/celda/plc_entradas · /irb120/panel/estado · /irb120/control/medido/joint_states (rad)
         /irb120/celda/color · /irb120/celda/orden {"accion": habilitar|deshabilitar|acusar|fuente_color|confirmar_retiro}
         /irb120/vision/lectura (objetivo del retiro con cámara) · /irb120/celda/pinza (confirmación de la pinza)
Publica  /irb120/celda/robot_salidas (cambios y 1 Hz) · /irb120/celda/color_solicitud
         /irb120/panel/orden · /irb120/celda/estado (4 Hz). Tic a 10 Hz.

    python -m irb120_control.celda_profinet.nodo_celda [--config yaml] [--habilitar] [--carpeta DIR]"""
import argparse
import json
import math
import time
from uuid import uuid4

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from irb120_control.celda_profinet import config
from irb120_control.celda_profinet.maquina import Entrada, Maquina
from irb120_control.celda_profinet.senales import PINZA
from irb120_control.celda_profinet.telegrama import codigo_fase


def _json(msg):
    try:
        d = json.loads(msg.data)
        return d if isinstance(d, dict) else None
    except ValueError:
        return None


class NodoCelda(Node):
    def __init__(self, cfg, archivo_de, habilitar):
        super().__init__('irb120_celda_robot')
        if habilitar:
            cfg['habilitar_al_inicio'] = True
        self.cfg, self.maquina = cfg, Maquina(cfg, archivo_de)
        self.edad_enlace = cfg['tiempos']['edad_enlace_max_s']
        self.plc = self.estado_brazo = self.q = self.color = None
        self.t_plc = self.t_estado = self.t_q = None
        self.fuente_color, self.etapa_plc = cfg['color']['fuente'], 0
        self.ultimas_salidas, self.t_salidas = None, 0.
        self.ultimo_estado = {}
        self.vision = self.pinza = self.t_vision = self.t_pinza = None
        self.sesion = uuid4().hex
        self.pub_salidas = self.create_publisher(String, '/irb120/celda/robot_salidas', 10)
        self.pub_solicitud = self.create_publisher(String, '/irb120/celda/color_solicitud', 10)
        self.pub_orden = self.create_publisher(String, '/irb120/panel/orden', 10)
        self.pub_estado = self.create_publisher(String, '/irb120/celda/estado', 10)
        self.create_subscription(String, '/irb120/celda/plc_entradas', self._plc, 10)
        self.create_subscription(String, '/irb120/panel/estado', self._brazo, 10)
        self.create_subscription(JointState, '/irb120/control/medido/joint_states', self._joints, 10)
        self.create_subscription(String, '/irb120/celda/color', self._color, 10)
        self.create_subscription(String, '/irb120/celda/orden', self._orden, 10)
        self.create_subscription(String, '/irb120/vision/lectura', self._lectura, 10)
        self.create_subscription(String, '/irb120/celda/pinza', self._pinza, 10)
        self.create_timer(1. / cfg['tick_hz'], self._tic)
        self.create_timer(.25, self._publicar_estado)
        self.get_logger().info(f"Celda del robot lista (habilitada: {self.maquina.habilitada}).")

    def _plc(self, msg):
        d = _json(msg)
        if d is not None:
            self.plc, self.t_plc = d, time.monotonic()
            self.etapa_plc = d.get('etapa_plc', 0)

    def _brazo(self, msg):
        d = _json(msg)
        if d is not None:
            self.estado_brazo, self.t_estado = d, time.monotonic()

    def _joints(self, msg):
        if len(msg.position) == 6:
            self.q, self.t_q = [math.degrees(v) for v in msg.position], time.monotonic()

    def _color(self, msg):
        d = _json(msg)
        if d is not None and d.get('sesion', self.sesion) == self.sesion:
            self.color = d
            self.fuente_color = d.get('fuente', self.fuente_color)

    def _lectura(self, msg):
        d = _json(msg)
        if d is not None:
            self.vision, self.t_vision = d, time.monotonic()

    def _pinza(self, msg):
        d = _json(msg)
        if d is not None:
            self.pinza, self.t_pinza = d, time.monotonic()

    def _orden(self, msg):
        d = _json(msg) or {}
        accion = d.get('accion')
        if accion == 'habilitar':
            self.maquina.habilitar()
        elif accion == 'deshabilitar':
            self.maquina.deshabilitar()
        elif accion == 'acusar':
            self.maquina.acusar()
        elif accion == 'confirmar_retiro':
            self.maquina.confirmar_retiro()
        elif accion == 'fuente_color':
            self.fuente_color = d.get('valor')

    def _tic(self):
        ahora = time.monotonic()
        plc = self.plc or {}
        enlace = bool(plc.get('enlace')) and self.t_plc is not None and ahora - self.t_plc <= self.edad_enlace
        edad = lambda t: None if t is None else ahora - t
        salida = self.maquina.tick(Entrada(
            t=ahora, plc=plc.get('senales') or {}, enlace=enlace, robot=self.estado_brazo, robot_edad=edad(self.t_estado),
            q=self.q, q_edad=edad(self.t_q), color=self.color,
            vision=self.vision, vision_edad=edad(self.t_vision), pinza=self.pinza, pinza_edad=edad(self.t_pinza)))
        for linea in self.maquina.tomar_log():
            self.get_logger().info(linea)
        for o in salida.ordenes:
            self.get_logger().info(f'Orden al brazo: {json.dumps(o)[:200]}')
            self.pub_orden.publish(String(data=json.dumps(o)))
        for s in salida.color_solicitudes:
            self.pub_solicitud.publish(String(data=json.dumps({**s, 'sesion': self.sesion})))
        if self.ultimo_estado.get('fase') == 'lectura' and salida.estado['fase'] != 'lectura':
            self.color = None
            self.pub_solicitud.publish(String(data=json.dumps({
                'cancelar': True, 'sesion': self.sesion,
            })))
        cuerpo = dict(salida.rb, fase_codigo=codigo_fase(salida.estado['fase']))
        if salida.pinza is not None:
            cuerpo[PINZA] = salida.pinza
        if cuerpo != self.ultimas_salidas or ahora - self.t_salidas >= 1.:
            self.ultimas_salidas, self.t_salidas = cuerpo, ahora
            self.pub_salidas.publish(String(data=json.dumps(cuerpo)))
        self.ultimo_estado = salida.estado
        self.ultimo_estado['plc'] = dict(salida.estado['plc'], etapa=self.etapa_plc)

    def _publicar_estado(self):
        if self.ultimo_estado:
            self.pub_estado.publish(String(data=json.dumps({**self.ultimo_estado, 'fuente_color': self.fuente_color})))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=None, help='YAML que se superpone a config/celda_profinet.yaml')
    p.add_argument('--habilitar', action='store_true', help='arranca habilitada (por defecto lo manda RViz)')
    p.add_argument('--carpeta', default='salidas/trayectorias', help='carpeta de trayectorias NN_*.json')
    p.add_argument('--fuente-color', choices=('manual', 'simulado', 'camara'))
    args, resto = p.parse_known_args(argv)
    from irb120_conexion.rutas import PROJECT
    from irb120_control.celda import config as catalogo
    cfg = config.cargar(args.config)
    if args.fuente_color:
        cfg['color']['fuente'] = args.fuente_color
    rutas = catalogo.rutas({}, args.carpeta, PROJECT)
    archivo_de = lambda n: rutas[n].name if n in rutas else None
    rclpy.init(args=resto)
    nodo = NodoCelda(cfg, archivo_de, args.habilitar)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
