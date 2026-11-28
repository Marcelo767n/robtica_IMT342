"""Nodo ROS 2 `irb120_plc_profinet_sim`: el PLC de la mesa simplificado (logica_plc.py) para probar sin hardware.

Por defecto (`--via tcp`) es CLIENTE TCP de irb120_profinet_io con el mismo telegrama «celda» que el PLC real.
Con `--via topicos` usa /irb120/sim/plc_a_robot y /irb120/sim/robot_a_plc (para pruebas puras).
Mando en caliente: /irb120/sim/plc_orden {"emergencia":0|1, "ciclico":0|1}. Estado: /irb120/sim/plc_estado.

    python -m irb120_control.celda_profinet.plc_simulado [--ip 127.0.0.1] [--puerto 2000] [--ciclico]
        [--t-robot 15] [--t-cw 2] [--emergencia-caja N --emergencia-fase caja|espera_retiro --emergencia-s 3]"""
import argparse
import json
import logging
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from irb120_control.celda_profinet.logica_plc import LogicaPlc
from irb120_control.celda_profinet.telegrama import LARGO, TramaPlc, TramaRobot


ETAPAS = {'pausa': 0, 'caja': 1, 'ack': 2, 'espera_retiro': 3, 'espera_zona': 4, 'cw': 5, 'falla': 90, 'emergencia': 99}


class NodoPlcSim(Node):
    def __init__(self, args, logica):
        super().__init__('irb120_plc_profinet_sim')
        self.logica, self.via, self.rb, self.t_rb, self.vida = logica, args.via, None, None, False
        self.estado_pub = self.create_publisher(String, '/irb120/sim/plc_estado', 10)
        self.create_subscription(String, '/irb120/sim/plc_orden', self._orden, 10)
        self.vistos = 0
        if args.via == 'tcp':
            from irb120_control.plc.transporte import Transporte
            self.transporte = Transporte(self._trama, modo='cliente', ip=args.ip, puerto=args.puerto, guardian_s=1.,
                                         largo=LARGO, decodificar=TramaRobot.unpack)
            self.transporte.iniciar()
            self.get_logger().info(f'PLC simulado: cliente TCP de {args.ip}:{args.puerto}')
        else:
            self.pub = self.create_publisher(String, '/irb120/sim/plc_a_robot', 10)
            self.create_subscription(String, '/irb120/sim/robot_a_plc', self._rb_topico, 10)
        self.create_timer(.1, self._tic)

    def _trama(self, trama):
        self.rb, self.t_rb = trama.senales, time.monotonic()

    def _rb_topico(self, msg):
        try:
            self.rb, self.t_rb = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def _orden(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if 'emergencia' in d:
            self.logica.emergencia = bool(d['emergencia'])
        if 'ciclico' in d:
            self.logica.ciclico = bool(d['ciclico'])

    def _tic(self):
        ahora = time.monotonic()
        rb = self.rb if self.t_rb is not None and ahora - self.t_rb < 1. else None
        plc = self.logica.tick(ahora, rb)
        for linea in self.logica.log[self.vistos:]:
            self.get_logger().info(linea)
        self.vistos = len(self.logica.log)
        if self.via == 'tcp':
            self.vida = not self.vida
            self.transporte.enviar(TramaPlc(plc, self.vida, ETAPAS.get(self.logica.fase, 0)).pack())
        else:
            self.pub.publish(String(data=json.dumps(plc)))
        self.estado_pub.publish(String(data=json.dumps({
            'fase': self.logica.fase, 'caja': self.logica.caja, 'cajas_hechas': self.logica.cajas_hechas,
            'fallas': self.logica.fallas, 'historial': self.logica.historial[-10:], 'plc': plc})))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--via', choices=('tcp', 'topicos'), default='tcp')
    p.add_argument('--ip', default='127.0.0.1')
    p.add_argument('--puerto', type=int, default=2000)
    p.add_argument('--ciclico', action='store_true')
    p.add_argument('--t-robot', type=float, default=15.)
    p.add_argument('--t-cw', type=float, default=2.)
    p.add_argument('--pausa', type=float, default=1.)
    p.add_argument('--max-cajas', type=int, default=0, help='0 = sin límite')
    p.add_argument('--emergencia-caja', type=int, default=0)
    p.add_argument('--emergencia-fase', choices=('caja', 'espera_retiro'), default='espera_retiro')
    p.add_argument('--emergencia-s', type=float, default=3.)
    args, resto = p.parse_known_args(argv)
    inyectar = ({'caja': args.emergencia_caja, 'fase': args.emergencia_fase, 'duracion_s': args.emergencia_s}
                if args.emergencia_caja else None)
    logica = LogicaPlc(args.ciclico, args.t_robot, t_cw=args.t_cw, pausa_s=args.pausa, max_cajas=args.max_cajas,
                       inyectar=inyectar)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(name)s %(message)s')
    rclpy.init(args=resto)
    nodo = NodoPlcSim(args, logica)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if args.via == 'tcp':
            nodo.transporte.cerrar()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
