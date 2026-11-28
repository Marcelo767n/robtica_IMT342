"""Nodo ROS 2 `irb120_profinet_io`: solo transporte entre el PLC y los tópicos de la celda (no decide nada).

Modo `tcp` (real): la PC es servidor TCP del PLC (telegrama «celda» de 4 B, ver telegrama.py), envía cada 100 ms.
Modo `simulado`: sin red; usa /irb120/sim/plc_a_robot y /irb120/sim/robot_a_plc.
Opcional: la pinza como DO del IRC5 por RWS (config `pinza.senal`; null = no se usa).

Publica  /irb120/celda/plc_entradas  {"t","enlace","fuente","etapa_plc","senales","salidas_leidas","error"} (5 Hz y al cambiar)
Escucha  /irb120/celda/robot_salidas {"RB_…":0/1, "Pinza":0/1, "fase_codigo":n}

    python -m irb120_control.celda_profinet.nodo_io [--modo tcp|simulado] [--puerto 2000] [--config yaml]"""
import argparse
import json
import logging
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from irb120_control.celda_profinet import config
from irb120_control.celda_profinet.reafirmador import Reafirmador
from irb120_control.celda_profinet.senales import PINZA, PLC_SENALES, RB_SENALES, vacias
from irb120_control.celda_profinet.telegrama import LARGO, EnlacePlc, TramaPlc, TramaRobot

ENTRADAS, SALIDAS = '/irb120/celda/plc_entradas', '/irb120/celda/robot_salidas'
SIM_PLC, SIM_ROBOT = '/irb120/sim/plc_a_robot', '/irb120/sim/robot_a_plc'


class NodoIo(Node):
    def __init__(self, cfg):
        super().__init__('irb120_profinet_io')
        self.cfg, self.io = cfg, cfg['io']
        self.modo = self.io['modo']
        self.salidas, self.t_salidas = vacias(RB_SENALES), None
        self.fase_codigo, self.vida = 0, False
        self.enviado = vacias(RB_SENALES)
        self.senales, self.etapa, self.error = vacias(PLC_SENALES), 0, ''
        self.ultimo_publicado, self.t_publicado = None, 0.
        self.pub = self.create_publisher(String, ENTRADAS, 10)
        self.create_subscription(String, SALIDAS, self._salidas, 10)
        if self.modo == 'tcp':
            from irb120_control.plc.transporte import Transporte
            self.enlace_plc = EnlacePlc(self.io['vigencia_s'])
            self.transporte = Transporte(self._trama, modo='servidor', host=self.io['host'], puerto=self.io['puerto'],
                                         guardian_s=self.io['vigencia_s'], largo=LARGO, decodificar=TramaPlc.unpack)
            self.transporte.iniciar()
            self.create_timer(self.io['periodo_envio_s'], self._enviar)
            self.get_logger().info(f"Modo tcp: escuchando al PLC en {self.io['host']}:{self.transporte.puerto}")
        else:
            self.enlace_sim, self.t_sim = False, None
            self.sim_pub = self.create_publisher(String, SIM_ROBOT, 10)
            self.create_subscription(String, SIM_PLC, self._sim_plc, 10)
            self.create_timer(self.io['periodo_envio_s'], self._enviar_sim)
            self.get_logger().info('Modo simulado: sin red (tópicos /irb120/sim/*).')
        self._iniciar_pinza()
        self.create_timer(.2, self._publicar)

    # ---------- entradas ----------
    def _salidas(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        self.salidas = {n: int(bool(d.get(n))) for n in RB_SENALES}
        self.fase_codigo = int(d.get('fase_codigo', 0) or 0)
        self.t_salidas = time.monotonic()
        if self.pinza is not None and PINZA in d:
            self.pinza.fijar({PINZA: d[PINZA]})

    def _trama(self, trama):                         # hilo del transporte
        self.enlace_plc.registrar(trama)
        self.senales, self.etapa = dict(trama.senales), trama.etapa

    def _a_enviar(self):
        """RB_* a enviar: con las salidas caducas, RB_Listo = 0 (la celda dejó de publicar)."""
        s = dict(self.salidas)
        if self.t_salidas is None or time.monotonic() - self.t_salidas > self.io['salidas_caducan_s']:
            s['RB_Listo'] = 0
        return s

    def _enviar(self):
        self.vida = not self.vida
        self.enviado = self._a_enviar()
        self.transporte.enviar(TramaRobot(self.enviado, self.vida, self.fase_codigo).pack())

    def _sim_plc(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            self.senales, self.t_sim = {n: int(bool(d.get(n))) for n in PLC_SENALES}, time.monotonic()

    def _enviar_sim(self):
        self.enviado = self._a_enviar()
        self.sim_pub.publish(String(data=json.dumps(self.enviado)))

    # ---------- salida a ROS ----------
    def _enlace(self):
        if self.modo == 'tcp':
            return self.enlace_plc.vivo
        return self.t_sim is not None and time.monotonic() - self.t_sim < self.io['vigencia_s']

    def _publicar(self):
        enlace = self._enlace()
        cuerpo = {'enlace': enlace, 'fuente': 'tcp' if self.modo == 'tcp' else 'simulado', 'etapa_plc': self.etapa,
                  'senales': dict(self.senales), 'salidas_leidas': dict(self.enviado),
                  'error': '' if enlace else 'sin telegrama válido del PLC'}
        if cuerpo != self.ultimo_publicado or time.monotonic() - self.t_publicado >= .2:
            self.ultimo_publicado, self.t_publicado = cuerpo, time.monotonic()
            self.pub.publish(String(data=json.dumps({'t': time.time(), **cuerpo})))

    # ---------- pinza por RWS (opcional) ----------
    def _iniciar_pinza(self):
        self.pinza = None
        p = self.cfg['pinza']
        if not p.get('senal'):
            return
        from irb120_conexion.nodos.lectura_articular.puente_rws import build_base_url
        from irb120_control.celda_profinet import rws_io
        self.pinza = Reafirmador(1.)
        cliente = rws_io.RwsIo(rws_io.abrir_sesion(p['usuario']), build_base_url(p['host']), p['red'],
                               p['dispositivo'], p['timeout_s'])
        threading.Thread(target=self._hilo_pinza, args=(cliente, p['senal']), daemon=True, name='pinza-rws').start()

    def _hilo_pinza(self, cliente, senal):
        while rclpy.ok():
            ahora = time.monotonic()
            for nombre, valor in self.pinza.pendientes(ahora):
                try:
                    cliente.escribir(senal, valor)
                    self.pinza.confirmar(nombre, valor, ahora)
                except Exception as exc:
                    self.error = str(exc)
                    self.get_logger().warn(f'Pinza: {exc}', throttle_duration_sec=5.)
            time.sleep(.1)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=None)
    p.add_argument('--modo', choices=('tcp', 'simulado'), default=None)
    p.add_argument('--puerto', type=int, default=None)
    args, resto = p.parse_known_args(argv)
    cfg = config.cargar(args.config)
    if args.modo:
        cfg['io']['modo'] = args.modo
    if args.puerto is not None:
        cfg['io']['puerto'] = args.puerto
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(name)s %(message)s')
    rclpy.init(args=resto)
    nodo = NodoIo(cfg)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if nodo.modo == 'tcp':
            nodo.transporte.cerrar()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
