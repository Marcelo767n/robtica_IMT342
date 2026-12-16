"""Nodo ROS 2 `celda_plc`: solo transporte con el S7-1200 (TCP 2000, el PLC es el cliente, telegrama de 4 B probado el 8/12). No decide nada.

Publica /plc/entrada {"t", "enlace", "etapa_plc", "senales": {PLC_*}, "enviado": {RB_*}}. Escucha /plc/salida {"RB_*": 0/1, "fase": texto}.
Si /plc/salida deja de llegar (1 s), el PLC recibe RB_Listo = 0: el ciclo se cayó y no debe mandar cajas."""
import argparse
import threading
import time

import rclpy
from rclpy.node import Node

from irb120_control.celda_profinet.senales import PLC_SENALES, RB_SENALES, vacias
from irb120_control.celda_profinet.telegrama import LARGO, EnlacePlc, TramaPlc, TramaRobot, codigo_fase
from irb120_vision.celda_ros import comun as C

CADUCA_S = 1.0


class NodoPlc(Node):
    def __init__(self, host='0.0.0.0', puerto=2000, vigencia_s=1.):
        super().__init__('celda_plc')
        from irb120_control.plc.transporte import Transporte
        self.enlace, self.senales, self.etapa = EnlacePlc(vigencia_s, time.monotonic), vacias(PLC_SENALES), 0
        self.rb, self.fase, self.t_rb, self.vida, self.vivo = vacias(RB_SENALES), 'espera_caja', None, False, None
        self.pub = self.create_publisher(C.String, C.PLC_ENTRADA, 10)
        self.create_subscription(C.String, C.PLC_SALIDA, self._salida, 10)
        self.tr = Transporte(self._trama, modo='servidor', host=host, puerto=puerto, guardian_s=vigencia_s, largo=LARGO,
                             decodificar=TramaPlc.unpack).iniciar()
        self.puerto = self.tr.puerto
        # 16/12: el diálogo con el PLC no depende de ROS: lee el hilo del transporte y envía este otro; ROS solo copia el estado. Publicando
        # desde el hilo que lee, una demora de ROS de 1 s hacía caer el enlace
        self.cerrado = threading.Event()
        threading.Thread(target=self._enviar, daemon=True, name='plc-envio').start()
        self.create_timer(0.05, self._publicar)
        self.get_logger().info(f'Esperando al PLC en {host}:{self.puerto}')

    def _salida(self, msg):
        d = C.leer(msg)
        self.rb, self.fase, self.t_rb = {n: int(bool(d.get(n))) for n in RB_SENALES}, str(d.get('fase') or 'espera_caja'), time.monotonic()

    def _trama(self, trama):
        self.enlace.registrar(trama)
        self.senales, self.etapa = dict(trama.senales), trama.etapa

    def enviado(self):
        rb = dict(self.rb)
        if self.t_rb is None or time.monotonic() - self.t_rb > CADUCA_S:
            rb['RB_Listo'] = 0
        return rb

    def _enviar(self):
        while not self.cerrado.wait(0.1):
            self.vida = not self.vida
            self.tr.enviar(TramaRobot(self.enviado(), self.vida, codigo_fase('retiro' if self.fase in ('volviendo', 'midiendo') else self.fase)).pack())

    def _publicar(self):
        vivo = self.enlace.vivo
        if vivo != self.vivo:
            self.vivo = vivo
            self.get_logger().info('Enlace con el PLC ' + ('ACTIVO' if vivo else 'SIN ENLACE (¿cable, IP .69, programa del PLC?)'))
        self.pub.publish(C.texto({'t': time.time(), 'enlace': vivo, 'etapa_plc': self.etapa, 'enviado': self.enviado(), 'fase': self.fase,
                                  'senales': self.senales if vivo else vacias(PLC_SENALES)}))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--puerto', type=int, default=None)
    ap.add_argument('--simulado', action='store_true', help='PLC simulado dentro de esta PC (puerto 2001, el real no puede conectarse)')
    a, resto = ap.parse_known_args(argv)
    puerto = a.puerto if a.puerto is not None else 2001 if a.simulado else 2000
    rclpy.init(args=resto)
    nodo = NodoPlc('127.0.0.1' if a.simulado else '0.0.0.0', puerto)
    if a.simulado:
        from irb120_vision.puente_plc import plc_simulado
        threading.Thread(target=plc_simulado, kwargs={'puerto': nodo.puerto, 'parar': lambda: not rclpy.ok(),
                                                      'imprimir': lambda t: print(t, flush=True)}, daemon=True).start()
    try:
        C.girar(nodo)
    finally:
        nodo.cerrado.set()
        nodo.tr.cerrar()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
