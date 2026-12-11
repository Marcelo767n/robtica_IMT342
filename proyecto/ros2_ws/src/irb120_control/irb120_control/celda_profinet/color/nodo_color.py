"""Nodo ROS 2 `irb120_color`: contesta las solicitudes de color de la celda con una fuente intercambiable.

Escucha  /irb120/celda/color_solicitud  {"id"}                       /irb120/celda/color_manual {"resultado"}
         /irb120/celda/orden            {"accion":"fuente_color","valor":"manual"|"simulado"|"camara"}
         /irb120/vision/lectura         lectura del detector CW (solo con la fuente «camara» sin --vision-perfil)
Publica  /irb120/celda/color            {"id","resultado","confianza","fuente"[,"motivo"]}

Fuente «camara»: con --vision-perfil usa la captura propia (FuenteVision); SIN perfil usa FuenteCW, que solo escucha
las lecturas de `brazo vision cw` (la cámara tiene un solo dueño: ese proceso).

    python -m irb120_control.celda_profinet.color.nodo_color [--config celda_profinet.yaml] [--fuente manual]"""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from irb120_control.celda_profinet import config
from irb120_control.celda_profinet.color import fuentes


class NodoColor(Node):
    def __init__(self, cfg, fuente, perfil_vision=None):
        super().__init__('irb120_color')
        self.cfg = cfg['color']
        self.perfil_vision = perfil_vision
        self.sesion = ''
        self.fuente = self._crear(fuente)
        self.manual = fuentes.Manual()              # siempre escucha los botones, aunque no sea la fuente activa
        self.pub = self.create_publisher(String, '/irb120/celda/color', 10)
        self.create_subscription(String, '/irb120/celda/color_solicitud', self._solicitud, 10)
        self.create_subscription(String, '/irb120/celda/color_manual', self._manual, 10)
        self.create_subscription(String, '/irb120/celda/orden', self._orden, 10)
        self.create_subscription(String, '/irb120/vision/lectura', self._lectura, 10)
        self.create_timer(.02 if perfil_vision else .1, self._tic)
        self.get_logger().info(f'Fuente de color: {self.fuente.nombre}')

    def _crear(self, nombre):
        if nombre == 'camara' and self.perfil_vision:
            from irb120_vision.fuente_ros import FuenteVision
            return FuenteVision(self, self.perfil_vision)
        if nombre == 'camara':
            from irb120_control.celda_profinet.color.fuente_cw import FuenteCW
            c = self.cfg['camara']
            return FuenteCW(c['plazo_s'], c['lecturas_minimas'], c['edad_max_s'])
        return fuentes.crear(nombre, self.cfg)

    def _lectura(self, msg):
        recibir = getattr(self.fuente, 'recibir', None)
        if recibir is not None:
            d = self._json(msg)
            if d:
                recibir(d, time.monotonic())

    def _cerrar_fuente(self):
        cerrar = getattr(self.fuente, 'cerrar', None)
        if cerrar is not None:
            cerrar()

    def _solicitar(self, ident):
        t = time.monotonic()
        if hasattr(self.fuente, 'cancelar'):
            self.fuente.solicitar(ident, t, self.sesion)
        else:
            self.fuente.solicitar(ident, t)

    @staticmethod
    def _json(msg):
        try:
            d = json.loads(msg.data)
            return d if isinstance(d, dict) else {}
        except ValueError:
            return {}

    def _solicitud(self, msg):
        datos = self._json(msg)
        sesion = datos.get('sesion', '')
        if not isinstance(sesion, str):
            return
        if datos.get('cancelar'):
            if hasattr(self.fuente, 'cancelar'):
                self.fuente.cancelar(sesion)
            elif sesion == self.sesion:
                self.fuente.pendiente = None
            return
        ident = datos.get('id')
        if type(ident) is int and ident > 0:
            self.sesion = sesion
            self._solicitar(ident)

    def _manual(self, msg):
        t = time.monotonic()
        self.manual.recibir_manual(self._json(msg).get('resultado'), t)
        if isinstance(self.fuente, fuentes.Manual):
            self.fuente.recibir_manual(self._json(msg).get('resultado'), t)

    def _orden(self, msg):
        d = self._json(msg)
        if d.get('accion') != 'fuente_color':
            return
        if d.get('valor') == self.fuente.nombre:
            return
        try:
            nueva = self._crear(d.get('valor'))
        except ValueError as exc:
            self.get_logger().warn(str(exc))
            return
        if isinstance(nueva, fuentes.Manual):
            nueva.ultimo = self.manual.ultimo
        pendiente = self.fuente.pendiente
        self._cerrar_fuente()
        self.fuente = nueva
        if pendiente is not None:
            self._solicitar(pendiente)
        self.get_logger().info(f'Fuente de color cambiada a {nueva.nombre}')

    def _tic(self):
        r = self.fuente.consultar(time.monotonic())
        if r is not None:
            if self.sesion:
                r.setdefault('sesion', self.sesion)
            self.get_logger().info(f'Color: {r}')
            self.pub.publish(String(data=json.dumps(r)))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=None)
    p.add_argument('--fuente', choices=('manual', 'simulado', 'camara'), default=None)
    p.add_argument('--vision-perfil', default=None)
    args, resto = p.parse_known_args(argv)
    cfg = config.cargar(args.config)
    rclpy.init(args=resto)
    nodo = None
    from rclpy.executors import ExternalShutdownException
    try:
        nodo = NodoColor(cfg, args.fuente or cfg['color']['fuente'], args.vision_perfil)
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if nodo is not None:
            nodo._cerrar_fuente()
            nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
