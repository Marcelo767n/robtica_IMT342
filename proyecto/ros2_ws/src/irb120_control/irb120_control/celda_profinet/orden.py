"""Envía una orden a la celda desde la terminal (`brazo celda-orden`), igual que los botones de RViz.

    habilitar | deshabilitar | acusar | confirmar_retiro | fuente <manual|simulado|camara> | color <negro|blanco|no_seguro>

`confirmar_retiro` autoriza UN retiro de caja negra que esté esperando la confirmación del operador."""
import json
import sys
import time

import rclpy
from std_msgs.msg import String


def construir(args):
    if len(args) == 1 and args[0] in ('habilitar', 'deshabilitar', 'acusar', 'confirmar_retiro'):
        return '/irb120/celda/orden', {'accion': args[0]}
    if len(args) == 2 and args[0] == 'fuente' and args[1] in ('manual', 'simulado', 'camara'):
        return '/irb120/celda/orden', {'accion': 'fuente_color', 'valor': args[1]}
    if len(args) == 2 and args[0] == 'color' and args[1] in ('negro', 'blanco', 'no_seguro'):
        return '/irb120/celda/color_manual', {'resultado': args[1]}
    raise SystemExit(__doc__)


def main(argv=None):
    topico, cuerpo = construir(list(sys.argv[1:] if argv is None else argv))
    rclpy.init()
    nodo = rclpy.create_node('irb120_celda_orden')
    pub = nodo.create_publisher(String, topico, 10)
    t = time.monotonic()
    while pub.get_subscription_count() == 0 and time.monotonic() - t < 3:
        time.sleep(.1)
    pub.publish(String(data=json.dumps(cuerpo)))
    time.sleep(.3)
    print(f'{topico} ← {json.dumps(cuerpo)}')
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
