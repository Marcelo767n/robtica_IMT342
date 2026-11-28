"""Publica una orden en /irb120/egm/orden (o una acción del panel) desde la terminal.

    python -m irb120_control.egm.orden activar|desactivar|retener|soltar|velocidad N|fuente F
    python -m irb120_control.egm.orden --panel egm_detener
"""
import argparse
import json
import random
import time


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('accion')
    parser.add_argument('valor', nargs='?')
    parser.add_argument('--panel', action='store_true', help='la acción va a /irb120/panel/orden (egm_iniciar…)')
    args = parser.parse_args(argv)
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=[])
    nodo = rclpy.create_node('irb120_egm_orden')
    tema = '/irb120/panel/orden' if args.panel else '/irb120/egm/orden'
    publicador = nodo.create_publisher(String, tema, 10)
    cuerpo = {'accion': args.accion}
    if args.panel:
        cuerpo['id'] = random.randint(1, 10 ** 6)
    if args.valor is not None:
        try:
            cuerpo['valor'] = float(args.valor)
        except ValueError:
            cuerpo['valor'] = args.valor
    fin = time.monotonic() + 1.5          # esperar a que el descubrimiento DDS conecte
    while publicador.get_subscription_count() == 0 and time.monotonic() < fin:
        rclpy.spin_once(nodo, timeout_sec=.05)
    publicador.publish(String(data=json.dumps(cuerpo)))
    rclpy.spin_once(nodo, timeout_sec=.3)
    print('Orden enviada:', cuerpo, '→', tema)
    nodo.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
