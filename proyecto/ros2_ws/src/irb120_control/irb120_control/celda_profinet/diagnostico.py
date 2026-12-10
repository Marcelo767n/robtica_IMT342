"""Diagnóstico del enlace TCP con el PLC (`brazo celda-io`). Sin ROS. NUNCA mueve el robot.

Escucha el puerto como lo hace irb120_profinet_io, imprime lo que manda el PLC (PLC_*, etapa, vida, enlace)
y responde siempre con todo a 0 (RB_Listo = 0) alternando el bit de vida cada 100 ms.

    python -m irb120_control.celda_profinet.diagnostico [--host 0.0.0.0] [--puerto 2000] [--segundos 0] [--todas]"""
import argparse
import logging
import time

from irb120_control.celda_profinet.telegrama import LARGO, EnlacePlc, TramaPlc, TramaRobot
from irb120_control.plc.transporte import Transporte


def linea(trama, enlace):
    activos = [n for n, v in trama.senales.items() if v] or ['(ninguna)']
    return (f'enlace={"SI" if enlace else "NO"}  vida={int(trama.vida)}  etapa_plc={trama.etapa}  '
            f'PLC_* activas: {", ".join(activos)}')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--puerto', type=int, default=2000)
    p.add_argument('--segundos', type=float, default=0, help='0 = hasta Ctrl+C')
    p.add_argument('--todas', action='store_true', help='Imprime los cuatro bytes y las señales de cada trama recibida.')
    args = p.parse_args(argv)
    enlace = EnlacePlc()

    def recibir(datos):
        trama = TramaPlc.unpack(datos)
        enlace.registrar(trama)
        if args.todas:
            senales = '  '.join(f'{nombre}={valor}' for nombre, valor in trama.senales.items())
            print(f'{datos.hex(" ").upper()}  etapa={trama.etapa}  vida={int(trama.vida)}  {senales}', flush=True)

    if args.todas:
        logging.basicConfig(level=logging.INFO, format='%(message)s')
    try:
        transporte = Transporte(recibir, modo='servidor', host=args.host, puerto=args.puerto,
                                largo=LARGO, decodificar=bytes).iniciar()
    except OSError as error:
        p.exit(2, f'No se pudo escuchar en {args.host}:{args.puerto}: {error}\n')
    print(f'Escuchando al PLC en {args.host}:{transporte.puerto}. '
          'Diagnóstico con RB_Listo = 0 y bit de vida alternante. Ctrl+C para salir.', flush=True)
    vida, ultimo, fin = False, None, time.monotonic() + args.segundos if args.segundos else None
    try:
        while fin is None or time.monotonic() < fin:
            vida = not vida
            transporte.enviar(TramaRobot({}, vida, 0).pack())
            if enlace.ultima is not None:
                texto = (f'Bit de vida del PLC vigente: {"sí" if enlace.vivo else "no"}.' if args.todas
                         else linea(enlace.ultima, enlace.vivo))
                if texto != ultimo:
                    print(texto, flush=True)
                    ultimo = texto
            elif ultimo is None:
                print('Sin telegramas del PLC todavía…', flush=True)
                ultimo = 'esperando'
            time.sleep(.1)
    except KeyboardInterrupt:
        pass
    finally:
        transporte.cerrar()


if __name__ == '__main__':
    main()
