"""Diagnóstico del enlace TCP con el PLC (`brazo celda-io`). Sin ROS. NUNCA mueve el robot.

Escucha el puerto como lo hace irb120_profinet_io, imprime lo que manda el PLC (PLC_*, etapa, vida, enlace)
y responde siempre con todo a 0 (RB_Listo = 0) alternando el bit de vida cada 100 ms.

    python -m irb120_control.celda_profinet.diagnostico [--host 0.0.0.0] [--puerto 2000] [--segundos 0]"""
import argparse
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
    args = p.parse_args(argv)
    enlace = EnlacePlc()
    transporte = Transporte(enlace.registrar, modo='servidor', host=args.host, puerto=args.puerto, largo=LARGO,
                            decodificar=TramaPlc.unpack).iniciar()
    print(f'Escuchando al PLC en {args.host}:{transporte.puerto}. Respondo con todo a 0 (RB_Listo = 0). Ctrl+C para salir.')
    vida, ultimo, fin = False, None, time.monotonic() + args.segundos if args.segundos else None
    try:
        while fin is None or time.monotonic() < fin:
            vida = not vida
            transporte.enviar(TramaRobot({}, vida, 0).pack())
            if enlace.ultima is not None:
                texto = linea(enlace.ultima, enlace.vivo)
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
