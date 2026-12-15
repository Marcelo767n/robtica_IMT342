#!/usr/bin/env python3
"""Guarda la postura ACTUAL del brazo como una postura de la celda (15/12: `dejar` sobre el recipiente).

    ./brazo.sh vision-guardar-postura dejar --perfil ../salidas/vision/sesion_cw/perfil.yaml

Pide a la cola abierta que LEA los ejes (no mueve nada) y escribe `posturas.<nombre>: [J1..J6]` en celda_profinet.yaml
(copia .bak con fecha). Se lleva el brazo a mano (RViz o FlexPendant) y después se corre esto.
"""
import argparse
import re
import shutil
import sys
from datetime import datetime
from pathlib import Path

from irb120_vision.proponer_retiro import _buscar
from irb120_vision.recalibrar_camara import ErrorRecalibracion, leer_postura

NOMBRES = ('dejar', 'sobre_dejar', 'fuera_de_zona')


def escribir_postura(ruta, nombre, q, nota):
    """Reemplaza la línea `  nombre: …` del bloque `posturas:` conservando la sangría. ValueError si no está."""
    texto = Path(ruta).read_text(encoding='utf-8')
    patron = re.compile(rf'^(\s+){re.escape(nombre)}:[^\n]*$', re.M)
    bloque = texto.find('posturas:')
    m = patron.search(texto, bloque if bloque >= 0 else 0)
    if bloque < 0 or m is None:
        raise ValueError(f'no encuentro posturas.{nombre} en {ruta}')
    linea = f'{m.group(1)}{nombre}: [{", ".join(f"{v:.3f}" for v in q)}]   # {nota}'
    Path(ruta).write_text(texto[:m.start()] + linea + texto[m.end():], encoding='utf-8')
    return linea.strip()


def main(argv=None, imprimir=print):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('nombre', choices=NOMBRES)
    ap.add_argument('--perfil', type=Path, required=True, help='perfil.yaml de la sesión (la cola está a su lado)')
    ap.add_argument('--celda', type=Path, help='celda_profinet.yaml (por defecto el del paquete irb120_control)')
    a = ap.parse_args(argv)
    ruta = a.celda or _buscar('irb120_control/config/celda_profinet.yaml')
    if ruta is None or not Path(ruta).is_file():
        imprimir('No encuentro celda_profinet.yaml (--celda).')
        return 2
    sello = datetime.now().strftime('%Y%m%d_%H%M%S')
    try:
        q = leer_postura(a.perfil.resolve().parent, f'post_{a.nombre}_{sello}', imprimir=imprimir)
    except ErrorRecalibracion as exc:
        imprimir(f'ERROR: {exc}')
        return 1
    respaldo = a.perfil.resolve().parent / 'respaldo_celda'     # fuera del paquete de código
    respaldo.mkdir(exist_ok=True)
    shutil.copy2(ruta, respaldo / f'{Path(ruta).stem}_{sello}.yaml.bak')
    imprimir('Guardado: ' + escribir_postura(ruta, a.nombre, q, f'medida {sello[:8]} con la cola (brazo llevado a mano)'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
