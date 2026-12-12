#!/usr/bin/env python3
"""Toques con la punta de la pinza para calibrar la cámara: SOLO LECTURA por RWS 1.0.

El operador lleva a mano (FlexPendant) las puntas cerradas de la pinza hasta una marca sobre la cinta y pulsa Enter.
Se lee el robtarget de tool0 (wobj0, Base) y se calcula la punta = brida + R·[0, 0, punta_mm]. Cada toque se añade a
toques_robot.csv junto al perfil. No escribe nada en el controlador, no arranca RAPID ni motores.

    brazo vision-toque --perfil ../salidas/vision/sesion_cw/perfil.yaml [--punta-mm 168]
"""

import argparse
import csv
import getpass
import math
import sys
import time
from datetime import datetime
from pathlib import Path

from irb120_conexion.comunicacion.lectura_rws import read_resource, robot_axes

NOMBRE_TOQUES = 'toques_robot.csv'
CAMPOS = ['fecha', 'etiqueta', 'X', 'Y', 'Z', 'brida_x', 'brida_y', 'brida_z', 'qw', 'qx', 'qy', 'qz',
          'inclinacion_deg', 'punta_mm', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6']


def rotar_z(q, d):
    """Columna Z de la rotación del cuaternión (qw, qx, qy, qz) multiplicada por d."""
    w, x, y, z = q
    return (2 * (x * z + w * y) * d, 2 * (y * z - w * x) * d, (1 - 2 * (x * x + y * y)) * d)


def punta(brida, q, d):
    """Punto de la punta en base_link y la inclinación del eje Z de la herramienta respecto de la vertical (abajo)."""
    n = math.sqrt(sum(v * v for v in q))
    q = [v / n for v in q]
    dz = rotar_z(q, d)
    zx, zy, zz = rotar_z(q, 1.)
    inclinacion = math.degrees(math.acos(max(-1., min(1., -zz))))
    return [brida[i] + dz[i] for i in range(3)], inclinacion


def pose_de_registros(registros):
    for r in registros:
        try:
            return [float(r[k]) for k in ('x', 'y', 'z')], [float(r[k]) for k in ('q1', 'q2', 'q3', 'q4')]
        except (KeyError, TypeError, ValueError):
            continue
    return None


def leer(sesion, base, unidad='ROB_1'):
    rt = read_resource(sesion, base, f'/rw/motionsystem/mechunits/{unidad}/robtarget', 4.)
    if rt['http_status'] != 200:
        raise RuntimeError(f'robtarget HTTP {rt["http_status"]}: {rt.get("controller_error")}')
    pose = pose_de_registros(rt['records'])
    if pose is None:
        raise RuntimeError('el robtarget no trae x, y, z, q1..q4')
    jt = read_resource(sesion, base, f'/rw/motionsystem/mechunits/{unidad}/jointtarget', 4.)
    ejes = robot_axes(jt['records']) if jt['http_status'] == 200 else None
    return pose[0], pose[1], ejes


def guardar(ruta, fila):
    nuevo = not ruta.exists()
    with ruta.open('a', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=CAMPOS)
        if nuevo:
            w.writeheader()
        w.writerow(fila)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True, help='perfil.yaml de la sesión: toques_robot.csv va a su lado')
    ap.add_argument('--host', default='192.168.125.1')
    ap.add_argument('--user', default='Default User')
    ap.add_argument('--punta-mm', type=float, default=168., help='brida → puntas cerradas (CAD 168 mm)')
    args = ap.parse_args(argv)
    import requests
    from requests.auth import HTTPDigestAuth
    ruta = args.perfil.resolve().parent / NOMBRE_TOQUES
    base = f'http://{args.host}'
    clave = getpass.getpass(f'Contraseña RWS de "{args.user}" (no se guarda): ')
    with requests.Session() as s:
        s.trust_env = False
        s.auth = HTTPDigestAuth(args.user, clave)
        del clave
        print(f'Solo lectura. Toques en {ruta}\n'
              'Enter = ver la punta sin guardar; escribe una etiqueta (p1, p2, cinta...) y Enter = guardar; q = salir.')
        while True:
            try:
                linea = input('> ').strip()
            except (EOFError, KeyboardInterrupt):
                break
            if linea.lower() in ('q', 'salir'):
                break
            try:
                brida, q, ejes = leer(s, base)
            except Exception as exc:   # red o RWS: se informa y se sigue
                print(f'  ERROR de lectura: {exc}')
                continue
            p, inc = punta(brida, q, args.punta_mm)
            aviso = '' if inc <= 3. else f'   ¡pinza inclinada {inc:.1f}°: X, Y dependen de punta_mm!'
            print(f'  punta X={p[0]:.1f} Y={p[1]:.1f} Z={p[2]:.1f} mm   brida z={brida[2]:.1f}   inclinación {inc:.1f}°{aviso}')
            if linea:
                fila = {'fecha': datetime.now().isoformat(timespec='seconds'), 'etiqueta': linea,
                        'X': round(p[0], 2), 'Y': round(p[1], 2), 'Z': round(p[2], 2),
                        'brida_x': round(brida[0], 2), 'brida_y': round(brida[1], 2), 'brida_z': round(brida[2], 2),
                        'qw': q[0], 'qx': q[1], 'qy': q[2], 'qz': q[3], 'inclinacion_deg': round(inc, 2),
                        'punta_mm': args.punta_mm}
                fila.update({f'j{i + 1}': (None if ejes is None else round(ejes[i], 3)) for i in range(6)})
                guardar(ruta, fila)
                print(f'  guardado «{linea}»')
            sys.stdout.flush()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
