#!/usr/bin/env python3
"""Arranque de la cámara con UN comando (15/12): revisa todo y decide qué hacer.

    ./brazo.sh vision-inicio --perfil ../salidas/vision/sesion_cw/perfil.yaml

1. Red del robot (RWS en 192.168.125.1:80) y cámara conectada y libre.
2. ArUco: cuáles se ven (en >= la mitad de 10 cuadros), tamaño y reparto en la imagen. Guarda `revision_aruco.png` anotada
   junto al perfil.
3. Decide (código de salida que usa brazo.sh):
     0  → hay >= 3 marcadores REGISTRADOS a la vista: `vision-preparar` (la cámara se ubica sola, sin robot) y abre la visión.
     10 → no hay registro válido pero se ven >= 3 marcadores y la cola está abierta: `vision-recalibrar` (robot + registro).
     1  → falta algo: lo dice (red, cámara, marcadores, cola).
No mueve el robot ni escribe en el controlador.
"""
import argparse
import socket
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

PREPARAR, RECALIBRAR, FALTA = 0, 10, 1
LADO_MIN_PX = 25.          # marcador más chico que esto: lectura poco fiable
REPARTO_MIN = 0.04         # área de la envolvente de los centros / área de la imagen
HOST_ROBOT = '192.168.125.1'
NOMBRE_REVISION = 'revision_aruco.png'


def robot_alcanzable(host=HOST_ROBOT, puerto=80, espera_s=2.):
    try:
        with socket.create_connection((host, puerto), timeout=espera_s):
            return True
    except OSError:
        return False


def cola_abierta():
    return subprocess.run(['pgrep', '-f', 'irb120_vision.mover_cola'], capture_output=True).returncode == 0


def camara_libre(dispositivo):
    return not subprocess.run(['fuser', dispositivo], capture_output=True, text=True).stdout.strip()


def revisar_aruco(cuadros, registrados=()):
    """→ dict(vistos={id: (centro, lado_px)}, reparto, avisos, registrados_vistos). Un id cuenta si se ve en >= la mitad."""
    from irb120_vision import aruco_cw as A
    acum = {}
    for im in cuadros:
        for i, c in A.detectar(im).items():
            acum.setdefault(i, []).append(c)
    vistos = {}
    for i, v in sorted(acum.items()):
        if 2 * len(v) >= len(cuadros):
            c = np.mean(v, 0)
            lado = float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]))
            vistos[i] = (c.mean(0), lado)
    h, w = cuadros[0].shape[:2]
    reparto = 0.
    if len(vistos) >= 3:
        pts = np.float32([v[0] for v in vistos.values()])
        reparto = float(cv2.contourArea(cv2.convexHull(pts))) / (w * h)
    avisos = []
    for i, (_, lado) in vistos.items():
        if lado < LADO_MIN_PX:
            avisos.append(f'el marcador {i} se ve muy chico ({lado:.0f} px)')
    raros = sorted(set(acum) - set(vistos))
    if raros:
        avisos.append(f'marcadores {raros} aparecen solo a ratos: ¿tapados, arrugados o con reflejo?')
    if len(vistos) >= 3 and reparto < REPARTO_MIN:
        avisos.append(f'los marcadores están muy juntos (cubren {100 * reparto:.1f} % de la imagen): repártelos más')
    return {'vistos': vistos, 'reparto': reparto, 'avisos': avisos, 'registrados_vistos': sorted(set(vistos) & set(registrados))}


def anotar(img, rev, ruta):
    im = img.copy()
    for i, (c, lado) in rev['vistos'].items():
        color = (0, 200, 0) if i in rev['registrados_vistos'] else (0, 165, 255)
        cv2.circle(im, (int(c[0]), int(c[1])), int(lado * .75), color, 2)
        cv2.putText(im, f'id {i}', (int(c[0]) - 20, int(c[1]) - int(lado * .8)), cv2.FONT_HERSHEY_SIMPLEX, .6, color, 2)
    cv2.putText(im, f'ArUco vistos: {sorted(rev["vistos"])}  registrados: {rev["registrados_vistos"]}', (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 255), 2)
    cv2.imwrite(str(ruta), im)
    return ruta


def decidir(rev, cola, n_min=3):
    """→ (código, texto)."""
    n_vistos, n_reg = len(rev['vistos']), len(rev['registrados_vistos'])
    if n_reg >= n_min:
        return PREPARAR, f'{n_reg} marcadores registrados a la vista: la cámara se ubica sola (sin robot).'
    if n_vistos < n_min:
        return FALTA, (f'se ven {n_vistos} marcadores {sorted(rev["vistos"])}; hacen falta {n_min}: revisa que estén lisos, '
                       'sin tapar y dentro de la imagen (mira revision_aruco.png).')
    if not cola:
        return FALTA, (f'se ven {n_vistos} marcadores pero todavía NO están registrados: hace falta UNA calibración con el robot. '
                       'Abre la cola en otra terminal (./brazo.sh vision-cola --perfil … --modulo v4), deja la CW VACÍA '
                       'y vuelve a correr ./brazo.sh vision-inicio.')
    return RECALIBRAR, f'se ven {n_vistos} marcadores sin registrar y la cola está abierta: calibración con el robot + registro.'


def main(argv=None, imprimir=print):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--cuadros', type=int, default=10)
    a, _ = ap.parse_known_args(argv)
    from irb120_vision import aruco_cw as A
    from irb120_vision.camara import CamaraV4L2
    from irb120_vision.perfil import cargar
    perfil, base = cargar(a.perfil)
    ok = True
    if robot_alcanzable():
        imprimir('Robot: la red responde (RWS en 192.168.125.1).')
    else:
        imprimir('Robot: SIN RED. Revisa el cable y la IP de la PC: ./brazo.sh enlace '
                 '(o sudo ip addr add 192.168.125.69/24 dev enx00e04c36006d).')
        ok = False
    disp = perfil['captura'].get('dispositivo', '/dev/video0')
    if not Path(disp).exists():
        imprimir(f'Cámara: NO conectada ({disp}). Conecta la PS Eye directo a la laptop, con el cable sin tirar del soporte.')
        return FALTA
    if not camara_libre(disp):
        imprimir('Cámara: en uso por otro programa (¿«Visión CW» abierta?): ciérralo.')
        return FALTA
    cam = CamaraV4L2(perfil['captura'])
    try:
        for _ in range(5):
            cam.siguiente()
        cuadros = [cam.siguiente().copy() for _ in range(a.cuadros)]
    finally:
        cam.cerrar()
    ruta_m = base / A.NOMBRE_MARCADORES
    registrados = ()
    if ruta_m.is_file():
        try:
            registrados = tuple(A.cargar_marcadores(ruta_m))
        except ValueError:
            registrados = ()
    rev = revisar_aruco(cuadros, registrados)
    ruta = anotar(cuadros[len(cuadros) // 2], rev, base / NOMBRE_REVISION)
    for i, (c, lado) in rev['vistos'].items():
        imprimir(f'  ArUco {i}: centro ({c[0]:.0f}, {c[1]:.0f}) px, lado {lado:.0f} px'
                 + ('  [registrado]' if i in rev['registrados_vistos'] else '  [sin registrar]'))
    for av in rev['avisos']:
        imprimir(f'  AVISO: {av}')
    imprimir(f'Imagen revisada: {ruta}')
    codigo, texto = decidir(rev, cola_abierta())
    imprimir(texto)
    if codigo == RECALIBRAR and not ok:
        imprimir('Sin red con el robot no se puede calibrar.')
        return FALTA
    return codigo


if __name__ == '__main__':
    sys.exit(main())
