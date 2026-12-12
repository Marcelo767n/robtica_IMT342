"""Cámara simulada de CW: cajas de 50 mm dibujadas sobre una foto real con el modelo de cámara calibrado.

Toma `referencia_camara.png` (foto cruda de la sesión), borra la caja que haya en el recuadro (inpaint) y dibuja
cubos negros o blancos en (x, y, yaw) de base_link con `camara_robot.yaml`, proyectando sus 8 vértices. Escribe una
ráfaga de PNG que `brazo vision cw --rafaga DIR --balance B G R --simulado` reproduce en bucle: cinta vacía, llega
la caja deslizando por la cinta, se detiene, se va; y así con cada caja del guion.

    brazo vision simular-camara --perfil P [--cajas "513.5,101.3,-44,negro" "500,107,3,negro" ...] [--salida DIR]
"""
import argparse
import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from .calib_robot import base_a_pixel, cargar_camara

LADO_MM = 50.
COLOR_BGR = {'negro': ((14, 14, 14), (24, 24, 24), (32, 32, 32)),        # tapa, cara clara, cara oscura (crudo)
             'blanco': ((150, 235, 205), (135, 215, 190), (115, 190, 170))}
GUION = ['513.5,101.3,-44,negro', '500.0,107.0,3,negro', '505.0,106.0,20,blanco', '505.0,104.0,-30,negro']


def vertices(x, y, yaw_deg, z_cinta, lado=LADO_MM):
    a = math.radians(yaw_deg)
    c, s, h = math.cos(a), math.sin(a), lado / 2.
    base = [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h))]
    return np.array([[px, py, z_cinta] for px, py in base] + [[px, py, z_cinta + lado] for px, py in base])


CARAS = [(4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]   # tapa y 4 laterales


def dibujar_caja(img, cam, x, y, yaw_deg, color, z_cinta):
    """Pinta las caras visibles (normal hacia la cámara), de la más lejana a la más cercana."""
    V = vertices(x, y, yaw_deg, z_cinta)
    P = np.asarray(base_a_pixel(cam, V)).reshape(-1, 2)
    centro_cam = cam.centro_mm
    cen = V.mean(0)
    visibles = []
    for k, cara in enumerate(CARAS):
        q = V[list(cara)]
        n = np.cross(q[1] - q[0], q[2] - q[0])
        if n @ (q.mean(0) - cen) < 0:
            n = -n
        if n @ (centro_cam - q.mean(0)) > 0:
            visibles.append((np.linalg.norm(centro_cam - q.mean(0)), k, cara))
    tapa, clara, oscura = COLOR_BGR[color]
    for _, k, cara in sorted(visibles, reverse=True):
        col = tapa if k == 0 else (clara if k % 2 else oscura)
        cv2.fillConvexPoly(img, np.round(P[list(cara)]).astype(np.int32), col, lineType=cv2.LINE_AA)
    return img


def fondo_sin_caja(ref_bgr, poligono_px, umbral=50):
    """Borra la caja oscura del recuadro (si la hay) con inpaint, para tener la cinta vacía."""
    m = np.zeros(ref_bgr.shape[:2], np.uint8)
    cv2.fillPoly(m, [np.array(poligono_px, np.int32)], 255)
    oscuro = ((cv2.cvtColor(ref_bgr, cv2.COLOR_BGR2GRAY) < umbral) & (m > 0)).astype(np.uint8) * 255
    oscuro = cv2.dilate(cv2.morphologyEx(oscuro, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)), np.ones((9, 9), np.uint8))
    return cv2.inpaint(ref_bgr, oscuro, 7, cv2.INPAINT_TELEA) if oscuro.any() else ref_bgr.copy()


def leer_caja(texto):
    x, y, yaw, color = [t.strip() for t in texto.split(',')]
    if color not in COLOR_BGR:
        raise ValueError(f'color {color!r}: usa negro o blanco')
    return float(x), float(y), float(yaw), color


def guion_cuadros(fondo, cam, cajas, z_cinta, vacios=15, llegada=10, quieta=40, avance_mm=(-80., 0.), ruido=1.5, semilla=0):
    """Lista de cuadros: por cada caja, cinta vacía, llegada deslizando `avance_mm` y caja quieta."""
    rng = np.random.default_rng(semilla)
    out = []

    def ruidoso(img):
        return np.clip(img.astype(np.float32) + rng.normal(0, ruido, img.shape), 0, 255).astype(np.uint8)
    for x, y, yaw, color in cajas:
        out += [ruidoso(fondo) for _ in range(vacios)]
        for k in range(llegada, 0, -1):
            f = k / llegada
            out.append(ruidoso(dibujar_caja(fondo.copy(), cam, x + avance_mm[0] * f, y + avance_mm[1] * f, yaw, color, z_cinta)))
        quieta_img = dibujar_caja(fondo.copy(), cam, x, y, yaw, color, z_cinta)
        out += [ruidoso(quieta_img) for _ in range(quieta)]
    return out


def escribir_guion(salida, fondo, cam, cajas, z_cinta, vacios, llegada, quieta, avance_mm=(-80., 0.), rep_llegada=1):
    """Como guion_cuadros pero en disco y sin guardar la lista: devuelve el número de cuadros escritos."""
    salida, k, u = Path(salida), 0, 0

    def unico(img):
        nonlocal u
        nombre = f'unicos/{u:04d}.png'
        cv2.imwrite(str(salida / nombre), img)
        u += 1
        return nombre

    def enlaces(nombre, veces):
        nonlocal k
        for _ in range(veces):
            (salida / f'cuadro_{k:05d}.png').symlink_to(nombre)
            k += 1
    vacio = unico(fondo)
    for x, y, yaw, color in cajas:
        enlaces(vacio, vacios)
        for j in range(llegada, 0, -1):
            f = j / llegada
            enlaces(unico(dibujar_caja(fondo.copy(), cam, x + avance_mm[0] * f, y + avance_mm[1] * f, yaw, color, z_cinta)), rep_llegada)
        enlaces(unico(dibujar_caja(fondo.copy(), cam, x, y, yaw, color, z_cinta)), quieta)
    return k


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--cajas', nargs='+', default=GUION, help='"x,y,yaw,color" en mm/grados de base_link (negro|blanco)')
    ap.add_argument('--quieta-s', type=float, default=40., help='segundos que cada caja queda detenida (para el retiro)')
    ap.add_argument('--vacia-s', type=float, default=3., help='segundos de cinta vacía entre cajas')
    ap.add_argument('--salida', type=Path, help='carpeta de la ráfaga (por defecto sim_camara/ junto al perfil)')
    a = ap.parse_args(argv)
    base = a.perfil.resolve().parent
    cam = cargar_camara(base / 'camara_robot.yaml')
    z_cinta = float(yaml.safe_load((base / 'camara_robot.yaml').read_text(encoding='utf-8')).get('z_cinta_mm', 295.))
    rec = yaml.safe_load((base / 'recuadro_cw.yaml').read_text(encoding='utf-8'))
    ref = cv2.imread(str(base / 'referencia_camara.png'))
    if ref is None:
        raise SystemExit(f'falta {base / "referencia_camara.png"}')
    fondo = fondo_sin_caja(ref, rec['poligono_px'])
    cajas = [leer_caja(t) for t in a.cajas]
    salida = a.salida or base / 'sim_camara'
    salida.mkdir(parents=True, exist_ok=True)
    for viejo in salida.glob('cuadro_*.png'):
        viejo.unlink()
    for viejo in salida.glob('cuadro_*.png'):      # enlaces rotos incluidos
        viejo.unlink(missing_ok=True)
    unicos = salida / 'unicos'          # subcarpeta: la ráfaga solo lee los *.png de la carpeta principal
    unicos.mkdir(exist_ok=True)
    for viejo in unicos.glob('*.png'):
        viejo.unlink()
    # cada imagen distinta se dibuja y guarda UNA vez (unicos/); la ráfaga son enlaces: 40 s quieta a 50 fps no ocupa RAM
    fps = float(yaml.safe_load(a.perfil.read_text(encoding='utf-8'))['captura'].get('fps', 50))
    n = escribir_guion(salida, fondo, cam, cajas, z_cinta, round(a.vacia_s * fps), 12, round(a.quieta_s * fps),
                       rep_llegada=max(1, round(fps / 12)))   # 1 s de llegada con 12 imágenes distintas
    cuadros, vistos = range(n), list(unicos.glob('*.png'))
    cv2.imwrite(str(base / 'sim_fondo.png'), fondo)   # fuera de la ráfaga
    print(f'{len(cuadros)} cuadros ({len(vistos)} distintos) en {salida} ({len(cajas)} cajas: ' + '; '.join(f'{c[3]} en ({c[0]:.0f}, {c[1]:.0f}) yaw {c[2]:+.0f}°' for c in cajas) + ')')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
