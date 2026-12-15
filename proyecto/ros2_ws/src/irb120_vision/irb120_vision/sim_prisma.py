"""Simulación con VERDAD CONOCIDA: prismas verticales (cualquier planta convexa) dibujados con el modelo de cámara calibrado.

Complementa a camara_sim.py (que solo dibuja cubos de 50): aquí la planta es un polígono en mm (cuadrado, rectángulo,
círculo, hexágono, triángulo...), el alto es parámetro y se pueden aplicar degradaciones (brillo, ruido, desenfoque, sombra,
caras laterales claras). La cámara es la de `calib_robot` (pinhole + K), independiente de la homografía de `CalibracionCinta`
que usa el estimador: así no es un «crimen inverso». Puro: no escribe en disco.
"""
import math

import cv2
import numpy as np

from .calib_robot import base_a_pixel

COLORES = {'negro': ((14, 14, 14), (30, 30, 30), (22, 22, 22)),            # tapa, laterales cara A, cara B (crudo)
           'negro_claro': ((14, 14, 14), (80, 85, 80), (60, 64, 60)),      # laterales iluminados como el cubo real (L 25–40)
           'blanco': ((150, 235, 205), (135, 215, 190), (115, 190, 170))}


def planta(forma, lado=50., ancho=None, giro_deg=0., centro=(0., 0.)):
    """Polígono (N,2) en mm de la planta: cuadrado, rectangulo, circulo, hexagono, triangulo. `lado` = lado/diámetro."""
    ancho = lado if ancho is None else ancho
    if forma == 'cuadrado':
        p = [(-lado / 2, -lado / 2), (lado / 2, -lado / 2), (lado / 2, lado / 2), (-lado / 2, lado / 2)]
    elif forma == 'rectangulo':
        p = [(-lado / 2, -ancho / 2), (lado / 2, -ancho / 2), (lado / 2, ancho / 2), (-lado / 2, ancho / 2)]
    elif forma == 'circulo':
        p = [(lado / 2 * math.cos(t), lado / 2 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 72, endpoint=False)]
    elif forma == 'hexagono':           # lado = distancia entre caras paralelas
        r = lado / math.sqrt(3)
        p = [(r * math.cos(t), r * math.sin(t)) for t in np.radians(np.arange(0, 360, 60))]
    elif forma == 'triangulo':
        r = lado / math.sqrt(3)
        p = [(r * math.cos(t), r * math.sin(t)) for t in np.radians((90, 210, 330))]
    else:
        raise ValueError(f'forma desconocida: {forma}')
    a = math.radians(giro_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return np.asarray(p, float) @ R.T + np.asarray(centro, float)


def dibujar_prisma(img, cam, poly_mm, alto, z_cinta, color='negro', suavizado=True):
    """Dibuja sobre `img` (se modifica) el prisma: caras laterales visibles de lejos a cerca y la tapa."""
    n = len(poly_mm)
    z1 = z_cinta + alto
    tapa, a, b = COLORES[color]
    cen = poly_mm.mean(0)
    c_cam = np.asarray(cam.centro_mm, float)
    px = lambda xyz: np.asarray(base_a_pixel(cam, np.asarray(xyz, float))).reshape(-1, 2)
    lat = []
    for i in range(n):
        p0, p1 = poly_mm[i], poly_mm[(i + 1) % n]
        e = p1 - p0
        nor = np.array([e[1], -e[0]])
        if nor @ ((p0 + p1) / 2 - cen) < 0:
            nor = -nor
        m = np.array([*((p0 + p1) / 2), z_cinta + alto / 2])
        if np.array([*nor, 0.]) @ (c_cam - m) > 0:
            lat.append((np.linalg.norm(c_cam - m), i))
    lt = cv2.LINE_AA if suavizado else cv2.LINE_8
    for _, i in sorted(lat, reverse=True):
        p0, p1 = poly_mm[i], poly_mm[(i + 1) % n]
        q = px([[*p0, z_cinta], [*p1, z_cinta], [*p1, z1], [*p0, z1]])
        cv2.fillConvexPoly(img, np.rint(q).astype(np.int32), a if i % 2 else b, lineType=lt)
    q = px(np.c_[poly_mm, np.full(n, z1)])
    cv2.fillConvexPoly(img, np.rint(q).astype(np.int32), tapa, lineType=lt)
    return img


def degradar(img, rng, brillo=1., ruido=1.5, desenfoque=1.0, sombra=0., tapado=None):
    """Degradaciones tipo cámara: desenfoque gaussiano, brillo global, ruido, sombra suave (fracción 0–0,5) y un
    rectángulo de color de piel (`tapado` = (x0, y0, x1, y1)) que simula una mano."""
    v = img.astype(np.float32)
    if desenfoque > 0:
        v = cv2.GaussianBlur(v, (0, 0), desenfoque)
    v = v * brillo
    if sombra:
        h, w = v.shape[:2]
        g = np.linspace(1 - sombra, 1, w, dtype=np.float32)[None, :, None]
        v = v * g
    if tapado is not None:
        x0, y0, x1, y1 = tapado
        v[y0:y1, x0:x1] = (110, 150, 200)
    if ruido:
        v = v + rng.normal(0, ruido, v.shape)
    return np.clip(v, 0, 255).astype(np.uint8)
