"""16/12 (usuario): de camino al recipiente, con la caja agarrada y ya en alto, el brazo baila o saluda. Es un adorno: si algo no cabe (espacio,
límites o el tiempo del PLC) se lleva la caja directo, sin detener el ciclo. No abre la pinza en ningún momento.

Cada rutina son desplazamientos de los ejes respecto de un punto del viaje normal (CENTRO_DEG) y vuelve a ese punto. `revisar` mira todo el
recorrido: la caja, los dedos y la muñeca dentro de una zona que el brazo ya usa al viajar, lejos de la cámara y del lado de la cinta, y la
caja nunca más baja que en el viaje normal (por el motor). Lo que haya colgado por encima de esa zona (cables, estructura) NO está medido."""
import math
import random

import numpy as np

from irb120_vision import mover_cola as M

CENTRO_DEG = -35.             # dirección de la punta vista desde la base: entre la CW (+13°) y el recipiente (-74°), lejos de la cámara
BAJA_MAX_MM = 20.             # la caja no baja más que esto respecto del viaje normal
Y_MAX_MM, RADIO_MAX_MM, Z_MAX_MM = 60., 690., 900.
RADIO_CAJA_MIN_MM, RADIO_MUNECA_MIN_MM = 320., 190.      # la caja y la muñeca, lejos del propio brazo (en el viaje normal: 480 y 245)
CAMARA_MIN_MM = 250.          # de cualquier punto de la caja, la pinza o la muñeca a la cámara
INCLINA_MAX_DEG = 45.         # la caja respecto de como viaja: se sujeta solo por el roce de los dedos
MITAD_CAJA_MM, ALTO_CAJA_MM = 25., 90.
T_LIMITE_S = 85.              # el PLC espera 99,999 s desde que detecta la caja: con menos margen que este no se baila

# desplazamientos (J1..J6, °) respecto del centro
RUTINAS = {
    'balanceo': [(14, 0, 0, 0, 0, 14), (-14, 0, 0, 0, 0, -14), (14, 0, 0, 0, 0, 14), (-14, 0, 0, 0, 0, -14)],
    'saludo': [(0, -8, -4, 0, 0, 14), (0, -8, -4, 0, 0, -14), (0, -8, -4, 0, 0, 14), (0, -8, -4, 0, 0, -14), (0, -8, -4, 0, 0, 14)],
    'reverencia': [(0, -8, -4, 0, 0, 0), (0, 3, -4, 0, -10, 0), (0, -8, -4, 0, 0, 0), (0, 3, -4, 0, -10, 0)],
    'ola': [(12, -8, -4, 0, 0, 10), (4, -2, -6, 0, 10, 0), (-4, -8, -4, 0, -10, 0), (-14, -4, -6, 0, 8, -10), (0, -8, -4, 0, 0, 12)],
    'ocho': [(10, -10, -4, 0, 0, 12), (16, -4, -4, 0, 0, 0), (10, 0, -4, 0, 0, -12), (0, -5, -4, 0, 0, 0), (-10, -10, -4, 0, 0, 12),
             (-16, -4, -4, 0, 0, 0), (-10, 0, -4, 0, 0, -12)],
}


def _T(q):
    from irb120_control.panel.verificacion import fk_matriz
    T = fk_matriz(list(q), 'brida')
    return T[:3, :3], T[:3, 3] * 1000.


def caja_en_pinza(q_agarre, z_cinta):
    """Las 8 esquinas de la caja en el marco de la brida, tal como quedó agarrada (de pie sobre la cinta, entre las puntas)."""
    R, p = _T(q_agarre)
    x, y, _ = M.fk_punta(q_agarre, 168.)[0]
    P = np.array([[x + sx * MITAD_CAJA_MM, y + sy * MITAD_CAJA_MM, z_cinta + z] for sx in (-1, 1) for sy in (-1, 1) for z in (0., ALTO_CAJA_MM)])
    return (P - p) @ R


def _puntos(q, caja):
    """Caja, dedos y brida (3 alturas hacia la muñeca) en base_link."""
    R, p = _T(q)
    pinza = np.array([[sx * 37., sy * 37., z] for sx in (-1, 1) for sy in (-1, 1) for z in (-72., 0., 80., 173.)])
    return caja @ R.T + p, pinza @ R.T + p


def revisar(q0, posturas, caja, piso_caja, camara=None, pasos=10):
    """'' si todo el recorrido cabe en la zona, o el motivo."""
    arriba0, a = _T(q0)[0][2], list(q0)        # la vertical vista desde la pinza, como viaja la caja
    for b in posturas:
        e = M.validar(list(b), a)
        if e:
            return e
        for k in range(1, pasos + 1):
            q = [x + (y - x) * k / pasos for x, y in zip(a, b)]
            c, g = _puntos(q, caja)
            P = np.vstack((c, g))
            r = np.hypot(P[:, 0], P[:, 1])
            if c[:, 2].min() < piso_caja:
                return f'la caja bajaría a Z {c[:, 2].min():.0f} (mínimo {piso_caja:.0f})'
            if P[:, 1].max() > Y_MAX_MM or P[:, 2].max() > Z_MAX_MM or r.max() > RADIO_MAX_MM \
                    or r[:len(c)].min() < RADIO_CAJA_MIN_MM or r.min() < RADIO_MUNECA_MIN_MM:
                return f'se sale de la zona (Y {P[:, 1].max():.0f}, Z {P[:, 2].max():.0f}, radio {r.min():.0f}–{r.max():.0f})'
            if camara is not None and np.linalg.norm(P - np.asarray(camara, float), axis=1).min() < CAMARA_MIN_MM:
                return 'pasaría cerca de la cámara'
            giro = math.degrees(math.acos(np.clip(_T(q)[0][2] @ arriba0, -1., 1.)))
            if giro > INCLINA_MAX_DEG:
                return f'la caja se inclinaría {giro:.0f}°'
        a = list(b)
    return ''


def partir_viaje(secuencia, q_agarre, z_min_viaje):
    """(índice del primer paso tras subir, postura en alto, postura sobre el recipiente) del viaje normal, o None."""
    x0, y0, _ = M.fk_punta(q_agarre, 168.)[0]
    P = [M.fk_punta(s['q'], 168.)[0] if 'q' in s else None for s in secuencia]
    if any(p is None for p in P):
        return None
    alto = [i for i, p in enumerate(P) if math.hypot(p[0] - x0, p[1] - y0) < 10. and p[2] >= z_min_viaje]
    if not alto:
        return None
    i = alto[-1]
    xf, yf, _ = P[-1]                                        # el recipiente; su paso más alto es el final del viaje
    sobre = [k for k in range(i + 1, len(P)) if math.hypot(P[k][0] - xf, P[k][1] - yf) < 10. and P[k][2] >= z_min_viaje]
    return (i + 1, sobre[0]) if sobre else None


def insertar(secuencia, q_agarre, *, z_cinta, z_viaje, camara=None, nombre=None, cuantas=1, azar=random):
    """Secuencia del viaje al recipiente con `cuantas` rutinas al azar en el medio. → (secuencia nueva, nombres) o (None, motivo)."""
    from irb120_vision import ruta_recipiente as RR
    corte = partir_viaje(secuencia, q_agarre, z_viaje - RR.Z_VIAJE_HOLGURA_MM)
    if corte is None:
        return None, 'el viaje no pasa por la altura de seguridad'
    i, j = corte
    alto, sobre = secuencia[i - 1]['q'], secuencia[j]['q']
    viaje = [[round(a + (b - a) * k / 40, 3) for a, b in zip(alto, sobre)] for k in range(1, 40)]
    rumbo = [abs(math.degrees(math.atan2(p[1], p[0])) - CENTRO_DEG) for p in (M.fk_punta(q, 168.)[0] for q in viaje)]
    if min(rumbo) > 5.:
        return None, 'el viaje no pasa por el centro del baile'
    centro = viaje[int(np.argmin(rumbo))]
    caja = caja_en_pinza(q_agarre, z_cinta)
    piso = _puntos(centro, caja)[0][:, 2].min() - BAJA_MAX_MM
    opciones, motivo = [nombre] if nombre else azar.sample(list(RUTINAS), len(RUTINAS)), ''
    medio, hechas = [], []
    for n in opciones:
        paso = [[round(c + d, 3) for c, d in zip(centro, v)] for v in RUTINAS[n]] + [centro]
        motivo = revisar(centro, paso, caja, piso, camara)
        if motivo:
            motivo = f'{n}: {motivo}'
            continue
        medio += [{'q': q, 'libre': True, 'baile': n} for q in paso]
        hechas.append(n)
        if len(hechas) >= cuantas:
            break
    if not hechas:
        return None, motivo
    ida, vuelta = ([{'q': q, 'libre': True} for q in RR.tramos(a, b)] for a, b in ((alto, centro), (centro, sobre)))
    return secuencia[:i] + ida + medio + vuelta + secuencia[j + 1:], ' y '.join(hechas)


def posicion_camara(ruta):
    """[x, y, z] mm de la cámara en base_link (camara_robot.yaml), o None."""
    import cv2
    from irb120_vision.calib_robot import cargar_camara
    try:
        cam = cargar_camara(ruta)
    except Exception:
        return None
    return (-cv2.Rodrigues(np.array(cam.rvec, float))[0].T @ np.array(cam.tvec, float).ravel()).tolist()
