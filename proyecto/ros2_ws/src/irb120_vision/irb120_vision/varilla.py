"""Holgura entre la pinza y la varilla de la guarda de CW (funciones puras salvo la FK, que se inyecta).

La varilla es un segmento horizontal en base_link, de VARILLA_A_MM a VARILLA_B_MM, a una altura Z que 15/12 solo se ESTIMÓ
por foto (288 mm: 33 sobre la cinta a 255): hay que medirla (`--varilla-z`) o declarar que la quitaron (`--sin-varilla`). La pinza son cajas en el
marco de la brida (mm; z hacia las puntas):
    z   0-20   x ±36,8        y ±36,8
    z  20-60   x ±22          y ±21,2
    z  60-80   x ±22          y ±30,6
    z  80-168  x ±10          |y| de 24,5 a 36,6 (dos dedos)
La varilla se trata como una LÍNEA (sin grosor): la holgura es distancia a su eje; el grosor real no está medido."""
import numpy as np

# 16/12 02:35: vista con la cámara recalibrada (X 466–469 entre Y -104 y 152, codo en Y ~185). Antes (435, -220)–(448, 144), de otro sistema
VARILLA_A_MM = (464., -220.)
VARILLA_B_MM = (470., 185.)
VARILLA_Z_ESTIMADA_MM = 328.   # 15/12 (tarde): 33 sobre la cinta; la cinta pasó de 255 a 295 (tapa medida por la cámara a 385)
HOLGURA_MIN_MM = 5.
# 18/12 19:05: error de torque al bajar con 12,7 mm calculados y la base de los dedos justo sobre la varilla: de 10 a 15. Las bajadas buenas tenían 16–26
HOLGURA_CICLO_MM = 15.       # 16/12 (usuario: «la segunda, un centímetro más»): a 57 mm bajo la tapa la pinza pasa a 11–17 mm de la varilla
HOLGURA_ESTIMADA_MM = 20.    # con la altura solo estimada, holgura >= esto permite escribir (con aviso)
# (x0, x1, y0, y1, z0, z1) en el marco de la brida
CAJAS_PINZA = (
    (-36.8, 36.8, -36.8, 36.8, 0., 20.),
    (-22., 22., -21.2, 21.2, 20., 60.),
    (-22., 22., -30.6, 30.6, 60., 80.),
    (-10., 10., 24.5, 36.6, 80., 168.),
    (-10., 10., -36.6, -24.5, 80., 168.),
)
_LO = np.array([[c[0], c[2], c[4]] for c in CAJAS_PINZA])
_HI = np.array([[c[1], c[3], c[5]] for c in CAJAS_PINZA])
MUESTRAS_SEGMENTO = 2001      # a lo largo de la varilla (~0,17 mm de paso): el error por muestreo es < 0,1 mm
SUBPASOS = 12                 # muestras por tramo entre dos posturas (interpolación articular, como tramo_z_min)


def extremos(z_mm):
    return np.array([*VARILLA_A_MM, z_mm]), np.array([*VARILLA_B_MM, z_mm])


def distancia_pinza_varilla(R_brida, p_brida_mm, z_mm):
    """Distancia mínima (mm, 0 si se tocan) entre las cajas de la pinza y la varilla a la altura z_mm.
    R_brida y p_brida_mm: orientación y posición (mm) de la brida en base_link."""
    a, b = extremos(z_mm)
    t = np.linspace(0., 1., MUESTRAS_SEGMENTO)[:, None]
    pts = (a + t * (b - a) - np.asarray(p_brida_mm, float)) @ np.asarray(R_brida, float)   # al marco de la brida
    fuera = pts[:, None, :] - np.clip(pts[:, None, :], _LO, _HI)
    return float(np.sqrt((fuera ** 2).sum(axis=2)).min())


def _fk_brida(q):
    from irb120_control.panel.verificacion import fk_matriz
    T = np.asarray(fk_matriz(list(q), 'brida'))
    return T[:3, :3], T[:3, 3] * 1000.


def muestras_recorrido(qs, subpasos=SUBPASOS):
    """Posturas intermedias (interpolación articular lineal) del recorrido qs = [q0, q1, ...]."""
    qs = [np.asarray(q, float) for q in qs]
    salida = [qs[0]] if qs else []
    for qa, qb in zip(qs, qs[1:]):
        salida += [qa + (qb - qa) * k / subpasos for k in range(1, subpasos + 1)]
    return salida


def holgura_recorrido(qs, z_mm, fk=_fk_brida):
    """→ (holgura mínima mm, índice de la muestra) en todo el recorrido qs de posturas articulares (°)."""
    mejor, donde = float('inf'), -1
    for i, q in enumerate(muestras_recorrido(qs)):
        d = distancia_pinza_varilla(*fk(q), z_mm)
        if d < mejor:
            mejor, donde = d, i
    return mejor, donde


def qs_de_propuestas(props, q_inicial=None):
    """Lista de posturas q de las propuestas, en orden, precedida por la partida de la primera (o q_inicial)."""
    qs = []
    inicio = q_inicial if q_inicial is not None else (props[0].get('partida') if props else None)
    if inicio is not None:
        qs.append(list(inicio))
    for p in props:
        qs += [list(s['q']) for s in p['secuencia'] if 'q' in s]
    return qs
