"""Varias cajas iguales en la CW (16/12 02:20, usuario: «las cajas son todas del mismo tamaño, están muy cerca y el brazo no quiere agarrarla»).

El detector esperaba UNA caja: con otra detrás contestaba «varios objetos» o «hay algo más que la caja», y dos pegadas salían como una sola
demasiado grande. Aquí se separan por el tamaño esperado y se trabaja con la PRIMERA de la fila (la más cercana a la salida según
`cw.avance_px`); las que vienen DETRÁS se quitan del primer plano. Solo se quita lo negro o blanco sin color: una mano o un objeto de color
detrás de la caja sigue contando y la lectura sigue siendo «no seguro». Lo que esté DELANTE de la primera caja tampoco se quita."""
import cv2
import numpy as np

GRANDE = 1.6          # veces el área esperada desde las que una mancha son varias cajas juntas
ENTERA = 0.5          # fracción del área esperada para contar como caja
NEUTRO_MIN = 0.5      # fracción negra o blanca para poder quitar una mancha


def _partir(m):
    """Separa cajas pegadas: núcleos de la transformada de distancia + watershed. → lista de máscaras."""
    dt = cv2.distanceTransform(m, cv2.DIST_L2, 5)
    n, nuc = cv2.connectedComponents((dt > 0.62 * dt.max()).astype(np.uint8))
    if n <= 2:
        return [m.astype(bool)]
    marcas = nuc.astype(np.int32)
    marcas[m == 0] = n                        # fondo
    relieve = cv2.cvtColor((255 - 255 * dt / dt.max()).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    cv2.watershed(relieve, marcas)
    return [marcas == k for k in range(1, n)]


def piezas(m, area_ref):
    """Máscaras de las manchas de `m` (0/255), con las demasiado grandes partidas."""
    n, et, st, _ = cv2.connectedComponentsWithStats(m)
    salida = []
    for i in range(1, n):
        if st[i, 4] < 0.1 * area_ref:
            continue
        o = (et == i)
        salida += _partir(o.astype(np.uint8)) if st[i, 4] > GRANDE * area_ref else [o]
    return salida


def quitar_las_de_atras(m, neutro, pol, avance, area_ref):
    """→ (máscara sin las cajas de detrás, píxeles quitados). `neutro`: píxeles negros o blancos sin color; `pol`: zona de la CW."""
    d = np.asarray(avance, float)
    d = d / np.linalg.norm(d)
    lado = float(np.sqrt(area_ref))
    ps = []
    for o in piezas(m, area_ref):
        ys, xs = np.where(o)
        if len(xs):
            ps.append((float(xs.mean() * d[0] + ys.mean() * d[1]), int(ys.mean()), int(xs.mean()), len(xs), o))
    cajas = [p for p in ps if p[3] >= ENTERA * area_ref and pol[p[1], p[2]] and neutro[p[4]].mean() >= NEUTRO_MIN]
    if not cajas or len(ps) < 2:
        return m, 0
    primera = max(cajas, key=lambda p: p[0])
    fuera = np.zeros(m.shape, np.uint8)
    for p in ps:
        if p is not primera and p[0] < primera[0] - 0.5 * lado and neutro[p[4]].mean() >= NEUTRO_MIN:
            fuera[p[4]] = 1
    if not fuera.any():
        return m, 0
    fuera = cv2.dilate(fuera, np.ones((5, 5), np.uint8)).astype(bool) & ~cv2.erode(primera[4].astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    sale = m.copy()
    sale[fuera] = 0
    return sale, int(((m > 0) & fuera).sum())
