"""Dónde están los dos dedos en la foto, partiendo de dónde DEBERÍAN estar según la postura del robot (16/12 03:30).

En la mesa, con la pinza a 75° sobre la caja, buscar los dedos «a ciegas» fallaba (la pinza blanca sale quemada y la caja negra queda debajo). Con
la cámara calibrada la predicción cae a 1–2 px, así que basta mirar el BORDE EXTERIOR azul de cada dedo alrededor de esa línea:
  · corrimiento = media de los dos bordes (se cancela cuánto está abierta la pinza)     · giro = su inclinación respecto de la prevista
  · abertura    = lo que se separan los dos bordes (cerrar y abrir tiene que cambiarla)
No necesita fondo. Solo cálculo e imágenes."""
import cv2
import numpy as np

EXTERIOR_MM = 37.            # del medio de la pinza a la cara exterior de cada dedo abierto
GROSOR_MM = 10.
LARGOS_MM = np.arange(112., 162., 2.)      # tramo recto del dedo, sin la punta ni el codo
BUSCA_PX = 30.             # cerrada, cada dedo entra ~8 px más; con 15 se salía de la ventana (mesa, 03:33)
MIN_MUESTRAS = 12
DISPERSION_MAX_MM = 1.2


def _azul(bgr):
    """16/12 03:40: cuánto más azul que rojo. El filtro por tono (HSV) perdía la franja fina y oscura del dedo de arriba (foto de las 03:36)."""
    g = cv2.GaussianBlur(bgr, (3, 3), 0).astype(np.float32)
    return np.clip((g[..., 0] - g[..., 2]) / 60., 0., 1.)


def medir(bgr, cam, q, desfase_y=0.):
    """→ ({'corrido': mm a lo largo del eje y de la herramienta, 'abre': mm respecto de la abertura nominal (suma de los dos lados), 'giro': °}, '')
    o (None, motivo)."""
    from irb120_control.panel.verificacion import fk_matriz
    T = fk_matriz(list(q), 'brida')
    o, R = T[:3, 3] * 1000., T[:3, :3]
    m, t = _azul(bgr), np.arange(-BUSCA_PX, BUSCA_PX + .01, .25)
    px = lambda P: cv2.projectPoints(np.asarray(P, float).reshape(-1, 1, 3), cam.rvec, cam.tvec, cam.K, cam.dist)[0].reshape(-1, 2)
    lados = []
    for s in (-1., 1.):
        linea = lambda x, y: px([o + R @ np.array([x, y, l]) for l in LARGOS_MM])
        arriba, abajo = linea(-GROSOR_MM, desfase_y + s * EXTERIOR_MM), linea(GROSOR_MM, desfase_y + s * EXTERIOR_MM)
        paso = (linea(0., desfase_y + s * (EXTERIOR_MM + 5.)) - linea(0., desfase_y + s * (EXTERIOR_MM - 5.))) / 10.      # px por mm hacia afuera
        esc = np.linalg.norm(paso, axis=1)
        n = paso / esc[:, None]
        # la silueta exterior es la arista que asoma más (la de arriba o la de abajo del dedo, según la perspectiva)
        A = np.where((((abajo - arriba) * n).sum(1) > 0)[:, None], abajo, arriba)
        d = np.full(len(A), np.nan)
        for i, (a, v) in enumerate(zip(A, n)):
            p = a + v * t[:, None]
            b = cv2.remap(m, p[:, 0].astype(np.float32)[None], p[:, 1].astype(np.float32)[None], cv2.INTER_LINEAR)[0] > .5
            # último azul hacia afuera que siga a un tramo azul de verdad (>= 2 px)
            fin = np.where(b[8:] & (np.convolve(b, np.ones(9), 'valid')[:len(b) - 8] >= 7))[0]
            if len(fin) and fin[-1] + 8 < len(t) - 2:
                d[i] = t[fin[-1] + 8] / esc[i]
        ok = np.isfinite(d)
        if ok.sum() < MIN_MUESTRAS:
            return None, f'no se ve el borde del dedo {"izquierdo" if s < 0 else "derecho"} donde debería estar ({int(ok.sum())} puntos)'
        med = np.median(d[ok])
        ok &= np.abs(d - med) < 2.5
        if ok.sum() < MIN_MUESTRAS:
            return None, 'el borde de un dedo no es recto en la foto'
        pen, b0 = np.polyfit(LARGOS_MM[ok] - 140., d[ok], 1)
        if np.median(np.abs(d[ok] - (pen * (LARGOS_MM[ok] - 140.) + b0))) * 1.4826 > DISPERSION_MAX_MM:
            return None, 'el borde de un dedo se ve sucio'
        lados.append((s, b0, pen))
    (_, b1, p1), (_, b2, p2) = lados
    return {'corrido': (b2 - b1) / 2., 'abre': b1 + b2, 'giro': float(np.degrees(np.arctan((p2 - p1) / 2.))), 'lados': (round(b1, 2), round(b2, 2))}, ''
