"""Las hojas de los ArUco como referencia de blanco (17/12): siempre a la vista, quietas y bajo la misma lámpara que las cajas.

16/12 (presentación): la lámpara brillaba sobre la cinta de madera y, con el balance fijo, entre el 49 y el 75 % de la cinta VACÍA pasaba por
«blanco». Solo la foto del fondo lo tapaba, y el brillo cambia de sitio cuando se mueve la cámara. Lo que no cambia es el color: el canal azul no se
quema y la madera tiene siempre menos azul que el papel. `amarillo` mide eso respecto del papel de los marcadores, así que no depende de la
exposición ni del balance: papel 0,02–0,11; cinta con brillo 0,20–0,40 (mediana de 12 vistas). Solo cálculo."""
import cv2
import numpy as np

AMARILLO_CINTA = .12        # desde aquí un píxel claro no es papel ni caja blanca
CLARO_CINTA = .72           # brillo mínimo de la cinta respecto del papel (el cartón de una caja es más oscuro)
CINTA_VACIA_MIN = .82
_CELDA = 10


def _celdas(bgr, esquinas):
    """Color mediano (6, 6, 3) de cada celda del marcador 4x4 con su borde."""
    n = 6 * _CELDA
    H = cv2.getPerspectiveTransform(np.float32(esquinas), np.float32([[0, 0], [n, 0], [n, n], [0, n]]))
    r = cv2.warpPerspective(bgr, H, (n, n)).reshape(6, _CELDA, 6, _CELDA, 3)[:, 3:7, :, 3:7]
    return np.median(r.transpose(0, 2, 1, 3, 4).reshape(6, 6, -1, 3), 2)


def blanco_papel(bgr, detecciones):
    """BGR (3,) del papel blanco de los marcadores (mediana entre marcadores), o None si no se ve ninguno. `detecciones`: {id: esquinas}."""
    dic, v = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), []
    for i, c in detecciones.items():
        patron = cv2.aruco.generateImageMarker(dic, int(i), 6) > 0
        cel = _celdas(bgr, c)
        claro, oscuro = np.median(cel[patron], 0), np.median(cel[~patron], 0)
        if claro.max() > 60 and oscuro.max() < .6 * claro.max():          # el dibujo se lee bien: no está tapado ni en sombra
            v.append(claro)
    return np.median(v, 0) if v else None


def amarillo(bgr, blanco):
    """(cuánto menos azul que el papel [0 = como el papel], brillo respecto del papel), por píxel."""
    f = cv2.GaussianBlur(bgr, (5, 5), 0).astype(np.float32) / np.maximum(np.asarray(blanco, np.float32), 1.)
    return 1. - f[..., 0] / np.maximum(np.minimum(f[..., 1], f[..., 2]), .02), f.max(2)


ESCALA = 170.               # unidades de `rapido`: el papel blanco


def rapido(bgr, blanco):
    """(¿más amarillo que el papel?, brillo en unidades de ESCALA): lo mismo que `amarillo`, con enteros (1 ms en la zona de la CW)."""
    lut = np.stack([np.clip(np.arange(256) * ESCALA / max(float(b), 1.), 0, 255).round() for b in blanco], 1).astype(np.uint8).reshape(1, 256, 3)
    a, v, r = cv2.split(cv2.LUT(cv2.GaussianBlur(bgr, (5, 5), 0), lut))
    tope = np.clip(np.maximum(np.arange(256), .02 * ESCALA) * (1. - AMARILLO_CINTA), 0, 255).astype(np.uint8)
    return a < cv2.LUT(cv2.min(v, r), tope), cv2.max(cv2.max(a, v), r)


def cw_vacia(bgr, blanco, poligono_px):
    """True si en el recuadro no hay más que cinta, SIN comparar con ninguna foto de antes: sirve para renovar el fondo solo.
    Medido (17/12): vacía, 0,88–0,91 del recuadro es cinta en 12 vistas distintas; con una caja, 0,65 o menos."""
    q = np.rint(np.asarray(poligono_px, float)).astype(np.int32)
    (x0, y0), (x1, y1) = np.maximum(q.min(0), 0), q.max(0) + 1
    am, claro = rapido(bgr[y0:y1, x0:x1], blanco)
    m = np.zeros(am.shape, np.uint8)
    cv2.fillPoly(m, [q - [x0, y0]], 1)
    m = cv2.erode(m, np.ones((9, 9), np.uint8)) > 0
    if m.sum() < 500 or (am & (claro > CLARO_CINTA * ESCALA))[m].mean() < CINTA_VACIA_MIN:
        return False
    for resto in (claro < .35 * ESCALA, ~am & (claro > .5 * ESCALA)):          # nada oscuro ni blanco macizo, aunque sea chico
        n, _, st, _ = cv2.connectedComponentsWithStats(cv2.morphologyEx((resto & m).astype(np.uint8), cv2.MORPH_OPEN, np.ones((9, 9), np.uint8)))
        if n > 1 and st[1:, 4].max() > .04 * m.sum():
            return False
    return True

