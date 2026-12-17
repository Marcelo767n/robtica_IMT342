"""Lo que el detector tiene en PÍXELES (recuadro, tamaño de la caja, margen, fondo), calculado desde lo que no cambia: milímetros en base_link (17/12).

16/12 (presentación): al moverse la cámara la pose se recalculaba, pero el recuadro seguía en los píxeles viejos, el área máxima era la de una cámara
80 mm más alta (la caja se ve un 40 % más grande) y el fondo se tiraba: «area_grande», «mezcla» y «relleno» con cajas buenas. Solo cálculo."""
import cv2
import numpy as np

AREA_MIN, AREA_MAX = .55, 1.45      # respecto de la tapa sola (mínimo) y de la silueta entera (máximo) según la perspectiva
MARGEN_EXTRA_PX = 12.


def zona_de_poligono(cal, poligono_px):
    """Esquinas (4, 2) mm del recuadro sobre la cinta."""
    return np.asarray(cal.pixel_a_base(np.asarray(poligono_px, float), cal.z_cinta_mm), float)[:, :2]


def poligono(cal, zona_mm):
    """[[u, v] x 4] enteros del recuadro con esta cámara, dentro de la imagen; ValueError si la CW no se ve."""
    z = np.asarray(zona_mm, float)
    uv = np.asarray(cal.base_a_pixel(np.c_[z, np.full(len(z), cal.z_cinta_mm)]), float)
    w, h = cal.resolucion_px
    dentro = np.c_[np.clip(uv[:, 0], 0, w - 1), np.clip(uv[:, 1], 0, h - 1)]
    if cv2.contourArea(dentro.astype(np.float32)) < .7 * cv2.contourArea(uv.astype(np.float32)):
        raise ValueError('la zona de la CW queda fuera de la imagen: vuelve a apuntar la cámara')
    return [[int(round(u)), int(round(v))] for u, v in dentro]


def _siluetas(cal, zona_mm, caja):
    """[(contorno de la tapa, contorno de la caja entera)] en el centro y las esquinas (metidas un 25 %) de la zona."""
    z = np.asarray(zona_mm, float)
    c = z.mean(0)
    for x, y in [c, *(c + .5 * (z - c))]:
        for g in (0., 45.):
            t = np.radians(g)
            q = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * [caja.largo / 2., caja.ancho / 2.] @ np.array([[np.cos(t), np.sin(t)], [-np.sin(t), np.cos(t)]]) + [x, y]
            abajo, arriba = (np.float32(cal.base_a_pixel(np.c_[q, np.full(4, cal.z_cinta_mm + h)])) for h in (0., caja.alto))
            yield arriba, cv2.convexHull(np.vstack([abajo, arriba])).reshape(-1, 2)


def medidas_caja(cal, zona_mm, caja):
    """(area_min_px, area_max_px, margen_px) que le tocan a `caja` con esta perspectiva."""
    tapas, enteras, sale = [], [], 0.
    pol = np.float32(poligono(cal, zona_mm))
    for t, s in _siluetas(cal, zona_mm, caja):
        tapas.append(cv2.contourArea(t))
        enteras.append(cv2.contourArea(s))
        sale = max(sale, *(-cv2.pointPolygonTest(pol, (float(u), float(v)), True) for u, v in s))
    return round(AREA_MIN * min(tapas)), round(AREA_MAX * max(enteras)), round(max(sale, 0.) + MARGEN_EXTRA_PX)


def parametros(params, cal, zona_mm, caja):
    """`params` con recuadro, áreas y margen para esta cámara."""
    a, b, m = medidas_caja(cal, zona_mm, caja)
    return params.con(poligono_px=poligono(cal, zona_mm), area_min_px=a, area_max_px=b, margen_px=max(params.margen_px, m))


def llevar_fondo(fondo, vieja, nueva, ganancia=None):
    """La foto de la CW vacía vista desde la cámara nueva (exacta en el plano de la cinta). `ganancia`: (3,) cambio de luz por canal."""
    G = np.linalg.inv(np.asarray(nueva.H, float)) @ np.asarray(vieja.H, float)
    f = cv2.warpPerspective(fondo, G / G[2, 2], fondo.shape[1::-1], flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return f if ganancia is None else np.clip(f.astype(np.float32) * np.float32(ganancia), 0, 255).astype(np.uint8)
