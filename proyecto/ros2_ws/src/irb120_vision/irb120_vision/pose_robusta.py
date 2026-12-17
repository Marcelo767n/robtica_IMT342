"""Pose robusta de la caja en base_link (puro: sin ROS, cámara ni red), por encima de `pose_caja.estimar_pose`.

Regla de diseño: ante cualquier duda NO se entrega pose para agarrar y se dice por qué (motivos en español). No se promete
«0 errores»: se mide (evaluar_cw --pose) cuántos casos buenos se pierden para que los errores peligrosos sean 0 en los datos.

Piezas
  1. PLANTA sin catálogo (`medir_planta`): para un prisma vertical convexo de alto h conocido la silueta es la unión de la
     planta proyectada entre z_cinta y z_cinta+h; la planta es la INTERSECCIÓN de las retroproyecciones de la silueta a los
     planos z_cinta, z_cinta+h/2 y z_cinta+h (polígono de la tapa en mm). `analizar_planta` la clasifica (cuadrada,
     rectangular, redonda, poligonal, irregular), busca las direcciones de cierre de la pinza (dos apoyos enfrentados y
     paralelos; para redondas, la tangencial a la radial base→caja) y dice si ENTRA. Se limita a plantas convexas: si la planta
     reproyectada no explica la silueta (IoU) -> «forma no convexa: sin agarre».
  2. REFINADO SUBPÍXEL (`refinar_aristas`): X, Y y yaw continuos por mínimos cuadrados robustos (Tukey) de las aristas
     proyectadas del contorno de la caja a los bordes subpíxel del gris (perfiles perpendiculares a cada arista); en
     paralelo ajusta el lado (diagnóstico de plausibilidad frente al catálogo).
  3. SEGUNDA MEDIDA: la planta medida (retroproyección) frente a la pose refinada. Comparten imagen y calibración: detectan
     fallos de ajuste/segmentación, NO errores de calibración ni de la propia cámara.
  4. PLAUSIBILIDAD de cada cuadro: lado frente al catálogo, IoU, caja entera dentro de imagen y zona, iluminación frente al
     fondo, cuadro repetido, borroso, un solo objeto.
  5. CONSENSO TEMPORAL (`ConsensoPose`): CONFIRMADA solo con N medidas válidas seguidas, dispersión pequeña y sin saltos;
     la pose confirmada es la mediana. Cualquier cuadro dudoso reinicia.
"""
from dataclasses import dataclass, field, replace
import math
import time

import cv2
import numpy as np

from . import tapa_marco
from .pose_caja import Caja, PoseCaja, _Ajuste, _envolver, esquinas_caja, estimar_pose

PINZA_CERRADA_MM, PINZA_ABIERTA_MM = 49., 60.
MARGEN_CIERRE_MM, MARGEN_APERTURA_MM = 1., 2.
try:                                   # función pura del otro agente: cabe_en_pinza(cfg, ancho_mm) -> (bool, motivo)
    from .pose_caja import ConfigAgarre, cabe_en_pinza as _cabe_externa
except ImportError:
    _cabe_externa = ConfigAgarre = None


def cabe_en_pinza(ancho_mm, incertidumbre_mm=0., cfg=None):
    """(cabe, motivo): cerrada 49 + 1 mm <= ancho <= 60 - 2 mm, y a más de `incertidumbre_mm` de cada límite (si no, NO cabe).
    Con incertidumbre 0 delega en pose_caja.cabe_en_pinza (límites del perfil); si no existe, usa estos valores."""
    if _cabe_externa is not None:
        cfg = cfg or ConfigAgarre()
        lo, hi = cfg.pinza_cerrada_mm + cfg.margen_cerrada_mm, cfg.pinza_abierta_mm - cfg.margen_cierre_mm
        if incertidumbre_mm <= 0:
            return _cabe_externa(cfg, ancho_mm)
    else:
        lo, hi = PINZA_CERRADA_MM + MARGEN_CIERRE_MM, PINZA_ABIERTA_MM - MARGEN_APERTURA_MM
    u = max(0., incertidumbre_mm)
    if ancho_mm - u < lo - 1e-9:
        return False, f'ancho de cierre {ancho_mm:.1f} ± {u:.1f} mm: no supera con seguridad el mínimo {lo:g} mm de la pinza cerrada'
    if ancho_mm + u > hi + 1e-9:
        return False, f'ancho de cierre {ancho_mm:.1f} ± {u:.1f} mm: no cabe con seguridad en la pinza abierta (máx. {hi:g} mm)'
    return True, ''


@dataclass
class ConfigRobusta:
    # consenso temporal
    n_consenso: int = 10
    disp_xy_mm: float = 1.0        # sigma robusta (1,4826·MAD) máxima de X e Y
    disp_yaw_deg: float = 1.5
    rango_xy_mm: float = 3.0       # rango (máx - mín) máximo de X e Y en la ventana
    rango_yaw_deg: float = 4.0
    salto_xy_mm: float = 2.0       # salto máximo entre medidas seguidas
    salto_yaw_deg: float = 3.0
    # concordancia entre las dos medidas (aristas refinadas / planta retroproyectada)
    dif_xy_mm: float = 3.0
    dif_yaw_deg: float = 3.0
    # plausibilidad por cuadro
    iou_min: float = 0.85          # IoU de la caja refinada contra la silueta
    corr_planta_max_mm: float = 4. # corrección máxima que los bordes pueden aplicar a una planta «propia»
    corr_planta_max_deg: float = 4.
    propia_colores: tuple = ('negro',)   # sin catálogo solo cajas negras: la cara lateral blanca se confunde con la madera
    planta_min_mm: float = 20.     # planta «propia»: lado mínimo y máximo razonables
    planta_max_mm: float = 120.
    iou_planta_min: float = 0.92   # IoU de la planta medida reproyectada contra la silueta (convexidad)
    # 15/12: con la caja lisa la sombra deforma la planta y la medida saltaba entre catálogo y «propia» (3 mm en Y: más que la holgura de
    # la pinza). Si los BORDES encajan así de bien con la caja del catálogo, mandan ellos aunque la planta discrepe hasta esto:
    borde_rms_px: float = 1.0
    borde_cobertura: float = 0.7
    borde_lado_mm: float = 2.0
    borde_dif_xy_mm: float = 6.0
    borde_dif_yaw_deg: float = 6.0
    ajenas_max: int = 3            # cuadros seguidos con «medida propia» que no reinician un consenso de caja del catálogo
    tapa_tol_mm: float = 3.5       # tapa negra con costados claros: lado medido frente al catálogo
    lado_tol_mm: float = 4.0       # lado medido (ajuste de aristas y planta) frente al catálogo
    cobertura_min: float = 0.6     # fracción de muestras de arista con borde válido
    aristas_min: int = 3
    rms_borde_max_px: float = 1.6
    borde_ancho_max_px: float = 7.0
    ilum_ratio: tuple = (0.8, 1.25)
    saturado_max: float = 0.03
    oscuro_max: float = 0.30
    margen_imagen_px: float = 3.
    primer_plano_max: float = 1.6  # primer plano / área de la caja (16/12: 1,25 → 1,6; la caja de 90 mm suma sus caras laterales)
    sigma_xy_max_mm: float = 1.5   # incertidumbre formal del ajuste de aristas
    sigma_yaw_max_deg: float = 2.0
    tol_catalogo_mm: float = 5.0   # (16/12: todas las cajas son iguales; mandan los bordes) planta que coincide con el catálogo: se usa la pose ajustada al catálogo
    ancho_px_sigma: float = 0.5    # error de borde de la silueta (px) para la incertidumbre del ancho medido
    marco: object = field(default_factory=tapa_marco.ConfigMarco)   # cajas con marco en la tapa
    incert_marco_mm: float = 0.8   # incertidumbre del ancho medido con el marco
    sesgo_mm: float = 0.5          # incertidumbre sistemática de calibración sumada al ancho


# --- Geometría auxiliar ----------------------------------------------------------

def _offset_poligono(p, d):
    """Desplaza cada arista de un polígono convexo (N,2) hacia fuera `d` y recalcula los vértices (mitra)."""
    p = np.asarray(p, float)
    if len(p) < 3 or d == 0:
        return p
    area = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
    s = 1. if area > 0 else -1.
    e = np.roll(p, -1, 0) - p
    n = s * np.stack([e[:, 1], -e[:, 0]], 1) / np.maximum(np.linalg.norm(e, axis=1, keepdims=True), 1e-9)
    out = []
    for i in range(len(p)):
        a, b = p[i - 1] + n[i - 1] * d, p[i] + n[i] * d             # arista previa y arista i, desplazadas
        da, db = e[i - 1], e[i]
        den = da[0] * db[1] - da[1] * db[0]
        if abs(den) < 1e-9:
            out.append(p[i] + n[i] * d)
            continue
        t = ((b[0] - a[0]) * db[1] - (b[1] - a[1]) * db[0]) / den
        out.append(a + t * da)
    return np.array(out)


def _hull_mm(pts):
    return cv2.convexHull(np.asarray(pts, np.float32)).reshape(-1, 2).astype(float)


def _area(p):
    return abs(0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]))


def _anchos(poly, paso=1.):
    th = np.radians(np.arange(0, 180, paso))
    d = np.stack([np.cos(th), np.sin(th)], 1)
    pr = poly @ d.T
    return np.degrees(th), pr.max(0) - pr.min(0)


def mm_por_px(calib, uv):
    """Escala local (mm/px) de la cinta alrededor de un píxel."""
    q = calib.pixel_a_base(np.array([uv, [uv[0] + 10., uv[1]], [uv[0], uv[1] + 10.]]))
    return float(0.5 * (np.linalg.norm(q[1] - q[0]) + np.linalg.norm(q[2] - q[0])) / 10.)


# --- Planta sin catálogo ---------------------------------------------------------

@dataclass
class Planta:
    poligono_mm: object            # (N, 2) planta convexa en base_link
    centro_mm: tuple               # centroide
    forma: str                     # cuadrada | rectangular | redonda | poligonal | irregular
    largo_mm: float                # extensión perpendicular al cierre
    ancho_mm: float                # ancho de cierre elegido
    yaw_deg: float                 # eje «largo» (perpendicular al cierre), envuelto en su módulo
    modulo_yaw: int
    incert_mm: float               # incertidumbre del ancho medido
    entra: bool
    motivo: str                    # '' si entra; si no, por qué NO entra / no hay agarre
    cierres: tuple = ()            # (ángulo de cierre°, ancho mm) de todas las direcciones válidas
    iou: float = 0.                # planta reproyectada contra la silueta
    diametro_mm: float = 0.
    alto_mm: float = 0.
    ancho_min_mm: float = 0.
    ancho_max_mm: float = 0.


def retroproyectar(calib, contorno, alto, planos=3, sesgo_px=0.6):
    """Intersección de las retroproyecciones de la silueta a los planos z_cinta..z_cinta+alto (polígono (N,2) mm o None)."""
    cnt = np.asarray(contorno, np.float32).reshape(-1, 2)
    if len(cnt) < 3:
        return None
    h = cv2.convexHull(cnt).reshape(-1, 2).astype(float)
    h = _offset_poligono(h, sesgo_px) if sesgo_px else h
    zs = calib.z_cinta_mm + alto * np.linspace(0., 1., planos)
    inter = None
    for z in zs:
        q = _hull_mm(calib.pixel_a_base(h, z))
        if inter is None:
            inter = q
            continue
        a, r = cv2.intersectConvexConvex(inter.astype(np.float32), q.astype(np.float32))
        if a <= 0 or r is None or len(r) < 3:
            return None
        inter = _hull_mm(r.reshape(-1, 2))
    return inter


def _caras_paralelas(poly, tol=1.5, contacto_min=12.):
    """Direcciones de cierre con dos apoyos planos enfrentados: [(ángulo de cierre°, ancho mm)] sin repetidos (±2°)."""
    out = []
    n = len(poly)
    for i in range(n):
        e = poly[(i + 1) % n] - poly[i]
        lon = float(np.hypot(*e))
        if lon < contacto_min:
            continue
        t = e / lon
        nor = np.array([t[1], -t[0]])
        pn, pt = poly @ nor, poly @ t
        for sgn in (1., -1.):
            ext = sgn * pn
            m = ext.max()
            lado_a = pt[ext >= m - tol]
            lado_b = pt[ext <= ext.min() + tol]
            if np.ptp(lado_a) >= contacto_min and np.ptp(lado_b) >= contacto_min:
                ang = math.degrees(math.atan2(nor[1], nor[0])) % 180
                w = float(pn.max() - pn.min())
                if all(min(abs(ang - a), 180 - abs(ang - a)) > 2. for a, _ in out):
                    out.append((ang, w))
    return out


def analizar_planta(poly_mm, alto_mm, calib=None, centro_px=None, dims_catalogo=None, cfg=None, radial_deg=None,
                    mm_px=1.3, iou=0.):
    """Clasifica la planta convexa y elige el cierre. `radial_deg`: ángulo de base→caja (para redondas y empates)."""
    cfg = cfg or ConfigRobusta()
    p = _hull_mm(poly_mm)
    A = _area(p)
    mo = cv2.moments(p.astype(np.float32))
    cen = np.array([mo['m10'] / mo['m00'], mo['m01'] / mo['m00']]) if mo['m00'] else p.mean(0)
    th, w = _anchos(p)
    wmin, wmax, wmed = float(w.min()), float(w.max()), float(w.mean())
    rect = cv2.minAreaRect(p.astype(np.float32))
    (rw, rh) = rect[1]
    llen = _area(cv2.boxPoints(rect)) or 1.
    simp = cv2.approxPolyDP(p.astype(np.float32).reshape(-1, 1, 2), 1.2, True).reshape(-1, 2)
    nv = len(simp)
    incert = 2 * cfg.ancho_px_sigma * mm_px + cfg.sesgo_mm
    if radial_deg is None:
        radial_deg = math.degrees(math.atan2(cen[1], cen[0]))
    redonda = (wmax - wmin) <= 0.05 * wmed and A >= 0.93 * math.pi / 4 * wmed ** 2
    cierres = [] if redonda else _caras_paralelas(simp if nv >= 3 else p)
    if cierres and min(w_ for _, w_ in cierres) > wmin + 2.0:
        cierres = []              # no se midieron las caras paralelas más próximas: la planta está mal medida, no se adivina
    if redonda:
        forma = 'redonda'
    elif A / llen >= 0.92 and nv >= 4:
        forma = 'cuadrada' if abs(rw - rh) <= 0.05 * max(rw, rh) else 'rectangular'
    elif cierres:
        forma = 'poligonal'
    elif nv == 3:
        forma = 'poligonal'
    else:
        forma = 'irregular'
    tang = (radial_deg + 90.) % 180          # cierre tangencial: la entrada (eje de la pinza) queda a lo largo de la radial
    if redonda:
        ang_c = tang
        cand = [(ang_c, wmed)]
    else:
        cand = cierres
    base = dict(poligono_mm=p, centro_mm=(float(cen[0]), float(cen[1])), forma=forma, alto_mm=float(alto_mm), iou=float(iou),
                incert_mm=float(incert), diametro_mm=float(wmed) if redonda else 0., ancho_min_mm=wmin, ancho_max_mm=wmax)
    if not cand:
        mot = ('forma sin caras paralelas enfrentadas (triángulo o similar): sin agarre' if forma == 'poligonal'
               else 'forma irregular sin caras paralelas: sin agarre')
        return Planta(modulo_yaw=180, largo_mm=float(wmax), ancho_mm=float(wmin), yaw_deg=0., entra=False, motivo=mot, **base)
    info = []
    for ang, wc in cand:
        ok, mot = cabe_en_pinza(wc, incert)
        d = min(abs(ang - tang) % 180, 180 - abs(ang - tang) % 180)
        info.append((not ok, round(wc / 1.5), d, ang, wc, mot))
    info.sort()
    _, _, _, ang, wc, mot = info[0]
    t = np.radians(ang + 90.)
    ext = p @ np.array([math.cos(t), math.sin(t)])
    largo = float(ext.max() - ext.min())
    mod = 90 if forma == 'cuadrada' or abs(largo - wc) <= 0.05 * max(largo, wc) else 180
    yaw = float(_envolver((ang + 90.), mod))
    ok = not info[0][0]
    return Planta(modulo_yaw=mod, largo_mm=largo, ancho_mm=float(wc), yaw_deg=yaw, entra=ok,
                  motivo='' if ok else mot, cierres=tuple((round(a, 1), round(b, 1)) for _, _, _, a, b, _ in info), **base)


def _iou_prisma(calib, poly_mm, alto, contorno):
    """IoU de la planta (prisma de alto `alto`) reproyectada contra la silueta rellena del contorno."""
    z0 = calib.z_cinta_mm
    pts = np.vstack([np.c_[poly_mm, np.full(len(poly_mm), z0)], np.c_[poly_mm, np.full(len(poly_mm), z0 + alto)]])
    px = calib.base_a_pixel(pts)
    cnt = np.asarray(contorno, np.float32).reshape(-1, 2)
    ox, oy = np.floor(min(px[:, 0].min(), cnt[:, 0].min())) - 3, np.floor(min(px[:, 1].min(), cnt[:, 1].min())) - 3
    w = int(math.ceil(max(px[:, 0].max(), cnt[:, 0].max()) - ox)) + 4
    h = int(math.ceil(max(px[:, 1].max(), cnt[:, 1].max()) - oy)) + 4
    if w > 2000 or h > 2000 or w <= 0 or h <= 0:
        return 0.
    a = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(a, np.rint((cv2.convexHull(px.astype(np.float32)).reshape(-1, 2) - [ox, oy]) * 16).astype(np.int32), 1, cv2.LINE_8, 4)
    b = np.zeros((h, w), np.uint8)
    cv2.fillPoly(b, [np.rint(cnt - [ox, oy]).astype(np.int32)], 1)
    u = int(np.count_nonzero(a | b))
    return float(np.count_nonzero(a & b)) / u if u else 0.


def medir_planta(calib, contorno, alto, cfg=None, radial_deg=None):
    """Planta + clasificación + cierre a partir de la silueta; None si no se puede retroproyectar. El IoU de reproyección
    (convexidad) queda en `iou`; `forma_ok` lo decide el llamador con cfg.iou_planta_min."""
    cfg = cfg or ConfigRobusta()
    poly = retroproyectar(calib, contorno, alto)
    if poly is None or len(poly) < 3 or _area(poly) < 100.:
        return None
    mo = cv2.moments(poly.astype(np.float32))
    c = np.array([mo['m10'] / mo['m00'], mo['m01'] / mo['m00']])
    uv = calib.base_a_pixel(np.array([c[0], c[1], calib.z_cinta_mm + alto / 2]))
    mm_px = mm_por_px(calib, uv)
    iou = _iou_prisma(calib, poly, alto, contorno)
    return analizar_planta(poly, alto, mm_px=mm_px, iou=iou, cfg=cfg,
                           radial_deg=radial_deg if radial_deg is not None else math.degrees(math.atan2(c[1], c[0])))


def pose_desde_planta(calib, planta, nombre='medida_propia', alto=None):
    """PoseCaja de una planta medida (dims = largo, ancho de cierre, alto; módulo 90 solo si es cuadrada)."""
    alto = planta.alto_mm if alto is None else alto
    z0 = calib.z_cinta_mm
    c = planta.centro_mm
    return PoseCaja(nombre, (planta.largo_mm, planta.ancho_mm, float(alto)), (c[0], c[1], z0 + alto / 2), z0 + alto,
                    planta.yaw_deg, planta.modulo_yaw, planta.iou, False, 'medida_propia')


# --- Refinado subpíxel de aristas ---------------------------------------------------

def _bilineal(img, x, y):
    h, w = img.shape
    x = np.clip(x, 0, w - 1.001)
    y = np.clip(y, 0, h - 1.001)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - x0, y - y0
    return (img[y0, x0] * (1 - fx) * (1 - fy) + img[y0, x0 + 1] * fx * (1 - fy) + img[y0 + 1, x0] * (1 - fx) * fy
            + img[y0 + 1, x0 + 1] * fx * fy)


@dataclass
class Refinado:
    x: float
    y: float
    yaw: float
    lado_mm: float                 # lado (largo) del ajuste con escala libre (diagnóstico)
    cobertura: float
    aristas: int
    rms_px: float
    ancho_borde_px: float
    sigma_xy_mm: float
    sigma_yaw_deg: float
    iteraciones: int
    ancho_mm: float = 0.           # solo con libre_lado='ambos'


def _perfiles(gris, V, dentro_oscuro, ventana, paso_px=3., g_min=3., lon_min=15.):
    """Muestras de borde a lo largo de las aristas del casco de V (8,2 px). Devuelve dict con puntos, normales, residuos
    (px, + hacia fuera), índices de los extremos de la arista y parámetro s, y el ancho de borde (contraste/pico)."""
    hull = cv2.convexHull(V.astype(np.float32), returnPoints=False).reshape(-1)
    cen = V[hull].mean(0)
    P, N, A, B, S, E = [], [], [], [], [], []
    for k in range(len(hull)):
        a, b = hull[k], hull[(k + 1) % len(hull)]
        d = V[b] - V[a]
        lon = float(np.hypot(*d))
        if lon < lon_min:
            continue
        n = np.array([d[1], -d[0]]) / lon
        if n @ (V[a] + d / 2 - cen) < 0:
            n = -n
        m = max(2, int(lon / paso_px))
        s = (np.arange(m) + 0.5) / m
        s = s[(s > 0.06) & (s < 0.94)] if lon_min >= 15. else s
        P.append(V[a] + s[:, None] * d)
        N.append(np.tile(n, (len(s), 1)))
        A += [a] * len(s)
        B += [b] * len(s)
        S.append(s)
        E += [k] * len(s)
    if not P:
        return None
    P, N, S = np.vstack(P), np.vstack(N), np.concatenate(S)
    t = np.arange(-ventana, ventana + 1e-9, 0.5)
    X = P[:, 0:1] + N[:, 0:1] * t
    Y = P[:, 1:2] + N[:, 1:2] * t
    prof = _bilineal(gris, X, Y)
    der = np.gradient(prof, 0.5, axis=1)
    sg = 1. if dentro_oscuro else -1.            # objeto oscuro: sube hacia fuera
    sc = der * sg
    j = np.argmax(sc, axis=1)
    pico = sc[np.arange(len(j)), j]
    ok = (pico >= g_min) & (j > 1) & (j < len(t) - 2)
    jj = np.clip(j, 1, len(t) - 2)
    y0, y1, y2 = sc[np.arange(len(j)), jj - 1], sc[np.arange(len(j)), jj], sc[np.arange(len(j)), jj + 1]
    den = y0 - 2 * y1 + y2
    off = np.where(np.abs(den) > 1e-9, 0.5 * (y0 - y2) / np.where(np.abs(den) > 1e-9, den, 1.), 0.)
    delta = t[jj] + np.clip(off, -1, 1) * 0.5
    contraste = np.abs(prof[:, -4:].mean(1) - prof[:, :4].mean(1))
    ancho = np.where(pico > 1e-6, contraste / np.maximum(pico, 1e-6), 99.)
    return dict(P=P, N=N, a=np.array(A), b=np.array(B), s=S, delta=delta, ok=ok, ancho=ancho, arista=np.array(E))


def _ajustar(gris, esq, th, pasos, oscuro, ventana=6., iteraciones=7, lon_min=15.):
    """Gauss-Newton robusto (Tukey): ajusta los parámetros `th` para que las aristas del casco de esq(th) (8 o más vértices en
    píxeles) coincidan con los bordes subpíxel de `gris`. Devuelve (th, diagnóstico) o None si no hay bordes."""
    th = np.array(th, float)
    npar = len(th)
    ultimo = None
    it = 0
    for it in range(1, iteraciones + 1):
        V = esq(th)
        pf = _perfiles(gris, V, oscuro, ventana, lon_min=lon_min)
        if pf is None or pf['ok'].sum() < 8:
            return None
        Jv = []
        for k in range(npar):
            dth = th.copy()
            dth[k] += pasos[k]
            Jv.append((esq(dth) - V) / pasos[k])
        Jv = np.stack(Jv, 0)                                  # (npar, vértices, 2)
        i = np.where(pf['ok'])[0]
        mov = ((1 - pf['s'][i, None, None]) * Jv[:, pf['a'][i], :].transpose(1, 0, 2)
               + pf['s'][i, None, None] * Jv[:, pf['b'][i], :].transpose(1, 0, 2))   # (m, npar, 2)
        J = np.einsum('mkc,mc->mk', mov, pf['N'][i])
        r = pf['delta'][i]
        sc = max(0.5, 1.4826 * float(np.median(np.abs(r - np.median(r))))) * 4.685
        w = np.where(np.abs(r) < sc, (1 - (r / sc) ** 2) ** 2, 0.)
        JtW = J.T * w
        M = JtW @ J + 1e-6 * np.eye(npar)
        d = np.linalg.solve(M, JtW @ r)
        d = np.clip(d, [-3] * npar, [3] * npar)
        th += d
        ultimo = M
        if np.abs(d[:3]).max() < 0.02:
            break
    pf = _perfiles(gris, esq(th), oscuro, ventana, lon_min=lon_min)
    if pf is None:
        return None
    ok = pf['ok']
    r_f = pf['delta'][ok]
    inl = np.abs(r_f) < 1.5
    cob = float(ok.mean()) * float(inl.mean() if len(inl) else 0.)
    aristas = len({int(a) for a, o, q in zip(pf['arista'], ok, np.abs(pf['delta'])) if o and q < 1.5})
    rms = float(np.sqrt(np.mean(r_f[inl] ** 2))) if inl.any() else 99.
    try:
        cov = np.linalg.inv(ultimo) * max(0.3, rms) ** 2
        sxy = float(np.sqrt(max(cov[0, 0], cov[1, 1])))
        syaw = float(np.sqrt(max(cov[2, 2], 0))) if npar > 2 else 0.     # yaw en grados
    except np.linalg.LinAlgError:
        sxy, syaw = 99., 99.
    return th, dict(cobertura=cob, aristas=aristas, rms_px=rms, ancho_borde_px=float(np.median(pf['ancho'][ok])) if ok.any() else 99.,
                    sigma_xy_mm=sxy, sigma_yaw_deg=syaw, iteraciones=it)


def refinar_aristas(gris, calib, dims, x, y, yaw, oscuro, ventana=6., iteraciones=7, libre_lado=True):
    """Refina (x, y, yaw) de una caja de planta dims[0]×dims[1] y alto dims[2] contra los bordes subpíxel de `gris`
    (float32 ya suavizado). `oscuro`: objeto más oscuro que el fondo. En paralelo ajusta el lado (diagnóstico de plausibilidad
    frente al catálogo). Devuelve Refinado o None si no hay bordes."""
    l0, a0, h = dims
    n = 5 if libre_lado == 'ambos' else (4 if libre_lado else 3)

    def esq(p):
        if n == 5:
            return esquinas_caja(calib, p[:2], p[2], (l0 + p[3], a0 + p[4], h))
        d = p[3] if n == 4 else 0.
        return esquinas_caja(calib, p[:2], p[2], (l0 + d, a0 + d, h))
    r = _ajustar(gris, esq, [x, y, yaw, 0., 0.][:n], [0.25, 0.25, 0.25, 0.5, 0.5][:n], oscuro, ventana, iteraciones)
    if r is None:
        return None
    th, d = r
    dl = th[3] if n >= 4 else 0.
    da = th[4] if n == 5 else dl
    return Refinado(float(th[0]), float(th[1]), float(th[2]), float(l0 + dl), d['cobertura'], d['aristas'],
                    d['rms_px'], d['ancho_borde_px'], d['sigma_xy_mm'], d['sigma_yaw_deg'], d['iteraciones'], float(a0 + da))


def refinar_planta(gris, calib, poly_mm, alto, oscuro, ventana=6.):
    """Mueve (dx, dy) la planta medida, sin girarla, para que su prisma encaje con los bordes del gris (su contorno tiene
    chaflanes en las esquinas y girarla empeoraba el yaw). Devuelve (dx, dy, 0, diagnóstico) o None."""
    poly = np.asarray(poly_mm, float)
    n = len(poly)
    z0 = calib.z_cinta_mm

    def esq(p):
        q = poly + p[:2]
        return np.asarray(calib.base_a_pixel(np.vstack([np.c_[q, np.full(n, z0)], np.c_[q, np.full(n, z0 + alto)]])), float)
    r = _ajustar(gris, esq, [0., 0.], [0.25, 0.25], oscuro, ventana, lon_min=4.)
    if r is None:
        return None
    th, d = r
    return float(th[0]), float(th[1]), 0., d


def verificar_bordes(gris, calib, poly_mm, alto, oscuro, ventana=5.):
    """Sin ajustar nada: ¿hay bordes del gris donde la planta medida predice la silueta? -> (cobertura, rms px, ancho de borde px)
    o None. Es la comprobación independiente de una planta «propia» (sin catálogo)."""
    z0 = calib.z_cinta_mm
    n = len(poly_mm)
    V = np.asarray(calib.base_a_pixel(np.vstack([np.c_[poly_mm, np.full(n, z0)], np.c_[poly_mm, np.full(n, z0 + alto)]])), float)
    pf = _perfiles(gris, V, oscuro, ventana, paso_px=3., lon_min=4.)
    if pf is None or pf['ok'].sum() < 8:
        return None
    ok = pf['ok']
    d = pf['delta'][ok]
    inl = np.abs(d) < 1.5
    return float(ok.mean() * (inl.mean() if len(inl) else 0.)), float(np.sqrt(np.mean(d[inl] ** 2))) if inl.any() else 99., \
        float(np.median(pf['ancho'][ok]))


# --- Comprobaciones de cuadro ----------------------------------------------------------

class ComprobadorCuadro:
    """Iluminación frente al fondo, cuadro repetido, un solo objeto (comprobaciones globales, baratas)."""

    def __init__(self, params, fondo_bgr=None, cfg=None):
        self.cfg, self.params = cfg or ConfigRobusta(), params
        self.fondo = None
        self.previo = None
        self.ref = None
        if fondo_bgr is not None and fondo_bgr.ndim == 3:
            self.fondo = fondo_bgr
            g = self._pequena(fondo_bgr)
            self.mascara = self._mascara(g.shape[:2], fondo_bgr.shape[1] / g.shape[1]) if params.poligono_px is not None else None
            self.ref = self._estadisticas(g)

    def _pequena(self, bgr):
        return cv2.resize(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)

    def _mascara(self, forma, k):
        m = np.full(forma, 255, np.uint8)
        pol = np.rint(np.array(self.params.poligono_px) / k).astype(np.int32)
        cv2.fillPoly(m, [pol], 0)
        r = int(round((self.params.margen_px + 40) / k))
        return cv2.erode(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))) > 0

    def _estadisticas(self, g):
        v = g[self.mascara] if self.mascara is not None and self.mascara.any() else g.ravel()
        return dict(med=float(np.median(v)), sat=float((v >= 250).mean()), osc=float((v <= 5).mean()))

    def iluminacion(self, bgr):
        c = self.cfg
        if self.ref is None:
            return ['sin fondo de referencia: no se puede comprobar la iluminación']
        g = self._pequena(bgr)
        if g.shape != self.mascara.shape:
            return ['imagen de otro tamaño que el fondo: iluminación no comprobable']
        e = self._estadisticas(g)
        m = []
        ratio = e['med'] / max(self.ref['med'], 1.)
        if not c.ilum_ratio[0] <= ratio <= c.ilum_ratio[1]:
            m.append(f'iluminación distinta de la del fondo (brillo ×{ratio:.2f})')
        if e['sat'] - self.ref['sat'] > c.saturado_max:
            m.append(f'imagen quemada ({100 * e["sat"]:.1f} % de píxeles saturados)')
        if e['osc'] - self.ref['osc'] > c.oscuro_max:
            m.append(f'imagen demasiado oscura ({100 * e["osc"]:.1f} % de píxeles negros)')
        return m

    def repetido(self, bgr):
        """True si el cuadro es idéntico, píxel a píxel, al de la medida anterior (cámara congelada o cuadro repetido)."""
        igual = False
        if self.previo is not None and self.previo.shape == bgr.shape:
            igual = cv2.countNonZero(cv2.cvtColor(cv2.absdiff(self.previo, bgr), cv2.COLOR_BGR2GRAY)) == 0
        self.previo = bgr.copy()
        return igual

    def reiniciar(self):
        self.previo = None


def _afinar_tapa(crudo, cal, esq_mm, z):
    """Esquinas (4, 2) mm de la tapa negra ajustando cada lado al borde oscuro→claro del gris. → (esquinas, rms px) o None."""
    gris = cv2.GaussianBlur(cv2.cvtColor(crudo, cv2.COLOR_BGR2GRAY), (0, 0), 1.0).astype(np.float32)
    px = cal.base_a_pixel(np.c_[esq_mm, np.full(4, z)])[:, :2]
    cen, rectas, resid = px.mean(0), [], []
    t = np.arange(-5., 5.01, 0.25)
    for i in range(4):
        a, b = px[i], px[(i + 1) % 4]
        u = (b - a) / max(np.linalg.norm(b - a), 1e-6)
        n = np.array([u[1], -u[0]])
        n = n if n @ ((a + b) / 2. - cen) > 0 else -n
        P = []
        for s in np.linspace(0.12, 0.88, 25):
            q = a + (b - a) * s
            g = np.gradient(_bilineal(gris, q[0] + n[0] * t, q[1] + n[1] * t))
            # el PRIMER borde hacia fuera (la tapa), no el de una sombra más lejos
            fuertes = np.where(g > max(0.5 * g.max(), 2.))[0]
            if not len(fuertes):
                continue
            k = fuertes[0]
            while k + 1 < len(g) and g[k + 1] >= g[k]:
                k += 1
            P.append(q + n * t[k])
        if len(P) < 15:
            return None
        P = np.array(P, np.float32)
        vx, vy, x0, y0 = cv2.fitLine(P, cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        d = np.abs((P - [x0, y0]) @ np.array([-vy, vx]))
        if np.median(d) > 1.:
            return None
        rectas.append((np.array([x0, y0]), np.array([vx, vy])))
        resid.append(np.median(d) * 1.4826)
    E = []
    for i in range(4):
        (p, u), (q, w) = rectas[i - 1], rectas[i]
        M_ = np.array([u, -w]).T
        if abs(np.linalg.det(M_)) < 0.2:
            return None
        E.append(p + u * np.linalg.solve(M_, q - p)[0])
    return np.asarray(cal.pixel_a_base(np.array(E, float), z), float), float(np.max(resid))


TAPA_SALTO_GRIS = 35.     # escalón mínimo de gris para creer el borde de la tapa (contra la cinta); contra el costado negro no hay
TAPA_AJUSTE_MAX_MM = 2.5


def centrar_por_tapa(crudo, cal, dims, x, y, yaw_deg, z_tapa):
    """16/12 (usuario: «cuidado con la perspectiva, solo la cara que mira a la cámara»): corrige (x, y) SOLO con los bordes de la cara de
    arriba, a su altura. La caja mide siempre lo mismo: cada borde con contraste dice dónde está el centro; los que dan al costado de la propia
    caja no se usan. → (x, y, mm corregidos) o None si no hay al menos un borde nítido por eje."""
    gris = cv2.GaussianBlur(cv2.cvtColor(crudo, cv2.COLOR_BGR2GRAY), (0, 0), 0.8).astype(np.float32)
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    ejes = (np.array([c, s]), np.array([-s, c]))
    medios = (dims[0] / 2., dims[1] / 2.)
    mov = np.zeros(2)
    for k in (0, 1):
        corr = []
        for sg in (-1., 1.):
            d = np.arange(medios[k] - 6., medios[k] + 6.01, 0.5)
            t = np.linspace(-0.6, 0.6, 13) * medios[1 - k]
            P = np.array([[np.array([x, y]) + ejes[k] * sg * a + ejes[1 - k] * b for b in t] for a in d]).reshape(-1, 2)
            uv = np.asarray(cal.base_a_pixel(np.c_[P, np.full(len(P), z_tapa)]), np.float32)[:, :2]
            g = cv2.remap(gris, uv[:, 0].reshape(len(d), -1), uv[:, 1].reshape(len(d), -1), cv2.INTER_LINEAR)
            v = np.median(g, axis=1)
            dentro, fuera = v[:4].mean(), v[-6:].max()
            if fuera - dentro < TAPA_SALTO_GRIS:
                continue
            m = (dentro + fuera) / 2.
            j = int(np.argmax(v > m))
            if j == 0:
                continue
            corr.append(sg * (d[j - 1] + (m - v[j - 1]) / (v[j] - v[j - 1]) * 0.5 - medios[k]))
        if not corr:
            return None
        mov[k] = float(np.mean(corr))
    total = float(np.linalg.norm(mov))
    if total > TAPA_AJUSTE_MAX_MM:
        return None
    n = np.array([x, y]) + ejes[0] * mov[0] + ejes[1] * mov[1]
    return float(n[0]), float(n[1]), total


# --- Medida de un cuadro ----------------------------------------------------------------

@dataclass
class MedidaRobusta:
    pose: object = None            # PoseCaja refinada (o medida propia); None si no hay
    pose0: object = None           # estimar_pose (silueta, pasos de 1°)
    planta: object = None
    motivos: list = field(default_factory=list)
    datos: dict = field(default_factory=dict)
    ms: float = 0.
    origen: str = ''               # 'catalogo' | 'propia'

    @property
    def valida(self):
        return self.pose is not None and not self.motivos


def _dif_yaw(a, b, mod):
    return (a - b + mod / 2) % mod - mod / 2


class MedidorPose:
    """Medida robusta de UN cuadro: planta + aristas + plausibilidad. Sin estado salvo el cuadro previo (repetido)."""

    def __init__(self, calib, cajas, params, fondo_bgr=None, cfg=None):
        self.calib, self.cajas, self.params = calib, list(cajas), params
        self.cfg = cfg or ConfigRobusta()
        self.cuadro = ComprobadorCuadro(params, fondo_bgr, self.cfg)

    def reiniciar(self):
        self.cuadro.reiniciar()

    def medir(self, crudo, res, lut=None):
        """`res`: ResultadoCW negro/blanco con contorno. Devuelve MedidaRobusta (motivos vacíos = válida)."""
        t0 = time.perf_counter()
        c, cal = self.cfg, self.calib
        m = MedidaRobusta()
        mot = m.motivos
        if res is None or res.clase not in ('negro', 'blanco') or res.contorno is None:
            mot.append('no hay caja negra o blanca')
            return m
        if list(crudo.shape[1::-1]) != cal.resolucion_px:
            mot.append(f'la imagen {crudo.shape[1]}x{crudo.shape[0]} no coincide con la calibración {cal.resolucion_px}')
            return m
        if self.cuadro.repetido(crudo):
            mot.append('cuadro repetido o cámara congelada')
        mot += self.cuadro.iluminacion(crudo)
        alto = self.cajas[0].alto
        # la tapa primero: «marco» tomaba el costado claro de una caja de tapa negra por un marco blanco (58 x 54 mm en vez de 50)
        if res.clase == 'negro' and (self._por_cuadrado(m, crudo, res) or self._por_tapa(m, crudo, res)):
            self._dentro(m, crudo)
            if res.primer_plano_px and res.area_px and res.primer_plano_px > c.primer_plano_max * res.area_px:
                mot.append(f'hay algo más que la caja (primer plano {res.primer_plano_px} px frente a {res.area_px} px de la caja)')
            m.ms = (time.perf_counter() - t0) * 1e3
            return m
        if self._por_marco(m, crudo, res, alto):
            if m.pose is not None:      # 15/12: marco sin dos caras paralelas → sin pose (con motivo); antes la vista CW se caía
                self._dentro(m, crudo)
            m.ms = (time.perf_counter() - t0) * 1e3
            return m
        # --- planta medida (segunda medida; también la pose «propia» si no coincide con el catálogo)
        cen_px = np.asarray(res.centro, float)
        c0 = cal.pixel_a_base(cen_px, cal.z_cinta_mm + alto / 2)
        planta = medir_planta(cal, res.contorno, alto, c, math.degrees(math.atan2(c0[1], c0[0])))
        m.planta = planta
        if planta is None:
            mot.append('la silueta no se puede retroproyectar a una planta')
            m.ms = (time.perf_counter() - t0) * 1e3
            return m
        if planta.iou < c.iou_planta_min:
            mot.append(f'forma no convexa: sin agarre (la planta no explica la silueta, IoU {planta.iou:.2f} < {c.iou_planta_min:g})')
        # --- ¿coincide con alguna caja del catálogo?
        cat = None
        for cj in self.cajas:
            l, a, _ = cj.dims
            d1 = max(abs(planta.largo_mm - max(l, a)), abs(planta.ancho_mm - min(l, a)))
            d2 = max(abs(planta.largo_mm - min(l, a)), abs(planta.ancho_mm - max(l, a)))
            if planta.forma in ('cuadrada', 'rectangular') and min(d1, d2) <= c.tol_catalogo_mm and (cat is None or min(d1, d2) < cat[1]):
                cat = (cj, min(d1, d2))
        m.datos['planta'] = dict(forma=planta.forma, largo=round(planta.largo_mm, 1), ancho=round(planta.ancho_mm, 1),
                                 yaw=round(planta.yaw_deg, 1), iou=round(planta.iou, 3))
        rescate = self._por_bordes(crudo, res, planta) if cat is None and res.clase == 'negro' and planta.iou >= c.iou_planta_min else None
        if rescate is not None:
            m.pose, m.pose0, m.origen = rescate.pose, rescate.pose0, 'catalogo'
            m.datos.update(rescate.datos)
        elif cat is None:
            m.origen = 'propia'
            m.datos['origen'] = 'propia'
            if res.clase not in c.propia_colores:
                mot.append(f'caja {res.clase} que no coincide con el catálogo: la medida propia solo se admite en {"/".join(c.propia_colores)}')
            elif planta.cierres:
                m.pose = pose_desde_planta(cal, planta)       # si la pinza no cierra, la pose existe pero planta.entra = False
                self._verificar_propia(m, crudo, res, planta, alto)
            else:
                mot.append(planta.motivo or 'sin dirección de cierre medible')
        else:
            self._catalogo(m, crudo, res, cat[0], planta)
        if m.pose is not None and m.pose.nombre != 'medida_propia' and res.clase == 'negro':
            t = centrar_por_tapa(crudo, cal, m.pose.dims_mm, *m.pose.centro_base_mm[:2], m.pose.yaw_deg, m.pose.z_tapa_mm)
            if t is not None:
                m.pose = replace(m.pose, centro_base_mm=(t[0], t[1], m.pose.centro_base_mm[2]))
                m.datos['tapa_mm'] = round(t[2], 2)
            if m.pose.modulo_yaw == 90:
                from . import cuadrado_tapa
                r = cuadrado_tapa.afinar(crudo, cal, (m.pose.dims_mm[0] + m.pose.dims_mm[1]) / 2., *m.pose.centro_base_mm[:2], m.pose.yaw_deg, m.pose.z_tapa_mm)
                if r is not None:
                    m.pose = replace(m.pose, centro_base_mm=(r['x'], r['y'], m.pose.centro_base_mm[2]), yaw_deg=float(_envolver(r['yaw'], 90)))
                    m.datos['cuadrado'] = r
        if m.pose is not None:
            self._dentro(m, crudo)
        if res.primer_plano_px and res.area_px and res.primer_plano_px > c.primer_plano_max * res.area_px:
            mot.append(f'hay algo más que la caja (primer plano {res.primer_plano_px} px frente a {res.area_px} px de la caja)')
        m.ms = (time.perf_counter() - t0) * 1e3
        return m

    def _por_cuadrado(self, m, crudo, res):
        """16/12 03:35: la caja es siempre de 50 x 50: se encaja ese cuadrado en los bordes de la tapa (cuadrado_tapa). True si vale."""
        from . import cuadrado_tapa
        cal = self.calib
        for cj in self.cajas:
            if not _modulo90(cj) == 90:
                continue
            z, L = cal.z_cinta_mm + cj.alto, (cj.dims[0] + cj.dims[1]) / 2.
            lleno = np.zeros(crudo.shape[:2], np.uint8)
            cv2.fillPoly(lleno, [np.asarray(res.contorno, np.int32).reshape(-1, 1, 2)], 1)
            lleno = cv2.morphologyEx(lleno, cv2.MORPH_OPEN, np.ones((25, 25), np.uint8))          # sin marcas ni sombras pegadas
            cs = cv2.findContours(lleno, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
            if not cs:
                return False
            P = np.asarray(cal.pixel_a_base(max(cs, key=cv2.contourArea).reshape(-1, 2).astype(float), z), np.float32)
            (x, y), _, g = cv2.minAreaRect(P)
            # 17/12 (mesa): con la cámara más baja la silueta suma dos costados negros y su centro queda ~12 mm lejos de la tapa: fuera de la
            # ventana de búsqueda. La base, vista en el plano de la tapa, es la tapa encogida hacia la cámara (factor k): el centro de la
            # silueta queda a medio camino entre las dos, así que la tapa está en (2·silueta − C·(1 − k)) / (1 + k)
            C = np.asarray(cal.camara_mm, float)
            k = (C[2] - z) / (C[2] - cal.z_cinta_mm)
            xt, yt = (2. * np.array([x, y]) - C[:2] * (1. - k)) / (1. + k)
            r = None
            for x0, y0 in ((xt, yt), (x, y)):
                r = cuadrado_tapa.ajustar(crudo, cal, L, x0, y0, g, z)
                if r is not None:
                    break
            if r is None:
                continue
            m.origen = 'cuadrado'
            m.datos.update(origen='cuadrado', caja=cj.nombre, cuadrado=r)
            m.pose = PoseCaja(cj.nombre, cj.dims, (r['x'], r['y'], z - cj.alto / 2), z, float(_envolver(r['yaw'], 90)), 90, 1., False, 'cuadrado')
            return True
        return False

    def _por_tapa(self, m, crudo, res):
        """15/12: cajas con la TAPA negra y los costados claros: lo negro es solo la tapa, no la silueta entera. El contorno llevado al plano
        de la tapa tiene que ser un rectángulo lleno con las medidas del catálogo (una caja toda negra suma sus costados y no calza; un
        cubo más bajo sale más chico). Los bordes se afinan con el gradiente del gris (subpíxel). True si vale."""
        c, cal = self.cfg, self.calib
        # pestañas finas pegadas a la tapa (la sombra entre la caja y el pistón agrandaba el rectángulo 5 mm): fuera
        lleno = np.zeros(crudo.shape[:2], np.uint8)
        cv2.fillPoly(lleno, [np.asarray(res.contorno, np.int32).reshape(-1, 1, 2)], 1)
        lleno = cv2.morphologyEx(lleno, cv2.MORPH_OPEN, np.ones((25, 25), np.uint8))
        cs = cv2.findContours(lleno, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
        if not cs:
            return False
        cnt = max(cs, key=cv2.contourArea).reshape(-1, 2).astype(np.float32)
        hull = cv2.convexHull(cnt).reshape(-1, 2)
        if len(hull) < 4 or cv2.contourArea(cnt.reshape(-1, 1, 2)) < 0.94 * cv2.contourArea(hull.reshape(-1, 1, 2)):
            return False
        for cj in self.cajas:
            z = cal.z_cinta_mm + cj.alto
            rect = cv2.minAreaRect(np.asarray(cal.pixel_a_base(hull.astype(float), z), np.float32))
            esq = cv2.boxPoints(rect).astype(float)
            if _area(np.asarray(cal.pixel_a_base(hull.astype(float), z), float)) < 0.93 * rect[1][0] * rect[1][1]:
                continue
            fino = _afinar_tapa(crudo, cal, esq, z)
            if fino is None:
                continue
            esq, rms = fino
            lados = [float(np.linalg.norm(esq[(i + 1) % 4] - esq[i])) for i in range(4)]
            l, a = (lados[0] + lados[2]) / 2., (lados[1] + lados[3]) / 2.
            d = min(max(abs(l - cj.dims[0]), abs(a - cj.dims[1])), max(abs(l - cj.dims[1]), abs(a - cj.dims[0])))
            if d > c.tapa_tol_mm or max(abs(lados[0] - lados[2]), abs(lados[1] - lados[3])) > 2. or rms > c.rms_borde_max_px:
                continue
            e = esq[1] - esq[0] if (l >= a) == (cj.dims[0] >= cj.dims[1]) else esq[2] - esq[1]
            mod = _modulo90(cj)
            cen = esq.mean(0)
            m.origen = 'tapa'
            m.datos.update(origen='tapa', caja=cj.nombre, tapa=dict(largo=round(l, 1), ancho=round(a, 1), rms_px=round(rms, 2)))
            m.pose = PoseCaja(cj.nombre, cj.dims, (float(cen[0]), float(cen[1]), z - cj.alto / 2), z,
                              float(_envolver(math.degrees(math.atan2(e[1], e[0])), mod)), mod, 1., False, 'tapa')
            return True
        return False

    def _por_marco(self, m, crudo, res, alto):
        """Cajas con marco en la tapa (15/12): dos contornos subpíxel en el plano de la tapa. True si la medida es válida; si no
        hay marco nítido se sigue con la silueta, que tiene sus propios filtros."""
        cal = self.calib
        z_tapa = cal.z_cinta_mm + alto
        zona = np.zeros(crudo.shape[:2], np.uint8)
        cv2.fillConvexPoly(zona, cv2.convexHull(np.asarray(res.contorno, np.int32).reshape(-1, 1, 2)), 255)
        zona = cv2.dilate(zona, np.ones((17, 17), np.uint8))
        t = tapa_marco.medir_tapa(crudo, zona, cal, z_tapa, res.clase, self.cfg.marco)
        m.datos['marco'] = dict(valida=t.valida, motivos=list(t.motivos), dif_mm=round(t.dif_mm, 2), dif_deg=round(t.dif_deg, 2),
                                ancho=round(t.marco_mm, 1), residuo_px=round(t.residuo_px, 2))
        if not t.valida:
            return False
        c = t.centro_mm
        planta = analizar_planta(t.exterior_mm, alto, cfg=self.cfg, radial_deg=math.degrees(math.atan2(c[1], c[0])),
                                 mm_px=mm_por_px(cal, t.exterior_px.mean(0)), iou=1.)
        planta.centro_mm = (float(c[0]), float(c[1]))
        if planta.cierres:
            incert, caja = self.cfg.incert_marco_mm, self._del_catalogo(planta)
            planta.incert_mm = incert
            planta.entra, planta.motivo = cabe_en_pinza(planta.ancho_mm, 0. if caja else incert)
            if caja:
                m.datos['caja'] = caja.nombre
            if len(t.exterior_px) == 4:          # yaw de los dos contornos, módulo 90 → el equivalente al eje largo
                planta.yaw_deg = float(_envolver(planta.yaw_deg + _dif_yaw(t.yaw_deg, planta.yaw_deg, 90), planta.modulo_yaw))
            m.pose = pose_desde_planta(cal, planta, caja.nombre if caja else 'medida_propia')
        else:
            m.motivos.append(planta.motivo or 'sin dirección de cierre medible')
        m.planta, m.origen = planta, 'marco'
        m.datos['origen'] = 'marco'
        return True

    def _del_catalogo(self, planta):
        for cj in self.cajas:
            d = np.abs(np.sort([planta.largo_mm, planta.ancho_mm]) - np.sort(cj.dims[:2])).max()
            if planta.forma in ('cuadrada', 'rectangular') and d <= self.cfg.tol_catalogo_mm:
                return cj
        return None

    def _catalogo(self, m, crudo, res, caja, planta):
        c, cal, mot = self.cfg, self.calib, m.motivos
        m.origen = 'catalogo'
        m.datos['origen'] = 'catalogo'
        m.datos['caja'] = caja.nombre
        gris = cv2.GaussianBlur(cv2.cvtColor(crudo, cv2.COLOR_BGR2GRAY), (0, 0), 1.0).astype(np.float32)
        oscuro = res.clase == 'negro'
        mod = _modulo90(caja)
        # semilla 1: la planta retroproyectada (yaw continuo, ~0,5°); si los bordes no encajan, semilla 2: estimar_pose
        # (IoU de silueta en pasos de 1°). Gana la de menor error de borde.
        mejor = refinar_aristas(gris, cal, caja.dims, planta.centro_mm[0], planta.centro_mm[1], planta.yaw_deg, oscuro)
        if mejor is None or mejor.rms_px > 1.0 or mejor.cobertura < c.cobertura_min:
            try:
                p0 = estimar_pose(res, cal, [caja])
                m.pose0 = p0
                r2 = refinar_aristas(gris, cal, caja.dims, p0.centro_base_mm[0], p0.centro_base_mm[1], p0.yaw_deg, oscuro)
                if r2 is not None and (mejor is None or r2.rms_px < mejor.rms_px):
                    mejor = r2
            except ValueError as exc:
                mot.append(f'pose: {exc}')
        if mejor is None:
            mot.append('sin bordes medibles alrededor de la caja')
            return
        r = mejor
        yaw = float(_envolver(r.yaw, mod))
        iou = _iou_caja(cal, res.contorno, caja, r.x, r.y, yaw)
        m.pose = PoseCaja(caja.nombre, caja.dims, (r.x, r.y, cal.z_cinta_mm + caja.alto / 2), cal.z_cinta_mm + caja.alto, yaw, mod,
                          iou, False, 'aristas')
        m.datos['aristas'] = dict(cobertura=round(r.cobertura, 2), aristas=r.aristas, rms_px=round(r.rms_px, 2),
                                  borde_px=round(r.ancho_borde_px, 1), lado=round(r.lado_mm, 1), sxy=round(r.sigma_xy_mm, 2),
                                  syaw=round(r.sigma_yaw_deg, 2))
        if r.cobertura < c.cobertura_min or r.aristas < c.aristas_min:
            mot.append(f'bordes insuficientes ({100 * r.cobertura:.0f} % de cobertura, {r.aristas} aristas)')
        if r.rms_px > c.rms_borde_max_px:
            mot.append(f'los bordes no encajan con la caja (error {r.rms_px:.1f} px)')
        if r.ancho_borde_px > c.borde_ancho_max_px:
            mot.append(f'imagen borrosa (borde de {r.ancho_borde_px:.1f} px)')
        if r.sigma_xy_mm > c.sigma_xy_max_mm or r.sigma_yaw_deg > c.sigma_yaw_max_deg:
            mot.append('ajuste de bordes poco determinado')
        if abs(r.lado_mm - caja.dims[0]) > c.lado_tol_mm:
            mot.append(f'lado medido {r.lado_mm:.1f} mm frente a {caja.dims[0]:g} mm del catálogo')
        if iou < c.iou_min:
            mot.append(f'IoU baja ({iou:.2f} < {c.iou_min:g})')
        # segunda medida: planta retroproyectada
        dxy = math.hypot(planta.centro_mm[0] - r.x, planta.centro_mm[1] - r.y)
        dyaw = abs(_dif_yaw(planta.yaw_deg, yaw, mod)) if planta.modulo_yaw == mod else 0.
        m.datos['dif_ab'] = dict(xy=round(dxy, 2), yaw=round(dyaw, 2))
        if self._bordes_mandan(r, caja, iou, dxy, dyaw):
            return
        if dxy > c.dif_xy_mm or dyaw > c.dif_yaw_deg:
            mot.append(f'las dos medidas no concuerdan ({dxy:.1f} mm, {dyaw:.1f}°)')
        if abs(planta.largo_mm - caja.dims[0]) > c.lado_tol_mm or abs(planta.ancho_mm - caja.dims[1]) > c.lado_tol_mm:
            if abs(planta.largo_mm - caja.dims[1]) > c.lado_tol_mm or abs(planta.ancho_mm - caja.dims[0]) > c.lado_tol_mm:
                mot.append('la planta medida no coincide con el catálogo')

    def _bordes_mandan(self, r, caja, iou, dxy, dyaw):
        c = self.cfg
        return (r.rms_px <= c.borde_rms_px and r.cobertura >= c.borde_cobertura and r.aristas >= c.aristas_min and iou >= c.iou_min
                and abs(r.lado_mm - caja.dims[0]) <= c.borde_lado_mm and dxy <= c.borde_dif_xy_mm and dyaw <= c.borde_dif_yaw_deg)

    def _por_bordes(self, crudo, res, planta):
        """La planta no coincide con el catálogo: ¿encajan aun así los bordes con una caja del catálogo? → MedidaRobusta o None."""
        for cj in self.cajas:
            m = MedidaRobusta(planta=planta)
            self._catalogo(m, crudo, res, cj, planta)
            if m.pose is not None and not m.motivos:
                return m
        return None

    def _verificar_propia(self, m, crudo, res, planta, alto):
        """La planta medida sin catálogo no tiene segunda medida de silueta: se exige que el gris tenga bordes donde ella los
        predice, se corrige su posición con esos bordes (la silueta de color puede incluir o perder una cara lateral) y se
        exigen medidas razonables."""
        c, mot = self.cfg, m.motivos
        if min(planta.largo_mm, planta.ancho_mm) < c.planta_min_mm or max(planta.largo_mm, planta.ancho_mm) > c.planta_max_mm:
            mot.append(f'medidas fuera de lo razonable ({planta.largo_mm:.0f} x {planta.ancho_mm:.0f} mm)')
        gris = cv2.GaussianBlur(cv2.cvtColor(crudo, cv2.COLOR_BGR2GRAY), (0, 0), 1.0).astype(np.float32)
        p = m.pose
        if planta.forma in ('cuadrada', 'rectangular'):
            # rectángulo ideal de las medidas (sin los chaflanes del polígono retroproyectado): x, y y yaw con los bordes
            rf = refinar_aristas(gris, self.calib, p.dims_mm, p.centro_base_mm[0], p.centro_base_mm[1], p.yaw_deg, res.clase == 'negro',
                                 libre_lado='ambos')
            r = None if rf is None else (rf.x - p.centro_base_mm[0], rf.y - p.centro_base_mm[1], float(_dif_yaw(rf.yaw, p.yaw_deg, p.modulo_yaw)),
                                         dict(cobertura=rf.cobertura, rms_px=rf.rms_px, aristas=rf.aristas, ancho_borde_px=rf.ancho_borde_px,
                                              medidas=(rf.lado_mm, rf.ancho_mm)))
        else:
            r = refinar_planta(gris, self.calib, planta.poligono_mm, alto, res.clase == 'negro')
        if r is None:
            mot.append('sin bordes medibles alrededor de la planta medida')
            return
        dx, dy, dyaw, d = r
        m.datos['verificacion'] = dict(cobertura=round(d['cobertura'], 2), rms_px=round(d['rms_px'], 2), borde_px=round(d['ancho_borde_px'], 1),
                                       dx=round(dx, 2), dy=round(dy, 2), dyaw=round(dyaw, 2))
        if d['cobertura'] < c.cobertura_min or d['rms_px'] > c.rms_borde_max_px or d['aristas'] < c.aristas_min:
            mot.append(f'los bordes no confirman la planta medida (apoyo {100 * d["cobertura"]:.0f} %, error {d["rms_px"]:.1f} px)')
        if math.hypot(dx, dy) > c.corr_planta_max_mm or abs(dyaw) > c.corr_planta_max_deg:
            mot.append(f'los bordes no coinciden con la planta medida (corrección {math.hypot(dx, dy):.1f} mm, {dyaw:.1f}°)')
        if d['ancho_borde_px'] > c.borde_ancho_max_px:
            mot.append(f'imagen borrosa (borde de {d["ancho_borde_px"]:.1f} px)')
        dims = p.dims_mm
        if 'medidas' in d:           # largo y ancho de cierre medidos con los bordes (rectángulo ideal); la pinza se decide con ellos
            if max(abs(d['medidas'][0] - dims[0]), abs(d['medidas'][1] - dims[1])) > c.corr_planta_max_mm:
                mot.append('los bordes no coinciden con las medidas de la planta')
            dims = (d['medidas'][0], d['medidas'][1], dims[2])
            planta.largo_mm, planta.ancho_mm = dims[0], dims[1]
            planta.entra, planta.motivo = cabe_en_pinza(planta.ancho_mm, planta.incert_mm)
        m.pose = replace(p, dims_mm=dims, centro_base_mm=(p.centro_base_mm[0] + dx, p.centro_base_mm[1] + dy, p.centro_base_mm[2]),
                         yaw_deg=float(_envolver(p.yaw_deg + dyaw, p.modulo_yaw)))

    def _dentro(self, m, crudo):
        c, cal, mot = self.cfg, self.calib, m.motivos
        p = m.pose
        P = esquinas_caja(cal, p.centro_base_mm[:2], p.yaw_deg, p.dims_mm)
        H, W = crudo.shape[:2]
        k = c.margen_imagen_px
        if P[:, 0].min() < k or P[:, 1].min() < k or P[:, 0].max() > W - 1 - k or P[:, 1].max() > H - 1 - k:
            mot.append('la caja no está entera dentro de la imagen')
        pol = np.array(self.params.poligono_px, np.float32)
        base = P[:4]
        centro_ok = cv2.pointPolygonTest(pol, (float(np.mean(P[:, 0])), float(np.mean(P[:, 1]))), False) >= 0
        fuera = min(cv2.pointPolygonTest(pol, (float(q[0]), float(q[1])), True) for q in P)
        if not centro_ok or fuera < -(self.params.margen_px - 3):
            mot.append('la caja no está entera dentro de la zona CW')


def _modulo90(caja):
    return 90 if abs(caja.largo - caja.ancho) <= 0.05 * max(caja.largo, caja.ancho) else 180


def _iou_caja(calib, contorno, caja, x, y, yaw):
    aj = _Ajuste(calib, contorno)
    pre = aj.preparar(caja, 'completa')
    return float(aj.iou(aj.casco(pre, np.array([x, y]), yaw)))


# --- Consenso temporal -----------------------------------------------------------------

@dataclass
class EstadoConsenso:
    confirmada: bool = False
    pose: object = None            # mediana si está confirmada; si no, la última medida válida (solo informativa)
    n: int = 0
    n_necesarias: int = 10
    motivos: list = field(default_factory=list)
    disp: dict = field(default_factory=dict)


def _mediana_yaw(yaws, mod):
    fase = np.radians(np.asarray(yaws, float)) * 360 / mod
    ref = math.atan2(np.sin(fase).sum(), np.cos(fase).sum())
    dif = np.angle(np.exp(1j * (fase - ref)))
    med = ref + float(np.median(dif))
    return float(_envolver(math.degrees(med) * mod / 360, mod)), np.degrees(np.angle(np.exp(1j * (fase - med)))) * mod / 360


class ConsensoPose:
    """CONFIRMADA solo con N medidas válidas seguidas de la misma pasada, con dispersión pequeña y sin saltos."""

    def __init__(self, cfg=None):
        self.cfg = cfg or ConfigRobusta()
        self.reiniciar()

    def reiniciar(self, motivo=''):
        self.v, self.id, self.clave, self.motivo, self.saltados = [], None, None, motivo, 0

    def actualizar(self, medida, id_pasada=None, clave=None):
        """`medida`: MedidaRobusta (None = cuadro sin medida). `clave`: cualquier cosa comparable (p. ej. fecha de la
        calibración): si cambia, se reinicia."""
        c = self.cfg
        est = EstadoConsenso(n_necesarias=c.n_consenso)
        if id_pasada != self.id or clave != self.clave:
            self.reiniciar('otra pasada o calibración cambiada' if self.id is not None else '')
            self.id, self.clave = id_pasada, clave
        if medida is None or not medida.valida:
            razon = 'sin medida' if medida is None else '; '.join(medida.motivos) or 'medida no válida'
            self.reiniciar('reinicio: ' + razon)
            self.id, self.clave = id_pasada, clave
            est.motivos = [f'consenso: 0/{c.n_consenso} medidas válidas seguidas ({razon})'] if medida is not None else \
                [f'consenso: 0/{c.n_consenso} medidas válidas seguidas']
            if medida is not None and medida.pose is not None:
                est.pose = medida.pose
            return est
        p = medida.pose
        if self.v and p.nombre == 'medida_propia' and self.v[-1].nombre != 'medida_propia' and self.saltados < c.ajenas_max:
            # 15/12: venía midiendo la caja del catálogo y UN cuadro sale por el método de respaldo (5 mm más allá): no cuenta, pero tampoco
            # borra lo medido. Más de ajenas_max seguidos sí reinician.
            self.saltados += 1
            est.n, est.pose = len(self.v), self.v[-1]
            est.motivos = [f'consenso: {est.n}/{c.n_consenso} (cuadro con otra medida, no cuenta)']
            return est
        self.saltados = 0
        if self.v:
            ult = self.v[-1]
            dxy = math.hypot(p.centro_base_mm[0] - ult.centro_base_mm[0], p.centro_base_mm[1] - ult.centro_base_mm[1])
            dyaw = abs(_dif_yaw(p.yaw_deg, ult.yaw_deg, p.modulo_yaw)) if ult.modulo_yaw == p.modulo_yaw else 99.
            if dxy > c.salto_xy_mm or dyaw > c.salto_yaw_deg or ult.modulo_yaw != p.modulo_yaw:
                self.reiniciar(f'salto entre medidas ({dxy:.1f} mm, {dyaw:.1f}°): la caja se movió')
                self.id, self.clave = id_pasada, clave
        self.v = (self.v + [p])[-c.n_consenso:]
        est.n = len(self.v)
        est.pose = p
        if est.n < c.n_consenso:
            est.motivos = [f'consenso: {est.n}/{c.n_consenso} medidas válidas seguidas']
            return est
        xs = np.array([q.centro_base_mm[0] for q in self.v])
        ys = np.array([q.centro_base_mm[1] for q in self.v])
        mod = p.modulo_yaw
        yaw_med, dev = _mediana_yaw([q.yaw_deg for q in self.v], mod)
        sig = lambda a: 1.4826 * float(np.median(np.abs(a - np.median(a))))
        d = dict(sx=sig(xs), sy=sig(ys), syaw=sig(dev), rx=float(np.ptp(xs)), ry=float(np.ptp(ys)), ryaw=float(np.ptp(dev)))
        est.disp = {k: round(v, 3) for k, v in d.items()}
        mal = []
        if max(d['sx'], d['sy']) > c.disp_xy_mm or max(d['rx'], d['ry']) > c.rango_xy_mm:
            mal.append(f'X/Y dispersas (σ {max(d["sx"], d["sy"]):.2f} mm, rango {max(d["rx"], d["ry"]):.1f} mm)')
        if d['syaw'] > c.disp_yaw_deg or d['ryaw'] > c.rango_yaw_deg:
            mal.append(f'yaw disperso (σ {d["syaw"]:.2f}°, rango {d["ryaw"]:.1f}°)')
        if mal:
            est.motivos = ['consenso: ' + '; '.join(mal)]
            return est
        z = float(np.median([q.centro_base_mm[2] for q in self.v]))
        est.pose = replace(p, centro_base_mm=(float(np.median(xs)), float(np.median(ys)), z), yaw_deg=yaw_med,
                           iou=float(np.median([q.iou for q in self.v])))
        est.confirmada = True
        return est


class PoseRobusta:
    """Medidor + consenso: lo que usa SesionCW y el evaluador."""

    def __init__(self, calib, cajas, params, fondo_bgr=None, cfg=None):
        self.cfg = cfg or ConfigRobusta()
        self.medidor = MedidorPose(calib, cajas, params, fondo_bgr, self.cfg)
        self.consenso = ConsensoPose(self.cfg)
        self.calib = calib

    def reiniciar(self):
        self.medidor.reiniciar()
        self.consenso.reiniciar()

    def paso(self, crudo, res, id_pasada=None, camara_movida=False):
        """Devuelve (MedidaRobusta, EstadoConsenso). Un cuadro de otra clase, parcial, con cámara movida o con medida
        dudosa reinicia el consenso."""
        clave = (self.calib.fecha, self.calib.estado)
        if camara_movida:
            self.consenso.reiniciar('cámara movida')
            m = MedidaRobusta(motivos=['cámara movida'])
        elif res is None or res.clase not in ('negro', 'blanco'):
            self.medidor.reiniciar()
            m = MedidaRobusta(motivos=['no hay caja negra o blanca'])
        else:
            m = self.medidor.medir(crudo, res)
        est = self.consenso.actualizar(m, id_pasada, clave)
        if not est.confirmada and m.motivos:
            est.motivos = list(m.motivos) + est.motivos
        return m, est
