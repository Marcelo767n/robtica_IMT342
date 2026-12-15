"""Tapa de la caja por su MARCO: medida de precisión, independiente de la silueta, de la base y de la altura de la cinta.

Las cajas de trabajo (15/12) llevan en el borde de la tapa una cinta de otro tono (marco blanco en la caja negra). La tapa es
entonces una región de un tono ENCERRADA por un anillo del contrario. Se miden dos contornos subpíxel:
  * interior: borde entre la tapa y el marco;
  * exterior: borde entre el marco y lo que haya fuera (cara lateral, cinta, cartón).
Cada lado se ajusta con una recta robusta y las esquinas salen de cortar rectas, así que un pliegue, un brillo o el bloque de la CW
no mueven una esquina. Solo interviene el plano Z de la TAPA, que es el que el robot tocó.

Regla: ante cualquier duda la medida no es válida y dice por qué. Las dos medidas comparten imagen y calibración: descubren fallos
de detección, no un error de calibración (eso lo ven los ArUco y la verificación en alto)."""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np


@dataclass
class ConfigMarco:
    contraste_min: float = 25.       # niveles entre tapa y marco
    cerrado_min: float = 0.90        # fracción del perímetro de la tapa con marco al lado
    area_min_px: float = 900.
    area_max_px: float = 12000.
    inliers_min: float = 0.60        # por lado: muestras con borde sobre la recta
    residuo_max_px: float = 0.60
    concordancia_mm: float = 1.5     # centro interior frente a centro exterior
    concordancia_deg: float = 1.5
    angulo_tol_deg: float = 3.0      # esquinas rectas en mm (rectangulares)
    marco_mm: tuple = (1.0, 12.0)    # ancho razonable del marco
    lados_max: int = 6               # más lados = se trata como redonda
    relleno_min: float = 0.93        # área / envolvente convexa: descarta formas cóncavas


@dataclass
class TapaMedida:
    valida: bool = False
    motivos: list = field(default_factory=list)
    interior_px: object = None       # (n, 2) esquinas subpíxel
    exterior_px: object = None
    interior_mm: object = None
    exterior_mm: object = None       # planta de la caja (la que cierra la pinza)
    centro_mm: object = None
    yaw_deg: float = 0.
    lados_mm: tuple = ()
    marco_mm: float = 0.
    dif_mm: float = 0.
    dif_deg: float = 0.
    contraste: float = 0.
    residuo_px: float = 0.


def _tono(bgr):
    return cv2.GaussianBlur(bgr, (0, 0), 0.8).max(2).astype(np.float32)


def _blancura(bgr):
    """Canal menor: alto solo en lo blanco o gris claro; la madera, el cartón y los colores quedan bajos aunque brillen."""
    return cv2.GaussianBlur(bgr, (0, 0), 0.8).min(2).astype(np.float32)


def _bilineal(g, X, Y):
    return cv2.remap(g, X.astype(np.float32), Y.astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def _normales(p):
    """Normales unitarias hacia fuera de un polígono convexo (n, 2)."""
    d = np.roll(p, -1, 0) - p
    L = np.hypot(d[:, 0], d[:, 1])[:, None]
    n = np.stack([d[:, 1], -d[:, 0]], 1) / np.maximum(L, 1e-9)
    c = p.mean(0)
    s = np.sign(np.sum(n * (p + d / 2 - c), 1))
    return n * np.where(s == 0, 1, s)[:, None]


def _marco_cerrado(g, cnt, oscuro, contraste_min, alcance=7.):
    """(fracción del contorno con un tono contrario justo fuera, contraste mediano)."""
    p = cnt.reshape(-1, 2).astype(float)
    p = p[:: max(1, len(p) // 80)]
    n = np.roll(p, -2, 0) - np.roll(p, 2, 0)
    n = np.stack([n[:, 1], -n[:, 0]], 1) / np.maximum(np.hypot(n[:, 0], n[:, 1]), 1e-9)[:, None]
    n *= np.where(np.sum(n * (p - p.mean(0)), 1) < 0, -1, 1)[:, None]
    t = np.arange(1., alcance, .5)
    fuera = _bilineal(g, p[:, :1] + n[:, :1] * t, p[:, 1:] + n[:, 1:] * t)
    dentro = _bilineal(g, p[:, :1] - n[:, :1] * 4, p[:, 1:] - n[:, 1:] * 4)[:, 0]
    salto = (fuera.max(1) - dentro) if oscuro else (dentro - fuera.min(1))
    return float((salto >= contraste_min).mean()), float(np.median(salto))


def candidatas(g, zona, cfg, oscuro):
    """Regiones de la zona (máscara uint8) encerradas por un anillo del tono contrario, la mejor primero."""
    v = g if oscuro else 255. - g
    x, y, w, h = cv2.boundingRect(zona)
    sub = v[y:y + h, x:x + w].astype(np.uint8)
    msk = zona[y:y + h, x:x + w] > 0
    if not msk.any():
        return []
    salida = []
    otsu = cv2.threshold(sub[msk].reshape(-1, 1), 0, 255, cv2.THRESH_OTSU)[0]
    for u in sorted({float(np.clip(otsu * k, 20, 235)) for k in (0.6, 0.8, 1.0, 1.2)}):
        m = ((sub < u) & msk).astype(np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for c in cnts:
            a = cv2.contourArea(c)
            if not cfg.area_min_px <= a <= cfg.area_max_px:
                continue
            hull = cv2.convexHull(c)
            relleno = a / max(cv2.contourArea(hull), 1.)
            if relleno < cfg.relleno_min:
                continue
            c = c + np.array([[x, y]])
            cerrado, contraste = _marco_cerrado(g, c, oscuro, cfg.contraste_min)
            if cerrado >= cfg.cerrado_min:
                salida.append((cerrado * relleno * min(1., contraste / 60.), c, contraste))
    return sorted(salida, key=lambda s: -s[0])


def _poligono(cnt, cfg):
    """Vértices aproximados del contorno, o None si no tiene lados rectos claros (redonda)."""
    h = cv2.convexHull(cnt)
    per = cv2.arcLength(h, True)
    for e in (0.03, 0.04, 0.05):
        p = cv2.approxPolyDP(h, e * per, True).reshape(-1, 2).astype(float)
        if 3 <= len(p) <= cfg.lados_max and cv2.contourArea(p.astype(np.float32)) > 0.88 * cv2.contourArea(h):
            return p
    return None


def _recta(g, a, b, n, signo, desde, hasta, primero=False):
    """Recta robusta del borde (cambio de tono con `signo` hacia fuera) cerca del lado a-b → (punto, dirección, inliers, rms)."""
    d = b - a
    L = float(np.hypot(*d))
    m = max(8, int(L * 1.5))
    s = np.linspace(0.12, 0.88, m)
    P = a + s[:, None] * d
    t = np.arange(desde, hasta + 1e-9, 0.25)
    pr = _bilineal(g, P[:, :1] + n[0] * t, P[:, 1:] + n[1] * t)
    der = np.gradient(pr, 0.25, axis=1) * signo
    if primero:                                   # primer borde fuerte hacia fuera, no el más fuerte (borde exterior del marco)
        fuerte = der >= np.maximum(0.5 * der.max(1, keepdims=True), 3.)
        j = np.argmax(fuerte, 1)
        for _ in range(8):                        # sube hasta el pico local
            k = np.minimum(j + 1, der.shape[1] - 1)
            j = np.where(der[np.arange(m), k] > der[np.arange(m), j], k, j)
    else:
        j = der.argmax(1)
    pico = der[np.arange(m), j]
    ok = (pico >= 3.) & (j > 0) & (j < len(t) - 1)
    if ok.sum() < 6:
        return None
    jj = np.clip(j, 1, len(t) - 2)
    y0, y1, y2 = (der[np.arange(m), jj + k] for k in (-1, 0, 1))
    den = y0 - 2 * y1 + y2
    off = np.where(np.abs(den) > 1e-6, 0.5 * (y0 - y2) / np.where(np.abs(den) > 1e-6, den, 1), 0.)
    u = t[jj] + np.clip(off, -1, 1) * 0.25
    x, z = (s * L)[ok], u[ok]
    # mediana de pendientes (Theil-Sen) y refinado con los que caen cerca
    i, k = np.triu_indices(len(x), 4)
    if not len(i):
        return None
    pend = float(np.median((z[k] - z[i]) / (x[k] - x[i])))
    cte = float(np.median(z - pend * x))
    for _ in range(3):
        r = z - (pend * x + cte)
        q = np.abs(r) < 1.0
        if q.sum() < 6:
            return None
        pend, cte = np.polyfit(x[q], z[q], 1)
    r = z - (pend * x + cte)
    q = np.abs(r) < 1.0
    e = d / L
    return a + n * cte, e + n * pend, float(q.sum()) / m, float(np.sqrt(np.mean(r[q] ** 2)))


def _cortar(rectas):
    """Esquinas = corte de cada recta con la anterior."""
    out = []
    for k in range(len(rectas)):
        (p, d), (q, e) = rectas[k - 1], rectas[k]
        A = np.array([d, -e]).T
        if abs(np.linalg.det(A)) < 1e-3:
            return None
        out.append(p + d * np.linalg.solve(A, q - p)[0])
    return np.array(out)


def _lados_rectos(g, pol, signo, desde, hasta, cfg, primero=False):
    """`g`: una imagen de tono o varias en orden de preferencia; en cada lado, la primera nítida."""
    n = _normales(pol)
    r = []
    for k in range(len(pol)):
        v = [_recta(q, pol[k], pol[(k + 1) % len(pol)], n[k], signo, desde, hasta, primero) for q in (g if isinstance(g, tuple) else (g,))]
        v = [x for x in v if x is not None]
        buena = next((x for x in v if x[2] >= 0.75 and x[3] <= cfg.residuo_max_px), None)     # la primera señal manda si es nítida
        r.append(buena or (max(v, key=lambda x: x[2] - 0.5 * x[3]) if v else None))
    if any(v is None for v in r):
        return None, 0., 99.
    esq = _cortar([(v[0], v[1]) for v in r])
    return esq, min(v[2] for v in r), max(v[3] for v in r)


def rectangulo(mm):
    """(centro, yaw° del lado k=0→1, (lado a, lado b), error máximo de ángulo recto) de un cuadrilátero en mm."""
    d = np.roll(mm, -1, 0) - mm
    L = np.hypot(d[:, 0], d[:, 1])
    ang = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    rectos = [abs((ang[(k + 1) % 4] - ang[k]) % 180 - 90) for k in range(4)]
    f = np.radians((ang - np.array([0, 90, 180, 270]) * (1 if ((ang[1] - ang[0]) % 360) < 180 else -1)) * 4)
    yaw = math.degrees(math.atan2(np.sin(f).sum(), np.cos(f).sum())) / 4
    # yaw módulo 90 → el equivalente más cercano a la dirección del lado 0
    yaw += 90. * round((ang[0] - yaw) / 90.)
    return mm.mean(0), yaw, ((L[0] + L[2]) / 2, (L[1] + L[3]) / 2), max(rectos)


def medir_tapa(bgr, zona, calib, z_tapa_mm, clase, cfg=None):
    """Mide la tapa dentro de `zona` (máscara uint8 de la imagen, p. ej. la caja detectada). → TapaMedida."""
    cfg = cfg or ConfigMarco()
    t = TapaMedida()
    g = _tono(bgr)
    oscuro = clase == 'negro'
    cs = candidatas(g, zona, cfg, oscuro)
    if not cs:
        t.motivos.append('no se ve la tapa encerrada por su marco')
        return t
    _, cnt, t.contraste = cs[0]
    pol = _poligono(cnt, cfg)
    if pol is None:
        t.motivos.append('tapa sin lados rectos: medida por marco no disponible')
        return t
    s = 1. if oscuro else -1.
    ext = None
    inte, inl, rms = _lados_rectos(g, pol, s, -4., 4., cfg)
    if inte is not None:
        inte, inl, rms = _lados_rectos(g, inte, s, -2.5, 2.5, cfg)
    if inte is None or inl < cfg.inliers_min or rms > cfg.residuo_max_px:
        t.motivos.append('el borde interior del marco no es nítido')
        return t
    t.interior_px, t.residuo_px = inte, rms
    t.interior_mm = calib.pixel_a_base(inte, z_tapa_mm)
    mm_px = math.sqrt(cv2.contourArea(t.interior_mm.astype(np.float32)) / max(cv2.contourArea(inte.astype(np.float32)), 1e-9))
    lejos = min(14., cfg.marco_mm[1] / mm_px)
    ext, inl_e, rms_e = _lados_rectos((g, _blancura(bgr)) if oscuro else g, inte, -s, 1.0, lejos, cfg, primero=True)
    if ext is None or inl_e < cfg.inliers_min or rms_e > cfg.residuo_max_px * 1.3:
        t.motivos.append('el borde exterior del marco no es nítido')
        return t
    t.exterior_px, t.exterior_mm = ext, calib.pixel_a_base(ext, z_tapa_mm)
    t.residuo_px = max(rms, rms_e)
    if len(pol) == 4:
        ci, yi, li, ri = rectangulo(t.interior_mm)
        ce, ye, le, re = rectangulo(t.exterior_mm)
        t.centro_mm, t.yaw_deg, t.lados_mm = ce, yi, le      # el exterior es lo que agarra la pinza (el marco no es uniforme)
        t.dif_mm, t.dif_deg = float(np.hypot(*(ci - ce))), abs((ye - yi + 45) % 90 - 45)
        anchos = [(le[k] - li[k]) / 2 for k in (0, 1)]
        t.marco_mm = float(np.mean(anchos))
        if max(ri, re) > cfg.angulo_tol_deg:
            t.motivos.append(f'las esquinas no son rectas ({max(ri, re):.1f}°)')
        if min(anchos) < cfg.marco_mm[0] or max(anchos) > cfg.marco_mm[1]:
            t.motivos.append(f'ancho de marco raro ({anchos[0]:.1f} y {anchos[1]:.1f} mm)')
    else:
        ci, ce = t.interior_mm.mean(0), t.exterior_mm.mean(0)
        d = t.interior_mm[1] - t.interior_mm[0]
        e = t.exterior_mm[1] - t.exterior_mm[0]
        t.centro_mm, t.yaw_deg = ce, math.degrees(math.atan2(d[1], d[0]))
        t.dif_mm = float(np.hypot(*(ci - ce)))
        t.dif_deg = abs((math.degrees(math.atan2(e[1], e[0])) - t.yaw_deg + 180) % 360 - 180)
        t.lados_mm = tuple(float(np.hypot(*v)) for v in np.roll(t.exterior_mm, -1, 0) - t.exterior_mm)
    if t.dif_mm > cfg.concordancia_mm or t.dif_deg > cfg.concordancia_deg:
        t.motivos.append(f'los dos contornos del marco no concuerdan ({t.dif_mm:.1f} mm, {t.dif_deg:.1f}°)')
    t.valida = not t.motivos
    return t
