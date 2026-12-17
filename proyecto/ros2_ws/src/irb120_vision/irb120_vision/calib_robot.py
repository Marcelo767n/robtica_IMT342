"""Calibración cámara ↔ base_link usando el ROBOT como patrón: una marca de color en la pinza recorre posiciones conocidas.

Flujo (cada sesión, porque la cámara se mueve):
  1. `mover_cola.py` lleva la marca por ~12-20 posiciones sobre la cinta, a 2-3 alturas, con la pinza vertical, y
     `toque_robot.py` añade una fila 'cal01', 'cal02'... a toques_robot.csv en cada una.
  2. `capturar` vigila ese CSV, toma la mediana de 5 cuadros, detecta la marca y guarda calib_robot/<etiqueta>.png y
     calib_robot_pixeles.csv. `redetectar` repite la detección desde los PNG (sin robot ni cámara).
  3. `resolver` ajusta el modelo completo de cámara (DLT normalizado + refinado con calibrateCamera), valida con puntos de
     reserva y, solo si el error es aceptable, escribe cinta_base.yaml (mismo formato que `calibrar-cinta`) y camara_robot.yaml.

    brazo vision calibrar-robot capturar|redetectar|resolver --perfil perfil.yaml ...
"""
import csv
from dataclasses import dataclass
import math
import os
from pathlib import Path
import shutil
import time

import cv2
import numpy as np
import yaml

from .cinta_base import NOMBRE_CALIBRACION, CalibracionCinta, CalibracionRechazada
from .toque_robot import rotar_z

NOMBRE_TOQUES = 'toques_robot.csv'            # el mismo que escribe toque_robot.py
NOMBRE_PIXELES = 'calib_robot_pixeles.csv'
CARPETA_PNG = 'calib_robot'
NOMBRE_CAMARA = 'camara_robot.yaml'
NOMBRE_RESULTADO = 'calib_robot_resultado.png'
CAMPOS_PIXELES = ['etiqueta', 'u', 'v', 'area', 'ok', 'motivo', 'u1', 'v1', 'u2', 'v2']   # u1..v2: las dos puntas (puntas_pinza)
PUNTOS_MIN = 6
K1_MEJORA = .8                    # k1 libre solo si el rms baja a menos de este factor
PUNTOS_K1 = 12                    # con menos puntos no se estima distorsión
COPLANAR_MIN = 0.05               # σ3/σ1 de los puntos 3D centrados por debajo de esto = casi coplanares
PRED_RMS_MAX_PX = 8.              # el ajuste provisional solo sirve de predicción si es así de bueno
MARGEN_REGION = 0.25              # la región de comparación crece 25 % alrededor de los píxeles observados

# HSV de OpenCV (H 0-179). Cada preset es una lista de rangos (h1, s1, v1, h2, s2, v2).
COLORES = {
    'rojo': [(0, 110, 70, 10, 255, 255), (170, 110, 70, 179, 255, 255)],
    'naranja': [(8, 140, 110, 20, 255, 255)],
    'verde': [(40, 80, 50, 85, 255, 255)],
    'azul': [(100, 100, 50, 130, 255, 255)],
}


# --- Marcador ----------------------------------------------------------------

def centro_marcador(fila, marcador_mm=0.):
    """Centro 3D de la marca en base_link (mm) = brida + R·[0, 0, punta_mm + marcador_mm].

    `fila` es una fila de toques_robot.csv (dict). marcador_mm es el desplazamiento extra a lo largo del eje Z de la
    herramienta desde las puntas cerradas hasta el centro de la marca (puede ser negativo).
    """
    q = np.array([float(fila[k]) for k in ('qw', 'qx', 'qy', 'qz')])
    q /= np.linalg.norm(q)
    d = float(fila['punta_mm']) + float(marcador_mm)
    brida = np.array([float(fila[k]) for k in ('brida_x', 'brida_y', 'brida_z')])
    return brida + np.array(rotar_z(q, d))


def _rangos(color, hsv):
    if hsv is not None:
        h = [float(x) for x in hsv]
        if len(h) != 6:
            raise ValueError('hsv necesita 6 números: h1 s1 v1 h2 s2 v2')
        return [tuple(h)]
    if color not in COLORES:
        raise ValueError(f'color {color!r} desconocido: usa {sorted(COLORES)} o --hsv')
    return COLORES[color]


def mascara_color(bgr, color='rojo', hsv=None):
    """Máscara binaria del color (HSV) con apertura y cierre morfológicos. Si h1 > h2 el tono da la vuelta (rojo)."""
    img = cv2.cvtColor(cv2.GaussianBlur(bgr, (3, 3), 0), cv2.COLOR_BGR2HSV)
    m = np.zeros(bgr.shape[:2], np.uint8)
    for h1, s1, v1, h2, s2, v2 in _rangos(color, hsv):
        if h1 <= h2:
            m |= cv2.inRange(img, (h1, s1, v1), (h2, s2, v2))
        else:
            m |= cv2.inRange(img, (h1, s1, v1), (179, s2, v2)) | cv2.inRange(img, (0, s1, v1), (h2, s2, v2))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))


def detectar_marcador(bgr, color='rojo', hsv=None, area_min=30, area_max=6000, prediccion_uv=None, max_dist_px=40.):
    """Busca la marca por color. Devuelve ((u, v, area), '') o (None, motivo).

    (u, v) es el centroide subpíxel (momentos) del blob; area en px. Se conservan los blobs con área en
    [area_min, area_max]; con `prediccion_uv` gana el más cercano (se rechaza si dista más de max_dist_px), si no el más grande.

    Elige un color que NO esté en la escena: las puntas de la pinza son AZULES (el azul es mala marca), la cinta es
    madera amarilla/naranja pálida (cuidado con 'naranja') y el robot es blanco/gris. Rojo o verde saturado suelen ir bien.
    """
    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(mascara_color(bgr, color, hsv), connectivity=8)
    blobs = []
    for i in range(1, n):
        x, y, w, h, area = (int(v) for v in stats[i])
        if not area_min <= area <= area_max:
            continue
        m = cv2.moments((etiquetas[y:y + h, x:x + w] == i).astype(np.uint8), binaryImage=True)
        blobs.append((x + m['m10'] / m['m00'], y + m['m01'] / m['m00'], float(area)))
    if not blobs:
        return None, f'sin blobs con área {area_min}-{area_max} px (hay {n - 1} fuera de rango)'
    if prediccion_uv is None:
        return max(blobs, key=lambda b: b[2]), ''
    p = np.asarray(prediccion_uv, float)
    mejor = min(blobs, key=lambda b: math.hypot(b[0] - p[0], b[1] - p[1]))
    d = math.hypot(mejor[0] - p[0], mejor[1] - p[1])
    if d > max_dist_px:
        return None, f'el blob más cercano está a {d:.0f} px de la predicción (> {max_dist_px:g})'
    return mejor, ''


# --- Modelo de cámara --------------------------------------------------------

@dataclass
class CamaraRobot:
    """Cámara pinhole con distorsión radial: base_link → píxel. rvec/tvec llevan puntos de base a la cámara."""
    K: np.ndarray
    dist: np.ndarray
    rvec: np.ndarray
    tvec: np.ndarray
    resolucion: tuple = (640, 480)
    rms_px: float = 0.
    n_puntos: int = 0
    k1_libre: bool = False

    @property
    def R(self):
        return cv2.Rodrigues(np.asarray(self.rvec, float).reshape(3))[0]

    @property
    def P(self):
        return self.K @ np.hstack([self.R, np.asarray(self.tvec, float).reshape(3, 1)])

    @property
    def centro_mm(self):
        """Centro óptico en base_link (mm)."""
        return -self.R.T @ np.asarray(self.tvec, float).reshape(3)

    def a_dict(self):
        return {'resolucion_px': [int(v) for v in self.resolucion], 'K': self.K.tolist(), 'dist': [float(v) for v in self.dist.ravel()],
                'rvec': [float(v) for v in np.ravel(self.rvec)], 'tvec': [float(v) for v in np.ravel(self.tvec)],
                'centro_mm': [float(v) for v in self.centro_mm], 'rms_px': float(self.rms_px), 'n_puntos': int(self.n_puntos),
                'k1_libre': bool(self.k1_libre)}

    @classmethod
    def desde_dict(cls, d):
        return cls(np.array(d['K'], float), np.array(d['dist'], float), np.array(d['rvec'], float).reshape(3, 1),
                   np.array(d['tvec'], float).reshape(3, 1), tuple(d['resolucion_px']), d.get('rms_px', 0.),
                   d.get('n_puntos', 0), d.get('k1_libre', False))


def _normalizacion(p):
    """Matriz de Hartley: centra en el origen y deja la distancia media en √dim."""
    n = p.shape[1]
    c = p.mean(0)
    s = math.sqrt(n) / max(np.linalg.norm(p - c, axis=1).mean(), 1e-12)
    T = np.eye(n + 1)
    T[:n, :n] *= s
    T[:n, n] = -s * c
    return T


def _dlt(X, uv):
    """P (3x4) por DLT normalizado, con signo tal que los puntos quedan delante de la cámara."""
    Tx, Tu = _normalizacion(X), _normalizacion(uv)
    Xh = np.hstack([X, np.ones((len(X), 1))]) @ Tx.T
    uh = np.hstack([uv, np.ones((len(X), 1))]) @ Tu.T
    A = np.zeros((2 * len(X), 12))
    A[0::2, 4:8] = -Xh
    A[0::2, 8:12] = uh[:, 1:2] * Xh
    A[1::2, 0:4] = Xh
    A[1::2, 8:12] = -uh[:, 0:1] * Xh
    P = np.linalg.svd(A)[2][-1].reshape(3, 4)
    P = np.linalg.inv(Tu) @ P @ Tx
    if np.mean(np.hstack([X, np.ones((len(X), 1))]) @ P[2]) < 0:
        P = -P
    return P / np.linalg.norm(P[2, :3])


def _error_px(K, dist, rvec, tvec, X, uv):
    pr = cv2.projectPoints(X.reshape(-1, 1, 3), rvec, tvec, K, dist)[0].reshape(-1, 2)
    return np.linalg.norm(pr - uv, axis=1)


def ajustar_camara(puntos3d, pixeles, resolucion=(640, 480)):
    """Ajusta la cámara con >= 6 correspondencias base_link (mm) ↔ píxel NO coplanares.

    1) DLT normalizado → K, R, t (cv2.decomposeProjectionMatrix).
    2) Refinado con cv2.calibrateCamera (una sola vista): punto principal en el centro de la imagen, píxel cuadrado,
       sin distorsión tangencial ni k2/k3. k1 solo se prueba con >= 12 puntos y se conserva únicamente si el rms baja un 20 %;
       si no, distorsión cero (con pocos puntos k1 se ajusta al ruido y falsea el centro óptico).
    """
    X, uv = np.asarray(puntos3d, float).reshape(-1, 3), np.asarray(pixeles, float).reshape(-1, 2)
    if len(X) != len(uv):
        raise ValueError('puntos3d y pixeles deben tener la misma longitud')
    if len(X) < PUNTOS_MIN:
        raise ValueError(f'faltan puntos: hay {len(X)}, se necesitan al menos {PUNTOS_MIN} no coplanares')
    s = np.linalg.svd(X - X.mean(0), compute_uv=False)
    if s[2] / s[0] < COPLANAR_MIN:
        raise ValueError('los puntos 3D son (casi) coplanares: repártelos en al menos 2-3 alturas bien separadas')
    P = _dlt(X, uv)
    K, R = cv2.decomposeProjectionMatrix(P)[:2]
    D = np.diag(np.sign(np.diag(K)))
    K, R = (K @ D) / (K @ D)[2, 2], D @ R
    if np.linalg.det(R) < 0:
        raise ValueError('el DLT dio una cámara reflejada: revisa que píxeles y puntos 3D se correspondan')
    t = np.linalg.solve(K, P[:, 3])                        # ‖fila 3 de M‖ = 1 (normalización del DLT) → P = K[R|t] sin escala
    ancho, alto = resolucion
    f = float((K[0, 0] + K[1, 1]) / 2)
    K0 = np.array([[f, 0, (ancho - 1) / 2], [0, f, (alto - 1) / 2], [0, 0, 1.]])
    rv0, tv0 = cv2.Rodrigues(R)[0], t.reshape(3, 1)

    def refinar(k1_libre):
        flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_ZERO_TANGENT_DIST
                 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_USE_EXTRINSIC_GUESS | (0 if k1_libre else cv2.CALIB_FIX_K1))
        try:
            _, Kf, dist, rvs, tvs = cv2.calibrateCamera([X.astype(np.float32)], [uv.astype(np.float32)], (ancho, alto), K0.copy(),
                                                        np.zeros((5, 1)), [rv0.copy()], [tv0.copy()], flags,
                                                        (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 200, 1e-10))
        except cv2.error as exc:
            raise ValueError(f'no convergió el refinado de la cámara: {exc}') from exc
        rms = float(np.sqrt(np.mean(_error_px(Kf, dist, rvs[0], tvs[0], X, uv) ** 2)))
        if not np.isfinite(rms) or Kf[0, 0] <= 0:
            raise ValueError('el refinado de la cámara dio un resultado no finito: revisa los puntos')
        return CamaraRobot(Kf, dist.reshape(-1), rvs[0].reshape(3, 1), tvs[0].reshape(3, 1), (ancho, alto), rms, len(X), k1_libre)

    cam = refinar(False)
    if len(X) >= PUNTOS_K1:
        con_k1 = refinar(True)          # k1 solo se conserva si mejora claramente: con pocos puntos se ajusta al ruido
        if con_k1.rms_px < K1_MEJORA * cam.rms_px:
            cam = con_k1
    return cam


def base_a_pixel(cam, xyz):
    """(..., 3) mm de base → (..., 2) píxeles (con distorsión). Vectorizada."""
    xyz = np.asarray(xyz, float)
    pr = cv2.projectPoints(xyz.reshape(-1, 1, 3), cam.rvec, cam.tvec, cam.K, cam.dist)[0]
    return pr.reshape(xyz.shape[:-1] + (2,))


def pixel_a_plano(cam, uv, z_mm):
    """(..., 2) píxeles → (..., 2) = (X, Y) mm donde el rayo corta el plano Z = z_mm (NaN si el rayo no baja a ese plano)."""
    uv = np.asarray(uv, float)
    n = cv2.undistortPoints(uv.reshape(-1, 1, 2), cam.K, cam.dist).reshape(-1, 2)
    d = np.hstack([n, np.ones((len(n), 1))]) @ cam.R                    # R^T d_cam, por filas
    c = cam.centro_mm
    z = np.broadcast_to(np.asarray(z_mm, float), uv.shape[:-1]).reshape(-1)
    with np.errstate(divide='ignore', invalid='ignore'):
        s = (z - c[2]) / d[:, 2]
    s = np.where(s > 0, s, np.nan)
    return (c[:2] + d[:, :2] * s[:, None]).reshape(uv.shape)


# --- Validación y paso a CalibracionCinta ------------------------------------

def validar(cam, puntos3d, pixeles, etiquetas=None, uso='reserva'):
    """Error XY (mm) de cada punto al cortar su rayo con el plano de su propia Z, y error de reproyección (px)."""
    X, uv = np.asarray(puntos3d, float).reshape(-1, 3), np.asarray(pixeles, float).reshape(-1, 2)
    xy = pixel_a_plano(cam, uv, X[:, 2])
    pr = base_a_pixel(cam, X)
    e_mm, e_px = np.linalg.norm(xy - X[:, :2], axis=1), np.linalg.norm(pr - uv, axis=1)
    tabla = [{'etiqueta': (etiquetas[i] if etiquetas is not None else f'{i + 1}'), 'uso': uso, 'u': float(uv[i, 0]), 'v': float(uv[i, 1]),
              'X': float(X[i, 0]), 'Y': float(X[i, 1]), 'Z': float(X[i, 2]), 'Xc': float(xy[i, 0]), 'Yc': float(xy[i, 1]),
              'ur': float(pr[i, 0]), 'vr': float(pr[i, 1]), 'error_mm': float(e_mm[i]), 'error_px': float(e_px[i])} for i in range(len(X))]
    return {'tabla': tabla, 'medio': float(np.nanmean(e_mm)), 'max': float(np.nanmax(e_mm)),
            'px_medio': float(e_px.mean()), 'px_max': float(e_px.max())}


def _cuadricula(region, nu=15, nv=11):
    u0, v0, u1, v1 = region
    g = np.stack(np.meshgrid(np.linspace(u0, u1, nu), np.linspace(v0, v1, nv)), -1)
    return g.reshape(-1, 2)


def _error_modelo(cal, tabla):
    """Error (mm) del modelo CalibracionCinta (el que usará el resto del pipeline) en cada fila de la tabla."""
    uv = np.array([[f['u'], f['v']] for f in tabla])
    z = np.array([f['Z'] for f in tabla])
    xy = cal.pixel_a_base(uv, z)
    for f, p in zip(tabla, xy):
        f['Xk'], f['Yk'] = float(p[0]), float(p[1])
        f['error_cinta_mm'] = float(math.hypot(p[0] - f['X'], p[1] - f['Y']))


def a_calibracion_cinta(cam, z_cinta_mm, ajuste, reserva, max_mm=5., region_px=None, notas='', fecha=None, solo_region=False):
    """Convierte la cámara completa en una CalibracionCinta 'medida' (misma que `calibrar-cinta`) para el pipeline existente.

    ajuste, reserva: (puntos3d, pixeles[, etiquetas]). H = homografía píxel → plano Z = z_cinta por mínimos cuadrados
    sobre una cuadrícula de píxeles de `region_px` (u0, v0, u1, v1; por defecto la imagen menos un 5 % de margen) con el
    rayo ya sin distorsión; camara_mm = centro óptico. El modelo de cinta no representa la distorsión del lente: la
    discrepancia máxima con el modelo completo (a z_cinta y a z_cinta+50) queda en `cal.discrepancia` y en las notas.
    `solo_region`: el modelo de cinta solo se juzga dentro de `region_px` (17/12: con lente con distorsión la homografía es exacta en la CW
    y no lejos de ella, donde nadie la usa); fuera cuenta el error de la cámara completa.
    Rechaza (CalibracionRechazada, con la tabla) si el peor error de reserva —del modelo completo o del de cinta— supera max_mm.
    """
    ancho, alto = cam.resolucion
    region = region_px or (.05 * ancho, .05 * alto, .95 * ancho, .95 * alto)
    uv = _cuadricula(region)
    xy = pixel_a_plano(cam, uv, z_cinta_mm)
    ok = np.isfinite(xy).all(1)
    if ok.sum() < 20:
        raise ValueError('la cámara no ve el plano de la cinta en la región elegida: revisa z_cinta_mm y los puntos')
    H = cv2.findHomography(uv[ok], xy[ok], 0)[0]
    c = cam.centro_mm
    base = dict(resolucion_px=[int(ancho), int(alto)], H=H, z_cinta_mm=z_cinta_mm, camara_mm=c, camara_xy_supuesta=False)
    tmp = CalibracionCinta('provisional', **base)
    disc = {}
    for nombre, z in (('cinta', z_cinta_mm), ('caja_50mm', z_cinta_mm + 50.)):
        dif = np.linalg.norm(tmp.pixel_a_base(uv[ok], z) - pixel_a_plano(cam, uv[ok], z), axis=1)
        disc[nombre] = {'medio_mm': float(dif.mean()), 'max_mm': float(dif.max())}
    val = {u: validar(cam, *dat[:2], etiquetas=(dat[2] if len(dat) > 2 else None), uso=u)
           for u, dat in (('ajuste', ajuste), ('reserva', reserva))}
    tabla = val['ajuste']['tabla'] + val['reserva']['tabla']
    _error_modelo(tmp, tabla)
    if solo_region:
        for f in tabla:
            if not (region[0] <= f['u'] <= region[2] and region[1] <= f['v'] <= region[3]):
                f['error_cinta_mm'] = f['error_mm']
    e = {u: [f['error_cinta_mm'] for f in tabla if f['uso'] == u] for u in ('ajuste', 'reserva')}
    if len(e['reserva']) < 2:
        raise ValueError(f'faltan puntos de reserva: hay {len(e["reserva"])}, se necesitan al menos 2 para validar')
    errores = {'ajuste_mm_medio': float(np.mean(e['ajuste'])), 'ajuste_mm_max': float(np.max(e['ajuste'])),
               'reserva_mm_medio': float(np.mean(e['reserva'])), 'reserva_mm_max': float(np.max(e['reserva'])),
               'n_ajuste': len(e['ajuste']), 'n_reserva': len(e['reserva'])}
    peor = max(errores['reserva_mm_max'], val['reserva']['max'])
    if peor > max_mm:
        raise CalibracionRechazada(f'el error de reserva {peor:.2f} mm supera el máximo de {max_mm:g} mm; '
                                   'revisa la tabla (¿algún punto mal detectado?), añade puntos o cambia la altura', tabla)
    nota = (f'calib-robot: rms {cam.rms_px:.2f} px, {cam.n_puntos} puntos, {"k1 libre" if cam.k1_libre else "sin distorsión"}; '
            f'discrepancia cinta vs cámara completa: {disc["cinta"]["max_mm"]:.2f} mm a z_cinta, {disc["caja_50mm"]["max_mm"]:.2f} mm a +50 mm. {notas}')
    cal = CalibracionCinta('medida', fecha=fecha or time.strftime('%Y-%m-%dT%H:%M:%S'), notas=nota.strip(), errores=errores, **base)
    cal.tabla, cal.discrepancia, cal.camara, cal.rms_px, cal.validacion = tabla, disc, cam, cam.rms_px, val
    return cal


def guardar_camara(cam, ruta, extra=None):
    """camara_robot.yaml (CalibracionCinta no admite claves extra, por eso va aparte). Escritura atómica con .bak."""
    ruta = Path(ruta)
    if ruta.exists():
        shutil.copy2(ruta, ruta.with_name(ruta.name + '.bak'))
    tmp = ruta.with_name(ruta.name + '.tmp')
    tmp.write_text(yaml.safe_dump({**cam.a_dict(), **(extra or {})}, allow_unicode=True, default_flow_style=None, sort_keys=False), encoding='utf-8')
    os.replace(tmp, ruta)
    return ruta


def cargar_camara(ruta):
    return CamaraRobot.desde_dict(yaml.safe_load(Path(ruta).read_text(encoding='utf-8')))


# --- CSV ---------------------------------------------------------------------

def leer_toques(ruta):
    """Filas 'cal*' completas de toques_robot.csv, en orden. Las demás etiquetas y las filas a medias se ignoran."""
    ruta = Path(ruta)
    if not ruta.is_file():
        return []
    filas = []
    with ruta.open(encoding='utf-8', newline='') as f:
        for r in csv.DictReader(f):
            try:
                if r['etiqueta'].strip().lower().startswith('cal'):
                    centro_marcador(r)
                    filas.append({**r, 'etiqueta': r['etiqueta'].strip()})
            except (KeyError, TypeError, ValueError, AttributeError):
                continue
    return filas


def leer_pixeles(ruta):
    """{etiqueta: fila} de calib_robot_pixeles.csv (la última fila de cada etiqueta manda)."""
    ruta = Path(ruta)
    if not ruta.is_file():
        return {}
    with ruta.open(encoding='utf-8', newline='') as f:
        return {r['etiqueta']: r for r in csv.DictReader(f) if r.get('etiqueta')}


def _escribir_pixeles(ruta, filas, nuevo=False):
    ruta = Path(ruta)
    cabecera = nuevo or not ruta.exists()
    with ruta.open('w' if nuevo else 'a', encoding='utf-8', newline='') as f:
        w = csv.writer(f)
        if cabecera:
            w.writerow(CAMPOS_PIXELES)
        w.writerows(filas)


def _fila_pixel(etiqueta, det, motivo):
    if det is None:
        return [etiqueta, '', '', '', 0, motivo, '', '', '', '']
    puntas = [f'{v:.2f}' for v in np.ravel(det[3])] if len(det) > 3 else [''] * 4
    return [etiqueta, f'{det[0]:.2f}', f'{det[1]:.2f}', f'{det[2]:.0f}', 1, '', *puntas]


def _es_reserva(etiqueta):
    return etiqueta.lower().endswith('r')


def resolver(ruta_toques, ruta_pixeles, z_cinta_mm, marcador_mm=0., reserva_cada=4, max_mm=5., resolucion=(640, 480), metodo='pnp'):
    """Empareja toques y píxeles por etiqueta 'cal*' (ok=1), reparte ajuste/reserva, ajusta, valida y devuelve (CalibracionCinta, informe).

    Reserva: las etiquetas que terminan en 'r' (si las hay) o, si no, una de cada `reserva_cada`. Si se rechaza lanza
    CalibracionRechazada (con .tabla y .reporte).
    """
    pix = leer_pixeles(ruta_pixeles)
    pares, dobles = [], []
    for f in {f['etiqueta']: f for f in leer_toques(ruta_toques)}.values():
        p = pix.get(f['etiqueta'])
        if p is not None and str(p.get('ok')).strip() == '1':
            if p.get('u1'):
                dobles.append((f, np.array([[float(p['u1']), float(p['v1'])], [float(p['u2']), float(p['v2'])]])))
                continue
            pares.append((f['etiqueta'], centro_marcador(f, marcador_mm), [float(p['u']), float(p['v'])]))
    if len(dobles) > len(pares):
        return _resolver_puntas(dobles, z_cinta_mm, reserva_cada, max_mm, resolucion)
    if len(pares) < PUNTOS_MIN + 2:
        raise ValueError(f'hay {len(pares)} puntos cal* con marca detectada; se necesitan al menos {PUNTOS_MIN + 2} (ajuste + reserva)')
    con_r = any(_es_reserva(e) for e, _, _ in pares)
    es_rs = [(_es_reserva(e) if con_r else bool(reserva_cada) and (i + 1) % reserva_cada == 0) for i, (e, _, _) in enumerate(pares)]
    grupos = {u: [p for p, r in zip(pares, es_rs) if r == (u == 'reserva')] for u in ('ajuste', 'reserva')}
    dat = {u: (np.array([p[1] for p in g]), np.array([p[2] for p in g]), [p[0] for p in g]) for u, g in grupos.items() if g}
    if 'reserva' not in dat or len(grupos['reserva']) < 2:
        raise ValueError('faltan puntos de reserva (>= 2): usa etiquetas terminadas en r o un --reserva-cada menor')
    if metodo == 'pnp':
        cam, dentro = ajustar_pnp(dat['ajuste'][0], dat['ajuste'][1], resolucion)
        descartados = [e for e, ok in zip(dat['ajuste'][2], dentro) if not ok]
        dat['ajuste'] = (dat['ajuste'][0][dentro], dat['ajuste'][1][dentro], [e for e, ok in zip(dat['ajuste'][2], dentro) if ok])
    else:
        cam, descartados = ajustar_camara(dat['ajuste'][0], dat['ajuste'][1], resolucion), []
    # Una reserva que reproyecta a > RESERVA_GRUESA_PX es una detección fallida (la manguera tapó un dedo, etc.), no
    # un error de la calibración (~1 px): se informa como descartada y no cuenta para validar.
    pr = np.asarray(base_a_pixel(cam, dat['reserva'][0])).reshape(-1, 2)
    buenas = np.sqrt(((pr - dat['reserva'][1]) ** 2).sum(1)) <= RESERVA_GRUESA_PX
    descartados += [e + ' (reserva)' for e, ok in zip(dat['reserva'][2], buenas) if not ok]
    dat['reserva'] = (dat['reserva'][0][buenas], dat['reserva'][1][buenas], [e for e, ok in zip(dat['reserva'][2], buenas) if ok])
    if len(dat['reserva'][2]) < 2:
        raise ValueError('quedan menos de 2 reservas bien detectadas: repite la captura o usa un --reserva-cada menor')
    ux = np.vstack([dat['ajuste'][1], dat['reserva'][1]])
    lo, hi = ux.min(0), ux.max(0)
    mg = (hi - lo) * MARGEN_REGION
    region = (max(0, lo[0] - mg[0]), max(0, lo[1] - mg[1]), min(resolucion[0] - 1, hi[0] + mg[0]), min(resolucion[1] - 1, hi[1] + mg[1]))
    try:
        cal = a_calibracion_cinta(cam, z_cinta_mm, dat['ajuste'], dat['reserva'], max_mm, region)
    except CalibracionRechazada as exc:
        exc.reporte = {'camara': cam, 'tabla': exc.tabla, 'rms_px': cam.rms_px, 'descartados': descartados}
        raise
    return cal, {'camara': cam, 'tabla': cal.tabla, 'rms_px': cam.rms_px, 'discrepancia': cal.discrepancia,
                 'validacion': cal.validacion, 'region_px': region, 'z_cinta_mm': z_cinta_mm, 'descartados': descartados}


def _resolver_puntas(dobles, z_cinta_mm, reserva_cada, max_mm, resolucion):
    """16/12 02:00: las dos puntas de cada postura como puntos separados (puntas_pinza). La reserva son posturas enteras."""
    from . import puntas_pinza as PP
    grupos = {'ajuste': [], 'reserva': []}
    for i, (f, uv) in enumerate(dobles):
        es_r = _es_reserva(f['etiqueta']) or (bool(reserva_cada) and (i + 1) % reserva_cada == 0)
        grupos['reserva' if es_r else 'ajuste'] += [(f['etiqueta'] + s, p, q) for s, p, q in zip('ab', PP.puntas_de_toque(f), uv)]
    if min(len(g) for g in grupos.values()) < 4:
        raise ValueError('muy pocas posturas con las dos puntas a la vista para ajustar y validar')
    dat = {u: (np.array([p[1] for p in g]), np.array([p[2] for p in g]), [p[0] for p in g]) for u, g in grupos.items()}
    cam, _ = PP.ajustar(dat['ajuste'][0], dat['ajuste'][1], resolucion)
    descartados = []
    for u in dat:                         # una punta a más de RANSAC_PX es una detección fallida (un cable, la varilla), no un error de la cámara
        X, uv, et = dat[u]
        ok = np.linalg.norm(np.asarray(base_a_pixel(cam, X)).reshape(-1, 2) - uv, axis=1) < PP.RANSAC_PX * (1. if u == 'ajuste' else 1.5)
        descartados += [e + (' (reserva)' if u == 'reserva' else '') for e, b in zip(et, ok) if not b]
        if ok.mean() < .6:
            raise ValueError(f'solo {int(ok.sum())} de {len(ok)} puntas de {u} coinciden con la cámara ajustada: repite la captura')
        dat[u] = (X[ok], uv[ok], [e for e, b in zip(et, ok) if b])
    ux = np.vstack([dat['ajuste'][1], dat['reserva'][1]])
    lo, hi = ux.min(0), ux.max(0)
    mg = (hi - lo) * MARGEN_REGION
    region = (max(0, lo[0] - mg[0]), max(0, lo[1] - mg[1]), min(resolucion[0] - 1, hi[0] + mg[0]), min(resolucion[1] - 1, hi[1] + mg[1]))
    try:
        cal = a_calibracion_cinta(cam, z_cinta_mm, dat['ajuste'], dat['reserva'], max_mm, region)
    except CalibracionRechazada as exc:
        exc.reporte = {'camara': cam, 'tabla': exc.tabla, 'rms_px': cam.rms_px, 'descartados': descartados}
        raise
    return cal, {'camara': cam, 'tabla': cal.tabla, 'rms_px': cam.rms_px, 'discrepancia': cal.discrepancia,
                 'validacion': cal.validacion, 'region_px': region, 'z_cinta_mm': z_cinta_mm, 'descartados': descartados}


def tabla_texto(tabla):
    l = ['etiqueta  uso      u      v       X       Y       Z     X_cam   Y_cam  err_cam  err_cinta  err_px']
    for f in tabla:
        l.append(f"{f['etiqueta']:<9s} {f['uso']:<8s}{f['u']:6.1f} {f['v']:6.1f} {f['X']:7.1f} {f['Y']:7.1f} {f['Z']:7.1f}"
                 f"{f['Xc']:8.1f}{f['Yc']:8.1f}{f['error_mm']:8.2f}{f.get('error_cinta_mm', float('nan')):10.2f}{f['error_px']:8.2f}")
    return '\n'.join(l)


def anotar_resultado(img, tabla):
    """Verde = píxel detectado, rojo = reproyección del punto 3D por la cámara ajustada (azul: reserva)."""
    out = img.copy()
    for f in tabla:
        col = (255, 120, 0) if f['uso'] == 'reserva' else (0, 0, 255)
        d, r = (int(round(f['u'])), int(round(f['v']))), (int(round(f['ur'])), int(round(f['vr'])))
        cv2.circle(out, d, 5, (0, 200, 0), 1)
        cv2.drawMarker(out, r, col, cv2.MARKER_CROSS, 9, 1)
        cv2.line(out, d, r, col, 1)
        cv2.putText(out, f['etiqueta'], (d[0] + 6, d[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, .35, (255, 255, 255), 1, cv2.LINE_AA)
    return out


# --- Captura y re-detección ----------------------------------------------------

# --- Puntas azules de la pinza (sin pegar marcas; medido el 12/12) ---------------------------------------------
# Dedos azules de la SMC MHZ2: el de abajo en la imagen H≈98 V≈110, el de arriba (en sombra) H≈86 V≈45. La manguera
# celeste es fina y se quita con una apertura de 5 px; el pedestal azul del robot queda a la derecha (u > 540).
HSV_PUNTAS = ((83, 150, 30), (110, 255, 190))


RESERVA_GRUESA_PX = 12.


def detectar_puntas_pinza(bgr, u_max=640, area_min=250, n_extremo=12, fondo=None, dE_fondo=25., borde_px=4):
    """((u, v, área), '') del punto medio entre las dos puntas de los dedos, o (None, motivo).

    15/12: con `fondo` (la CW vacía, misma cámara) solo cuenta el azul que NO está en el fondo: la pinza azul de «NO SACAR» y la
    manguera se tomaban por un dedo y las 27 puntas salían mal. Una punta a menos de `borde_px` del borde de la imagen se rechaza
    (el dedo sale del cuadro y su extremo visible no es la punta).

    Cada punta es la media de los `n_extremo` píxeles más a la izquierda de su dedo: la pinza va inclinada hacia la
    cinta (+X de la base, izquierda de la imagen), así que la punta es el extremo izquierdo. Vale para la cámara del
    12/12; si la pinza o la cámara cambian de lado hay que revisar este criterio."""
    h = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(h, *HSV_PUNTAS)
    m[:, int(u_max):] = 0
    if fondo is not None and fondo.shape == bgr.shape:
        lab = lambda x: cv2.cvtColor(cv2.GaussianBlur(x, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
        m[np.linalg.norm(lab(bgr) - lab(fondo), axis=2) < dE_fondo] = 0
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    comps = sorted([(st[k, cv2.CC_STAT_AREA], k) for k in range(1, n) if st[k, cv2.CC_STAT_AREA] >= area_min], reverse=True)[:2]
    if len(comps) < 2:
        return None, f'se ven {len(comps)} dedos azules (se necesitan 2)'
    puntas = []
    for _, k in comps:
        ys, xs = np.where(lab == k)
        j = np.argsort(xs)[:n_extremo]
        u, v = float(xs[j].mean()), float(ys[j].mean())
        if u < borde_px or v < borde_px or v > m.shape[0] - 1 - borde_px:
            return None, 'una punta está en el borde de la imagen (el dedo sale del cuadro)'
        puntas.append((u, v))
    (u1, v1), (u2, v2) = puntas
    return ((u1 + u2) / 2., (v1 + v2) / 2., float(comps[0][0] + comps[1][0])), ''


def ajustar_pnp(puntos3d, pixeles, resolucion=(640, 480), focales=(300, 1200, 5), ransac_px=6.):
    """Cámara sin distorsión, punto principal en el centro y focal buscada en `focales`: solvePnP RANSAC + LM.
    16/12: desde 300 px (antes 450): con el anillo de la PS Eye en ángulo amplio (75°) la focal es ~417 y quedaba trabada en 450.

    Mucho más estable que el DLT de 11 parámetros cuando los puntos cubren poca profundidad (12/12: 17 de 19 puntos,
    0,7 mm de error medio dejando uno fuera). Devuelve (CamaraRobot, máscara de puntos dentro)."""
    X, uv = np.asarray(puntos3d, float), np.asarray(pixeles, float)
    if len(X) < PUNTOS_MIN:
        raise ValueError(f'se necesitan al menos {PUNTOS_MIN} puntos y hay {len(X)}')
    c = (resolucion[0] / 2., resolucion[1] / 2.)
    mejor = None
    for f in np.arange(*focales):
        K = np.array([[f, 0, c[0]], [0, f, c[1]], [0, 0, 1.]])
        ok, rv, tv, dentro = cv2.solvePnPRansac(X, uv, K, None, reprojectionError=ransac_px, iterationsCount=300,
                                                flags=cv2.SOLVEPNP_SQPNP)
        if not ok or dentro is None or len(dentro) < PUNTOS_MIN:
            continue
        d = dentro.ravel()
        rv, tv = cv2.solvePnPRefineLM(X[d], uv[d], K, None, rv, tv)
        pr = cv2.projectPoints(X[d], rv, tv, K, None)[0].reshape(-1, 2)
        rms = float(np.sqrt(((pr - uv[d]) ** 2).sum(1).mean()))
        clave = (-len(d), rms)
        if mejor is None or clave < mejor[0]:
            mejor = (clave, K, rv, tv, d, rms)
    if mejor is None:
        raise ValueError('solvePnP no encontró una cámara coherente con los puntos')
    _, K, rv, tv, d, rms = mejor
    mascara = np.zeros(len(X), bool)
    mascara[d] = True
    return CamaraRobot(K, np.zeros(5), rv.reshape(3, 1), tv.reshape(3, 1), tuple(resolucion), rms, int(mascara.sum())), mascara


def _predecir(historial, xyz, resolucion):
    """Píxel esperado de xyz con el ajuste provisional (>= 6 puntos), o None si aún no es fiable."""
    if len(historial) < PUNTOS_MIN:
        return None
    try:
        cam = ajustar_camara([h[0] for h in historial], [h[1] for h in historial], resolucion)
    except ValueError:
        return None
    return base_a_pixel(cam, xyz) if cam.rms_px <= PRED_RMS_MAX_PX else None


def _fondo(carpeta):
    """fondo_cw.png (CW vacía) junto al perfil, o None: sirve para que las puntas no se confundan con el azul fijo de la mesa.
    Debe ser de la MISMA posición de la cámara que las fotos de calibración."""
    ruta = Path(carpeta) / 'fondo_cw.png'
    return cv2.imread(str(ruta), cv2.IMREAD_COLOR) if ruta.is_file() else None


def _detectar_fila(fila, img, det, historial, marcador_mm, resolucion):
    xyz = centro_marcador(fila, marcador_mm)
    if det['color'] == 'puntas':
        from . import puntas_pinza as PP          # 16/12 02:00: extremo a lo largo de cada dedo, las dos puntas por separado
        P, motivo = PP.detectar(img, det.get('fondo'))
        res = None if P is None else (float(P[:, 0].mean()), float(P[:, 1].mean()), 2., P)
    else:
        res, motivo = detectar_marcador(img, det['color'], det.get('hsv'), det.get('area_min', 30), det.get('area_max', 6000),
                                        _predecir(historial, xyz, resolucion), det.get('max_dist_px', 40.))
    if res is not None:
        historial.append((xyz, res[:2]))
    return res, motivo


def _balance(perfil):
    return (perfil.get('fotometria') or {}).get('balance_bgr')


def _preparar(crudo, balance):
    from .fotometria import aplicar_balance_bgr
    return aplicar_balance_bgr(crudo, balance) if balance else crudo


def capturar(perfil, carpeta, color='rojo', hsv=None, puntos=None, marcador_mm=0., area_min=30, area_max=6000, max_dist_px=40.,
             espera_s=.4, sondeo_s=.25, camara=None, incluir_existentes=False, imprimir=print):
    """Vigila toques_robot.csv: por cada fila 'cal*' nueva espera, toma la mediana de 5 cuadros, detecta la marca y la anota.

    perfil es el dict de perfil.yaml (usa captura y fotometria.balance_bgr). Termina con Ctrl-C o tras `puntos` filas.
    Las filas que ya estaban al arrancar se ignoran salvo incluir_existentes. `camara` permite inyectar otra fuente (tests).
    """
    from .camara import CamaraV4L2
    carpeta = Path(carpeta)
    (carpeta / CARPETA_PNG).mkdir(exist_ok=True)
    cam_ = camara or CamaraV4L2(perfil['captura'])
    res = tuple(perfil['captura'].get('resolucion_px') or (640, 480))
    balance, det = _balance(perfil), dict(color=color, hsv=hsv, area_min=area_min, area_max=area_max, max_dist_px=max_dist_px)
    det['fondo'] = _fondo(carpeta)          # puntas: imagen y fondo SIN balance (con balance los dedos se parten)
    ruta_t, ruta_p = carpeta / NOMBRE_TOQUES, carpeta / NOMBRE_PIXELES
    previas = leer_pixeles(ruta_p)
    historial = []
    for f in leer_toques(ruta_t):                     # semilla de la predicción con lo ya detectado
        p = previas.get(f['etiqueta'])
        if p and str(p.get('ok')) == '1':
            historial.append((centro_marcador(f, marcador_mm), [float(p['u']), float(p['v'])]))
    vistas = 0 if incluir_existentes else len(leer_toques(ruta_t))
    hechas = 0
    imprimir(f'Vigilando {ruta_t} (color {color}). Mueve el robot y guarda cal01, cal02... Ctrl-C para terminar.')
    try:
        while puntos is None or hechas < puntos:
            filas = leer_toques(ruta_t)
            if len(filas) <= vistas:
                time.sleep(sondeo_s)
                continue
            fila, vistas = filas[vistas], vistas + 1
            time.sleep(espera_s)
            for _ in range(2):
                cam_.siguiente()                      # descarta cuadros viejos del búfer
            crudo = np.median([cam_.siguiente() for _ in range(5)], axis=0).astype(np.uint8)
            et = fila['etiqueta']
            cv2.imwrite(str(carpeta / CARPETA_PNG / f'{et}.png'), crudo)
            r, motivo = _detectar_fila(fila, crudo if color == 'puntas' else _preparar(crudo, balance), det, historial, marcador_mm, res)
            _escribir_pixeles(ruta_p, [_fila_pixel(et, r, motivo)])
            hechas += 1
            imprimir(f'{et}: ' + (f'u={r[0]:.1f} v={r[1]:.1f} área={r[2]:.0f}' if r else f'SIN MARCA ({motivo})'))
    except KeyboardInterrupt:
        imprimir('Interrumpido.')
    finally:
        if camara is None:
            cam_.cerrar()
    return hechas


def redetectar(perfil, carpeta, color='rojo', hsv=None, marcador_mm=0., area_min=30, area_max=6000, max_dist_px=40., imprimir=print):
    """Repite la detección desde calib_robot/*.png (sin robot ni cámara) y reescribe calib_robot_pixeles.csv (queda .bak)."""
    carpeta = Path(carpeta)
    res = tuple(perfil['captura'].get('resolucion_px') or (640, 480))
    balance, det = _balance(perfil), dict(color=color, hsv=hsv, area_min=area_min, area_max=area_max, max_dist_px=max_dist_px)
    det['fondo'] = _fondo(carpeta)          # puntas: imagen y fondo SIN balance (con balance los dedos se parten)
    historial, filas_csv = [], []
    for fila in {f['etiqueta']: f for f in leer_toques(carpeta / NOMBRE_TOQUES)}.values():
        et = fila['etiqueta']
        crudo = cv2.imread(str(carpeta / CARPETA_PNG / f'{et}.png'), cv2.IMREAD_COLOR)
        if crudo is None:
            imprimir(f'{et}: sin PNG, se omite')
            continue
        r, motivo = _detectar_fila(fila, crudo if color == 'puntas' else _preparar(crudo, balance), det, historial, marcador_mm, res)
        filas_csv.append(_fila_pixel(et, r, motivo))
        imprimir(f'{et}: ' + (f'u={r[0]:.1f} v={r[1]:.1f} área={r[2]:.0f}' if r else f'SIN MARCA ({motivo})'))
    ruta = carpeta / NOMBRE_PIXELES
    if ruta.exists():
        shutil.copy2(ruta, ruta.with_name(ruta.name + '.bak'))
    _escribir_pixeles(ruta, filas_csv, nuevo=True)
    return len(filas_csv)


# --- CLI: brazo vision calibrar-robot ---------------------------------------------

def calibrar_robot(args):
    from .perfil import cargar
    perfil, base = cargar(args.perfil)
    if args.accion != 'resolver':
        det = dict(color=args.color, hsv=args.hsv, area_min=args.area_min, area_max=args.area_max)
    if args.accion == 'capturar':
        capturar(perfil, base, puntos=args.puntos, marcador_mm=args.marcador_mm, max_dist_px=args.max_dist_px,
                 incluir_existentes=args.incluir_existentes, **det)
        return 0
    if args.accion == 'redetectar':
        redetectar(perfil, base, marcador_mm=args.marcador_mm, max_dist_px=args.max_dist_px, **det)
        return 0
    res = tuple(perfil['captura'].get('resolucion_px') or (640, 480))
    try:
        cal, inf = resolver(base / NOMBRE_TOQUES, base / NOMBRE_PIXELES, args.z_cinta_mm, args.marcador_mm, args.reserva_cada, args.max_mm, res)
    except CalibracionRechazada as exc:
        print(tabla_texto(exc.tabla))
        _guardar_anotada(base, exc.tabla)
        raise
    print(tabla_texto(inf['tabla']))
    if inf.get('descartados'):
        print('Descartados por RANSAC (mal detectados): ' + ', '.join(inf['descartados']))
    c, e, d = inf['camara'], cal.errores, inf['discrepancia']
    print(f"Cámara: f={c.K[0, 0]:.1f} px, k1={c.dist[0]:+.4f}{'' if c.k1_libre else ' (fijo en 0: sin mejora clara o < 12 puntos)'}, rms {c.rms_px:.2f} px, "
          f"centro óptico (X, Y, Z) = ({c.centro_mm[0]:.0f}, {c.centro_mm[1]:.0f}, {c.centro_mm[2]:.0f}) mm")
    print(f"Ajuste: medio {e['ajuste_mm_medio']:.2f} mm, máx {e['ajuste_mm_max']:.2f} mm ({e['n_ajuste']} puntos). "
          f"Reserva: medio {e['reserva_mm_medio']:.2f} mm, máx {e['reserva_mm_max']:.2f} mm ({e['n_reserva']} puntos).")
    print(f"Modelo de cinta vs cámara completa en la región usada: máx {d['cinta']['max_mm']:.2f} mm en la cinta, "
          f"{d['caja_50mm']['max_mm']:.2f} mm a +50 mm (tapa de caja).")
    salida = args.salida if args.salida else base / NOMBRE_CALIBRACION
    print(f'Calibración {cal.estado.upper()} guardada en {cal.guardar(salida)}')
    print(f'Cámara completa en {guardar_camara(c, Path(salida).with_name(NOMBRE_CAMARA), {"z_cinta_mm": args.z_cinta_mm, "fecha": cal.fecha})}')
    _guardar_anotada(base, inf['tabla'])
    return 0


def _guardar_anotada(base, tabla):
    pngs = sorted((base / CARPETA_PNG).glob('*.png')) if (base / CARPETA_PNG).is_dir() else []
    img = cv2.imread(str(pngs[-1])) if pngs else None
    if img is None or not tabla or 'ur' not in tabla[0]:
        return
    cv2.imwrite(str(base / NOMBRE_RESULTADO), anotar_resultado(img, tabla))
    print(f'Imagen anotada (verde detectado, cruz reproyectado) en {base / NOMBRE_RESULTADO}')
