"""Calibración plana píxel → base_link sobre la cinta, paralaje y detección de cámara movida (puro)."""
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

NOMBRE_CALIBRACION = 'cinta_base.yaml'
NOMBRE_PUNTOS = 'puntos_cinta.csv'
NOMBRE_REFERENCIA = 'referencia_camara.png'
USOS = ('ajuste', 'reserva')
ESTADOS = ('provisional', 'medida')
CLAVES_ERRORES = ('ajuste_mm_medio', 'ajuste_mm_max', 'reserva_mm_medio', 'reserva_mm_max', 'n_ajuste', 'n_reserva')
MARGEN_CAMARA_MM = 100.
RESERVA_MAX_MM = 5.
MOVIMIENTO_MAX_PX = 3.
RESPUESTA_MIN = 0.05


def _num(v):
    return type(v) in (int, float) and math.isfinite(v)


def _vec(v, n, nombre):
    try:
        r = [float(x) for x in v]
    except (TypeError, ValueError):
        r = []
    if len(r) != n or not all(math.isfinite(x) for x in r):
        raise ValueError(f'{nombre} debe ser una lista de {n} números finitos')
    return r


class CalibracionRechazada(ValueError):
    """La calibración no cumple el criterio; `tabla` trae el detalle por punto para imprimirlo."""

    def __init__(self, mensaje, tabla=None):
        super().__init__(mensaje)
        self.tabla = tabla or []


class CalibracionCinta:
    """Homografía píxel → (X, Y) de base_link en mm sobre el plano de la cinta, más el centro óptico para el paralaje."""

    def __init__(self, estado, resolucion_px, H, z_cinta_mm, camara_mm, camara_xy_supuesta=True,
                 fecha='', notas='', errores=None):
        if estado not in ESTADOS:
            raise ValueError(f'estado debe ser uno de {ESTADOS}')
        if (not isinstance(resolucion_px, (list, tuple)) or len(resolucion_px) != 2
                or any(type(v) is not int or v <= 0 for v in resolucion_px)):
            raise ValueError('resolucion_px debe ser [ancho, alto] enteros positivos')
        try:
            Hm = np.array(H, float)
        except (TypeError, ValueError):
            raise ValueError('H debe ser una matriz numérica 3x3') from None
        if Hm.shape != (3, 3) or not np.isfinite(Hm).all():
            raise ValueError('H debe ser una matriz 3x3 de números finitos')
        if not np.isfinite(np.linalg.cond(Hm)) or np.linalg.cond(Hm) > 1e9 or abs(np.linalg.det(Hm)) < 1e-12:
            raise ValueError('H no es invertible')
        if not _num(z_cinta_mm):
            raise ValueError('z_cinta_mm debe ser un número finito')
        cam = _vec(camara_mm, 3, 'camara_mm')
        if cam[2] <= z_cinta_mm + MARGEN_CAMARA_MM:
            raise ValueError(f'camara_mm[2] ({cam[2]:g}) debe superar z_cinta_mm + {MARGEN_CAMARA_MM:g} mm')
        if type(camara_xy_supuesta) is not bool:
            raise ValueError('camara_xy_supuesta debe ser booleano')
        errores = {} if errores is None else errores
        if not isinstance(errores, dict) or set(errores) - set(CLAVES_ERRORES) or not all(_num(v) for v in errores.values()):
            raise ValueError(f'errores debe ser un mapa numérico con claves de {CLAVES_ERRORES}')
        if estado == 'medida' and (errores.get('n_reserva', 0) < 2 or 'reserva_mm_max' not in errores):
            raise ValueError("una calibración 'medida' necesita errores de al menos 2 puntos de reserva")
        self.estado, self.resolucion_px = estado, [int(v) for v in resolucion_px]
        self.H, self.z_cinta_mm, self.camara_mm = Hm / Hm[2, 2] if abs(Hm[2, 2]) > 1e-12 else Hm, float(z_cinta_mm), np.array(cam)
        self.camara_xy_supuesta = camara_xy_supuesta
        self.fecha, self.notas, self.errores = str(fecha), str(notas), dict(errores)
        self.Hi = np.linalg.inv(self.H)

    # --- Geometría -----------------------------------------------------------
    def _k(self, z):
        """Factor (Cz − z)/(Cz − z_cinta); z debe quedar bajo la cámara."""
        z = np.asarray(z, float)
        d = self.camara_mm[2] - z
        if np.any(d <= 1.):
            raise ValueError('hay puntos a la altura de la cámara o por encima')
        return d / (self.camara_mm[2] - self.z_cinta_mm)

    def pixel_a_base(self, uv, z_mm=None):
        """(u, v) → (X, Y) mm de un punto real a altura z_mm (por defecto el plano de la cinta). Vectorizada."""
        uv = np.asarray(uv, float)
        h = np.concatenate([uv, np.ones(uv.shape[:-1] + (1,))], -1) @ self.H.T
        p0 = h[..., :2] / h[..., 2:3]
        z = self.z_cinta_mm if z_mm is None else z_mm
        k = np.asarray(self._k(z), float)[..., None]
        c = self.camara_mm[:2]
        return c + (p0 - c) * k

    def en_plano(self, z_mm, nota=''):
        """La MISMA cámara con la homografía referida a otra altura de cinta (corrige z_cinta sin recalibrar)."""
        w, h = self.resolucion_px
        uv = np.array([[0., 0.], [w, 0.], [w, h], [0., h]])
        H = cv2.getPerspectiveTransform(uv.astype(np.float32), self.pixel_a_base(uv, z_mm).astype(np.float32))
        d = self.a_dict()
        d.update(H=H.tolist(), z_cinta_mm=float(z_mm), notas=(str(d.get('notas') or '') + (' ' + nota if nota else '')).strip())
        return type(self).desde_dict(d)

    def base_a_pixel(self, xyz):
        """(X, Y, Z) mm de base → (u, v) píxeles; inversa exacta de pixel_a_base. Vectorizada."""
        xyz = np.asarray(xyz, float)
        k = np.asarray(self._k(xyz[..., 2]), float)[..., None]
        c = self.camara_mm[:2]
        p0 = c + (xyz[..., :2] - c) / k
        h = np.concatenate([p0, np.ones(p0.shape[:-1] + (1,))], -1) @ self.Hi.T
        return h[..., :2] / h[..., 2:3]

    # --- Archivo -------------------------------------------------------------
    def a_dict(self):
        return {'estado': self.estado, 'resolucion_px': list(self.resolucion_px),
                'H': [[float(v) for v in fila] for fila in self.H], 'z_cinta_mm': self.z_cinta_mm,
                'camara_mm': [float(v) for v in self.camara_mm], 'camara_xy_supuesta': self.camara_xy_supuesta,
                'fecha': self.fecha, 'notas': self.notas,
                'errores': {k: (int(v) if k.startswith('n_') else float(v)) for k, v in self.errores.items()}}

    @classmethod
    def desde_dict(cls, d):
        claves = {'estado', 'resolucion_px', 'H', 'z_cinta_mm', 'camara_mm', 'camara_xy_supuesta', 'fecha', 'notas', 'errores'}
        if not isinstance(d, dict) or set(d) - claves or not {'estado', 'resolucion_px', 'H', 'z_cinta_mm', 'camara_mm'} <= set(d):
            raise ValueError('la calibración de cinta debe ser un mapa con estado, resolucion_px, H, z_cinta_mm y camara_mm')
        return cls(**d)

    @classmethod
    def cargar(cls, ruta):
        ruta = Path(ruta)
        try:
            return cls.desde_dict(yaml.safe_load(ruta.read_text(encoding='utf-8')))
        except (ValueError, TypeError) as exc:
            raise ValueError(f'{ruta}: {exc}') from exc

    def guardar(self, ruta):
        """Escritura atómica; si ya existía queda copia .bak (nunca se sobrescribe sin respaldo)."""
        ruta = Path(ruta)
        if ruta.exists():
            shutil.copy2(ruta, ruta.with_name(ruta.name + '.bak'))
        tmp = ruta.with_name(ruta.name + '.tmp')
        tmp.write_text(yaml.safe_dump(self.a_dict(), allow_unicode=True, default_flow_style=None, sort_keys=False), encoding='utf-8')
        os.replace(tmp, ruta)
        return ruta


# --- Construcción -------------------------------------------------------------

def _centro_xy(H, resolucion_px, camara_xy_mm):
    if camara_xy_mm is not None:
        return _vec(camara_xy_mm, 2, 'camara_xy_mm'), False
    c = np.array([resolucion_px[0] / 2, resolucion_px[1] / 2, 1.]) @ np.asarray(H).T
    return [float(c[0] / c[2]), float(c[1] / c[2])], True


def _colineales(p, tol=0.02):
    """True si los puntos (N, 2) caen casi en una recta (cociente de valores singulares)."""
    q = np.asarray(p, float) - np.mean(p, 0)
    s = np.linalg.svd(q, compute_uv=False)
    return s[0] <= 0 or s[1] / s[0] < tol


def _tres_colineales(p, tol=0.02):
    from itertools import combinations
    return any(_colineales(np.array(t), tol) for t in combinations(p, 3))


def calibrar(puntos, z_cinta, altura_camara, resolucion_px=(640, 480), camara_xy_mm=None, max_mm=RESERVA_MAX_MM,
             notas='', fecha=None):
    """Ajusta H por mínimos cuadrados con (u, v, X, Y, uso) sobre el plano de la cinta.

    altura_camara es la Z del centro óptico en base_link (mm). Devuelve CalibracionCinta 'medida' solo si
    hay >= 2 reservas y el peor error de reserva es <= max_mm; si no, CalibracionRechazada con la tabla.
    """
    filas = []
    for p in puntos:
        if len(p) != 5 or p[4] not in USOS or not all(_num(float(v)) for v in p[:4]):
            raise ValueError(f'punto inválido {p!r}: se espera (u, v, X, Y, ajuste|reserva) con números finitos')
        filas.append((float(p[0]), float(p[1]), float(p[2]), float(p[3]), p[4]))
    aj = [f for f in filas if f[4] == 'ajuste']
    rs = [f for f in filas if f[4] == 'reserva']
    if len(aj) < 4:
        raise ValueError(f'faltan puntos de ajuste: hay {len(aj)}, se necesitan al menos 4')
    if len(rs) < 2:
        raise ValueError(f'faltan puntos de reserva: hay {len(rs)}, se necesitan al menos 2 para validar')
    uv_aj = np.array([f[:2] for f in aj])
    if _colineales(uv_aj) or _colineales([f[2:4] for f in aj]) or (len(aj) == 4 and _tres_colineales(uv_aj)):
        raise ValueError('los puntos de ajuste son colineales (o casi): repártelos por toda la cinta')
    H, _ = cv2.findHomography(uv_aj, np.array([f[2:4] for f in aj]), 0)
    if H is None or not np.isfinite(H).all():
        raise ValueError('no se pudo calcular la homografía con esos puntos')
    centro, supuesta = _centro_xy(H, resolucion_px, camara_xy_mm)

    def predecir(f):
        v = H @ np.array([f[0], f[1], 1.])
        return v[:2] / v[2]
    tabla, err = [], {'ajuste': [], 'reserva': []}
    for f in filas:
        pr = predecir(f)
        e = float(np.hypot(pr[0] - f[2], pr[1] - f[3]))
        err[f[4]].append(e)
        tabla.append({'uso': f[4], 'u': f[0], 'v': f[1], 'X': f[2], 'Y': f[3], 'Xc': float(pr[0]), 'Yc': float(pr[1]), 'error_mm': e})
    errores = {'ajuste_mm_medio': float(np.mean(err['ajuste'])), 'ajuste_mm_max': float(np.max(err['ajuste'])),
               'reserva_mm_medio': float(np.mean(err['reserva'])), 'reserva_mm_max': float(np.max(err['reserva'])),
               'n_ajuste': len(aj), 'n_reserva': len(rs)}
    if errores['reserva_mm_max'] > max_mm:
        raise CalibracionRechazada(f'el error de reserva {errores["reserva_mm_max"]:.2f} mm supera el máximo de {max_mm:g} mm; '
                                   'revisa los puntos o añade más de ajuste', tabla)
    cal = CalibracionCinta('medida', list(resolucion_px), H, z_cinta, [centro[0], centro[1], altura_camara], supuesta,
                           fecha or time.strftime('%Y-%m-%dT%H:%M:%S'), notas, errores)
    cal.tabla = tabla
    return cal


def provisional(ancla_px, ancla_base_mm, mm_por_px, angulo_cinta_deg, z_cinta_mm, altura_camara_mm,
                resolucion_px=(640, 480), camara_xy_mm=None, notas='', fecha=None):
    """H por semejanza (estado 'provisional': bloquea el envío al robot real).

    X = X0 − s·((u−u0)cosα + (v−v0)senα);  Y = Y0 + s·(−(u−u0)senα + (v−v0)cosα).
    """
    u0, v0 = _vec(ancla_px, 2, 'ancla_px')
    x0, y0 = _vec(ancla_base_mm, 2, 'ancla_base_mm')
    if not _num(mm_por_px) or mm_por_px <= 0 or not _num(angulo_cinta_deg):
        raise ValueError('mm_por_px debe ser > 0 y angulo_cinta_deg finito')
    s, a = float(mm_por_px), math.radians(angulo_cinta_deg)
    c, sn = math.cos(a), math.sin(a)
    A = np.array([[-s * c, -s * sn, 0.], [-s * sn, s * c, 0.], [0., 0., 1.]])
    T0 = np.array([[1., 0., x0], [0., 1., y0], [0., 0., 1.]])
    T1 = np.array([[1., 0., -u0], [0., 1., -v0], [0., 0., 1.]])
    H = T0 @ A @ T1
    centro, supuesta = _centro_xy(H, resolucion_px, camara_xy_mm)
    return CalibracionCinta('provisional', list(resolucion_px), H, z_cinta_mm, [centro[0], centro[1], altura_camara_mm],
                            supuesta, fecha or time.strftime('%Y-%m-%dT%H:%M:%S'), notas, {})


# --- Puntos de calibración (CSV u,v,X,Y,uso) --------------------------------

def leer_puntos(ruta):
    ruta = Path(ruta)
    if not ruta.is_file():
        return []
    filas = []
    texto = [l for l in ruta.read_text(encoding='utf-8').splitlines() if l.strip() and not l.lstrip().startswith('#')]
    for n, f in enumerate(csv.DictReader(texto), 2):
        try:
            filas.append((float(f['u']), float(f['v']), float(f['X']), float(f['Y']), f['uso'].strip()))
        except (KeyError, TypeError, ValueError, AttributeError):
            raise ValueError(f'{ruta}: fila {n} inválida (columnas u,v,X,Y,uso)') from None
        if filas[-1][4] not in USOS or not all(math.isfinite(v) for v in filas[-1][:4]):
            raise ValueError(f'{ruta}: fila {n} inválida (uso ajuste|reserva, números finitos)')
    return filas


def agregar_punto(ruta, u, v, x, y, uso):
    """Añade una fila a puntos_cinta.csv (crea el archivo con su cabecera)."""
    if uso not in USOS or not all(_num(float(t)) for t in (u, v, x, y)):
        raise ValueError('punto inválido: números finitos y uso ajuste|reserva')
    ruta = Path(ruta)
    nuevo = not ruta.exists()
    with ruta.open('a', encoding='utf-8', newline='') as f:
        w = csv.writer(f)
        if nuevo:
            w.writerow(['u', 'v', 'X', 'Y', 'uso'])
        w.writerow([round(float(u), 1), round(float(v), 1), round(float(x), 2), round(float(y), 2), uso])


# --- Cámara movida -------------------------------------------------------------

def mascara_exclusion(forma, poligono_px, dilatacion_px=30):
    """Banda del recuadro CW extendida a todo el ancho y dilatada (255 = se ignora)."""
    alto, ancho = forma[:2]
    ys = [p[1] for p in poligono_px]
    m = np.zeros((alto, ancho), np.uint8)
    y0, y1 = max(0, int(min(ys) - dilatacion_px)), min(alto, int(max(ys) + dilatacion_px) + 1)
    m[y0:y1, :] = 255
    return m


@dataclass(frozen=True)
class ResultadoMovimiento:
    desplazamiento_px: float
    dx: float
    dy: float
    respuesta: float
    movida: bool
    fiable: bool = True        # False: la parte fija casi no tiene textura y la correlación no es creíble


class DetectorMovimiento:
    """Compara la parte fija de la imagen con la referencia (correlación de fase a media resolución, < 10 ms)."""

    def __init__(self, ref_gris, mascara_excluida, umbral_px=MOVIMIENTO_MAX_PX, respuesta_min=RESPUESTA_MIN):
        ref = np.asarray(ref_gris)
        if ref.ndim != 2 or ref.shape != np.asarray(mascara_excluida).shape:
            raise ValueError('la referencia debe ser gris y de la misma forma que la máscara')
        self.umbral, self.respuesta_min = float(umbral_px), float(respuesta_min)
        self.forma = ref.shape
        self.fijo = cv2.resize((np.asarray(mascara_excluida) == 0).astype(np.uint8), None, fx=.5, fy=.5, interpolation=cv2.INTER_NEAREST) > 0
        if self.fijo.mean() < 0.2:
            raise ValueError('la zona fija es menos del 20 % de la imagen: reduce la exclusión')
        h, w = self.fijo.shape
        self.ventana = cv2.createHanningWindow((w, h), cv2.CV_32F)
        self.ref = self._preparar(ref)

    def _preparar(self, gris):
        a = cv2.resize(gris, (self.fijo.shape[1], self.fijo.shape[0]), interpolation=cv2.INTER_AREA).astype(np.float32)
        a -= a[self.fijo].mean()
        a[~self.fijo] = 0
        return a

    def medir(self, gris):
        if gris.shape != self.forma:
            raise ValueError(f'imagen {gris.shape[::-1]} distinta de la referencia {self.forma[::-1]}')
        (dx, dy), resp = cv2.phaseCorrelate(self.ref, self._preparar(gris), self.ventana)
        dx, dy = 2 * dx, 2 * dy
        d = math.hypot(dx, dy)
        fiable = resp >= self.respuesta_min
        return ResultadoMovimiento(d, dx, dy, float(resp), bool(fiable and d > self.umbral), bool(fiable))


# --- CLI: brazo vision calibrar-cinta ----------------------------------------

def _tabla(tabla):
    lineas = ['  #  uso      u      v       X       Y      X_aj    Y_aj   error mm']
    for i, f in enumerate(tabla, 1):
        lineas.append(f"{i:3d}  {f['uso']:<8s}{f['u']:6.1f} {f['v']:6.1f} {f['X']:8.1f}{f['Y']:8.1f}{f['Xc']:8.1f}{f['Yc']:8.1f}{f['error_mm']:9.2f}")
    return '\n'.join(lineas)


def calibrar_cinta(args):
    from .perfil import cargar
    perfil, base = cargar(args.perfil)
    res = perfil['captura'].get('resolucion_px') or [640, 480]
    salida = args.salida if args.salida else base / NOMBRE_CALIBRACION
    if bool(args.puntos) == bool(args.provisional):
        raise ValueError('usa --puntos o --provisional (uno solo)')
    if args.puntos:
        if args.z_cinta_mm is None or args.altura_camara_mm is None:
            raise ValueError('--puntos requiere --z-cinta-mm y --altura-camara-mm')
        puntos = leer_puntos(args.puntos)
        try:
            cal = calibrar(puntos, args.z_cinta_mm, args.altura_camara_mm, res, args.camara_xy_mm, args.max_mm)
        except CalibracionRechazada as exc:
            print(_tabla(exc.tabla))
            raise
    else:
        datos = yaml.safe_load(Path(args.provisional).read_text(encoding='utf-8'))
        claves = {'ancla_px', 'ancla_base_mm', 'mm_por_px', 'angulo_cinta_deg', 'z_cinta_mm', 'altura_camara_mm', 'camara_xy_mm', 'notas'}
        if not isinstance(datos, dict) or set(datos) - claves or not claves - {'camara_xy_mm', 'notas'} <= set(datos):
            raise ValueError(f'{args.provisional} debe ser un mapa con {sorted(claves)} (camara_xy_mm y notas opcionales)')
        cal = provisional(datos['ancla_px'], datos['ancla_base_mm'], datos['mm_por_px'], datos['angulo_cinta_deg'],
                          datos['z_cinta_mm'], datos['altura_camara_mm'], res, datos.get('camara_xy_mm'), datos.get('notas', ''))
    if getattr(cal, 'tabla', None):
        print(_tabla(cal.tabla))
        e = cal.errores
        print(f"Ajuste: medio {e['ajuste_mm_medio']:.2f} mm, máx {e['ajuste_mm_max']:.2f} mm ({e['n_ajuste']} puntos). "
              f"Reserva: medio {e['reserva_mm_medio']:.2f} mm, máx {e['reserva_mm_max']:.2f} mm ({e['n_reserva']} puntos).")
    ruta = cal.guardar(salida)
    print(f'Calibración {cal.estado.upper()} guardada en {ruta}')
    if cal.estado == 'provisional':
        print('AVISO: provisional (no medida): bloquea el envío al robot real hasta calibrar con puntos.')
    if cal.camara_xy_supuesta:
        print('AVISO: la posición XY de la cámara es supuesta (proyección del centro de la imagen); mídela con --camara-xy-mm.')
    if args.imagen:
        img = cv2.imread(str(args.imagen), cv2.IMREAD_COLOR)
        if img is None or list(img.shape[1::-1]) != cal.resolucion_px:
            raise ValueError(f'--imagen debe ser una imagen legible de {cal.resolucion_px[0]}x{cal.resolucion_px[1]}')
        dest = base / NOMBRE_REFERENCIA
        if dest.exists():
            shutil.copy2(dest, dest.with_name(dest.name + '.bak'))
        tmp = dest.with_name('.' + dest.name + '.tmp.png')
        cv2.imwrite(str(tmp), img)
        os.replace(tmp, dest)
        print(f'Referencia de cámara fija en {dest}')
    return 0
