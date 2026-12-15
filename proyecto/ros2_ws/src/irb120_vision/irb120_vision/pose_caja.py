"""Pose de una caja en base_link por silueta, objetivo de agarre y motivos de bloqueo (puro, sin ROS)."""
from dataclasses import dataclass
import math

import cv2
import numpy as np

CAJAS_DEFECTO = [{'nombre': 'cubo_50', 'dimensiones_mm': [50, 50, 50]}]
IOU_MIN = 0.70
EDAD_MAX_S = 1.0
TOL_CUADRADA = 0.05
MARGEN_RECORTE = 30


def _num(v):
    return type(v) in (int, float) and math.isfinite(v)


# --- Catálogo -----------------------------------------------------------------

@dataclass(frozen=True)
class Caja:
    nombre: str
    largo: float
    ancho: float
    alto: float

    def __post_init__(self):
        if not isinstance(self.nombre, str) or not self.nombre.strip():
            raise ValueError('caja: falta el nombre')
        if not all(_num(v) and v > 0 for v in (self.largo, self.ancho, self.alto)):
            raise ValueError(f'caja {self.nombre}: dimensiones_mm deben ser tres números > 0')

    @property
    def dims(self):
        return (float(self.largo), float(self.ancho), float(self.alto))


def cajas_desde_perfil(perfil):
    """Lista `cajas:` del perfil (nombre, dimensiones_mm [largo, ancho, alto]); por defecto un cubo de 50 mm."""
    lista = perfil.get('cajas')
    lista = CAJAS_DEFECTO if lista is None else lista
    if not isinstance(lista, list) or not lista:
        raise ValueError('cajas debe ser una lista no vacía')
    cajas = []
    for c in lista:
        if not isinstance(c, dict) or set(c) != {'nombre', 'dimensiones_mm'}:
            raise ValueError('cada caja debe ser un mapa con nombre y dimensiones_mm')
        d = c['dimensiones_mm']
        if not isinstance(d, (list, tuple)) or len(d) != 3:
            raise ValueError(f"caja {c['nombre']}: dimensiones_mm debe tener [largo, ancho, alto]")
        cajas.append(Caja(c['nombre'], *d))
    if len({c.nombre for c in cajas}) != len(cajas):
        raise ValueError('hay nombres de caja repetidos')
    return cajas


@dataclass(frozen=True)
class PoseCaja:
    nombre: str
    dims_mm: tuple              # (largo, ancho, alto)
    centro_base_mm: tuple       # centro geométrico (X, Y, Z) en base_link
    z_tapa_mm: float
    yaw_deg: float              # del eje «largo» respecto a X de base, en (−módulo/2, módulo/2]
    modulo_yaw: int             # 90 si la base es cuadrada (±5 %), si no 180
    iou: float
    tamano_estimado: bool
    hipotesis: str = ''         # completa | tapa | minarea


def _envolver(a, modulo):
    a = (a + modulo / 2) % modulo - modulo / 2
    return modulo / 2 if a == -modulo / 2 else a


def _modulo(largo, ancho):
    return 90 if abs(largo - ancho) <= TOL_CUADRADA * max(largo, ancho) else 180


def esquinas_caja(calib, centro_xy, yaw_deg, dims, z_cinta=None):
    """Las 8 esquinas proyectadas (8, 2) píxeles: primero la base (z cinta), luego la tapa."""
    l, a, h = dims
    z0 = calib.z_cinta_mm if z_cinta is None else z_cinta
    t = math.radians(yaw_deg)
    c, s = math.cos(t), math.sin(t)
    off = np.array([[sx * l / 2, sy * a / 2] for sx in (-1, 1) for sy in (-1, 1)])
    xy = np.asarray(centro_xy) + off @ np.array([[c, s], [-s, c]])
    pts = np.concatenate([np.c_[xy, np.full(4, z0)], np.c_[xy, np.full(4, z0 + h)]])
    return calib.base_a_pixel(pts)


# --- Ajuste por silueta ----------------------------------------------------------

class _Ajuste:
    """Ajusta X, Y y yaw de una caja a una silueta detectada; todo con numpy mínimo para ir rápido."""

    def __init__(self, calib, contorno):
        self.cal = calib
        self.Hi, self.H = calib.Hi, calib.H
        self.C = calib.camara_mm[:2]
        self.Cz, self.zc = float(calib.camara_mm[2]), calib.z_cinta_mm
        cnt = np.rint(np.asarray(contorno)).astype(np.int32).reshape(-1, 1, 2)
        x, y, w, h = cv2.boundingRect(cnt)
        self.ox, self.oy = x - MARGEN_RECORTE, y - MARGEN_RECORTE
        self.forma = (h + 2 * MARGEN_RECORTE, w + 2 * MARGEN_RECORTE)
        self.det = np.zeros(self.forma, np.uint8)
        cv2.fillPoly(self.det, [cnt - [self.ox, self.oy]], 1)
        self.n_det = int(self.det.sum())
        m = cv2.moments(self.det, binaryImage=True)
        self.c_det = np.array([m['m10'] / m['m00'] + self.ox, m['m01'] / m['m00'] + self.oy])

    def px_a_xy(self, uv, z):
        h = self.H @ np.array([uv[0], uv[1], 1.])
        p0 = h[:2] / h[2]
        return self.C + (p0 - self.C) * (self.Cz - self.zc) / (self.Cz - z)

    def preparar(self, caja, hip):
        """Precalcula lo que no depende de X, Y ni yaw para una caja e hipótesis."""
        l, a, h = caja.dims
        off = np.array([[sx * l / 2, sy * a / 2] for sx in (-1, 1) for sy in (-1, 1)])
        z_alto = self.zc + h
        if hip == 'completa':
            zs, offs, zref = np.r_[np.full(4, self.zc), np.full(4, z_alto)], np.vstack([off, off]), self.zc + h / 2
        else:
            zs, offs, zref = np.full(4, z_alto), off, z_alto
        k = ((self.Cz - self.zc) / (self.Cz - zs))[:, None]
        return {'offs': offs, 'k': k, 'zref': zref, 'objetivo': self.px_a_xy(self.c_det, zref)}

    def casco(self, pre, xy, yaw):
        t = math.radians(yaw)
        c, s = math.cos(t), math.sin(t)
        P = xy + pre['offs'] @ np.array([[c, s], [-s, c]])
        Q = self.C * (1 - pre['k']) + pre['k'] * P
        h = Q @ self.Hi[:, :2].T + self.Hi[:, 2]
        return cv2.convexHull((h[:, :2] / h[:, 2:3]).astype(np.float32))

    def iou(self, casco):
        im = np.zeros(self.forma, np.uint8)
        pts = np.rint((casco.reshape(-1, 2) - [self.ox, self.oy]) * 16).astype(np.int32)
        cv2.fillConvexPoly(im, pts, 1, cv2.LINE_8, 4)
        inter = int(np.count_nonzero(im & self.det))
        union = int(np.count_nonzero(im)) + self.n_det - inter
        return inter / union if union else 0.

    def evaluar(self, pre, yaw, xy, iteraciones):
        for _ in range(iteraciones):
            m = cv2.moments(self.casco(pre, xy, yaw))
            c = (m['m10'] / m['m00'], m['m01'] / m['m00']) if m['m00'] else self.c_det
            xy = xy + pre['objetivo'] - self.px_a_xy(c, pre['zref'])
        return self.iou(self.casco(pre, xy, yaw)), xy

    def mejor(self, caja, modulo, iter_final=5):
        """(iou, xy, yaw, hipótesis) de la mejor hipótesis de silueta para esta caja."""
        mitad = modulo // 2
        mejores = {}
        for hip in ('completa', 'tapa'):
            pre = self.preparar(caja, hip)
            xy, resultados = pre['objetivo'], {}
            for yaw in range(-mitad, mitad, 5):
                resultados[yaw] = self.evaluar(pre, yaw, xy, 2)
                xy = resultados[yaw][1]
            y0 = max(resultados, key=lambda y: resultados[y][0])
            mejores[hip] = (resultados[y0][0], y0, pre, resultados)
        hip = max(mejores, key=lambda h: mejores[h][0])
        _, y0, pre, resultados = mejores[hip]
        xy = resultados[y0][1]
        fino = {y0: resultados[y0]}
        for yaw in range(y0 - 4, y0 + 5):
            if yaw != y0:
                fino[yaw] = self.evaluar(pre, yaw, xy, 2)
        yb = max(fino, key=lambda y: fino[y][0])
        iou, xy = self.evaluar(pre, yb, fino[yb][1], iter_final)
        return iou, xy, _envolver(float(yb), modulo), hip


def estimar_pose(resultado_cw, calib, cajas=None):
    """Pose de la caja a partir del contorno detectado; gana la caja del catálogo con mayor IoU de siluetas."""
    cajas = [Caja('cubo_50', 50, 50, 50)] if cajas is None else list(cajas)
    if not cajas:
        raise ValueError('el catálogo de cajas está vacío')
    if resultado_cw is None or resultado_cw.contorno is None or len(resultado_cw.contorno) < 3:
        raise ValueError('el resultado no trae contorno')
    aj = _Ajuste(calib, resultado_cw.contorno)
    mejor = None
    for caja in cajas:
        r = aj.mejor(caja, _modulo(caja.largo, caja.ancho))
        if mejor is None or r[0] > mejor[1][0]:
            mejor = (caja, r)
    caja, (iou, xy, yaw, hip) = mejor
    if iou >= IOU_MIN:
        return PoseCaja(caja.nombre, caja.dims, (float(xy[0]), float(xy[1]), calib.z_cinta_mm + caja.alto / 2),
                        calib.z_cinta_mm + caja.alto, float(yaw), _modulo(caja.largo, caja.ancho), float(iou), False, hip)
    # El modelo no explica la silueta: lados medidos a la altura de la tapa (solo informativo; bloquea el envío).
    alto = cajas[0].alto
    z_tapa = calib.z_cinta_mm + alto
    rect = cv2.minAreaRect(np.asarray(resultado_cw.contorno, np.float32).reshape(-1, 1, 2))
    q = calib.pixel_a_base(cv2.boxPoints(rect), z_tapa)
    lados = [float(np.hypot(*(q[(i + 1) % 4] - q[i]))) for i in range(2)]
    i_largo = 0 if lados[0] >= lados[1] else 1
    d = q[(i_largo + 1) % 4] - q[i_largo]
    largo, ancho = max(lados), min(lados)
    mod = _modulo(largo, ancho)
    c = q.mean(0)
    return PoseCaja('estimada', (largo, ancho, float(alto)), (float(c[0]), float(c[1]), calib.z_cinta_mm + alto / 2), z_tapa,
                    float(_envolver(math.degrees(math.atan2(d[1], d[0])), mod)), mod, float(iou), True, 'minarea')


class SuavizadorPose:
    """Mediana de las últimas N poses de la misma pasada (id); se reinicia al cambiar el id."""

    def __init__(self, n=5):
        if type(n) is not int or n < 1:
            raise ValueError('n debe ser un entero >= 1')
        self.n, self.id, self.poses = n, None, []

    def reiniciar(self):
        self.id, self.poses = None, []

    def actualizar(self, pose, id_pasada):
        if id_pasada != self.id:
            self.id, self.poses = id_pasada, []
        self.poses.append(pose)
        self.poses = self.poses[-self.n:]
        ult = self.poses[-1]
        if len(self.poses) == 1:
            return ult
        med = lambda xs: float(np.median(xs))
        mod = ult.modulo_yaw
        fase = np.radians([p.yaw_deg for p in self.poses]) * 360 / mod
        ref = math.atan2(np.sin(fase).sum(), np.cos(fase).sum())
        dif = np.angle(np.exp(1j * (fase - ref)))
        yaw = _envolver(math.degrees(ref + float(np.median(dif))) * mod / 360, mod)
        c = tuple(med([p.centro_base_mm[i] for p in self.poses]) for i in range(3))
        return PoseCaja(ult.nombre, ult.dims_mm, c, med([p.z_tapa_mm for p in self.poses]), float(yaw), mod,
                        med([p.iou for p in self.poses]), ult.tamano_estimado, ult.hipotesis)


TCP_DESDE_BRIDA_MM = 150.          # TCP del proyecto (Hito 2)
PUNTA_MEDIA_X_MM, PUNTA_MEDIA_Y_MM = 10., 36.6   # medio tamaño de las dos puntas abiertas (CAD): x, y de la herramienta


# --- Agarre ----------------------------------------------------------------------

@dataclass
class ConfigAgarre:
    aproximacion_mm: float = 80.
    profundidad_mm: float = 25.
    holgura_cinta_mm: float = 15.
    rpy_deg: tuple = (180., 0., 0.)
    inclinaciones_deg: tuple = (0.,)
    desfase_yaw_deg: float = 0.      # giro de la herramienta respecto al eje de cierre (0 = sin medir)
    pinza_cerrada_mm: float = 49.
    pinza_abierta_mm: float = 60.
    margen_cierre_mm: float = 2.
    # 15/12: la pinza cerrada mide 49 y el cubo real de 50 mm debe caber: ancho >= cerrada + este margen (1 mm).
    margen_cerrada_mm: float = 1.
    # Puntas de los dedos según el CAD de la pinza (Gripper.rar), desde la brida; PENDIENTE medirlo en el robot.
    # El TCP del proyecto está a 150 mm: las puntas bajan más que el TCP y hay que descontarlo.
    punta_desde_brida_mm: float = 168.
    # Medio de los dedos respecto del eje del TCP, en x, y de la herramienta (mm). 12/12, robot real: (−0,03; 1,71),
    # hallado bajando entre dos roces (a3 y c3) con el cubo de 50 mm; sin él un dedo pisa el borde (holgura ~1 mm).
    desfase_dedos_mm: tuple = (0., 0.)
    # True: la inclinación se hace alrededor de la línea de los dedos (y de la herramienta), que queda horizontal y
    # paralela a la normal de las caras de la caja; False: alrededor de la horizontal perpendicular a la radial (12/12:
    # con la caja girada 45° los dedos quedaban ~4° fuera de las caras y uno más bajo que el otro).
    inclinar_sobre_dedos: bool = False
    referencia_grados: tuple = (0., 0., 0., 0., 0., 0.)   # solo ordena ramas del IK; no cambia la alcanzabilidad

    def __post_init__(self):
        for n in ('aproximacion_mm', 'profundidad_mm', 'holgura_cinta_mm', 'pinza_cerrada_mm', 'pinza_abierta_mm', 'margen_cierre_mm', 'margen_cerrada_mm',
                  'punta_desde_brida_mm', 'desfase_yaw_deg'):
            if not _num(getattr(self, n)) or (n != 'desfase_yaw_deg' and getattr(self, n) < 0):
                raise ValueError(f'agarre.{n} debe ser un número finito' + ('' if n == 'desfase_yaw_deg' else ' >= 0'))
        for n, k in (('rpy_deg', 3), ('referencia_grados', 6), ('desfase_dedos_mm', 2)):
            v = getattr(self, n)
            if not isinstance(v, (list, tuple)) or len(v) != k or not all(_num(x) for x in v):
                raise ValueError(f'agarre.{n} debe ser una lista de {k} números')
            setattr(self, n, tuple(float(x) for x in v))
        if not isinstance(self.inclinar_sobre_dedos, bool):
            raise ValueError('agarre.inclinar_sobre_dedos debe ser true o false')
        inc = self.inclinaciones_deg
        if not isinstance(inc, (list, tuple)) or not inc or not all(_num(x) and abs(x) <= 80 for x in inc):
            raise ValueError('agarre.inclinaciones_deg debe ser una lista no vacía de ángulos (|a| <= 80)')
        self.inclinaciones_deg = tuple(float(x) for x in inc)
        if self.pinza_cerrada_mm >= self.pinza_abierta_mm - self.margen_cierre_mm:
            raise ValueError('agarre: la pinza abierta menos el margen debe superar la cerrada')

    @classmethod
    def desde_perfil(cls, perfil):
        d = perfil.get('agarre')
        d = {} if d is None else d
        if not isinstance(d, dict):
            raise ValueError('la sección agarre del perfil debe ser un mapa')
        validas = set(cls.__dataclass_fields__)
        if set(d) - validas:
            raise ValueError(f'claves desconocidas en agarre: {sorted(set(d) - validas)}')
        return cls(**d)


@dataclass(frozen=True)
class Agarre:
    pose_aproximacion: tuple
    pose_agarre: tuple
    alcanzable_aprox: bool
    alcanzable_agarre: bool
    veredicto_aprox: str
    veredicto_agarre: str
    cabe_en_pinza: bool
    ancho_cierre_mm: float
    inclinacion_deg: float
    yaw_tcp_deg: float
    z_limitada: bool = False
    aviso: str = ''
    motivo_cabe: str = ''

    @property
    def alcanzable(self):
        return self.alcanzable_aprox and self.alcanzable_agarre


def _rpy_a_R(roll, pitch, yaw):
    r, p, y = (math.radians(v) for v in (roll, pitch, yaw))
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    return _Rz(y) @ Ry @ Rx


def _Rz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def _R_a_rpy(R):
    p = -math.asin(max(-1., min(1., R[2, 0])))
    if abs(math.cos(p)) > 1e-8:
        r, y = math.atan2(R[2, 1], R[2, 2]), math.atan2(R[1, 0], R[0, 0])
    else:
        r, y = 0., math.atan2(-R[0, 1], R[1, 1])
    v = [round(math.degrees(t), 6) for t in (r, p, y)]
    return tuple(180. if t == -180. else t + 0. for t in v)


def _rodrigues(eje, ang):
    k = np.asarray(eje, float)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def _dist_ang(a, b):
    return abs((a - b + 180) % 360 - 180)


def orientacion_tcp(cfg, yaw_deg, x, y, inclinacion_deg):
    """rpy del TCP: Rz(yaw) · R(cfg.rpy) y luego inclinación hacia afuera (en el plano vertical radial o, con
    cfg.inclinar_sobre_dedos, alrededor de la línea de los dedos, que así queda horizontal y alineada con la caja)."""
    R = _Rz(math.radians(yaw_deg)) @ _rpy_a_R(*cfg.rpy_deg)
    if inclinacion_deg and getattr(cfg, 'inclinar_sobre_dedos', False):
        eje = R[:, 1] / np.linalg.norm(R[:, 1])          # línea de cierre de los dedos (horizontal con la pinza vertical)
        radial = np.array([x, y, 0.]) / (math.hypot(x, y) or 1.)
        candidatas = [_rodrigues(tuple(eje), sg * math.radians(inclinacion_deg)) @ R for sg in (1., -1.)]
        # la que lleva las puntas (eje z de la herramienta, hacia abajo) hacia afuera de la base
        R = max(candidatas, key=lambda M: float(M[:, 2] @ radial))
        return _R_a_rpy(R)
    if inclinacion_deg:
        phi = math.atan2(y, x)
        R = _rodrigues((-math.sin(phi), math.cos(phi), 0.), -math.radians(inclinacion_deg)) @ R
    return _R_a_rpy(R)


def tcp_para_puntas(cfg, x, y, z_punta, rpy):
    """TCP que deja el centro de las puntas sobre (x, y) y su esquina más baja a z_punta."""
    R = _rpy_a_R(*rpy)
    extra = cfg.punta_desde_brida_mm - TCP_DESDE_BRIDA_MM
    dx, dy = cfg.desfase_dedos_mm
    esquinas = [R @ np.array([dx + sx * PUNTA_MEDIA_X_MM, dy + sy * PUNTA_MEDIA_Y_MM, extra]) for sx in (-1, 1) for sy in (-1, 1)]
    centro = R @ np.array([dx, dy, extra])
    return float(x - centro[0]), float(y - centro[1]), float(z_punta - min(e[2] for e in esquinas))


def cabe_en_pinza(cfg, ancho_mm):
    """→ (cabe, motivo): pinza_cerrada + margen_cerrada <= ancho <= pinza_abierta − margen_cierre. Antes (49 < lado) era
    estricto y dejaba pasar 49,01 mm, que la pinza cerrada (49) no agarra; con 1 mm de margen el cubo de 50 sigue cabiendo."""
    minimo, maximo = cfg.pinza_cerrada_mm + cfg.margen_cerrada_mm, cfg.pinza_abierta_mm - cfg.margen_cierre_mm
    if ancho_mm < minimo - 1e-9:
        return False, f'{ancho_mm:g} mm es menos que el mínimo {minimo:g} mm (pinza cerrada {cfg.pinza_cerrada_mm:g} + margen {cfg.margen_cerrada_mm:g})'
    if ancho_mm > maximo + 1e-9:
        return False, f'{ancho_mm:g} mm es más que el máximo {maximo:g} mm (pinza abierta {cfg.pinza_abierta_mm:g} − margen {cfg.margen_cierre_mm:g})'
    return True, ''


def _lado_de_cierre(cfg, largo, ancho):
    """→ (ancho que cierran los dedos, giro extra de yaw, cabe, motivo): primero `ancho` (perpendicular al eje largo); si no
    cabe pero `largo` sí, se cierra sobre `largo` (+90°)."""
    ok, motivo = cabe_en_pinza(cfg, ancho)
    if ok:
        return ancho, 0., True, ''
    ok_l, motivo_l = cabe_en_pinza(cfg, largo)
    if ok_l:
        return largo, 90., True, ''
    return ancho, 0., False, f'ancho: {motivo}; largo: {motivo_l}'


def objetivo_agarre(pose, cfg, resolver_ik):
    """Poses TCP de aproximación y agarre; resolver_ik(pose6) → (alcanzable: bool, veredicto: str).

    Prueba los equivalentes de yaw (módulo 90/180, primero el más cercano al de referencia cfg.rpy_deg) y, para
    cada uno, las inclinaciones en orden; devuelve el primer par aproximación+agarre alcanzable, o el primero
    evaluado si ninguno lo es.
    """
    x, y, zc = pose.centro_base_mm
    largo, ancho, alto = pose.dims_mm
    z_cinta = zc - alto / 2
    lado_cierre, giro_lado, cabe, motivo_cabe = _lado_de_cierre(cfg, largo, ancho)
    z_ap = pose.z_tapa_mm + cfg.aproximacion_mm      # alturas de las PUNTAS de los dedos, no del TCP
    z_ag_ideal = pose.z_tapa_mm - cfg.profundidad_mm
    z_ag = max(z_ag_ideal, z_cinta + cfg.holgura_cinta_mm)
    base = pose.yaw_deg + giro_lado + cfg.desfase_yaw_deg
    m = pose.modulo_yaw
    cands = sorted({round((base + k * m + 180) % 360 - 180, 6) for k in range(-4, 5)}, key=abs)[:360 // m]
    primero = None
    for yaw, inc in _pares_yaw_inc(cfg, cands, x, y):
        rpy = orientacion_tcp(cfg, yaw, x, y, inc)
        p_ap, p_ag = ((*tcp_para_puntas(cfg, x, y, z, rpy), *rpy) for z in (z_ap, z_ag))
        ok_ap, v_ap = resolver_ik(list(p_ap))
        ok_ag, v_ag = resolver_ik(list(p_ag)) if ok_ap else (False, 'no evaluada: la aproximación no es alcanzable')
        aviso = _aviso_entrada(cfg, cands, yaw, inc, x, y)
        ag = Agarre(p_ap, p_ag, bool(ok_ap), bool(ok_ag), str(v_ap), str(v_ag), cabe, float(lado_cierre), inc,
                    float(rpy[2]), z_ag > z_ag_ideal, aviso, motivo_cabe)
        if ag.alcanzable:
            return ag
        primero = primero or ag
    return primero


INCLINACION_C_DEG = 45.   # desde aquí (con inclinar_sobre_dedos) la pinza va «en C» y importa por dónde entra


def _ang_entrada(cfg, yaw, x, y, inc):
    """Ángulo (°) entre la dirección horizontal de entrada de la pinza (proyección del eje z de la herramienta) y la
    radial base→caja."""
    z = _rpy_a_R(*orientacion_tcp(cfg, yaw, x, y, inc))[:, 2]
    if math.hypot(z[0], z[1]) < 1e-9:
        return 0.
    return abs(_dist_ang(math.degrees(math.atan2(z[1], z[0])), math.degrees(math.atan2(y, x))))


def _orden_entrada(cfg, cands, x, y, inc):
    """cands reordenados por cercanía de la entrada a la radial; a igualdad (180°: misma entrada) el de antes."""
    return sorted(cands, key=lambda yw: round(_ang_entrada(cfg, yw, x, y, inc), 3))


def _pares_yaw_inc(cfg, cands, x, y):
    """(yaw, inclinación) en orden de prueba: yaw por fuera, inclinación por dentro. Con inclinar_sobre_dedos, las
    inclinaciones >= 45° ocupan los mismos lugares pero con los yaw ordenados por la entrada más radial."""
    pares = [(yw, inc) for yw in cands for inc in cfg.inclinaciones_deg]
    if not cfg.inclinar_sobre_dedos:
        return pares
    for inc in {i for i in cfg.inclinaciones_deg if abs(i) >= INCLINACION_C_DEG}:
        lugares = [k for k, (_, i) in enumerate(pares) if i == inc]
        for k, yw in zip(lugares, _orden_entrada(cfg, cands, x, y, inc)):
            pares[k] = (yw, inc)
    return pares


def _aviso_entrada(cfg, cands, yaw, inc, x, y):
    """Texto de aviso si el giro elegido hace entrar la pinza de costado (último recurso), '' si no."""
    if not cfg.inclinar_sobre_dedos or abs(inc) < INCLINACION_C_DEG:
        return ''
    mejor = min(_ang_entrada(cfg, yw, x, y, inc) for yw in cands)
    ang = _ang_entrada(cfg, yaw, x, y, inc)
    if ang <= mejor + 1.:
        return f'la pinza entra a {ang:.0f}° de la radial: esta forma no permite otro giro' if ang > INCLINACION_C_DEG + 1. else ''
    return (f'la pinza entra de COSTADO ({ang:.0f}° respecto de la radial desde el robot; lo normal es {mejor:.0f}°): '
            'los giros que entran desde el robot no tienen IK o saltan demasiado')


def crear_resolver_ik(referencia_grados, tool='tcp'):
    """Resolver de producción: envuelve solve_pose de irb120_control (import perezoso; ImportError si no está)."""
    from irb120_control.panel.cinematica import solve_pose
    from irb120_control.rws_j6 import Refused

    def resolver(pose):
        try:
            r = solve_pose(list(pose), list(referencia_grados), tool)
        except Refused as exc:
            return False, str(exc)
        return r['elegida'] is not None, r['veredicto']
    return resolver


# --- Bloqueos ----------------------------------------------------------------------

def motivos_bloqueo(calib, pose, agarre, *, clase, detenido, edad_s, movimiento=None, simulado=False, ik_disponible=True,
                    iou_min=IOU_MIN, edad_max_s=EDAD_MAX_S, color_requerido='negro'):
    """Textos de lo que impide enviar al robot real; lista vacía = se puede enviar."""
    m = []
    if calib is None:
        m.append('sin calibración de cinta (cinta_base.yaml)')
    elif calib.estado != 'medida' and not simulado:
        m.append('calibración provisional (no medida)')
    if movimiento is None:
        if not simulado:
            m.append('cámara sin verificar (falta referencia_camara.png)')
    elif movimiento.movida:
        m.append(f'cámara movida ({movimiento.desplazamiento_px:.1f} px)')
    elif not movimiento.fiable and not simulado:
        m.append('cámara sin verificar (la parte fija no tiene textura suficiente)')
    if clase != color_requerido:
        m.append(f'color «{clase}»: se requiere {color_requerido}')
    if not detenido:
        m.append('objeto no detenido')
    if pose is None:
        m.append('sin pose de la caja')
    else:
        if edad_s is None or edad_s > edad_max_s:
            m.append('medida vieja' + ('' if edad_s is None else f' ({edad_s:.1f} s)'))
        if pose.tamano_estimado:
            m.append('tamaño estimado (la caja no coincide con el catálogo)')
        if pose.iou < iou_min:
            m.append(f'IoU baja ({pose.iou:.2f} < {iou_min:g})')
    if not ik_disponible:
        m.append('IK no disponible')
    elif agarre is None:
        m.append('sin objetivo de agarre')
    else:
        if not agarre.cabe_en_pinza:
            m.append(f'no cabe en la pinza (lado {agarre.ancho_cierre_mm:.0f} mm)')
        if not agarre.alcanzable:
            m.append('no alcanzable por el IK')
    return m
