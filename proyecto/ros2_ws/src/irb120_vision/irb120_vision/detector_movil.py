"""Detector clásico de objetos negros/blancos en movimiento sobre la cinta.

Lógica pura (sin ROS ni cámara). Flujo por cuadro:

  balance de blancos -> blur -> ΔE Lab contra el fondo -> quitar sombra -> ROI ->
  morfología -> unión de piezas cercanas -> candidatos -> color (L*, croma) -> seguidor.

Decisiones de diseño (documentadas aquí y en MEDICIONES_CELDA.md):

* Lab es el de OpenCV a 8 bits: L en 0..255 (se reporta L* = L*100/255), a y b con
  sesgo 128; croma = hypot(a-128, b-128). El balance de color se aplica ANTES de Lab.
* Sombra: un píxel es sombra si es más oscuro que el fondo (factor de intensidad en
  [sombra_factor_min, 1)) y su cromaticidad es parecida a la del fondo (residuo
  normalizado <= sombra_similitud_max). Es la misma fórmula de segmentacion.py, pero con
  valores por defecto activos. Efecto colateral conocido: el borde de un objeto negro,
  mezclado con la cinta por el blur, también cumple la regla y se pierde (≈ 2 px por lado).
* Unión de piezas: si la sombra o un reflejo parten al objeto, las componentes a menos de
  `union_px` entre sí se funden en un solo candidato (dilatación con radio ceil(union_px/2)
  solo para agrupar; la máscara resultante son los píxeles originales). Riesgo: dos objetos
  separados menos de `union_px` se verían como uno.
* Centroide: cv2.moments del contorno externo relleno (sin huecos); rectángulo: minAreaRect
  de todos los puntos del candidato; ángulo = dirección del lado largo en [0, 180).
* Fondo adaptable (`fondo_adaptable`, apagado por defecto): el fondo se mezcla con un
  factor `fondo_alfa` en los píxeles que no son primer plano bruto (se excluye además un
  anillo de `fondo_excluir_px` para no absorber la sombra). Solo se llama a `Fondo.adaptar`
  desde el seguidor cuando no hay pista activa; con objeto detenido el fondo se congela.
"""
from collections import Counter, deque
from dataclasses import dataclass, field
import math

import cv2
import numpy as np

DEFECTOS = {
    'balance_bgr': None,            # None: usa fotometria.balance_bgr del perfil
    'roi_xyxy_relativa': None,      # None: usa segmentacion.roi_xyxy_relativa
    'gaussiano_px': 5,
    'diferencia_min': 20.,          # ΔE Lab 8 bits; ruido de cinta vacía p99.9 ≈ 9, máx 18
    'sombra_similitud_max': .12,
    'sombra_factor_min': .35,
    'morfologia_px': 3,
    'union_px': 6,
    'area_candidato_min_px': 150,
    'area_min_px': 1200,
    'area_max_px': 12000,
    'segundo_area_frac': .4,
    'negro_L_max': 15.,
    'blanco_L_min': 80.,
    'croma_max': 15.,
    'erosion_relativa_lado_menor': .15,
    'fraccion_util_min': .6,
    'reflejo_delta_L': 15.,
    'dispersion_max': 8.,
    'mm_por_px': 1.,
    'pinza_min_mm': 49.,
    'pinza_max_mm': 60.,
    'pinza_margen_mm': 0.,
    'asociacion_px': 80.,
    'ventana_vel_cuadros': 10,
    'v_parada_px_s': 20.,
    'v_mov_px_s': 60.,
    't_parada_s': .3,
    'cuadros_perdido': 3,
    'ventana_votos': 12,
    'votos_minimos': 5,
    'votos_contrarios_max': 0,
    'exigir_movimiento': True,
    'fondo_adaptable': False,
    'fondo_alfa': .02,
    'fondo_excluir_px': 15,
    'fondos': {'est_': 'cinta_vacia_paradas_quietas.png', 'res_': 'cinta_vacia_paradas_quietas.png',
               'neg_vacia_': 'cinta_vacia_paradas_quietas.png', 'mov_': 'cinta_vacia.png',
               'resmov_': 'cinta_vacia.png', 'neg_mixto_': 'cinta_vacia.png'},
    'prefijos_quietos': ['est_', 'res_', 'neg_vacia_'],
}


def parametros_detector(perfil):
    """Combina `detector:` del perfil con los valores por defecto y valida todo."""
    perfil = perfil or {}
    p = dict(DEFECTOS)
    extra = perfil.get('detector') or {}
    if not isinstance(extra, dict):
        raise ValueError('detector debe ser un mapa')
    desconocidos = set(extra) - set(DEFECTOS)
    if desconocidos:
        raise ValueError(f'parámetros de detector desconocidos: {sorted(desconocidos)}')
    p.update(extra)
    if p['balance_bgr'] is None:
        p['balance_bgr'] = (perfil.get('fotometria') or {}).get('balance_bgr', [1., 1., 1.])
    if p['roi_xyxy_relativa'] is None:
        p['roi_xyxy_relativa'] = (perfil.get('segmentacion') or {}).get('roi_xyxy_relativa', [0, 0, 1, 1])
    validar_detector(p)
    return p


def validar_detector(p):
    def num(nombre, minimo, maximo, entero=False):
        v = p[nombre]
        if (isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                or not minimo <= v <= maximo or (entero and int(v) != v)):
            raise ValueError(f'parámetro de detector inválido: {nombre}')
    roi = p['roi_xyxy_relativa']
    if (not isinstance(roi, (list, tuple)) or len(roi) != 4
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in roi)
            or not (0 <= roi[0] < roi[2] <= 1 and 0 <= roi[1] < roi[3] <= 1)):
        raise ValueError('ROI del detector inválida')
    g = p['balance_bgr']
    if (not isinstance(g, (list, tuple)) or len(g) != 3
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not .25 <= v <= 4 for v in g)):
        raise ValueError('balance_bgr requiere tres ganancias entre 0.25 y 4')
    num('gaussiano_px', 1, 31, True)
    if p['gaussiano_px'] % 2 != 1:
        raise ValueError('gaussiano_px debe ser impar')
    num('diferencia_min', .01, 442)
    num('sombra_similitud_max', 0, 1)
    num('sombra_factor_min', .05, .95)
    num('morfologia_px', 1, 99, True)
    num('union_px', 0, 200)
    num('area_candidato_min_px', 1, 10 ** 7)
    num('area_min_px', 1, 10 ** 7)
    num('area_max_px', 1, 10 ** 8)
    if p['area_min_px'] >= p['area_max_px']:
        raise ValueError('area_min_px debe ser menor que area_max_px')
    num('segundo_area_frac', 0, 1)
    num('negro_L_max', 0, 100)
    num('blanco_L_min', 0, 100)
    if p['negro_L_max'] >= p['blanco_L_min']:
        raise ValueError('umbrales L* invertidos (negro_L_max >= blanco_L_min)')
    num('croma_max', 0, 181)
    num('erosion_relativa_lado_menor', 0, .49)
    num('fraccion_util_min', .00001, 1)
    num('reflejo_delta_L', 0, 100)
    num('dispersion_max', 0, 100)
    num('mm_por_px', .001, 1000)
    num('pinza_min_mm', 0, 1000)
    num('pinza_max_mm', 0, 1000)
    if p['pinza_min_mm'] >= p['pinza_max_mm']:
        raise ValueError('pinza_min_mm debe ser menor que pinza_max_mm')
    num('pinza_margen_mm', 0, 100)
    num('asociacion_px', 1, 10 ** 5)
    num('ventana_vel_cuadros', 4, 200, True)
    num('v_parada_px_s', 0, 10 ** 5)
    num('v_mov_px_s', 0, 10 ** 5)
    if p['v_mov_px_s'] < p['v_parada_px_s']:
        raise ValueError('v_mov_px_s debe ser >= v_parada_px_s')
    num('t_parada_s', 0, 3600)
    num('cuadros_perdido', 1, 1000, True)
    num('ventana_votos', 1, 1000, True)
    num('votos_minimos', 1, p['ventana_votos'], True)
    num('votos_contrarios_max', 0, 1000, True)
    num('fondo_alfa', .0001, 1)
    num('fondo_excluir_px', 0, 200, True)
    for clave in ('exigir_movimiento', 'fondo_adaptable'):
        if not isinstance(p[clave], bool):
            raise ValueError(f'{clave} debe ser booleano')
    if not isinstance(p['fondos'], dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in p['fondos'].items()):
        raise ValueError('fondos debe mapear prefijo -> imagen')
    if not isinstance(p['prefijos_quietos'], list) or not all(isinstance(v, str) for v in p['prefijos_quietos']):
        raise ValueError('prefijos_quietos debe ser una lista de prefijos')


# ----------------------------------------------------------------- segmentación

def balancear(bgr, p):
    ganancias = np.asarray(p['balance_bgr'], np.float32)
    return np.rint(np.clip(bgr.astype(np.float32) * ganancias, 0, 255)).astype(np.uint8)


def _suavizar(bgr, p):
    g = int(p['gaussiano_px'])
    return cv2.GaussianBlur(bgr, (g, g), 0) if g > 1 else bgr


def _roi_px(forma, p):
    h, w = forma[:2]
    x0, y0, x1, y1 = p['roi_xyxy_relativa']
    return int(x0 * w), int(y0 * h), int(x1 * w), int(y1 * h)


class Fondo:
    """Fondo de cinta vacía ya balanceado y suavizado, en BGR (float32) y Lab (float32)."""

    def __init__(self, bgr, p):
        if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3 or bgr.dtype != np.uint8:
            raise ValueError('fondo BGR inválido')
        self.forma = bgr.shape
        suave = _suavizar(balancear(bgr, p), p)
        self.bgr = suave.astype(np.float32)
        self.lab = cv2.cvtColor(suave, cv2.COLOR_BGR2LAB).astype(np.float32)

    def adaptar(self, suave_u8, primer_plano_bruto, p):
        """Mezcla lenta (alfa) del cuadro actual en los píxeles sin objeto. `primer_plano_bruto`
        es una máscara uint8 en coordenadas de imagen completa, antes de quitar la sombra."""
        r = int(p['fondo_excluir_px'])
        excl = primer_plano_bruto
        if r:
            excl = cv2.dilate(excl, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))
        libre = (excl == 0)[:, :, None]
        a = float(p['fondo_alfa'])
        self.bgr = np.where(libre, (1 - a) * self.bgr + a * suave_u8.astype(np.float32), self.bgr)
        self.lab = cv2.cvtColor(np.rint(self.bgr).astype(np.uint8), cv2.COLOR_BGR2LAB).astype(np.float32)


def angulo_lado_largo(rect):
    _, (w, h), a = rect
    return float((a if w >= h else a + 90.) % 180.)


@dataclass
class Candidato:
    area_px: int
    centroide: tuple
    rect: tuple                 # ((cx, cy), (w, h), ángulo) de cv2.minAreaRect
    lado_menor_px: float
    lado_mayor_px: float
    angulo_grados: float        # dirección del lado largo, [0, 180)
    solidez: float
    bordes: frozenset           # subconjunto de {'izq', 'der', 'arriba', 'abajo'} de la ROI
    caja: tuple                 # x, y, ancho, alto
    mascara: object = field(repr=False, default=None)

    @property
    def toca_borde(self):
        return bool(self.bordes)


@dataclass
class Analisis:
    candidatos: list
    roi: tuple
    bruto: object = field(repr=False, default=None)       # primer plano antes de quitar la sombra (imagen completa)
    sombra_dE: object = field(repr=False, default=None)   # ΔE de los píxeles marcados como sombra (vector)
    suave: object = field(repr=False, default=None)       # cuadro balanceado y suavizado


def _candidato(mascara, roi):
    x0, y0, x1, y1 = roi
    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    relleno = np.zeros_like(mascara)
    cv2.drawContours(relleno, contornos, -1, 255, cv2.FILLED)
    m = cv2.moments(relleno, binaryImage=True)
    if m['m00'] <= 0:
        return None
    puntos = np.vstack(contornos)
    rect = cv2.minAreaRect(puntos)
    casco = cv2.contourArea(cv2.convexHull(puntos))
    area = int(np.count_nonzero(mascara))
    x, y, w, h = cv2.boundingRect(puntos)
    bordes = set()
    if x <= x0: bordes.add('izq')
    if x + w >= x1: bordes.add('der')
    if y <= y0: bordes.add('arriba')
    if y + h >= y1: bordes.add('abajo')
    lados = sorted(rect[1])
    return Candidato(area, (m['m10'] / m['m00'], m['m01'] / m['m00']), rect, float(lados[0]), float(lados[1]),
                     angulo_grados=angulo_lado_largo(rect), solidez=float(area / casco) if casco > 0 else 0.,
                     bordes=frozenset(bordes), caja=(x, y, w, h), mascara=mascara)


def analizar(bgr_balanceado, fondo, p):
    """Segmenta un cuadro YA balanceado. Devuelve un `Analisis` con todos los intermedios."""
    h, w = bgr_balanceado.shape[:2]
    if (h, w, 3) != tuple(fondo.forma):
        raise ValueError('el cuadro no coincide con el fondo')
    x0, y0, x1, y1 = roi = _roi_px((h, w), p)
    if x1 <= x0 or y1 <= y0:
        raise ValueError('ROI vacía')
    suave = _suavizar(bgr_balanceado, p)
    sl = np.s_[y0:y1, x0:x1]
    actual = cv2.cvtColor(suave[sl], cv2.COLOR_BGR2LAB).astype(np.float32)
    dE = np.linalg.norm(actual - fondo.lab[sl], axis=2)
    bruto_roi = dE >= p['diferencia_min']
    color = suave[sl].astype(np.float32)
    ref = fondo.bgr[sl]
    intensidad = color.sum(axis=2)
    factor = intensidad / np.maximum(ref.sum(axis=2), 1.)
    residuo = np.abs(color - ref * factor[:, :, None]).sum(axis=2) / np.maximum(intensidad, 1.)
    sombra = bruto_roi & (factor >= p['sombra_factor_min']) & (factor < 1) & (residuo <= p['sombra_similitud_max'])
    objeto = bruto_roi & ~sombra
    mascara = np.zeros((h, w), np.uint8)
    mascara[sl] = objeto.astype(np.uint8) * 255
    bruto = np.zeros((h, w), np.uint8)
    bruto[sl] = bruto_roi.astype(np.uint8) * 255
    k = int(p['morfologia_px'])
    if k > 1:
        nucleo = np.ones((k, k), np.uint8)
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, nucleo)
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, nucleo)
    # Unión: se agrupa con una versión dilatada y se conservan los píxeles originales.
    r = int(math.ceil(p['union_px'] / 2.))
    agrupada = cv2.dilate(mascara, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))) if r else mascara
    n, etiquetas = cv2.connectedComponents(agrupada)
    candidatos = []
    for i in range(1, n):
        m = (np.where(etiquetas == i, mascara, 0)).astype(np.uint8)
        if np.count_nonzero(m) < p['area_candidato_min_px']:
            continue
        c = _candidato(m, roi)
        if c is not None:
            candidatos.append(c)
    candidatos.sort(key=lambda c: -c.area_px)
    return Analisis(candidatos, roi, bruto, dE[sombra].astype(np.float32), suave)


def segmentar(bgr, fondo_lab, p):
    """Lista de candidatos (mayor primero). `fondo_lab` es un `Fondo` (Lab + BGR del fondo)."""
    return analizar(balancear(bgr, p), fondo_lab, p).candidatos


# ----------------------------------------------------------------------- color

@dataclass
class Color:
    clase: str                  # 'negro', 'blanco' o 'no_seguro'
    confianza: float
    L: object                   # L* mediana (0-100) o None
    croma: object
    fraccion_util: float
    dispersion: object
    motivo: str                 # 'ok' o croma_alto, L_intermedio, poca_area_util, dispersion, mascara_invalida


def medir_color(bgr_balanceado, mascara, p):
    def no(motivo, **kw):
        return Color('no_seguro', 0., kw.get('L'), kw.get('croma'), kw.get('fraccion', 0.), kw.get('disp'), motivo)
    if bgr_balanceado is None or mascara is None or mascara.shape != bgr_balanceado.shape[:2] or not np.any(mascara):
        return no('mascara_invalida')
    x, y, w, h = cv2.boundingRect(mascara)
    sub_m = (mascara[y:y + h, x:x + w] != 0).astype(np.uint8)
    lado = min(cv2.minAreaRect(cv2.findNonZero(sub_m))[1])
    e = max(1, int(round(lado * p['erosion_relativa_lado_menor'])))
    interior = cv2.erode(sub_m, np.ones((2 * e + 1, 2 * e + 1), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0) != 0
    total = int(np.count_nonzero(interior))
    if not total:
        return no('poca_area_util')
    lab = cv2.cvtColor(bgr_balanceado[y:y + h, x:x + w], cv2.COLOR_BGR2LAB)
    L = lab[:, :, 0].astype(np.float32) * (100. / 255.)
    croma = np.hypot(lab[:, :, 1].astype(np.float32) - 128, lab[:, :, 2].astype(np.float32) - 128)
    L0 = float(np.median(L[interior]))
    util = interior & (np.abs(L - L0) <= p['reflejo_delta_L'])
    fraccion = float(np.count_nonzero(util) / total)
    if not util.any():
        return no('poca_area_util', fraccion=fraccion)
    Lm = float(np.median(L[util]))
    cm = float(np.median(croma[util]))
    disp = float(np.median(np.abs(L[util] - Lm)))
    datos = dict(L=Lm, croma=cm, fraccion=fraccion, disp=disp)
    if fraccion < p['fraccion_util_min']:
        return no('poca_area_util', **datos)
    if cm > p['croma_max']:
        return no('croma_alto', **datos)
    if Lm <= p['negro_L_max']:
        clase, margen_L = 'negro', (p['negro_L_max'] - Lm) / max(p['negro_L_max'], 1.)
    elif Lm >= p['blanco_L_min']:
        clase, margen_L = 'blanco', (Lm - p['blanco_L_min']) / max(100. - p['blanco_L_min'], 1.)
    else:
        return no('L_intermedio', **datos)
    if disp > p['dispersion_max']:
        return no('dispersion', **datos)
    margen = min(margen_L, (p['croma_max'] - cm) / max(p['croma_max'], 1.))
    conf = float(min(1., max(0., fraccion * (.5 + .5 * margen))))
    return Color(clase, conf, Lm, cm, fraccion, disp, 'ok')


def ancho_agarre_mm(rect, mm_por_px, p=None):
    """Lado menor del rectángulo mínimo en mm y si cabe entre los dedos de la pinza.
    El lado menor es la dirección de cierre más favorable; para un objeto no convexo el
    ancho real de agarre puede ser mayor (se ve con la solidez del candidato)."""
    p = {**DEFECTOS, **(p or {})}
    ancho = float(min(rect[1])) * float(mm_por_px)
    lo, hi = p['pinza_min_mm'] + p['pinza_margen_mm'], p['pinza_max_mm'] - p['pinza_margen_mm']
    return {'ancho_mm': ancho, 'cabe': bool(lo <= ancho <= hi), 'rango_mm': [lo, hi]}


def mediana_circular_180(angulos):
    a = np.deg2rad(np.asarray(angulos, float) * 2.)
    mu = math.atan2(np.sin(a).mean(), np.cos(a).mean())
    d = (a - mu + math.pi) % (2 * math.pi) - math.pi
    return float((math.degrees(mu + float(np.median(d))) / 2.) % 180.)


# -------------------------------------------------------------------- seguidor

@dataclass
class Paso:
    estado: str
    motivo: str
    principal: object = None
    color: object = None
    velocidad_px_s: object = None
    decision: object = None


class _Pista:
    def __init__(self, indice, t, p):
        self.indice0, self.t0, self.n = indice, t, 0
        self.hist = deque(maxlen=int(p['ventana_vel_cuadros']))
        self.votos = deque(maxlen=int(p['ventana_votos']))
        self.motivos = Counter()
        self.estado = 'entrando'
        self.se_movio = False
        self.t_lento = None
        self.quieto = []           # (centroide, rect, area, indice) mientras está detenido
        self.decision = None
        self.dos_objetos = False
        self.mejor = None          # (prioridad, indice, candidato, color) para anotar
        self.velocidad = None


class SeguidorObjeto:
    """Seguimiento cuadro a cuadro de un objeto con decisión de color y parada."""

    def __init__(self, fondo, p, exigir_movimiento=None):
        validar_detector(p)
        self.p = p
        self.fondo = fondo
        self.exigir = p['exigir_movimiento'] if exigir_movimiento is None else bool(exigir_movimiento)
        self.reiniciar()

    def reiniciar(self):
        self.pista = None
        self.pistas = []
        self._vacios = 0
        self.estado = 'sin_objeto'

    # --- API
    def actualizar(self, bgr, t, indice=0):
        bal = balancear(bgr, self.p)
        an = analizar(bal, self.fondo, self.p)
        paso = self.actualizar_candidatos(bal, an.candidatos, t, indice)
        if self.p['fondo_adaptable'] and self.pista is None:
            self.fondo.adaptar(an.suave, an.bruto, self.p)
        return paso

    def actualizar_candidatos(self, bal, candidatos, t, indice=0):
        p = self.p
        grandes = [c for c in candidatos if c.area_px >= p['area_min_px']]
        principal = max(grandes, key=lambda c: c.area_px) if grandes else None
        motivo = None
        if principal is not None:
            if principal.area_px > p['area_max_px']:
                motivo = 'area_excesiva'
            elif principal.bordes - {'izq'}:
                motivo = 'toca_borde'
        if principal is None or motivo:
            self._vacios += 1
            if self.pista is not None and self._vacios >= p['cuadros_perdido']:
                self._cerrar()
            return Paso(self.estado, motivo or 'sin_objeto', principal if motivo else None,
                        decision=self._decision_actual())
        self._vacios = 0
        otros = [c for c in grandes if c is not principal and c.area_px >= p['segundo_area_frac'] * principal.area_px]
        pista = self.pista
        if pista is not None and pista.hist:
            tp, xp, yp = pista.hist[-1]
            v = pista.velocidad or (0., 0.)
            pred = (xp + v[0] * (t - tp), yp + v[1] * (t - tp))
            if math.hypot(principal.centroide[0] - pred[0], principal.centroide[1] - pred[1]) > p['asociacion_px']:
                self._cerrar()
                pista = None
        if pista is None:
            pista = self.pista = _Pista(indice, t, p)
            self.pistas.append(pista)
        pista.n += 1
        pista.hist.append((t, principal.centroide[0], principal.centroide[1]))
        if otros:
            pista.dos_objetos = True
        v = self._velocidad(pista)
        self._estado(pista, principal, v, t)
        color = None
        if pista.estado in ('en_movimiento', 'detenido') and not pista.dos_objetos:
            color = medir_color(bal, principal.mascara, p)
            self._votar(pista, color, t, indice)
        if pista.estado == 'detenido':
            pista.quieto.append((principal.centroide, principal.rect, principal.area_px, indice))
        prioridad = 3 if pista.estado == 'detenido' else 2 if pista.decision else 1
        if pista.mejor is None or prioridad >= pista.mejor[0]:
            pista.mejor = (prioridad, indice, principal, color)
        self.estado = pista.estado
        return Paso(pista.estado, 'dos_objetos' if pista.dos_objetos else (color.motivo if color else 'ok'),
                    principal, color, None if v is None else float(math.hypot(*v)) , self._decision_actual())

    # --- internos
    def _velocidad(self, pista):
        h = pista.hist
        if len(h) < 4:
            pista.velocidad = None
            return None
        m = len(h) // 2
        a, b = list(h)[:m], list(h)[-m:]
        ta, tb = float(np.median([e[0] for e in a])), float(np.median([e[0] for e in b]))
        if tb - ta <= 1e-6:
            pista.velocidad = None
            return None
        vx = (np.median([e[1] for e in b]) - np.median([e[1] for e in a])) / (tb - ta)
        vy = (np.median([e[2] for e in b]) - np.median([e[2] for e in a])) / (tb - ta)
        pista.velocidad = (float(vx), float(vy))
        return pista.velocidad

    def _estado(self, pista, principal, v, t):
        p = self.p
        if 'izq' in principal.bordes or v is None:
            pista.estado = 'entrando'
            pista.t_lento = None
            return
        rapidez = math.hypot(*v)
        if rapidez >= p['v_parada_px_s']:
            pista.se_movio = pista.se_movio or rapidez >= p['v_mov_px_s']
            pista.t_lento = None
            pista.quieto = []
            pista.estado = 'en_movimiento'
            return
        if pista.t_lento is None:
            pista.t_lento = t
        if t - pista.t_lento >= p['t_parada_s'] and (pista.se_movio or not self.exigir):
            pista.estado = 'detenido'
        else:
            pista.estado = 'en_movimiento' if pista.se_movio else 'entrando'

    def _votar(self, pista, color, t, indice):
        p = self.p
        pista.votos.append(color.clase)
        if color.motivo != 'ok':
            pista.motivos[color.motivo] += 1
        n_neg, n_bla = pista.votos.count('negro'), pista.votos.count('blanco')
        d = pista.decision
        if d is None:
            for clase, propio, contrario in (('negro', n_neg, n_bla), ('blanco', n_bla, n_neg)):
                if propio >= p['votos_minimos'] and contrario <= p['votos_contrarios_max']:
                    pista.decision = {'clase': clase, 'indice': indice, 't': t,
                                      'antes_de_parada': pista.estado != 'detenido', 'motivo': 'ok',
                                      'confianza': color.confianza if color.clase == clase else 0.}
                    break
        elif d['clase'] in ('negro', 'blanco'):
            contrario = n_bla if d['clase'] == 'negro' else n_neg
            if contrario > p['votos_contrarios_max']:
                pista.decision = {**d, 'clase': 'no_seguro', 'motivo': 'votos_contrarios', 'confianza': 0.}

    def _decision_actual(self):
        return self._resumen(self.pista) if self.pista is not None else None

    def _cerrar(self):
        self.pista = None
        self.estado = 'sin_objeto'

    def _resumen(self, pista):
        p = self.p
        if pista.dos_objetos:
            clase, motivo, conf = 'no_seguro', 'dos_objetos', 0.
        elif pista.decision:
            clase, motivo, conf = pista.decision['clase'], pista.decision['motivo'], pista.decision['confianza']
        else:
            clase, conf = 'no_seguro', 0.
            if self.exigir and not pista.se_movio:
                motivo = 'sin_movimiento'
            elif pista.motivos:
                motivo = pista.motivos.most_common(1)[0][0]
            else:
                motivo = 'votos_insuficientes'
        r = {'clase': clase, 'confianza': float(conf), 'motivo': motivo, 'estado': pista.estado,
             'cuadros': pista.n, 'indice_inicio': pista.indice0, 'se_movio': pista.se_movio,
             'indice_decision': None, 't_decision': None, 'antes_de_parada': None, 'parada': None}
        if pista.decision:
            r.update(indice_decision=pista.decision['indice'], t_decision=pista.decision['t'],
                     antes_de_parada=pista.decision['antes_de_parada'])
        if pista.quieto:
            r['parada'] = self._parada(pista)
        return r

    def _parada(self, pista):
        c = np.array([q[0] for q in pista.quieto], float)
        med = np.median(c, axis=0)
        disp = float(np.sqrt(np.mean(np.sum((c - med) ** 2, axis=1))))
        lados = [min(q[1][1]) for q in pista.quieto]
        rect_med = (tuple(med), (float(np.median(lados)), float(np.median([max(q[1][1]) for q in pista.quieto]))), 0.)
        ang = mediana_circular_180([angulo_lado_largo(q[1]) for q in pista.quieto])
        return {'x_px': float(med[0]), 'y_px': float(med[1]), 'dispersion_px': disp, 'angulo_grados': ang,
                'cuadros': len(pista.quieto), 'area_px': float(np.median([q[2] for q in pista.quieto])),
                'agarre': ancho_agarre_mm(rect_med, self.p['mm_por_px'], self.p)}

    def resumenes(self):
        """Resumen de cada pista (la activa incluida) con su mejor cuadro para anotar."""
        salida = []
        for pista in self.pistas:
            r = self._resumen(pista)
            r['mejor'] = pista.mejor
            salida.append(r)
        return salida

