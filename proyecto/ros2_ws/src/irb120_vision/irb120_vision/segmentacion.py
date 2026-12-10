"""Segmentación por diferencia respecto de una cinta vacía registrada."""
from dataclasses import dataclass
import cv2
import numpy as np


def validar_parametros(seccion, p):
    """Valida un perfil completo por sección y devuelve valores numéricos fiables."""
    def numero(nombre, defecto, minimo, maximo, entero=False):
        valor = p.get(nombre, defecto)
        if isinstance(valor, bool) or not isinstance(valor, (int, float)) or not np.isfinite(valor) or not minimo <= valor <= maximo or (entero and int(valor) != valor):
            raise ValueError(f'parámetro inválido: {nombre}')
        return valor
    if seccion == 'segmentacion':
        roi = p.get('roi_xyxy_relativa')
        if not isinstance(roi, (list, tuple)) or len(roi) != 4 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not np.isfinite(v) for v in roi) or not (0 <= roi[0] < roi[2] <= 1 and 0 <= roi[1] < roi[3] <= 1):
            raise ValueError('ROI inválida')
        numero('diferencia_min', 15, 0.01, 442)
        amin = numero('area_min_relativa', .03, 0.00001, 1)
        amax = numero('area_max_relativa', 1, 0.00001, 1)
        if amin >= amax: raise ValueError('áreas invertidas')
        gaussiano = numero('gaussiano_px', 1, 1, 31, True)
        if gaussiano % 2 != 1:
            raise ValueError('gaussiano_px debe ser impar')
        numero('sombra_similitud_max', 0, 0, 1)
        numero('sombra_factor_min', .35, .05, .95)
        numero('morfologia_px', 3, 1, 99, True)
        numero('relacion_lados_max', 4, 1, 100)
        numero('solidez_min', .75, 0, 1)
        numero('rectangularidad_min', .65, 0, 1)
        numero('confianza_min', .5, 0, 1)
        numero('umbral_mascara', .5, 0, 1)
    elif seccion == 'fotometria':
        negro = numero('negro_L_max', None, 0, 100)
        blanco = numero('blanco_L_min', None, 0, 100)
        if negro >= blanco: raise ValueError('umbrales L* invertidos')
        numero('erosion_relativa_lado_menor', .05, 0, .49)
        numero('fraccion_util_min', None, .00001, 1)
        numero('dispersion_max', 100, 0, 100)
        numero('reflejo_delta_L', 20, 0, 100)
        numero('saturacion_sensor_min', 255, 1, 255, True)
        numero('recorte_oscuro_max', 0, 0, 254, True)
        numero('fraccion_recorte_max', .2, 0, 1)
        numero('croma_max', 20, 0, 181)
        ganancias = p.get('balance_bgr', [1., 1., 1.])
        if (not isinstance(ganancias, (list, tuple)) or len(ganancias) != 3
                or any(type(v) not in (float, int) or not np.isfinite(v) or not .25 <= v <= 4
                       for v in ganancias)):
            raise ValueError('balance_bgr requiere tres ganancias entre 0.25 y 4')
    elif seccion == 'lectura':
        n = numero('cuadros', None, 1, 1000, True)
        votos = numero('votos_minimos', None, 1, n, True)
        if votos <= n // 2: raise ValueError('votos sin mayoría')
        numero('plazo_local_s', None, .000001, 3600)
        numero('iou_estabilidad_min', None, 0, 1)
        numero('desplazamiento_max_px', None, 0, 100000)
    else:
        raise ValueError('sección desconocida')


def forma_caja(mascara, p):
    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if len(contornos) != 1: return False
    c = contornos[0]
    area = cv2.contourArea(c)
    casco = cv2.contourArea(cv2.convexHull(c))
    _, (w, h), _ = cv2.minAreaRect(c)
    if min(w, h) <= 0 or casco <= 0: return False
    return (max(w, h)/min(w, h) <= p.get('relacion_lados_max', 4) and
            area/casco >= p.get('solidez_min', .75) and
            area/(w*h) >= p.get('rectangularidad_min', .65))


@dataclass
class Segmentacion:
    mascara: object
    motivo: str
    instancias: int


class SegmentadorClasico:
    def __init__(self, referencia_bgr, parametros):
        if referencia_bgr is None or referencia_bgr.ndim != 3 or referencia_bgr.shape[2] != 3:
            raise ValueError('referencia BGR inválida')
        if referencia_bgr.dtype != np.uint8:
            raise ValueError('referencia BGR inválida')
        self.referencia = referencia_bgr.copy()
        self.p = dict(parametros)
        validar_parametros('segmentacion', self.p)
        self.gaussiano = int(self.p.get('gaussiano_px', 1))
        self.fondo = self._suavizar(self.referencia)
        self.fondo_lab = cv2.cvtColor(self.fondo, cv2.COLOR_BGR2LAB).astype(np.float32)

    def _suavizar(self, bgr):
        if self.gaussiano > 1:
            return cv2.GaussianBlur(bgr, (self.gaussiano, self.gaussiano), 0)
        return bgr

    def segmentar(self, bgr):
        if bgr is None or bgr.shape != self.referencia.shape or bgr.dtype != np.uint8:
            return Segmentacion(None, 'imagen_invalida', 0)
        h, w = bgr.shape[:2]
        x0, y0, x1, y1 = self.p['roi_xyxy_relativa']
        x0, y0, x1, y1 = int(x0*w), int(y0*h), int(x1*w), int(y1*h)
        if x1 <= x0 or y1 <= y0:
            return Segmentacion(None, 'roi_vacia', 0)
        roi = np.s_[y0:y1, x0:x1]
        suavizada = self._suavizar(bgr)[roi]
        actual = cv2.cvtColor(suavizada, cv2.COLOR_BGR2LAB).astype(np.float32)
        diferencia = np.linalg.norm(actual - self.fondo_lab[roi], axis=2)
        primer_plano = diferencia >= self.p['diferencia_min']
        similitud_max = self.p.get('sombra_similitud_max', 0)
        if similitud_max:
            color = suavizada.astype(np.float32)
            fondo = self.fondo[roi].astype(np.float32)
            intensidad = color.sum(axis=2, keepdims=True)
            factor = intensidad / np.maximum(fondo.sum(axis=2, keepdims=True), 1)
            residuo = np.abs(color - fondo * factor).sum(axis=2) / np.maximum(intensidad[:, :, 0], 1)
            factor = factor[:, :, 0]
            sombra = (factor >= self.p.get('sombra_factor_min', .35)) & (factor < 1) & (residuo <= similitud_max)
            primer_plano &= ~sombra
        bruto = np.zeros((h, w), np.uint8)
        bruto[roi] = primer_plano.astype(np.uint8) * 255
        k = int(self.p.get('morfologia_px', 3))
        if k > 1:
            kernel = np.ones((k, k), np.uint8)
            bruto = cv2.morphologyEx(bruto, cv2.MORPH_OPEN, kernel)
            bruto = cv2.morphologyEx(bruto, cv2.MORPH_CLOSE, kernel)
        n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(bruto)
        area_roi = (x1-x0)*(y1-y0)
        candidatos = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= self.p['area_min_relativa'] * area_roi]
        if len(candidatos) != 1:
            return Segmentacion(None, 'sin_caja' if not candidatos else 'multiples_cajas', len(candidatos))
        i = candidatos[0]
        x, y, ancho, alto, area = stats[i]
        if x <= x0 or y <= y0 or x + ancho >= x1 or y + alto >= y1:
            return Segmentacion(None, 'caja_parcial', 1)
        if area > self.p.get('area_max_relativa', 1.0) * area_roi:
            return Segmentacion(None, 'area_excesiva', 1)
        mascara = (etiquetas == i).astype(np.uint8) * 255
        if not forma_caja(mascara, self.p):
            return Segmentacion(None, 'forma_incompatible', 1)
        return Segmentacion(mascara, 'ok', 1)
