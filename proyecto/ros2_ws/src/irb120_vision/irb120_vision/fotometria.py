"""Fotometría robusta en L* y exclusión conservadora de reflejos."""
from dataclasses import dataclass
import cv2
import numpy as np
from .segmentacion import validar_parametros


@dataclass
class Medicion:
    resultado: str
    confianza: float
    l_mediana: object
    dispersion: object
    fraccion_util: float
    motivo: str
    mascara_util: object


def aplicar_balance_bgr(bgr, ganancias):
    return np.rint(np.clip(bgr.astype(np.float32) * np.asarray(ganancias, dtype=np.float32),
                          0, 255)).astype(np.uint8)


def medir(bgr, mascara, parametros):
    def rechazo(motivo, util=None, fraccion=0., mediana=None, dispersion=None):
        return Medicion('no_seguro', 0., mediana, dispersion, fraccion, motivo, util)
    p = parametros
    validar_parametros('fotometria', p)
    if bgr is None or mascara is None or bgr.ndim != 3 or mascara.shape != bgr.shape[:2] or not np.any(mascara):
        return rechazo('mascara_invalida')
    negro, blanco = float(p['negro_L_max']), float(p['blanco_L_min'])
    if not 0 <= negro < blanco <= 100:
        raise ValueError('umbrales L* inválidos')
    ys, xs = np.where(mascara != 0)
    lado = min(xs.max()-xs.min()+1, ys.max()-ys.min()+1)
    erosion = max(0, int(round(lado * p.get('erosion_relativa_lado_menor', 0.05))))
    interior = (mascara != 0).astype(np.uint8)
    if erosion:
        interior = cv2.erode(interior, np.ones((2*erosion+1, 2*erosion+1), np.uint8))
    total = int(np.count_nonzero(interior))
    if not total:
        return rechazo('interior_vacio')
    color = aplicar_balance_bgr(bgr, p['balance_bgr']) if 'balance_bgr' in p else bgr
    lab = cv2.cvtColor(color, cv2.COLOR_BGR2LAB)
    l = lab[:, :, 0].astype(np.float32) * (100.0 / 255.0)
    # Píxeles recortados del sensor y reflejos locales extremos no cuentan.
    clip = np.all(bgr >= int(p.get('saturacion_sensor_min', 255)), axis=2) | np.all(bgr <= int(p.get('recorte_oscuro_max', 0)), axis=2)
    if np.count_nonzero(clip & (interior != 0)) / total > p.get('fraccion_recorte_max', .2):
        return rechazo('sensor_recortado')
    croma = np.hypot(lab[:, :, 1].astype(np.float32) - 128, lab[:, :, 2].astype(np.float32) - 128)
    if float(np.median(croma[interior != 0])) > p.get('croma_max', 20):
        return rechazo('croma_excesivo')
    base = l[interior != 0]
    med_base = float(np.median(base))
    reflejo = l > med_base + float(p.get('reflejo_delta_L', 20.0))
    util = (interior != 0) & ~clip & ~reflejo
    fraccion = float(util.sum() / total)
    mascara_util = util.astype(np.uint8)*255
    if fraccion < p['fraccion_util_min'] or not util.any():
        return rechazo('area_util_insuficiente', mascara_util, fraccion)
    valores = l[util]
    mediana = float(np.median(valores))
    dispersion = float(np.median(np.abs(valores-mediana)))
    if dispersion > p.get('dispersion_max', 100):
        return rechazo('dispersion_excesiva', mascara_util, fraccion, mediana, dispersion)
    if mediana <= negro:
        resultado = 'negro'
        margen = (negro-mediana)/max(negro, 1.)
    elif mediana >= blanco:
        resultado = 'blanco'
        margen = (mediana-blanco)/max(100.-blanco, 1.)
    else:
        return rechazo('color_ambiguo', mascara_util, fraccion, mediana, dispersion)
    confianza = float(min(1., max(0., fraccion * (0.5 + 0.5*margen))))
    return Medicion(resultado, confianza, mediana, dispersion, fraccion, 'ok', mascara_util)
