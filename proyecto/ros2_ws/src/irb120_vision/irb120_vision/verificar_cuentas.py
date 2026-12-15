#!/usr/bin/env python3
"""Comprobar con la cámara que los cuentarrevoluciones del IRB 120 siguen bien contados.

Un eje mal contado corre la pinza decenas de mm aunque el controlador crea estar bien. La cámara está calibrada con
marcadores ArUco FIJOS en la mesa (no depende de los ángulos de hoy). En varias posturas ALTAS la cámara ve las dos
puntas azules de la pinza y se compara con la punta que calcula el controlador (toques_robot.csv). No hace falta suponer
la altura con el ojo: el rayo del píxel se corta con el plano Z que dice el controlador (calib_robot.pixel_a_plano).

    brazo vision-verificar-cuentas posturas --perfil P [--desde J1..J6 | --desde-ultima] [--escribir RUTA]
    brazo vision-verificar-cuentas capturar --perfil P [--puntos 6]
    brazo vision-verificar-cuentas informe  --perfil P [--prefijo cta] [--fotos DIR] [--toques CSV] [--camara YAML]

Flujo: `posturas --escribir` deja dos propuestas en la cola (etiquetas cta<sello>_01…, NUNCA «cal»: esas alimentan la
calibración); `capturar` (en otra terminal, con «Visión CW» PARADA: la cámara tiene un solo dueño) fotografía cada
toque nuevo cta* mientras `vision-cola` ejecuta; `informe` repite la comparación desde las fotos guardadas.

ESTO NO REEMPLAZA mirar las 6 marcas de los ejes ni la verificación en alto sobre el cubo (`--solo-aprox`).
COHERENTE NO AUTORIZA A BAJAR.

LÍMITES CONOCIDOS (quedan escritos a propósito):
  * Una sola cámara no ve bien el error a lo largo de su propio rayo: un corrimiento de la pinza hacia o desde la
    cámara se ve poco en la imagen aunque sea de decenas de mm.
  * El eje 6 (y en parte el 4 y el 5) casi no mueve el punto medio de las puntas, así que un error ahí puede pasar
    inadvertido en dX/dY. Para el eje 6 se informa además el ángulo de la línea entre las dos puntas en la imagen frente
    al previsto (informativo, no entra en el veredicto); los ejes 4 y 5 NO quedan cubiertos por esa comprobación.
  * El veredicto solo mira la punta (X, Y a la Z del controlador); no prueba la orientación de la pinza.
"""

import argparse
import csv
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

from irb120_vision import calib_robot as CR
from irb120_vision import mover_cola as M
from irb120_vision import proponer_retiro as PR

# --- Posturas altas (calibración buena del 12/12) -----------------------------------------------------------------
# Ejes j1..j6 copiados de sesion_cw/toques_robot.csv (filas cal14, cal18, cal20, cal22, cal24, cal26; punta a Z ≥ 430 mm,
# inclinación 35°, ya recorridas con el robot real). Son copia exacta: no se recalculan con la IK.
POSTURAS_12_12 = {
    'cal14': [11.613, 16.546, -18.023, -1.112, 56.493, 1.936],      # punta Z 430
    'cal18': [3.664, 23.632, -27.312, 4.242, 58.916, -7.392],       # Z 430
    'cal20': [4.01, 19.389, -31.52, 3.717, 67.317, -6.346],         # Z 480
    'cal22': [12.792, 12.448, -22.763, -1.766, 65.36, 3.026],       # Z 480
    'cal24': [10.632, 32.532, -50.328, -0.377, 72.803, 0.628],      # Z 480
    'cal26': [18.825, 25.125, -39.363, -5.388, 69.642, 9.129],      # Z 480
}
PREFIJO = 'cta'                 # etiquetas de registro cta<sello>_NN; jamás «cal» (alimentaría la calibración)
PISO_Z_MM = 400.                # la punta no baja de esto en ningún tramo
SALTO_TRAMO_DEG = 25.           # los saltos se parten en tramos de a lo sumo esto (la cola rechaza > 30°)
PAUSA_FOTO_S = 3.               # tiempo quieto en cada postura para la foto
PUNTA_MM = 168.
NOMBRE_CARPETA = 'verif_cuentas'
NOMBRE_INFORME = 'informe.json'
CALIBRACION_MAX_H = 12.         # una calibración ArUco más vieja que esto se avisa

# --- Veredicto (distancia en base_link entre la punta vista y la del controlador, en el plano Z del controlador) -------
MIN_VALIDAS = 4                 # menos posturas con detección = INSUFICIENTE
# 15/12, fotos del 12/12 con la cámara en otro sitio y calibrada SOLO con ArUco (cuentas buenas): mediana 2,0, máx 2,3 mm.
# Restando un error al controlador en esas fotos, la mediana da: 3° en J1/J2/J3 → 25 / 17 / 11 mm; 1° → 7 / 4 / 3 mm.
# O sea: 3° se detecta en los tres ejes; 1° en J3 NO (para eso está la verificación en alto sobre el cubo).
COHERENTE_MEDIANA_MM = 4.       # COHERENTE: mediana ≤ 4 mm …
COHERENTE_MAX_MM = 8.           # … y máximo ≤ 8 mm
MAL_MEDIANA_MM = 15.            # MAL CONTADO: mediana > 15 mm; entre medias, DUDOSO
ANGULO_TOL_DEG = 5.             # informativo (eje 6): diferencia de ángulo de la línea de puntas; el 12/12 salió ≤ 2,2°

ANGULO_DETECCION_DEG = 15.      # una postura cuya línea de puntas discrepa así de la MEDIANA de las demás es una mala detección

# --- Pista de eje (HIPÓTESIS) -------------------------------------------------------------------------------------
PISTA_EJES = (0, 1, 2)          # J1, J2, J3
PISTA_RANGO_DEG = 20.           # δ buscado en [-20°, 20°]
PISTA_PASO_DEG = 0.5
PISTA_TOPE_PX = 40.             # el error de cada postura cuenta hasta este tope: una detección fallida suelta no domina el ajuste
AMBIGUO_FACTOR = 1.5            # si el segundo mejor eje deja un residuo < 1,5 × el del mejor, no se distinguen

AVISO_ALCANCE = ('Esto NO reemplaza mirar las 6 marcas de los ejes ni la verificación en alto sobre el cubo (--solo-aprox). '
                 'COHERENTE no autoriza a bajar.')
AVISO_LIMITES = ('Límites: una sola cámara no ve bien el error a lo largo de su rayo; el eje 6 (y en parte el 4 y el 5) casi no '
                 'mueve el punto medio de las puntas y puede pasar inadvertido. Eje 6: solo la línea de puntas (informativa); '
                 'ejes 4 y 5: NO cubiertos.')


class ErrorVerificacion(Exception):
    """Mensaje en español para el operador; no es un fallo de programa."""


# --- Propuestas de posturas -----------------------------------------------------------------------------------------

def _orden_voraz(desde):
    """Etiquetas de POSTURAS_12_12 ordenadas: la más cercana a `desde` primero y luego siempre la más cercana a la última."""
    pendientes, actual, orden = dict(POSTURAS_12_12), list(desde), []
    while pendientes:
        k = min(pendientes, key=lambda e: max(abs(a - b) for a, b in zip(pendientes[e], actual)))
        orden.append(k)
        actual = pendientes.pop(k)
    return orden


def _tramos(qa, qb, piso, nombre):
    """Postura intermedias y final de qa → qb (saltos ≤ SALTO_TRAMO_DEG, validados como lo hará la cola)."""
    pasos, previo = [], list(qa)
    for qi in PR._interpolar(qa, qb, SALTO_TRAMO_DEG):
        qi = PR._redondear(qi)
        motivo = M.validar(qi, previo)
        if motivo:
            raise PR.ErrorPropuesta(f'{nombre}: {motivo}')
        zt = M.tramo_z_min(previo, qi, PUNTA_MM)
        if zt < piso:
            raise PR.ErrorPropuesta(f'{nombre}: la punta bajaría a Z={zt:.1f} < {piso:.0f} mm')
        pasos.append(qi)
        previo = qi
    return pasos


def posturas(desde=None, sello=None, piso=PISO_Z_MM, pausa_s=PAUSA_FOTO_S):
    """→ [propuesta1, propuesta2] para la cola (dicts JSON). PR.ErrorPropuesta si algo no cumple (no se escribe nada).

    1.ª: traslado desde `desde` (por defecto todo en 0) hasta la postura alta más cercana, y solo esa foto.
    2.ª: las otras cinco, encadenadas por cercanía. Cada propuesta lleva «partida» = los 6 ángulos desde los que sale
    (la cola lo comprobará contra la posición real). Etiquetas cta<sello>_01…, con pausa_s para la foto."""
    desde = [float(v) for v in (desde if desde is not None else [0.] * 6)]
    if len(desde) != 6:
        raise PR.ErrorPropuesta('--desde necesita 6 ángulos')
    sello = sello or datetime.now().strftime('%d%H%M%S')
    orden = _orden_voraz(desde)
    etiquetas = {k: f'{PREFIJO}{sello}_{i:02d}' for i, k in enumerate(orden, 1)}
    props, previo = [], desde
    for n, grupo in enumerate((orden[:1], orden[1:]), 1):
        pasos, partida = [], list(previo)
        for k in grupo:
            q = PR._redondear(POSTURAS_12_12[k])
            *inter, final = _tramos(previo, q, piso, f'{etiquetas[k]} (origen {k})')
            pasos += [{'q': qi} for qi in inter]
            pasos.append({'q': final, 'registrar': etiquetas[k], 'pausa_s': pausa_s})
            previo = final
        nota = (f'VERIFICAR CUENTAS {n}/2: ' + (f'traslado desde {[round(v, 3) for v in partida]} y foto de {etiquetas[grupo[0]]}'
                                                 if n == 1 else f'fotos de {", ".join(etiquetas[k] for k in grupo)}')
                + f'. Posturas altas del 12/12 (punta Z ≥ 430, inclinación 35°), quieto {pausa_s:g} s en cada una. '
                + 'NO reemplaza mirar las marcas ni la verificación en alto; COHERENTE no autoriza a bajar')
        props.append({'id': f'{PREFIJO}{sello}_p{n}', 'z_min': int(piso), 'nota': nota,
                      'partida': [round(v, 3) for v in partida], 'secuencia': pasos})
    return props


# --- Lectura de datos -------------------------------------------------------------------------------------------------

def leer_filas(ruta, prefijo=PREFIJO):
    """Filas completas de toques_robot.csv cuya etiqueta empieza por `prefijo` (sin distinguir mayúsculas), en orden;
    si una etiqueta se repite manda la última. Las filas a medias se ignoran."""
    ruta = Path(ruta)
    if not ruta.is_file():
        return []
    filas = {}
    with ruta.open(encoding='utf-8', newline='') as f:
        for r in csv.DictReader(f):
            try:
                if r['etiqueta'].strip().lower().startswith(prefijo.lower()):
                    CR.centro_marcador(r)
                    float(r['X']), float(r['Y']), float(r['Z'])
                    filas[r['etiqueta'].strip()] = {**r, 'etiqueta': r['etiqueta'].strip()}
            except (KeyError, TypeError, ValueError, AttributeError):
                continue
    return list(filas.values())


def _ejes_de(fila):
    try:
        return [float(fila[f'j{i}']) for i in range(1, 7)]
    except (KeyError, TypeError, ValueError):
        return None


def aviso_calibracion(ruta_camara, ahora=None, maximo_h=CALIBRACION_MAX_H):
    """Texto de aviso si camara_robot.yaml es vieja (o no tiene fecha); '' si es de hoy. Usa la clave «fecha»."""
    ahora = ahora or datetime.now()
    try:
        fecha = (yaml.safe_load(Path(ruta_camara).read_text(encoding='utf-8')) or {}).get('fecha')
        edad = (ahora - datetime.fromisoformat(str(fecha))).total_seconds() / 3600.
    except (OSError, ValueError, TypeError, yaml.YAMLError):
        return f'AVISO: {ruta_camara} no tiene una fecha legible: no se sabe si la calibración ArUco es de hoy.'
    if edad > maximo_h:
        return (f'AVISO: la calibración de la cámara ({Path(ruta_camara).name}, {fecha}) tiene {edad:.0f} h (> {maximo_h:g} h): '
                'si la cámara se movió, recalibra con los ArUco antes de fiarte de este informe.')
    return ''


# --- Detección ---------------------------------------------------------------------------------------------------------

def _dos_puntas(bgr, u_max=640, area_min=250, n_extremo=12):
    """Las dos puntas por separado, con el mismo criterio que calib_robot.detectar_puntas_pinza (que da el punto medio)."""
    m = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), *CR.HSV_PUNTAS)
    m[:, int(u_max):] = 0
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    comps = sorted([(st[k, cv2.CC_STAT_AREA], k) for k in range(1, n) if st[k, cv2.CC_STAT_AREA] >= area_min], reverse=True)[:2]
    if len(comps) < 2:
        return None
    out = []
    for _, k in comps:
        ys, xs = np.where(lab == k)
        j = np.argsort(xs)[:n_extremo]
        out.append((float(xs[j].mean()), float(ys[j].mean())))
    return out


def detectar(bgr_preparada):
    """({'u','v','area','ang'}, '') o (None, motivo). ang = ángulo (° en [0, 180)) de la línea entre las dos puntas en la imagen."""
    r, motivo = CR.detectar_puntas_pinza(bgr_preparada)
    if r is None:
        return None, motivo
    ang = None
    p = _dos_puntas(bgr_preparada)
    if p:
        ang = math.degrees(math.atan2(p[0][1] - p[1][1], p[0][0] - p[1][0])) % 180.
    return {'u': r[0], 'v': r[1], 'area': r[2], 'ang': ang}, ''


def _eje_y_herramienta(fila):
    """Eje Y de la herramienta en base_link (los dedos se abren a lo largo de él), del cuaternión del controlador."""
    w, x, y, z = (float(fila[k]) for k in ('qw', 'qx', 'qy', 'qz'))
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)])


def angulo_previsto(cam, fila, semiapertura_mm=10.):
    """Ángulo (° en [0, 180)) que debería tener en la imagen la línea entre las dos puntas, según la pose del controlador.
    No depende de la semiapertura (solo de la dirección). 12/12: el eje Y de la herramienta casó con el observado a ≤ 2,2°."""
    p = np.array([float(fila['X']), float(fila['Y']), float(fila['Z'])])
    a = _eje_y_herramienta(fila)
    uv = CR.base_a_pixel(cam, np.array([p + semiapertura_mm * a, p - semiapertura_mm * a]))
    d = uv[0] - uv[1]
    return math.degrees(math.atan2(d[1], d[0])) % 180.


def _dif_angulo(a, b):
    return (a - b + 90.) % 180. - 90.


# --- Comparación, veredicto y pista -----------------------------------------------------------------------------------

def veredicto(distancias_mm):
    """'COHERENTE' | 'DUDOSO' | 'MAL CONTADO' | 'INSUFICIENTE' a partir de las distancias (mm) de las posturas válidas."""
    d = [float(v) for v in distancias_mm if v is not None and math.isfinite(v)]
    if len(d) < MIN_VALIDAS:
        return 'INSUFICIENTE'
    med, mx = float(np.median(d)), max(d)
    if med <= COHERENTE_MEDIANA_MM and mx <= COHERENTE_MAX_MM:
        return 'COHERENTE'
    if med > MAL_MEDIANA_MM:
        return 'MAL CONTADO'
    return 'DUDOSO'


def comparar_fila(cam, fila, det, motivo=''):
    """Resultado de una postura. det = salida de `detectar` (dict) o None con el motivo."""
    r = {'etiqueta': fila['etiqueta'], 'valida': False, 'motivo': motivo or 'sin detección',
         'z_mm': float(fila['Z']), 'previsto_xy': [float(fila['X']), float(fila['Y'])]}
    if det is None:
        return r
    r.update(u=det['u'], v=det['v'])
    xy = CR.pixel_a_plano(cam, [det['u'], det['v']], r['z_mm'])
    if not np.all(np.isfinite(xy)):
        r['motivo'] = 'el rayo del píxel no corta el plano Z del controlador'
        return r
    dx, dy = float(xy[0]) - r['previsto_xy'][0], float(xy[1]) - r['previsto_xy'][1]
    r.update(valida=True, motivo='', dX=dx, dY=dy, dist_mm=math.hypot(dx, dy), visto_xy=[float(xy[0]), float(xy[1])])
    if det.get('ang') is not None:
        r['ang_obs'] = det['ang']
        r['ang_prev'] = angulo_previsto(cam, fila)
        r['ang_dif'] = _dif_angulo(det['ang'], r['ang_prev'])
    return r


def _rms_px(cam, qs, uvs, eje, delta, punta_mm):
    e = []
    for q, uv in zip(qs, uvs):
        qq = list(q)
        qq[eje] += delta
        p = M.fk_punta(qq, punta_mm)[0]
        e.append(np.asarray(CR.base_a_pixel(cam, np.array(p))).reshape(2) - uv)
    return float(np.sqrt(np.mean(np.minimum(np.sum(np.square(e), axis=1), PISTA_TOPE_PX ** 2))))


def pista_eje(cam, filas, pixeles, punta_mm=PUNTA_MM, ejes=PISTA_EJES, rango_deg=PISTA_RANGO_DEG, paso_deg=PISTA_PASO_DEG):
    """HIPÓTESIS de eje culpable (NUNCA una corrección a aplicar).

    Para cada eje de `ejes` (0=J1, 1=J2, 2=J3) POR SEPARADO busca por mínimos cuadrados 1D el error constante δ que mejor
    explica los píxeles observados: la punta real estaría en FK(q_controlador + δ) (signo: los dedos reales están en
    q_controlador + δ) y se proyecta con base_a_pixel. El error de cada postura se topa en PISTA_TOPE_PX para que una
    detección fallida no domine. `filas` llevan j1..j6 y `pixeles` es el (u, v) observado de cada una.
    → lista de {'eje', 'delta_deg', 'residuo_px', 'residuo_base_px'} ordenada por residuo; [] si faltan ejes o datos (< 3)."""
    qs, uvs = [], []
    for f, uv in zip(filas, pixeles):
        q = _ejes_de(f)
        if q is not None and uv is not None:
            qs.append(q)
            uvs.append(np.asarray(uv, float))
    if len(qs) < 3:
        return []
    base = _rms_px(cam, qs, uvs, 0, 0., punta_mm)
    salida = []
    for eje in ejes:
        malla = np.arange(-rango_deg, rango_deg + paso_deg / 2, paso_deg)
        errs = [_rms_px(cam, qs, uvs, eje, float(d), punta_mm) for d in malla]
        k = int(np.argmin(errs))
        a, b = float(malla[max(k - 1, 0)]), float(malla[min(k + 1, len(malla) - 1)])
        g = (math.sqrt(5) - 1) / 2                         # sección áurea sobre el intervalo vecino al mínimo
        c, d = b - g * (b - a), a + g * (b - a)
        fc, fd = _rms_px(cam, qs, uvs, eje, c, punta_mm), _rms_px(cam, qs, uvs, eje, d, punta_mm)
        for _ in range(30):
            if fc < fd:
                b, d, fd = d, c, fc
                c = b - g * (b - a)
                fc = _rms_px(cam, qs, uvs, eje, c, punta_mm)
            else:
                a, c, fc = c, d, fd
                d = a + g * (b - a)
                fd = _rms_px(cam, qs, uvs, eje, d, punta_mm)
        delta = (a + b) / 2.
        salida.append({'eje': f'J{eje + 1}', 'delta_deg': float(delta), 'residuo_px': _rms_px(cam, qs, uvs, eje, delta, punta_mm),
                       'residuo_base_px': base})
    return sorted(salida, key=lambda s: s['residuo_px'])


def descartar_malas(posturas_):
    """Anula las posturas cuya línea de puntas discrepa de la mediana de las demás (la manguera tapa un dedo, etc.).
    Se compara con las otras y no con lo previsto: un error real del eje 6 gira la línea en TODAS y no se descarta."""
    con = [p for p in posturas_ if p['valida'] and 'ang_dif' in p]
    if len(con) < MIN_VALIDAS:
        return posturas_
    med = float(np.median([p['ang_dif'] for p in con]))
    for p in con:
        if abs(_dif_angulo(p['ang_dif'], med)) > ANGULO_DETECCION_DEG:
            p.update(valida=False, motivo=f"mala detección: línea de puntas {p['ang_dif']:+.0f}° y en las demás {med:+.0f}° (descartada, "
                                          f"daba {p['dist_mm']:.1f} mm)")
    return posturas_


def evaluar(cam, filas, detecciones):
    """Informe completo. detecciones = {etiqueta: (det|None, motivo)}. → dict serializable."""
    posturas_ = descartar_malas([comparar_fila(cam, f, *detecciones.get(f['etiqueta'], (None, 'sin foto'))) for f in filas])
    validas = [p for p in posturas_ if p['valida']]
    dist = [p['dist_mm'] for p in validas]
    v = veredicto(dist)
    res = {'n_posturas': len(posturas_), 'n_validas': len(validas),
           'mediana_mm': float(np.median(dist)) if dist else None, 'max_mm': max(dist) if dist else None}
    difs = [abs(p['ang_dif']) for p in validas if 'ang_dif' in p]
    res['ang_mediana_deg'] = float(np.median(difs)) if difs else None
    res['ang_max_deg'] = max(difs) if difs else None
    pista = None
    if v != 'COHERENTE':
        por_et = {f['etiqueta']: f for f in filas}
        pf = [por_et[p['etiqueta']] for p in validas]
        pista = pista_eje(cam, pf, [(p['u'], p['v']) for p in validas])
    return {'veredicto': v, 'resumen': res, 'posturas': posturas_, 'pista': pista,
            'umbrales': {'validas_min': MIN_VALIDAS, 'coherente_mediana_mm': COHERENTE_MEDIANA_MM,
                         'coherente_max_mm': COHERENTE_MAX_MM, 'mal_mediana_mm': MAL_MEDIANA_MM}}


def texto_informe(inf):
    l = ['etiqueta        Z_ctrl     dX      dY    dist   ang_vis ang_prev  dif   observación']
    for p in inf['posturas']:
        if p['valida']:
            ang = (f"{p['ang_obs']:8.1f}{p['ang_prev']:8.1f}{p['ang_dif']:6.1f}" if 'ang_dif' in p else ' ' * 22)
            l.append(f"{p['etiqueta']:<14s}{p['z_mm']:7.1f}{p['dX']:8.1f}{p['dY']:8.1f}{p['dist_mm']:8.1f} {ang}")
        else:
            l.append(f"{p['etiqueta']:<14s}{p['z_mm']:7.1f}   SIN VALOR: {p['motivo']}")
    r = inf['resumen']
    l.append('')
    if r['n_validas']:
        l.append(f"Válidas {r['n_validas']}/{r['n_posturas']}: mediana {r['mediana_mm']:.1f} mm, máximo {r['max_mm']:.1f} mm "
                 f"(dX, dY y dist en base_link, en el plano Z de la punta según el controlador).")
    else:
        l.append(f"Válidas 0/{r['n_posturas']}.")
    if r.get('ang_mediana_deg') is not None:
        marca = '' if r['ang_max_deg'] <= ANGULO_TOL_DEG else f'  <-- SOBRE {ANGULO_TOL_DEG:g}°: revisa el eje 6 (y 4/5) con las marcas'
        l.append(f"Eje 6 (informativo): línea de puntas vs previsto, mediana {r['ang_mediana_deg']:.1f}°, máx {r['ang_max_deg']:.1f}°{marca}")
    else:
        l.append('Eje 6: sin ángulo de la línea de puntas (no cubierto).')
    u = inf['umbrales']
    l.append(f"VEREDICTO: {inf['veredicto']}  (COHERENTE: ≥{u['validas_min']} válidas, mediana ≤{u['coherente_mediana_mm']:g} mm y máx "
             f"≤{u['coherente_max_mm']:g} mm; MAL CONTADO: mediana >{u['mal_mediana_mm']:g} mm; INSUFICIENTE: <{u['validas_min']} válidas)")
    if inf['pista']:
        l.append('')
        l.append('PISTA DE EJE (HIPÓTESIS, no una corrección a aplicar; cada eje se prueba por separado):')
        for s in inf['pista']:
            l.append(f"  {s['eje']}: δ = {s['delta_deg']:+.2f}°  residuo {s['residuo_px']:.1f} px (con δ=0: {s['residuo_base_px']:.1f} px)")
        a, b = inf['pista'][0], inf['pista'][1] if len(inf['pista']) > 1 else None
        if b and b['residuo_px'] < AMBIGUO_FACTOR * max(a['residuo_px'], 0.3):
            l.append(f"  {a['eje']} y {b['eje']} explican casi igual de bien: con una sola cámara no se distinguen.")
        elif a['residuo_px'] > 3.:
            l.append('  Ningún eje por sí solo explica bien lo visto (residuo > 3 px): puede ser otro eje, varios, o una mala detección.')
        l.append('  Lo que se haga con esto se decide con las marcas de los ejes y el FlexPendant, no con este número.')
    l += ['', AVISO_ALCANCE, AVISO_LIMITES]
    return '\n'.join(l)


def codigo_salida(inf):
    return 0 if inf['veredicto'] == 'COHERENTE' else 1


def guardar_informe(ruta, inf):
    ruta = Path(ruta)
    ruta.parent.mkdir(parents=True, exist_ok=True)
    ruta.write_text(json.dumps(inf, ensure_ascii=False, indent=1, default=float), encoding='utf-8')
    return ruta


# --- capturar / informe -----------------------------------------------------------------------------------------------

def _detectar_foto(bgr, balance):
    return detectar(CR._preparar(bgr, balance))


def capturar(perfil, carpeta, camara=None, puntos=6, cam_modelo=None, espera_s=.4, sondeo_s=.25, incluir_existentes=False,
             imprimir=print, ahora=None):
    """Vigila toques_robot.csv junto al perfil: por cada fila nueva cta* toma la mediana de 5 cuadros, guarda
    verif_cuentas/<etiqueta>.png y la compara. Termina tras `puntos` filas o con Ctrl-C; imprime el informe y guarda
    verif_cuentas/informe.json. `camara` (siguiente()/cerrar()) se puede inyectar; `cam_modelo` = CamaraRobot."""
    carpeta = Path(carpeta)
    ruta_cam = carpeta / CR.NOMBRE_CAMARA
    imprimir('ATENCIÓN: la cámara tiene un solo dueño: antes de capturar hay que PARAR «Visión CW» (y cualquier otro programa que la use).')
    aviso = aviso_calibracion(ruta_cam, ahora)
    if aviso:
        imprimir(aviso)
    cam_modelo = cam_modelo or CR.cargar_camara(ruta_cam)
    out = carpeta / NOMBRE_CARPETA
    out.mkdir(exist_ok=True)
    balance = CR._balance(perfil)
    if camara is None:
        from .camara import CamaraV4L2
        cam_ = CamaraV4L2(perfil['captura'])
    else:
        cam_ = camara
    ruta_t = carpeta / CR.NOMBRE_TOQUES
    vistas = 0 if incluir_existentes else len(leer_filas(ruta_t))
    detecciones, hechas = {}, 0
    imprimir(f'Vigilando {ruta_t} (etiquetas {PREFIJO}*, {puntos} posturas). Ejecuta las propuestas en `vision-cola`. Ctrl-C para terminar.')
    try:
        while hechas < puntos:
            filas = leer_filas(ruta_t)
            if len(filas) <= vistas:
                time.sleep(sondeo_s)
                continue
            fila, vistas = filas[vistas], vistas + 1
            time.sleep(espera_s)
            for _ in range(2):
                cam_.siguiente()                      # descarta cuadros viejos del búfer
            crudo = np.median([cam_.siguiente() for _ in range(5)], axis=0).astype(np.uint8)
            et = fila['etiqueta']
            cv2.imwrite(str(out / f'{et}.png'), crudo)
            det, motivo = _detectar_foto(crudo, balance)
            detecciones[et] = (det, motivo)
            hechas += 1
            c = comparar_fila(cam_modelo, fila, det, motivo)
            imprimir(f'{et}: ' + (f"dX={c['dX']:+.1f} dY={c['dY']:+.1f} dist={c['dist_mm']:.1f} mm" if c['valida'] else f"SIN DETECCIÓN ({c['motivo']})"))
    except KeyboardInterrupt:
        imprimir('Interrumpido.')
    finally:
        if camara is None:
            cam_.cerrar()
    filas = [f for f in leer_filas(ruta_t) if f['etiqueta'] in detecciones]
    inf = evaluar(cam_modelo, filas, detecciones)
    imprimir(texto_informe(inf))
    imprimir(f'Informe guardado en {guardar_informe(out / NOMBRE_INFORME, inf)}')
    return inf


def informe(perfil, carpeta, prefijo=PREFIJO, fotos=None, toques=None, camara=None, salida=None, imprimir=print, ahora=None):
    """Lo mismo que `capturar` pero desde fotos guardadas, sin cámara. NO escribe nada salvo en `salida` si se da."""
    carpeta = Path(carpeta)
    fotos = Path(fotos) if fotos else carpeta / NOMBRE_CARPETA
    ruta_cam = Path(camara) if camara else carpeta / CR.NOMBRE_CAMARA
    filas = leer_filas(toques or carpeta / CR.NOMBRE_TOQUES, prefijo)
    if not filas:
        raise ErrorVerificacion(f'no hay filas «{prefijo}*» en {toques or carpeta / CR.NOMBRE_TOQUES}')
    aviso = aviso_calibracion(ruta_cam, ahora)
    if aviso:
        imprimir(aviso)
    cam = CR.cargar_camara(ruta_cam)
    balance, detecciones = CR._balance(perfil), {}
    for f in filas:
        img = cv2.imread(str(fotos / f"{f['etiqueta']}.png"), cv2.IMREAD_COLOR)
        detecciones[f['etiqueta']] = (None, f'sin foto en {fotos}') if img is None else _detectar_foto(img, balance)
    inf = evaluar(cam, filas, detecciones)
    imprimir(texto_informe(inf))
    if salida:
        imprimir(f'Informe guardado en {guardar_informe(salida, inf)}')
    return inf


# --- CLI ----------------------------------------------------------------------------------------------------------------

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='accion', required=True)
    p = sub.add_parser('posturas', help='propone las 6 posturas altas para la cola')
    p.add_argument('--perfil', type=Path, help='perfil.yaml (solo para avisar de la edad de la calibración)')
    p.add_argument('--desde', type=float, nargs=6, metavar=('J1', 'J2', 'J3', 'J4', 'J5', 'J6'),
                   help='postura actual del brazo (por defecto todo en 0)')
    p.add_argument('--desde-ultima', action='store_true', help='parte de la última postura medida en cola_resultados.jsonl (junto al --perfil)')
    p.add_argument('--escribir', type=Path, metavar='RUTA', help='agrega las propuestas a este cola_movimientos.jsonl')
    c = sub.add_parser('capturar', help='vigila toques_robot.csv, fotografía cada cta* y compara')
    c.add_argument('--perfil', type=Path, required=True)
    c.add_argument('--puntos', type=int, default=6)
    i = sub.add_parser('informe', help='compara desde fotos guardadas, sin cámara')
    i.add_argument('--perfil', type=Path, required=True)
    i.add_argument('--prefijo', default=PREFIJO)
    i.add_argument('--fotos', type=Path)
    i.add_argument('--toques', type=Path)
    i.add_argument('--camara', type=Path)
    i.add_argument('--salida', type=Path, help='guarda el informe .json aquí (por defecto no se escribe nada)')
    a = ap.parse_args(argv)
    try:
        if a.accion == 'posturas':
            if a.perfil:
                aviso = aviso_calibracion(a.perfil.resolve().parent / CR.NOMBRE_CAMARA)
                if aviso:
                    print(aviso, file=sys.stderr)
            if a.desde_ultima:
                if a.desde is not None or not a.perfil:
                    raise ErrorVerificacion('--desde-ultima necesita --perfil y no se combina con --desde')
                fecha, ident, a.desde = PR.ultima_postura(a.perfil.resolve().parent / M.RESULTADOS)
                print(f'--desde-ultima: postura de {ident} ({fecha}): {a.desde}', file=sys.stderr)
            props = posturas(a.desde)
            if a.escribir:
                PR.escribir(a.escribir, props)
            for pr in props:
                if a.escribir:
                    print(f'{pr["id"]:22s} z_min={pr["z_min"]}  {len(pr["secuencia"])} paso(s)  partida={pr["partida"]}', file=sys.stderr)
                else:
                    print(json.dumps(pr, ensure_ascii=True))
            print(f'{len(props)} propuestas ' + (f'AGREGADAS a {a.escribir}' if a.escribir else '(ensayo: nada escrito; use --escribir RUTA)'),
                  file=sys.stderr)
            print(AVISO_ALCANCE, file=sys.stderr)
            return 0
        from .perfil import cargar
        perfil, base = cargar(a.perfil)
        if a.accion == 'capturar':
            return codigo_salida(capturar(perfil, base, puntos=a.puntos))
        return codigo_salida(informe(perfil, base, a.prefijo, a.fotos, a.toques, a.camara, a.salida))
    except (PR.ErrorPropuesta, ErrorVerificacion, ValueError, OSError) as exc:
        print(f'RECHAZADO: {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
