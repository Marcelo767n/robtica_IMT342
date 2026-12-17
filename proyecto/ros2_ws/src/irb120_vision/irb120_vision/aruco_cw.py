"""Recalibración rápida de la cámara con marcadores ArUco fijos (DICT_4X4_50, ids 0-5, cuadro negro de 50 mm).

Los marcadores se pegan planos sobre superficies FIJAS (mesa o marco de la cinta, nunca sobre la cinta). Dos pasos:
  1. `registrar` (una vez, mientras la calibración con el robot es válida): mide la posición 3D de las 4 esquinas de cada
     marcador en base_link y la guarda en marcadores_aruco.yaml.
  2. `recalibrar` (cada vez que la cámara se mueve): detecta los marcadores en una imagen nueva y recalcula SOLO la pose de
     la cámara (K fija) con las esquinas registradas; escribe cinta_base.yaml y camara_robot.yaml.

    brazo vision aruco registrar|recalibrar --perfil perfil.yaml [--cuadros 10] [--imagen f.png ...] [--escribir]
"""
import datetime
import math
import os
from pathlib import Path
import shutil
import time

import cv2
import numpy as np
import yaml

from .calib_robot import NOMBRE_CAMARA, CamaraRobot, a_calibracion_cinta, base_a_pixel, cargar_camara, guardar_camara, _preparar, _balance
from .cinta_base import NOMBRE_CALIBRACION, NOMBRE_REFERENCIA

NOMBRE_MARCADORES = 'marcadores_aruco.yaml'
IDS_VALIDOS = tuple(range(6))
DICCIONARIO = cv2.aruco.DICT_4X4_50
LADO_MM = 50.
MARCADORES_MIN_REGISTRO = 3   # 12/12: en la mesa solo caben 3; con 3 bien repartidos hay 12 esquinas
MARCADORES_MIN_RECALIBRAR = 3
RMS_MAX_PX = 2.
RANSAC_PX = 4.
MOVIDO_MIN_PX = 1.5                # un marcador a más de esto de donde lo ponen los demás se movió
GRUPO_ALTURA_MM = 6.               # marcadores a menos de esta altura y GRUPO_ANGULO_DEG de inclinación se tratan como coplanares
GRUPO_ANGULO_DEG = 4.
LADO_TOLERANCIA_MM = 3.            # |lado medido − nominal| por encima de esto se avisa (marcador impreso a otra escala o mal detectado)


# --- Detección -----------------------------------------------------------------

def detectar(bgr):
    """{id: esquinas 4x2 float} de los marcadores ids 0-5 de la imagen (esquinas subpíxel; orden ArUco: sup-izq, sup-der, inf-der, inf-izq)."""
    par = cv2.aruco.DetectorParameters()
    par.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICCIONARIO), par)
    gris = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
    esquinas, ids, _ = det.detectMarkers(gris)
    if ids is None:
        return {}
    return {int(i): np.asarray(c, float).reshape(4, 2) for i, c in zip(ids.ravel(), esquinas) if int(i) in IDS_VALIDOS}


def _promediar(imagenes):
    """Detecta en cada cuadro y promedia las esquinas de cada id visto en al menos la mitad de los cuadros."""
    if not len(imagenes):
        raise ValueError('no hay imágenes')
    acum = {}
    for im in imagenes:
        for i, c in detectar(im).items():
            acum.setdefault(i, []).append(c)
    return {i: np.mean(v, 0) for i, v in sorted(acum.items()) if len(v) * 2 >= len(imagenes)}


# --- Geometría -----------------------------------------------------------------

def _rayos(cam, uv):
    """(n, 2) píxeles → direcciones (n, 3) unitarias en base_link."""
    n = cv2.undistortPoints(np.asarray(uv, float).reshape(-1, 1, 2), cam.K, cam.dist).reshape(-1, 2)
    d = np.hstack([n, np.ones((len(n), 1))]) @ cam.R
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def _corte_plano(cam, uv, p0, normal):
    """Puntos (n, 3) donde los rayos de los píxeles cortan el plano (p0, normal)."""
    d, c = _rayos(cam, uv), cam.centro_mm
    s = ((p0 - c) @ normal) / (d @ normal)
    return c + d * s[:, None]


def _plano(P):
    """(centroide, normal con +Z) del plano de mínimos cuadrados de los puntos P (n, 3)."""
    c = P.mean(0)
    n = np.linalg.svd(P - c)[2][-1]
    return c, (n if n[2] >= 0 else -n)


def _agrupar(plano):
    """{id: grupo}: los marcadores cuyo plano PnP (centroide, normal) coincide en altura (< GRUPO_ALTURA_MM) e inclinación
    (< GRUPO_ANGULO_DEG) con los del grupo comparten un plano ajustado a todas sus esquinas, que promedia el ruido de cada uno."""
    grupos = []                                          # [(altura media, normal media, [ids])]
    for i in sorted(plano, key=lambda k: plano[k][0][2]):
        c, n = plano[i]
        for g in grupos:
            if abs(c[2] - g[0]) < GRUPO_ALTURA_MM and math.degrees(math.acos(min(1., float(n @ g[1])))) < GRUPO_ANGULO_DEG:
                g[2].append(i)
                g[0] = float(np.mean([plano[j][0][2] for j in g[2]]))
                g[1] = np.mean([plano[j][1] for j in g[2]], 0)
                g[1] /= np.linalg.norm(g[1])
                break
        else:
            grupos.append([float(c[2]), n, [i]])
    return {i: k for k, g in enumerate(grupos) for i in g[2]}


def _lado_medio(E):
    return float(np.mean([np.linalg.norm(E[(k + 1) % 4] - E[k]) for k in range(4)]))


def _centro_pixel(c):
    """Píxel del centro del cuadrado (la perspectiva lo desplaza del promedio de esquinas): imagen de (.5, .5) por la homografía."""
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [1, 0], [1, 1], [0, 1]]), np.float32(c))
    p = H @ np.array([.5, .5, 1.])
    return p[:2] / p[2]


def _pnp_marcador(cam, c, lado_mm):
    """Esquinas 3D (4, 3) del marcador en base_link según solvePnP IPPE_SQUARE (la altura sale del tamaño del marcador)."""
    h = lado_mm / 2.
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rv, tv = cv2.solvePnP(obj, np.float32(c), cam.K, cam.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        raise ValueError('solvePnP no resolvió un marcador')
    Xc = (cv2.Rodrigues(rv)[0] @ obj.T.astype(float)).T + tv.reshape(3)
    return (cam.R.T @ (Xc - np.asarray(cam.tvec, float).reshape(3)).T).T


# --- Registro -------------------------------------------------------------------

def registrar(cam, imagenes_bgr, lado_mm=LADO_MM, alturas=None):
    """Mide las esquinas 3D (base_link, mm) de cada marcador con la cámara ya calibrada. Devuelve (marcadores, informe).

    marcadores = {id: (4, 3) mm}. Para cada marcador: solvePnP da su plano (altura e inclinación, que dependen del tamaño
    impreso); luego cada esquina es el corte de SU rayo con ese plano, así XY sale del rayo (preciso) y solo la altura
    depende del lado (y la altura por PnP es la parte débil: ±5-10 mm a 700 mm). Si se conoce, `alturas` = {id: Z mm} fija el
    marcador en un plano horizontal a esa Z y el XY queda limitado solo por la cámara. informe['tabla'] = [{id, altura_mm, inclinacion_deg, lado_mm, error_lado_mm, aviso}]."""
    medidas = _promediar(imagenes_bgr)
    if len(medidas) < MARCADORES_MIN_REGISTRO:
        raise ValueError(f'se ven {len(medidas)} marcadores ({sorted(medidas)}); se necesitan al menos {MARCADORES_MIN_REGISTRO} '
                         f'de los ids {IDS_VALIDOS[0]}-{IDS_VALIDOS[-1]} para registrar: acerca/reparte los marcadores y revisa la luz')
    pnp = {i: _pnp_marcador(cam, c, lado_mm) for i, c in medidas.items()}
    plano = {i: _plano(P) for i, P in pnp.items()}
    grupo = _agrupar(plano)
    marcadores, tabla = {}, []
    for i, c in medidas.items():
        miembros = [j for j in pnp if grupo[j] == grupo[i]]
        if i in (alturas or {}):
            p0, n = np.array([0., 0., float(alturas[i])]), np.array([0., 0., 1.])
        else:
            p0, n = _plano(np.vstack([pnp[j] for j in miembros])) if len(miembros) > 1 else plano[i]
        E = _corte_plano(cam, c, p0, n)
        lado = _lado_medio(E)
        marcadores[i] = E
        aviso = '' if abs(lado - lado_mm) <= LADO_TOLERANCIA_MM else f'lado {lado:.1f} mm lejos de {lado_mm:g}: ¿escala de impresión?'
        tabla.append({'id': i, 'grupo': grupo[i], 'altura_mm': float(E[:, 2].mean()), 'inclinacion_deg': math.degrees(math.acos(min(1., n[2]))),
                      'lado_mm': lado, 'error_lado_mm': lado - lado_mm, 'aviso': aviso})
    return marcadores, {'tabla': tabla, 'lado_mm': lado_mm, 'rms_cam_px': cam.rms_px}


def guardar_marcadores(marcadores, ruta, informe=None, cam=None, fecha=None, lente=None):
    """marcadores_aruco.yaml (escritura atómica, copia .bak si ya existía). `lente` = (K, dist, notas) del ajuste con varias vistas."""
    ruta = Path(ruta)
    por_id = {t['id']: t for t in (informe or {}).get('tabla', [])}
    datos = {'fecha': fecha or time.strftime('%Y-%m-%dT%H:%M:%S'), 'diccionario': 'DICT_4X4_50', 'lado_mm': float((informe or {}).get('lado_mm', LADO_MM)),
             'calibracion_origen': ({'rms_px': float(cam.rms_px), 'centro_mm': [float(v) for v in cam.centro_mm], 'n_puntos': int(cam.n_puntos)} if cam else {}),
             'marcadores': {int(i): {'esquinas_mm': [[float(v) for v in p] for p in E], 'altura_mm': float(E[:, 2].mean()),
                                     'inclinacion_deg': float(por_id.get(i, {}).get('inclinacion_deg', 0.)), 'lado_mm': _lado_medio(E)}
                            for i, E in sorted(marcadores.items())}}
    if lente is not None:
        datos['lente'] = {'K': [[float(v) for v in f] for f in np.asarray(lente[0])], 'dist': [float(v) for v in np.ravel(lente[1])], 'notas': str(lente[2])}
    if ruta.exists():
        shutil.copy2(ruta, ruta.with_name(ruta.name + '.bak'))
    tmp = ruta.with_name(ruta.name + '.tmp')
    tmp.write_text(yaml.safe_dump(datos, allow_unicode=True, default_flow_style=None, sort_keys=False), encoding='utf-8')
    os.replace(tmp, ruta)
    return ruta


def cargar_lente(ruta, K=None, dist=None):
    """(K, dist) que van con esos marcadores (ajuste con varias vistas); sin ellas, las que se pasan (las de camara_robot.yaml)."""
    le = (yaml.safe_load(Path(ruta).read_text(encoding='utf-8')) or {}).get('lente')
    return (K, dist) if not le else (np.array(le['K'], float).reshape(3, 3), np.array(le['dist'], float))


def cargar_marcadores(ruta):
    """{id: (4, 3) mm} de marcadores_aruco.yaml."""
    d = yaml.safe_load(Path(ruta).read_text(encoding='utf-8'))
    m = {int(i): np.array(v['esquinas_mm'], float).reshape(4, 3) for i, v in d['marcadores'].items()}
    if len(m) < MARCADORES_MIN_REGISTRO:
        raise ValueError(f'{ruta} tiene {len(m)} marcadores; se esperaban al menos {MARCADORES_MIN_REGISTRO}')
    return m


# --- Recalibración ----------------------------------------------------------------

def _pnp(K, dist, X, uv, ransac=False):
    """(rvec, tvec, máscara de esquinas dentro) por SQPNP (con RANSAC si se pide) y refinado LM con K fija."""
    X, uv = np.ascontiguousarray(X, np.float64), np.ascontiguousarray(uv, np.float64)
    if ransac:
        ok, rv, tv, d = cv2.solvePnPRansac(X, uv, K, dist, reprojectionError=RANSAC_PX, iterationsCount=500, flags=cv2.SOLVEPNP_SQPNP)
        dentro = np.zeros(len(X), bool)
        if ok and d is not None:
            dentro[d.ravel()] = True
    else:
        ok, rv, tv = cv2.solvePnP(X, uv, K, dist, flags=cv2.SOLVEPNP_SQPNP)
        dentro = np.ones(len(X), bool)
    if not ok or dentro.sum() < 6:
        raise ValueError('solvePnP no encontró una cámara coherente con las esquinas detectadas')
    rv, tv = cv2.solvePnPRefineLM(X[dentro], uv[dentro], K, dist, rv, tv)
    return rv, tv, dentro


def _rms(K, dist, rv, tv, X, uv):
    pr = cv2.projectPoints(np.asarray(X, float).reshape(-1, 1, 3), rv, tv, K, dist)[0].reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((pr - uv) ** 2, 1))))


def marcador_movido(K, dist, marcadores, vistos):
    """Id del marcador que ya no está donde se registró (se despegó, se dobló), o None. Con 4 o más a la vista: si sin uno los demás cuadran
    mucho mejor y ese queda lejos, es él; con 3 no se puede saber cuál."""
    ids = sorted(vistos)
    if len(ids) < 4:
        return None
    junta = lambda q: (np.vstack([marcadores[i] for i in q]), np.vstack([vistos[i] for i in q]))
    X, uv = junta(ids)
    rv, tv, _ = _pnp(K, dist, X, uv)
    todos, mejor = _rms(K, dist, rv, tv, X, uv), None
    for i in ids:
        X, uv = junta([j for j in ids if j != i])
        rv, tv, _ = _pnp(K, dist, X, uv)
        r, fuera = _rms(K, dist, rv, tv, X, uv), _rms(K, dist, rv, tv, marcadores[i], vistos[i])
        if mejor is None or r < mejor[0]:
            mejor = (r, fuera, i)
    r, fuera, i = mejor
    return i if r < .5 * todos and fuera > max(MOVIDO_MIN_PX, 5. * r) else None


def recalibrar(K, marcadores, bgr, dist=None, max_rms_px=RMS_MAX_PX):
    """Pose de la cámara (K fija) desde una imagen con >= 3 marcadores registrados. Devuelve (CamaraRobot, informe).

    informe: 'rms_px', 'ids', 'descartados' (ids con esquinas fuera del ajuste), 'tabla' (por marcador: error XY en mm de su centro dejándolo fuera del ajuste, sobre su propio plano),
    'ajuste' y 'reserva' = (puntos3d, pixeles, etiquetas) listos para `a_cinta`. Lanza ValueError si hay < 3 marcadores o rms > max_rms_px."""
    K = np.asarray(K, float)
    dist = np.zeros(5) if dist is None else np.asarray(dist, float)
    vistos = {i: c for i, c in detectar(bgr).items() if i in marcadores}
    if len(vistos) < MARCADORES_MIN_RECALIBRAR:
        raise ValueError(f'se ven {len(vistos)} marcadores registrados ({sorted(vistos)}); se necesitan al menos {MARCADORES_MIN_RECALIBRAR}')
    movido = marcador_movido(K, dist, marcadores, vistos)
    uv_movido = None if movido is None else vistos.pop(movido)
    ids = sorted(vistos)
    X = np.vstack([marcadores[i] for i in ids])
    uv = np.vstack([vistos[i] for i in ids])
    et = np.repeat(ids, 4)
    rv, tv, dentro = _pnp(K, dist, X, uv, ransac=True)
    if dentro.sum() < .75 * len(X):
        raise ValueError(f'solo {dentro.sum()} de {len(X)} esquinas concuerdan en la pose: algún marcador está movido o mal detectado')
    rms = _rms(K, dist, rv, tv, X[dentro], uv[dentro])
    if rms > max_rms_px:
        raise ValueError(f'el error de reproyección {rms:.2f} px supera {max_rms_px:g} px: ¿algún marcador se movió o la imagen está borrosa?')
    h, w = bgr.shape[:2]
    cam = CamaraRobot(K, dist, rv.reshape(3, 1), tv.reshape(3, 1), (w, h), rms, int(dentro.sum()))
    tabla, res_X, res_uv, res_et = [], [], [], []
    for i in ids:
        E, c = marcadores[i], vistos[i]
        sale = et != i
        rv_i, tv_i, _ = _pnp(K, dist, X[sale & dentro], uv[sale & dentro], ransac=False)
        cam_i = CamaraRobot(K, dist, rv_i.reshape(3, 1), tv_i.reshape(3, 1), (w, h))
        p0, n = _plano(E)
        centro_pix = _centro_pixel(c)
        centro_3d = E.mean(0)
        xy = _corte_plano(cam_i, centro_pix[None], p0, n)[0]
        err = float(np.hypot(*(xy[:2] - centro_3d[:2])))
        tabla.append({'id': i, 'esquinas_ok': int(dentro[et == i].sum()), 'error_centro_mm': err,
                      'error_px': _rms(K, dist, rv, tv, E, c), 'altura_mm': float(centro_3d[2])})
        res_X.append(centro_3d)
        res_uv.append(centro_pix)
        res_et.append(f'm{i}')
    if movido is not None:                          # no entra en el ajuste ni en la reserva, pero se informa cuánto se corrió
        E = marcadores[movido]
        xy = _corte_plano(cam, _centro_pixel(uv_movido)[None], *_plano(E))[0]
        tabla.append({'id': movido, 'esquinas_ok': 0, 'error_centro_mm': float(np.hypot(*(xy[:2] - E.mean(0)[:2]))),
                      'error_px': _rms(K, dist, rv, tv, E, uv_movido), 'altura_mm': float(E[:, 2].mean())})
    return cam, {'rms_px': rms, 'ids': ids, 'movido': movido, 'tabla': tabla, 'descartados': [t['id'] for t in tabla if t['esquinas_ok'] < 4], 'centro_mm': cam.centro_mm,
                 'ajuste': (X[dentro], uv[dentro], [f'm{e}' for e in et[dentro]]), 'reserva': (np.array(res_X), np.array(res_uv), res_et)}


def region_cw(cam, zona_mm, z_cinta_mm, alto_mm=90., margen_px=25.):
    """(u0, v0, u1, v1) que ocupan la zona de la CW y las cajas sobre ella, o None si no se sabe la zona o queda muy chica."""
    if zona_mm is None:
        return None
    z = np.asarray(zona_mm, float)
    uv = np.vstack([base_a_pixel(cam, np.c_[z, np.full(len(z), h)]) for h in (z_cinta_mm, z_cinta_mm + alto_mm)])
    w, h = cam.resolucion
    (u0, v0), (u1, v1) = np.maximum(uv.min(0) - margen_px, 0), np.minimum(uv.max(0) + margen_px, (w - 1, h - 1))
    return (float(u0), float(v0), float(u1), float(v1)) if u1 - u0 > 80 and v1 - v0 > 80 else None


def leer_zona(base):
    """`zona_base_mm` de recuadro_cw.yaml (o None)."""
    ruta = Path(base) / 'recuadro_cw.yaml'
    return (yaml.safe_load(ruta.read_text(encoding='utf-8')) or {}).get('zona_base_mm') if ruta.is_file() else None


def a_cinta(cam, z_cinta_mm, informe, max_mm=5., zona_mm=None):
    """CalibracionCinta 'medida' a partir de la cámara recalibrada: ajuste = esquinas de los marcadores, reserva = centros dejados fuera.

    Lo valida `a_calibracion_cinta` (CalibracionRechazada si el error de reserva supera max_mm)."""
    region = region_cw(cam, zona_mm, z_cinta_mm)           # la homografía se ajusta donde se usa: en la CW
    return a_calibracion_cinta(cam, z_cinta_mm, informe['ajuste'], informe['reserva'], max_mm, region, solo_region=region is not None,
                               notas=f'aruco: marcadores {informe["ids"]}, rms {informe["rms_px"]:.2f} px')


# --- Texto, archivos y CLI -----------------------------------------------------------

def tabla_registro(informe):
    l = ['id  grupo  altura_mm  inclin_deg  lado_mm  err_lado']
    for t in informe['tabla']:
        l.append(f"{t['id']:<3d}{t['grupo']:5d}{t['altura_mm']:11.1f}{t['inclinacion_deg']:12.2f}{t['lado_mm']:9.2f}{t['error_lado_mm']:+10.2f}"
                 + (f"  AVISO: {t['aviso']}" if t['aviso'] else ''))
    return '\n'.join(l)


def tabla_recalibracion(informe):
    l = ['id  esquinas  err_px  altura_mm  err_centro_mm (dejándolo fuera)']
    for t in informe['tabla']:
        l.append(f"{t['id']:<3d}{t['esquinas_ok']:6d}{t['error_px']:10.2f}{t['altura_mm']:10.1f}{t['error_centro_mm']:12.2f}")
    return '\n'.join(l)


def _respaldo(ruta):
    """Copia con sello de fecha del archivo (si existe) antes de sobrescribirlo."""
    ruta = Path(ruta)
    if ruta.exists():
        shutil.copy2(ruta, ruta.with_name(f'{ruta.stem}_{datetime.datetime.now():%Y%m%d_%H%M%S}{ruta.suffix}.bak'))


def escribir_calibracion(base, cam, cal, z_cinta, crudo, origen='aruco'):
    """Escribe cinta_base.yaml, camara_robot.yaml y referencia_camara.png en `base` con copia .bak con sello de fecha de cada uno.
    `crudo` es el cuadro BGR crudo que queda como referencia de cámara fija. Devuelve (ruta_cinta, ruta_ref, ruta_cam)."""
    base = Path(base)
    ruta_cinta, ruta_cam, ruta_ref = base / NOMBRE_CALIBRACION, base / NOMBRE_CAMARA, base / NOMBRE_REFERENCIA
    for r in (ruta_cinta, ruta_cam, ruta_ref):
        _respaldo(r)
    cal.guardar(ruta_cinta)
    guardar_camara(cam, ruta_cam, {'z_cinta_mm': float(z_cinta), 'fecha': cal.fecha, 'origen': origen})
    cv2.imwrite(str(ruta_ref), crudo)
    return ruta_cinta, ruta_ref, ruta_cam


def _cuadros(args, perfil):
    """Imágenes BGR: de --imagen (repetible) o de la cámara (mismo acceso que calib_robot.capturar), con el balance del perfil.
    Devuelve (cuadros con balance, mediana cruda para guardar como referencia)."""
    if args.imagen:
        crudos = [cv2.imread(str(p), cv2.IMREAD_COLOR) for p in args.imagen]
        if any(c is None for c in crudos):
            raise ValueError('no se pudo leer alguna --imagen')
    else:
        from .camara import CamaraV4L2
        cam = CamaraV4L2(perfil['captura'])
        try:
            for _ in range(3):
                cam.siguiente()                                        # descarta cuadros viejos del búfer
            crudos = [cam.siguiente().copy() for _ in range(args.cuadros)]
        finally:
            cam.cerrar()
    balance = _balance(perfil)
    return [_preparar(c, balance) for c in crudos], np.median(crudos, axis=0).astype(np.uint8)


def aruco(args):
    from .perfil import cargar
    perfil, base = cargar(args.perfil)
    ruta_cam, ruta_m = base / NOMBRE_CAMARA, base / NOMBRE_MARCADORES
    cuadros, crudo = _cuadros(args, perfil)
    if args.accion == 'registrar':
        cam = cargar_camara(ruta_cam)
        alturas = {int(a.split('=')[0]): float(a.split('=')[1]) for a in (args.altura or [])}
        marcadores, inf = registrar(cam, cuadros, alturas=alturas)
        print(tabla_registro(inf))
        print(f'Marcadores guardados en {guardar_marcadores(marcadores, ruta_m, inf, cam)} (calibración de origen: rms {cam.rms_px:.2f} px)')
        return 0
    if not ruta_m.is_file():
        raise ValueError(f'no existe {ruta_m}: registra los marcadores antes con «aruco registrar»')
    anterior = cargar_camara(ruta_cam) if ruta_cam.is_file() else None
    z_cinta = args.z_cinta_mm
    if z_cinta is None:
        z_cinta = (yaml.safe_load(ruta_cam.read_text(encoding='utf-8')) or {}).get('z_cinta_mm') if ruta_cam.is_file() else None
    if z_cinta is None:
        raise ValueError('falta z_cinta_mm: pásalo con --z-cinta-mm o que esté en camara_robot.yaml')
    K = anterior.K if anterior is not None else None
    if K is None:
        raise ValueError(f'no existe {ruta_cam}: se necesita la K de la calibración con el robot')
    h, w = cuadros[0].shape[:2]
    if (w, h) != tuple(anterior.resolucion):
        raise ValueError(f'la imagen mide {w}x{h} y la cámara calibrada {anterior.resolucion[0]}x{anterior.resolucion[1]}')
    K, dist = cargar_lente(ruta_m, K, anterior.dist)
    cam, inf = recalibrar(K, cargar_marcadores(ruta_m), cuadros[len(cuadros) // 2], dist)
    if inf['movido'] is not None:
        print(f'AVISO: el marcador {inf["movido"]} ya no está donde se registró: no se usa.')
    print(tabla_recalibracion(inf))
    if inf['descartados']:
        print(f'AVISO: RANSAC descartó esquinas de los marcadores {inf["descartados"]} (¿movidos o mal detectados?); no cuentan en el ajuste.')
    c = cam.centro_mm
    print(f'Cámara: rms {inf["rms_px"]:.2f} px, centro óptico (X, Y, Z) = ({c[0]:.0f}, {c[1]:.0f}, {c[2]:.0f}) mm'
          + (f' (antes {anterior.centro_mm[0]:.0f}, {anterior.centro_mm[1]:.0f}, {anterior.centro_mm[2]:.0f})' if anterior is not None else ''))
    cal = a_cinta(cam, z_cinta, inf, args.max_mm, leer_zona(base))
    e = cal.errores
    print(f"Cinta: ajuste medio {e['ajuste_mm_medio']:.2f} mm, máx {e['ajuste_mm_max']:.2f} mm ({e['n_ajuste']} esquinas). "
          f"Reserva: medio {e['reserva_mm_medio']:.2f} mm, máx {e['reserva_mm_max']:.2f} mm ({e['n_reserva']} centros).")
    if not args.escribir:
        print('Vista previa: no se escribió nada (usa --escribir para guardar cinta_base.yaml, camara_robot.yaml y referencia_camara.png).')
        return 0
    ruta_cinta, ruta_ref, _ = escribir_calibracion(base, cam, cal, z_cinta, crudo)
    print(f'Calibración {cal.estado.upper()} guardada en {ruta_cinta}')
    print(f'Cámara completa en {ruta_cam}')
    print(f'Referencia de cámara fija en {ruta_ref}')
    return 0
