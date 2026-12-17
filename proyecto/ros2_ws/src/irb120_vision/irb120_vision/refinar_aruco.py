"""Vuelve a medir los ArUco y la lente con todas las fotos que la sesión ya guardó (17/12). No usa la cámara ni el robot.

    ./brazo.sh vision-refinar-aruco --perfil ../salidas/vision/sesion_cw/perfil.yaml [--escribir]

Cada vez que la cámara se mueve la sesión guarda una foto (referencia_camara_*.png.bak, fondo_cw_*.png.bak). Con marcadores vistos desde varios
sitios `ajuste_vistas` corrige su posición 3D y la distorsión de la lente; las puntas de la pinza de la última calibración con el brazo lo atan
a base_link. Solo se acepta si en fotos que NO se usaron para ajustar el error baja y si las puntas y la CW no se corren. Sin --escribir, solo informa."""
import argparse
from pathlib import Path
import shutil
import time

import cv2
import numpy as np
import yaml

from . import ajuste_vistas as V
from . import aruco_cw as A
from . import puntas_pinza as PP
from .calib_robot import CamaraRobot, base_a_pixel, cargar_camara, leer_pixeles, leer_toques, pixel_a_plano

VISTAS_MIN = 4
MISMA_CAMARA_MM = 3.        # la foto es de la misma posición de cámara que la calibración con el brazo
CW_CORRIDA_MAX_MM = 3.      # cuánto puede cambiar la CW en la vista donde se calibró con el brazo
EMPEORA_PUNTAS_PX = .35


def _leer(ruta):
    return cv2.imdecode(np.fromfile(str(ruta), np.uint8), cv2.IMREAD_COLOR)


def puntas_robot(base):
    """(X, uv) de las puntas de la última calibración con el brazo, o None."""
    try:
        pix, toques = leer_pixeles(base / 'calib_robot_pixeles.csv'), leer_toques(base / 'toques_robot.csv')
    except (OSError, ValueError):
        return None
    X, U = [], []
    for f in {f['etiqueta']: f for f in toques}.values():
        p = pix.get(f['etiqueta'])
        if p is not None and str(p.get('ok')).strip() == '1' and p.get('u1'):
            X += list(PP.puntas_de_toque(f))
            U += [[float(p['u1']), float(p['v1'])], [float(p['u2']), float(p['v2'])]]
    return (np.array(X), np.array(U)) if len(X) >= 12 else None


def _error(det, marcadores, K, dist):
    ids = sorted(det)
    X, uv = np.vstack([marcadores[i] for i in ids]), np.vstack([det[i] for i in ids])
    rv, tv, _ = A._pnp(K, dist, X, uv)
    return A._rms(K, dist, rv, tv, X, uv), CamaraRobot(K, dist, rv, tv, (640, 480))


def vistas(base, marcadores, K, dist, centro):
    """[(nombre, {id: esquinas}, ¿misma cámara que la calibración con el brazo?)], primero esa cámara; sin repetidas."""
    rutas = sorted(base.glob('referencia_camara*.png*')) + sorted(base.glob('fondo_cw*.png*'))
    sale = []
    for r in rutas:
        img = _leer(r)
        if img is None:
            continue
        det = {i: c for i, c in A.detectar(img).items() if i in marcadores}
        if len(det) < 3:
            continue
        try:
            e, cam = _error(det, marcadores, K, dist)
        except (ValueError, cv2.error):
            continue
        if e > 3.:                                 # de antes de registrar estos marcadores: otra disposición
            continue
        sale.append((r.name, det, centro is not None and np.linalg.norm(cam.centro_mm - centro) < MISMA_CAMARA_MM, len(det), e))
    sale.sort(key=lambda v: (not v[2], -v[3], v[4] if v[2] else 0.))
    return [sale[j][:3] for j in V.distintas([v[1] for v in sale])]


def refinar(vs, marcadores, K, dist, puntas, zona=None, z_tapa=385.):
    """→ (resultado de ajuste_vistas, informe). ValueError si no mejora o si algo no cuadra."""
    if len(vs) < VISTAS_MIN:
        raise ValueError(f'solo hay {len(vs)} posiciones distintas de la cámara; hacen falta {VISTAS_MIN}. Mueve la cámara y deja que se ubique sola')
    if puntas is not None and not vs[0][2]:
        raise ValueError('ninguna foto es de la posición de cámara con la que se calibró con el brazo: calibra con el brazo y vuelve a registrar')
    atado = None if puntas is None else (0, *puntas)
    R = V.ajustar([v[1] for v in vs], marcadores, K, puntas=atado)
    malas = [j for j, e in enumerate(R['rms_vistas']) if j and e > max(.5, 2.5 * float(np.median(R['rms_vistas'])))]
    if malas and len(vs) - len(malas) >= VISTAS_MIN:             # foto movida o con un marcador tapado a medias
        vs = [v for j, v in enumerate(vs) if j not in malas]
        R = V.ajustar([v[1] for v in vs], marcadores, K, puntas=atado)
    fuera_v, fuera_n = [], []
    for k in (0, 1):                                 # validación cruzada: cada foto se juzga con un ajuste que no la vio
        aparte = [j for j in range(1, len(vs)) if j % 2 == k]
        if len(vs) - len(aparte) < 2:
            continue
        r = V.ajustar([v[1] for j, v in enumerate(vs) if j not in aparte], marcadores, K, puntas=atado)
        for j in aparte:
            if set(vs[j][1]) <= set(r['marcadores']):
                fuera_v.append(_error(vs[j][1], marcadores, K, dist)[0])
                fuera_n.append(_error(vs[j][1], r['marcadores'], r['K'], r['dist'])[0])
    inf = {'vistas': [v[0] for v in vs], 'antes_px': float(np.mean(fuera_v)), 'ahora_px': float(np.mean(fuera_n)), 'peor_antes_px': float(max(fuera_v)),
           'peor_ahora_px': float(max(fuera_n)), 'descartadas': len(malas)}
    if inf['ahora_px'] > .8 * inf['antes_px']:
        raise ValueError(f'no mejora en las fotos reservadas ({inf["antes_px"]:.2f} → {inf["ahora_px"]:.2f} px): se deja como está')
    _, cam_v = _error(vs[0][1], marcadores, K, dist)
    _, cam_n = _error(vs[0][1], R['marcadores'], R['K'], R['dist'])
    inf['centro_mm'] = [float(v) for v in cam_n.centro_mm]
    if puntas is not None:
        robusto = lambda cam: float(np.sqrt(np.mean(np.minimum(np.linalg.norm(base_a_pixel(cam, puntas[0]) - puntas[1], axis=1), 4.) ** 2)))
        inf['puntas_antes_px'], inf['puntas_ahora_px'] = robusto(cam_v), robusto(cam_n)
        if inf['puntas_ahora_px'] > inf['puntas_antes_px'] + EMPEORA_PUNTAS_PX:
            raise ValueError(f'las puntas de la pinza dejan de cuadrar ({inf["puntas_antes_px"]:.2f} → {inf["puntas_ahora_px"]:.2f} px): se deja como está')
    if zona is not None:
        z = np.asarray(zona, float)
        uv = base_a_pixel(cam_v, np.c_[z, np.full(len(z), z_tapa)])
        inf['cw_corrida_mm'] = float(np.linalg.norm(pixel_a_plano(cam_n, uv, z_tapa) - z, axis=1).max())
        if inf['cw_corrida_mm'] > CW_CORRIDA_MAX_MM:
            raise ValueError(f'la CW se correría {inf["cw_corrida_mm"]:.1f} mm donde se calibró con el brazo: se deja como está')
    return R, inf


def main(argv=None, imprimir=print):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--escribir', action='store_true', help='guarda marcadores_aruco.yaml (con copia del anterior)')
    ap.add_argument('--salida', type=Path, help='otro archivo en lugar de marcadores_aruco.yaml de la sesión')
    a = ap.parse_args(argv)
    base = a.perfil.resolve().parent
    ruta = base / A.NOMBRE_MARCADORES
    cam, marc = cargar_camara(base / 'camara_robot.yaml'), A.cargar_marcadores(ruta)
    K, dist = A.cargar_lente(ruta, cam.K, cam.dist)
    datos = yaml.safe_load(ruta.read_text(encoding='utf-8'))
    centro = (datos.get('calibracion_origen') or {}).get('centro_mm')
    rec = base / 'recuadro_cw.yaml'
    zona = (yaml.safe_load(rec.read_text(encoding='utf-8')) or {}).get('zona_base_mm') if rec.is_file() else None
    vs = vistas(base, marc, K, dist, None if centro is None else np.array(centro, float))
    imprimir(f'{len(vs)} posiciones distintas de la cámara en las fotos de {base}')
    try:
        R, inf = refinar(vs, marc, K, dist, puntas_robot(base), zona)
    except ValueError as exc:
        imprimir(f'NO se cambia nada: {exc}')
        return 1
    imprimir(f'Error de los marcadores en fotos reservadas: {inf["antes_px"]:.2f} → {inf["ahora_px"]:.2f} px (peor {inf["peor_antes_px"]:.2f} → {inf["peor_ahora_px"]:.2f})')
    if 'puntas_antes_px' in inf:
        imprimir(f'Puntas de la pinza (robot): {inf["puntas_antes_px"]:.2f} → {inf["puntas_ahora_px"]:.2f} px')
    if 'cw_corrida_mm' in inf:
        imprimir(f'La CW cambia como máximo {inf["cw_corrida_mm"]:.1f} mm donde se calibró con el brazo')
    imprimir(f'Lente: focal {R["K"][0, 0]:.1f} px, distorsión k1 {R["dist"][0]:+.3f}')
    for i, E in R['marcadores'].items():
        d = E.mean(0) - marc[i].mean(0)
        imprimir(f'  ArUco {i}: centro corrido ({d[0]:+.1f}, {d[1]:+.1f}, {d[2]:+.1f}) mm, inclinación {V.inclinacion(marc[i]):.1f} → {V.inclinacion(E):.1f}°')
    if not a.escribir and a.salida is None:
        imprimir('Vista previa: no se escribió nada (usa --escribir).')
        return 0
    destino = a.salida or ruta
    if a.salida is None:
        shutil.copy2(ruta, ruta.with_name(f'marcadores_aruco_apartado_{time.strftime("%Y%m%d_%H%M%S")}.yaml'))
    notas = f'ajuste con {len(inf["vistas"])} vistas: {inf["antes_px"]:.2f} → {inf["ahora_px"]:.2f} px en fotos reservadas'
    marc_n = {**marc, **R['marcadores']}
    A.guardar_marcadores(marc_n, destino, {'tabla': [{'id': i, 'inclinacion_deg': V.inclinacion(E)} for i, E in marc_n.items()], 'lado_mm': datos.get('lado_mm', 50.)},
                         lente=(R['K'], R['dist'], notas))
    nuevo = yaml.safe_load(Path(destino).read_text(encoding='utf-8'))
    # sigue siendo la calibración del brazo (ata las puntas a esa vista), con el centro de la cámara que da la lente nueva
    nuevo['calibracion_origen'] = {**(datos.get('calibracion_origen') or {}), 'centro_mm': inf['centro_mm']}
    Path(destino).write_text(yaml.safe_dump(nuevo, allow_unicode=True, default_flow_style=None, sort_keys=False), encoding='utf-8')
    imprimir(f'Marcadores y lente guardados en {destino}. La cámara se ubica de nuevo sola al arrancar.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
