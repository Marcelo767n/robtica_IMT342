#!/usr/bin/env python3
"""Recalibración cámara ↔ robot con UN comando (15/12: la cámara no se puede fijar y se mueve; esto repite lo de la mesa).

    ./brazo.sh vision-recalibrar --perfil ../salidas/vision/sesion_cw/perfil.yaml

Requisitos: la cola abierta en otra terminal (`./brazo.sh vision-cola --perfil … --modulo v4`), la CW VACÍA (las puntas bajan a
Z 380, por debajo de la tapa de una caja de 90 mm) y «Visión CW» cerrada (la cámara tiene un solo dueño). Pasos:
  1. Foto nueva de la CW vacía (`fondo_cw.png`, con copia). Si la cámara se movió poco, comprueba contra el fondo anterior que no
     haya nada en la CW. Tras el paso 5, el recuadro de la CW se vuelve a dibujar solo: sus esquinas pasan por base_link
     (calibración vieja → cinta → calibración nueva), así sirve aunque la cámara se haya vuelto a montar.
  2. Guarda aparte los datos de la calibración anterior (`calib_robot_archivo_<fecha>/`) para no mezclarlos.
  3. Pide a la cola que lea la postura y escribe 5 propuestas: traslado a cal01, cal01–09 (Z 380), cal10–18 (Z 430),
     cal19–27 (Z 480) y vuelta al reposo. Cada una con su «si» en la terminal de la cola.
  4. Mientras el robot pasa, detecta las puntas de la pinza en cada postura (contra el fondo nuevo).
  5. Resuelve la calibración con la cinta de `perfil.yaml` (`cinta_z_mm`). Solo la guarda si la reserva sale bien.
  6. Registra los ArUco fijos que se ven en el fondo: desde entonces `./brazo.sh vision-preparar` ubica la cámara sola (sin robot)
     cada vez que se use, aunque la muevan o la saquen. Hace falta ver al menos 3 marcadores.
No mueve nada por sí mismo: todo movimiento pasa por la cola y el «si» del operador.
"""
import argparse
import json
import shutil
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

from irb120_vision import mover_cola as M

PUNTA_MM = 168.
Z_PISO_MM = 360.        # la punta más baja de la calibración está a 380
SALTO_TRASLADO_DEG = 24.
Q_REPOSO = (0., 0., 0., 0., 0., 0.)
DE_OBJETO = 20.         # ΔE (Lab) de un objeto frente a la CW vacía
FRAC_OBJETO_MAX = 0.01  # fracción del recuadro con ΔE alto que se tolera (ruido, sombra)
ESPERA_LECTURA_S = 90.
DESPLAZ_FIABLE_PX = 20.  # más que esto (o franjas que no concuerdan): cámara remontada, el fondo anterior no sirve de comparación

# Las 27 posturas de la calibración del 12/12 (puntas a Z 380 / 430 / 480, X 470–540, Y 50–150, pinza a 35°)
CAL_POSTURAS = (
    ('cal01', (3.665, 21.065, -14.427, 4.84, 48.633, -8.398)),
    ('cal02', (4.01, 13.073, -4.385, 4.725, 46.555, -8.165)),
    ('cal03', (4.429, 5.478, 4.278, 4.479, 45.458, -7.713)),
    ('cal04', (12.792, 7.093, 2.505, -2.249, 45.458, 3.864)),
    ('cal05', (11.612, 14.595, -6.228, -1.268, 46.656, 2.192)),
    ('cal06', (10.632, 22.56, -16.415, -0.48, 48.856, 0.83)),
    ('cal07', (17.297, 25.542, -20.462, -5.436, 50.267, 9.47)),
    ('cal08', (18.825, 17.571, -9.922, -6.815, 47.872, 11.832)),
    ('cal09', (20.637, 10.215, -1.025, -8.385, 46.578, 14.529)),
    ('cal10', (20.636, 11.92, -12.382, -7.321, 56.145, 12.843)),
    ('cal11', (18.825, 19.771, -22.157, -5.964, 57.852, 10.428)),
    ('cal12', (17.296, 28.776, -34.534, -4.772, 61.064, 8.3)),
    ('cal13', (10.631, 25.317, -29.63, -0.418, 59.312, 0.726)),
    ('cal14', (11.613, 16.546, -18.023, -1.112, 56.493, 1.936)),
    ('cal15', (12.791, 8.67, -8.609, -1.956, 54.984, 3.41)),
    ('cal16', (4.429, 7.012, -6.747, 3.902, 54.927, -6.816)),
    ('cal17', (4.01, 14.932, -16.02, 4.128, 56.305, -7.206)),
    ('cal18', (3.664, 23.632, -27.312, 4.242, 58.916, -7.392)),
    ('cal19', (3.664, 30.13, -46.672, 3.819, 71.747, -6.393)),
    ('cal20', (4.01, 19.389, -31.52, 3.717, 67.317, -6.346)),
    ('cal21', (4.429, 10.665, -20.638, 3.516, 65.141, -6.046)),
    ('cal22', (12.792, 12.448, -22.763, -1.766, 65.36, 3.026)),
    ('cal23', (11.613, 21.265, -34.026, -0.996, 67.779, 1.697)),
    ('cal24', (10.632, 32.532, -50.328, -0.377, 72.803, 0.628)),
    ('cal25', (17.297, 38.298, -59.549, -4.299, 76.511, 6.996)),
    ('cal26', (18.825, 25.125, -39.363, -5.388, 69.642, 9.129)),
    ('cal27', (20.636, 15.998, -27.141, -6.619, 66.746, 11.372)),
)


class ErrorRecalibracion(Exception):
    pass


# --- Propuestas para la cola ----------------------------------------------------------

def _tramos(qa, qb, maximo=SALTO_TRASLADO_DEG):
    n = max(1, int(np.ceil(max(abs(a - b) for a, b in zip(qa, qb)) / maximo - 1e-9)))
    return [[round(a + (b - a) * k / n, 3) for a, b in zip(qa, qb)] for k in range(1, n + 1)]


# 15/12: en la cámara de la mesa cal16–cal21 nunca salen (un dedo fuera del cuadro): la versión rápida no las visita
SIN_RAPIDA = ('cal16', 'cal17', 'cal18', 'cal19', 'cal20', 'cal21')
PAUSA_RAPIDA_S = 1.2       # la captura espera 0,4 s y toma 7 cuadros (~0,25 s)


def posturas_cal(rapida=False):
    return [(e, q) for e, q in CAL_POSTURAS if not (rapida and e in SIN_RAPIDA)]


def propuestas(q0, sello, pausa_s=2.5, rapida=False):
    """5 propuestas (traslado, 3 grupos de 9 posturas con «registrar», regreso) validadas con las reglas de la cola:
    límites, saltos <= M.SALTO_MAX_DEG y la punta nunca por debajo de Z_PISO_MM en todo el recorrido."""
    q0 = [float(v) for v in q0]
    usadas = posturas_cal(rapida)
    cal = dict(usadas)
    nombres = [e for e, _ in usadas]
    grupos = [g for g in (nombres[k:k + 9] for k in range(0, len(nombres), 9)) if g]
    pausa_s = PAUSA_RAPIDA_S if rapida else pausa_s
    props = [{'id': f'{sello}_traslado', 'nota': 'recalibración: traslado a cal01 (CW VACÍA)', 'partida': q0,
              'secuencia': [{'q': q} for q in _tramos(q0, cal['cal01'])]}]
    previo = list(cal['cal01'])
    for k, g in enumerate(grupos, 1):
        props.append({'id': f'{sello}_cal_{k}', 'nota': f'recalibración: {g[0]}–{g[-1]}, guarda cada toque', 'partida': previo,
                      'secuencia': [{'q': list(cal[e]), 'registrar': e, 'pausa_s': pausa_s} for e in g]})
        previo = list(cal[g[-1]])
    props.append({'id': f'{sello}_regreso', 'nota': 'recalibración: vuelta al reposo', 'partida': previo,
                  'secuencia': [{'q': q} for q in _tramos(previo, Q_REPOSO)]})
    for p in props:
        p['z_min'] = Z_PISO_MM
        a = p['partida']
        for paso in p['secuencia']:
            error = M.validar(paso['q'], a)
            if error:
                raise ErrorRecalibracion(f'{p["id"]}: {error}')
            z = M.tramo_z_min(a, paso['q'], PUNTA_MM)
            if z < Z_PISO_MM:
                raise ErrorRecalibracion(f'{p["id"]}: la punta bajaría a Z={z:.0f} < {Z_PISO_MM:g}')
            a = paso['q']
    return props


# --- Cámara y fondo -------------------------------------------------------------------

def camara_libre(dispositivo):
    r = subprocess.run(['fuser', dispositivo], capture_output=True, text=True)
    return not r.stdout.strip()


def foto_mediana(perfil, n=15):
    from irb120_vision.camara import CamaraV4L2
    cam = CamaraV4L2(perfil['captura'])
    try:
        for _ in range(5):
            cam.siguiente()                      # descarta cuadros viejos y deja ajustar la exposición
        return np.median([cam.siguiente() for _ in range(n)], axis=0).astype(np.uint8)
    finally:
        cam.cerrar()


def desplazamiento(viejo, nuevo, franja=(0.75, 0.98)):
    """(dx, dy) px que se movió la imagen: correlación de fase en la franja de abajo (mesa fija, sin robot ni caja)."""
    g = [cv2.cvtColor(x, cv2.COLOR_BGR2GRAY).astype(np.float32) for x in (viejo, nuevo)]
    w = np.zeros_like(g[0])
    h = g[0].shape[0]
    w[int(franja[0] * h):int(franja[1] * h)] = 1
    (dx, dy), _ = cv2.phaseCorrelate(g[0] * w, g[1] * w)
    return float(dx), float(dy)


def desplazamiento_fiable(viejo, nuevo, max_px=DESPLAZ_FIABLE_PX):
    """(dx, dy) o None si la cámara cambió demasiado (otro montaje) para comparar con el fondo anterior: se mide en dos franjas
    y deben concordar."""
    a, b = desplazamiento(viejo, nuevo, (0.75, 0.98)), desplazamiento(viejo, nuevo, (0.02, 0.25))
    if max(map(abs, a)) > max_px or np.hypot(a[0] - b[0], a[1] - b[1]) > 3.:
        return None
    return a


def mover_imagen(img, d):
    return cv2.warpAffine(img, np.float32([[1, 0, d[0]], [0, 1, d[1]]]), img.shape[1::-1], borderMode=cv2.BORDER_REPLICATE)


def fraccion_objeto(fondo, img, poligono):
    """Fracción del recuadro donde la imagen difiere del fondo (ΔE > DE_OBJETO): algo en la CW."""
    lab = [cv2.cvtColor(cv2.GaussianBlur(x, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32) for x in (fondo, img)]
    dE = np.linalg.norm(lab[0] - lab[1], axis=2)
    m = np.zeros(dE.shape, np.uint8)
    cv2.fillPoly(m, [np.int32(poligono)], 1)
    return float((dE[m > 0] > DE_OBJETO).mean()) if m.any() else 0.


def _copia(ruta, sello):
    if ruta.is_file():
        shutil.copy2(ruta, ruta.with_name(f'{ruta.stem}_{sello}{ruta.suffix}.bak'))


def renovar_fondo(base, perfil, sello, imprimir=print, comprobar=True):
    """Paso 1. Devuelve (dx, dy)."""
    nuevo = foto_mediana(perfil)
    r_fondo, r_rec = base / 'fondo_cw.png', base / 'recuadro_cw.yaml'
    viejo = cv2.imread(str(r_fondo)) if r_fondo.is_file() else None
    rec = yaml.safe_load(r_rec.read_text(encoding='utf-8')) if r_rec.is_file() else None
    d = None
    if viejo is not None and viejo.shape == nuevo.shape:
        d = desplazamiento_fiable(viejo, nuevo)
        imprimir('La cámara cambió mucho (otro montaje): no se compara con el fondo anterior; vale tu «vacia».' if d is None
                 else f'La cámara se movió ({d[0]:+.1f}, {d[1]:+.1f}) px desde el fondo anterior.')
        if d is not None and rec and comprobar:
            pol = [[x + d[0], y + d[1]] for x, y in rec['poligono_px']]
            f = fraccion_objeto(mover_imagen(viejo, d), nuevo, pol)
            if f > FRAC_OBJETO_MAX:
                raise ErrorRecalibracion(f'hay algo en la CW ({100 * f:.1f} % del recuadro distinto del fondo anterior): '
                                         'déjala VACÍA (las puntas bajan a Z 380) o, si solo cambió la luz, usa --sin-comprobar-vacia')
    _copia(r_fondo, sello)
    cv2.imwrite(str(r_fondo), nuevo)
    imprimir(f'Fondo nuevo de la CW vacía: {r_fondo}')
    return d


def recuadro_en_base(base):
    """Esquinas del recuadro de la CW en base_link (sobre la cinta) con la calibración ACTUAL, o None. La zona de la CW no se mueve
    con la cámara: con esto el recuadro se vuelve a dibujar solo tras recalibrar (`recuadro_a_pixeles`)."""
    from irb120_vision.cinta_base import CalibracionCinta
    r_rec, r_cal = base / 'recuadro_cw.yaml', base / 'cinta_base.yaml'
    if not (r_rec.is_file() and r_cal.is_file()):
        return None
    rec = yaml.safe_load(r_rec.read_text(encoding='utf-8'))
    cal = CalibracionCinta.cargar(r_cal)
    if rec.get('zona_base_mm'):
        # 16/12 00:30: la zona guardada en mm manda. Si la cámara se movió ANTES de recalibrar, pasar el polígono en píxeles por la
        # calibración vieja la llevaba a otro lado (centro en Y 163, del otro lado del pistón) y la caja salía «no seguro».
        return [[float(x), float(y), float(cal.z_cinta_mm)] for x, y in rec['zona_base_mm']]
    return [[*(float(v) for v in cal.pixel_a_base(np.array(uv, float), cal.z_cinta_mm)[:2]), float(cal.z_cinta_mm)]
            for uv in rec['poligono_px']]


CAJA_MM = (50., 50., 90.)    # caja de referencia para los límites de área (tapa 50 x 50, alto 90)


def areas_caja_px(base, esquinas_base):
    """16/12 00:30: área en píxeles de la silueta de la caja en el centro de la zona, proyectada con la cámara ACTUAL → (ref, mín, máx)
    con los mismos factores que «Área de referencia» (0,6 y 1,6). Con la cámara más lejos la caja se ve más chica y los límites viejos
    la rechazaban («área pequeña»). None si no hay cámara calibrada."""
    from irb120_vision.calib_robot import cargar_camara
    try:
        cam = cargar_camara(base / 'camara_robot.yaml')
    except Exception:
        return None
    x, y, z = np.mean(np.asarray(esquinas_base, float), axis=0)
    a, b, h = CAJA_MM
    P = np.array([[x + dx, y + dy, zz] for dx in (-a / 2, a / 2) for dy in (-b / 2, b / 2) for zz in (z, z + h)], float)
    px = cv2.projectPoints(P, cam.rvec, cam.tvec, cam.K, cam.dist)[0].reshape(-1, 2).astype(np.float32)
    ref = float(cv2.contourArea(cv2.convexHull(px)))
    return round(ref), round(0.6 * ref), round(2.0 * ref)   # 16/12: la caja real suma sombra y bordes (~1,4 veces la silueta)


def recuadro_a_pixeles(base, esquinas_base, sello, imprimir=print):
    """Reescribe el polígono del recuadro con la calibración NUEVA (copia .bak). Avisa si queda fuera de la imagen."""
    from irb120_vision.cinta_base import CalibracionCinta
    r_rec = base / 'recuadro_cw.yaml'
    cal = CalibracionCinta.cargar(base / 'cinta_base.yaml')
    rec = yaml.safe_load(r_rec.read_text(encoding='utf-8'))
    pol = [[int(round(v)) for v in cal.base_a_pixel(np.array(p, float))[:2]] for p in esquinas_base]
    w, h = cal.resolucion_px
    if any(not (0 <= x < w and 0 <= y < h) for x, y in pol):
        imprimir(f'AVISO: el recuadro de la CW queda fuera de la imagen {pol}: dibújalo a mano en la vista CW («Dibujar recuadro»).')
        return None
    _copia(r_rec, sello)
    rec['poligono_px'] = pol
    rec['zona_base_mm'] = [[round(float(p[0]), 1), round(float(p[1]), 1)] for p in esquinas_base]
    areas = areas_caja_px(base, esquinas_base)
    if areas:
        rec['area_referencia_px'], rec['area_min_px'], rec['area_max_px'] = areas
        imprimir(f'Tamaño esperado de la caja con esta cámara: {areas[0]} px (acepta {areas[1]}–{areas[2]})')
    rec['fecha'] = datetime.now().isoformat(timespec='seconds')
    r_rec.write_text(yaml.safe_dump(rec, sort_keys=False), encoding='utf-8')
    imprimir(f'Recuadro de la CW pasado a la cámara nueva (misma zona de la cinta): {pol}')
    return pol


def archivar(base, sello, imprimir=print):
    """Paso 2: toques_robot.csv, calib_robot_pixeles.csv, calib_robot/ y la imagen anotada van a calib_robot_archivo_<sello>/."""
    destino = base / f'calib_robot_archivo_{sello}'
    nombres = ('toques_robot.csv', 'calib_robot_pixeles.csv', 'calib_robot', 'calib_robot_resultado.png')
    presentes = [n for n in nombres if (base / n).exists()]
    if not presentes:
        return None
    destino.mkdir()
    for n in presentes:
        shutil.move(str(base / n), str(destino / n))
    for n in ('cinta_base.yaml', 'camara_robot.yaml'):
        if (base / n).is_file():
            shutil.copy2(base / n, destino / n)
    imprimir(f'Calibración anterior guardada en {destino}')
    return destino


def registrar_aruco(base, perfil, sello, imprimir=print):
    """Paso 6: con la calibración recién hecha y el fondo de la CW vacía, mide dónde están los ArUco fijos y los guarda en
    marcadores_aruco.yaml. Desde entonces la cámara se ubica sola con ellos (`vision-preparar`, o la vista CW con autocalibración)
    aunque se mueva o la saquen y la vuelvan a poner. Con < 3 marcadores no se puede: el registro anterior (de otra posición de
    los marcadores) se aparta para que nadie lo use y se avisa. → True si quedó registrado."""
    from irb120_vision import aruco_cw as A
    ruta = base / A.NOMBRE_MARCADORES
    fondo = cv2.imread(str(base / 'fondo_cw.png'))
    try:
        cam = A.cargar_camara(base / A.NOMBRE_CAMARA)
        marcadores, inf = A.registrar(cam, [A._preparar(fondo, A._balance(perfil))])
    except ValueError as exc:
        if ruta.is_file():
            viejo = ruta.with_name(f'marcadores_aruco_apartado_{sello}.yaml')
            shutil.move(str(ruta), str(viejo))
            imprimir(f'Registro ArUco anterior apartado en {viejo.name}: ya no corresponde a esta calibración.')
        imprimir(f'AVISO: sin autocalibración ArUco ({exc}). Pega al menos 3 marcadores (ids 0-5, 50 mm) en partes FIJAS y planas, '
                 'bien repartidos y sin que los cruce la varilla, y repite este comando: después bastará con ./brazo.sh vision-preparar.')
        return False
    imprimir(A.tabla_registro(inf))
    imprimir(f'Marcadores ArUco registrados en {A.guardar_marcadores(marcadores, ruta, inf, cam)}: '
             'desde ahora ./brazo.sh vision-preparar ubica la cámara sola, sin robot.')
    return True


def seguir_camara(base, ruta_cal_vieja, sello, imprimir=print):
    """Tras ubicar la cámara de nuevo (ArUco), lleva a la cámara nueva lo que está en píxeles: el recuadro de la CW (sus esquinas pasan
    por base_link) y el fondo de la CW vacía (homografía de la cinta: píxel viejo → cinta → píxel nuevo; exacta en el plano de la
    cinta, aproximada en lo que está a otra altura). Con copias .bak. → (polígono nuevo o None, True si se movió el fondo)."""
    from irb120_vision.cinta_base import CalibracionCinta
    vieja, nueva = CalibracionCinta.cargar(ruta_cal_vieja), CalibracionCinta.cargar(base / 'cinta_base.yaml')
    r_rec, r_fondo = base / 'recuadro_cw.yaml', base / 'fondo_cw.png'
    pol = None
    if r_rec.is_file():
        rec = yaml.safe_load(r_rec.read_text(encoding='utf-8'))
        if rec.get('zona_base_mm'):                    # 16/12: la zona en mm manda (no depende de la calibración vieja)
            esquinas = [[float(x), float(y), float(nueva.z_cinta_mm)] for x, y in rec['zona_base_mm']]
        else:
            esquinas = [[*(float(v) for v in vieja.pixel_a_base(np.array(uv, float), vieja.z_cinta_mm)[:2]), float(vieja.z_cinta_mm)]
                        for uv in rec['poligono_px']]
        pol = recuadro_a_pixeles(base, esquinas, sello, imprimir)
    movido = False
    if r_fondo.is_file():
        G = np.linalg.inv(np.asarray(nueva.H, float)) @ np.asarray(vieja.H, float)
        f = cv2.imread(str(r_fondo))
        _copia(r_fondo, sello)
        cv2.imwrite(str(r_fondo), cv2.warpPerspective(f, G / G[2, 2], f.shape[1::-1], borderMode=cv2.BORDER_REPLICATE))
        imprimir('Fondo de la CW llevado a la cámara nueva (si la detección falla, toma «Fondo: CW vacía» con la CW vacía).')
        movido = True
    return pol, movido


# --- Cola -----------------------------------------------------------------------------

def _resultado(ruta, ident):
    if not ruta.exists():
        return None
    for linea in reversed(ruta.read_text(encoding='utf-8').splitlines()):
        try:
            fila = json.loads(linea)
        except ValueError:
            continue
        if fila.get('id') == ident:
            return fila
    return None


def leer_postura(base, sello, espera_s=ESPERA_LECTURA_S, imprimir=print):
    """Pide a la cola que lea la postura (no mueve) y espera el resultado."""
    ident = f'{sello}_leer'
    escribir(base, [{'id': ident, 'leer': ident}])
    imprimir('Esperando a que la cola lea la postura del brazo (¿está abierta la cola?)...')
    t0 = time.time()
    while time.time() - t0 < espera_s:
        fila = _resultado(base / M.RESULTADOS, ident)
        if fila is not None:
            if not M.seis_numeros(fila.get('ejes')):
                raise ErrorRecalibracion(f'la cola no pudo leer la postura: {fila.get("motivo") or fila.get("resultado")}')
            return [float(v) for v in fila['ejes']]
        time.sleep(0.5)
    raise ErrorRecalibracion(f'la cola no respondió en {espera_s:g} s: ábrela con ./brazo.sh vision-cola --perfil … --modulo v4')


def escribir(base, props):
    from irb120_vision import ciclo_demo
    if ciclo_demo.TRANSPORTE is not None:          # 16/12: nodos ROS 2 (acción /celda/mover)
        return ciclo_demo.TRANSPORTE(Path(base), props)
    with open(base / M.COLA, 'a', encoding='utf-8') as f:
        for p in props:
            f.write(json.dumps(p, ensure_ascii=False) + '\n')


# --- Programa -------------------------------------------------------------------------

def main(argv=None, entrada=input, imprimir=print):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--sin-comprobar-vacia', action='store_true', help='no comparar la CW con el fondo anterior (p. ej. cambió la luz)')
    ap.add_argument('--solo-resolver', action='store_true', help='solo el paso 5 (con los toques y píxeles ya guardados)')
    ap.add_argument('--max-mm', type=float, default=5., help='error máximo de reserva para aceptar (5)')
    ap.add_argument('--rapida', action='store_true', help='sin las posturas que salen del cuadro y con pausas cortas (~1,5 min)')
    ap.add_argument('--sin-confirmar', action='store_true', help='no preguntar «vacia» (quien llama ya lo confirmó: presentación)')
    ap.add_argument('--seguir-desde', type=Path, help='SOLO lleva recuadro y fondo de la calibración dada (la de antes) a la actual')
    a = ap.parse_args(argv)
    if a.seguir_desde:
        from irb120_vision.perfil import cargar as _cargar
        _, base_ = _cargar(a.perfil)
        seguir_camara(base_, a.seguir_desde, datetime.now().strftime('%Y%m%d_%H%M%S'), imprimir)
        return 0
    from irb120_vision.calib_robot import calibrar_robot, capturar
    from irb120_vision.cinta_base import CalibracionRechazada
    from irb120_vision.perfil import cargar
    perfil, base = cargar(a.perfil)
    z_cinta = perfil.get('cinta_z_mm')
    if not isinstance(z_cinta, (int, float)):
        imprimir('Falta cinta_z_mm en el perfil.')
        return 2
    sello = datetime.now().strftime('%Y%m%d_%H%M%S')
    try:
        if not a.solo_resolver:
            disp = perfil['captura'].get('dispositivo', '/dev/video0')
            if not camara_libre(disp):
                raise ErrorRecalibracion(f'{disp} está en uso: cierra «Visión CW» (la cámara tiene un solo dueño)')
            if not a.sin_confirmar and \
                    entrada('¿La CW está VACÍA, sin caja, mano ni objetos, y nadie dentro del alcance? Escribe «vacia»: ').strip().lower() != 'vacia':
                imprimir('Cancelado: no se cambió nada.')
                return 1
            esquinas_cw = recuadro_en_base(base)        # con la calibración anterior, antes de cambiar nada
            imprimir('1/6 Fondo de la CW vacía')
            renovar_fondo(base, perfil, sello, imprimir, comprobar=not a.sin_comprobar_vacia)
            imprimir('2/6 Datos de la calibración anterior')
            archivar(base, sello, imprimir)
            imprimir('3/6 Propuestas para la cola')
            q0 = leer_postura(base, sello, imprimir=imprimir)
            props = propuestas(q0, f'rc{sello[4:]}', rapida=a.rapida)
            n_cal = len(posturas_cal(a.rapida))
            escribir(base, props)
            imprimir(f'{len(props)} propuestas en la cola: en su terminal, escribe «si» en cada una (traslado, 3 grupos y regreso).')
            imprimir('4/6 Detección de las puntas (Ctrl-C si hay que cortar; el robot se para con Stop)')
            hechas = capturar(perfil, base, color='puntas', puntos=n_cal, imprimir=imprimir)
            if hechas < n_cal:
                raise ErrorRecalibracion(f'solo {hechas} de {n_cal} posturas: sin calibración nueva (la anterior sigue en uso)')
        imprimir(f'5/6 Calibración con la cinta a Z {z_cinta:g}')
        args = argparse.Namespace(perfil=a.perfil, accion='resolver', z_cinta_mm=float(z_cinta), marcador_mm=0., reserva_cada=4,
                                  max_mm=a.max_mm, salida=None)
        try:
            calibrar_robot(args)
        except CalibracionRechazada as exc:
            raise ErrorRecalibracion(f'calibración RECHAZADA ({exc}): la anterior sigue en uso; revisa calib_robot_resultado.png')
        if not a.solo_resolver:
            if esquinas_cw:
                recuadro_a_pixeles(base, esquinas_cw, sello, imprimir)
            imprimir('6/6 Marcadores ArUco para la autocalibración')
            registrar_aruco(base, perfil, sello, imprimir)
    except ErrorRecalibracion as exc:
        imprimir(f'ERROR: {exc}')
        return 1
    imprimir('LISTO. Para usar la cámara: ./brazo.sh vision-preparar --perfil … (o, sin ArUco registrados, '
             './brazo.sh vision cw --perfil … --sin-autocalib)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
