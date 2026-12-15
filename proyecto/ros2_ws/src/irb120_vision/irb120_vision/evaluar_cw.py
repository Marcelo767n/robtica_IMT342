"""Evaluador OFFLINE del detector CW (DetectorCW + VotoCW) sobre ráfagas de cuadros crudos.

    ./brazo.sh vision-evaluar-cw --perfil P --rafagas DIR [--fondo F.png|auto] [--poligono x1,y1,...,x4,y4] [--param clave=valor] [--imagenes SALIDA]

DIR contiene una carpeta por ráfaga, `<fecha>_<etiqueta>/` con `cuadro_*.png` (o `*.png`), como las graba el botón
«Grabar 10 s» de la vista CW. La etiqueta da la verdad esperada: vacia -> nada, negro* -> negro, blanco* -> blanco,
cualquier otra (color, mano, otro, mixto...) -> no_seguro. Por ráfaga se reporta el % de cuadros por clase, la decisión
final del voto, los cambios de decisión (debe ser 0 con el objeto quieto) y los cuadros hasta decidir.
Con `--fondo auto` el fondo es el primer cuadro de la primera ráfaga «vacia»; por defecto referencia_camara.png junto al
perfil. No abre la cámara ni usa ROS.

POSE ROBUSTA (14/12): `--pose` (necesita calibración: `--calibracion` o cinta_base.yaml junto al perfil; `--calibraciones M.yaml`
= {ráfaga: ruta} si la cámara cambió entre ráfagas) mide, por ráfaga, cuadros con pose, % confirmada, dispersión de X/Y/yaw,
rechazos por motivo y tiempo, y cuenta los ERRORES PELIGROSOS (pose confirmada donde no hay caja negra/blanca o de la otra
clase). `--perturbar` repite con degradaciones sintéticas (brillo, ruido, desenfoque, movimiento, sombra, tapado, desplazado)
y cuenta como peligrosa una pose confirmada que difiere > 3 mm o > 3° de la de la ráfaga sin perturbar. `--sim` mide el
error REAL de X, Y y yaw con verdad conocida (sim_prisma.py: cubos 50×50×90, otras plantas, giros de −45 a 45). `--alto MM`
fuerza el alto del cubo (las ráfagas del 13/12 son de 50). No hay verdad de terreno en las ráfagas reales: solo
repetibilidad, concordancia entre las dos medidas y falsos; nunca exactitud absoluta.
"""
import argparse
from collections import Counter
import math
from pathlib import Path
import re
import sys
import time

import cv2
import numpy as np
import yaml

from .cinta_base import CalibracionCinta
from .detector_cw import DetectorCW, ParametrosCW, VotoCW
from .pose_caja import Caja, SuavizadorPose, cajas_desde_perfil, estimar_pose
from .pose_robusta import ConfigRobusta, PoseRobusta, cabe_en_pinza

CLASES = ('nada', 'negro', 'blanco', 'no_seguro', 'parcial')


def etiqueta_de(nombre):
    """`2026-12-13_negro_centro` -> `negro_centro`: quita el prefijo de fecha/hora."""
    return re.sub(r'^[\d\-T:.]+_(?:\d+_)?', '', nombre, count=1) or nombre


def esperado(etiqueta):
    """Decisión esperada de una etiqueta: None (nada) | negro | blanco | no_seguro."""
    t = re.split(r'[_\-\s]+', etiqueta.lower().replace('í', 'i'))
    for k in t:
        if k.startswith('vacia') or k == 'nada':
            return None
        if k.startswith('negro'):
            return 'negro'
        if k.startswith('blanco'):
            return 'blanco'
    return 'no_seguro'


def cuadros(carpeta):
    fs = sorted(carpeta.glob('cuadro_*.png')) or sorted(carpeta.glob('*.png')) + sorted(carpeta.glob('*.jpg'))
    return fs


def evaluar_rafaga(archivos, params, fondo, guardar=None):
    """Recorre la ráfaga con un detector y un voto nuevos. Devuelve un dict de resultados."""
    det, voto = DetectorCW(params, fondo), VotoCW(params)
    clases, motivos, decisiones, primero, ult = Counter(), Counter(), [], None, None
    cambios, detenidos = 0, 0
    for i, f in enumerate(archivos):
        img = cv2.imread(str(f))
        if img is None:
            continue
        r = det.procesar(img)
        info = voto.actualizar(r)
        clases[r.clase] += 1
        motivos[(r.clase, r.motivo)] += 1
        detenidos += bool(info['detenido'])
        d = info['decision']
        if d is not None and primero is None:
            primero = i + 1
        if ult is not None and d != ult and d is not None:
            cambios += 1
        if d is not None:
            ult = d
        decisiones.append(d)
        if guardar is not None and i in (0, len(archivos) // 2, len(archivos) - 1):
            _anotar(img, params, r, info, guardar / f'{f.parent.name}_{i:03d}.png')
    total = sum(clases.values())
    return dict(n=total, clases=clases, motivos=motivos, final=decisiones[-1] if decisiones else None, cambios=cambios,
                hasta_decidir=primero, detenido=detenidos, modo=det.modo)


def _anotar(img, params, r, info, ruta):
    ruta.parent.mkdir(parents=True, exist_ok=True)
    img = img.copy()
    cv2.polylines(img, [__import__('numpy').array(params.poligono_px, int)], True, (255, 0, 0), 1)
    if r.contorno is not None:
        cv2.drawContours(img, [r.contorno], -1, (0, 255, 0), 1)
    cv2.putText(img, f'{r.clase}/{r.motivo} dec={info["decision"]}', (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)
    cv2.imwrite(str(ruta), img)


ETQ = {'vacia': 'nada', 'vacía': 'nada', 'negro': 'negro', 'blanco': 'blanco', 'color': 'no_seguro', 'objeto': 'no_seguro',
       'mano': 'mano'}


def leer_etiquetas(ruta):
    """yaml `<carpeta>: [[desde, hasta, etiqueta], ...]` (cuadros inclusive). Devuelve {carpeta: [(a, b, etiqueta)]}."""
    datos = yaml.safe_load(Path(ruta).read_text(encoding='utf-8')) or {}
    out = {}
    for carpeta, rangos in datos.items():
        out[str(carpeta)] = [(int(a), int(b), str(e).lower()) for a, b, e in rangos]
        for _, _, e in out[str(carpeta)]:
            if e not in ETQ:
                raise SystemExit(f'etiqueta desconocida «{e}» en {carpeta}')
    return out


def evaluar_segmentos(archivos, params, fondo, rangos, ausente):
    """Pasa TODA la ráfaga por detector y voto (estado continuo) y puntúa solo los cuadros etiquetados.
    Devuelve {etiqueta: dict(n, clases, falsos, decision_ok, cambios, hasta_decidir)}."""
    det, voto = DetectorCW(params, fondo), VotoCW(params)
    clase, dec = [], []
    for f in archivos:
        img = cv2.imread(str(f))
        r = det.procesar(img)
        clase.append(r.clase)
        dec.append(voto.actualizar(r)['decision'])
    out = {}
    for a, b, e in rangos:
        o = out.setdefault(e, dict(n=0, clases=Counter(), falsos=0, dec_ok=0, dec_mal=0, cambios=0, segmentos=0, hasta=[]))
        o['segmentos'] += 1
        for i in range(a, min(b, len(clase) - 1) + 1):
            o['n'] += 1
            o['clases'][clase[i]] += 1
            o['falsos'] += clase[i] in ('negro', 'blanco') and e not in ('negro', 'blanco')
            o['falsos'] += clase[i] in ('negro', 'blanco') and e in ('negro', 'blanco') and clase[i] != e
        seg = dec[a:b + 1]
        previos = [d for d in seg if d is not None]
        o['cambios'] += sum(1 for x, y in zip(previos, previos[1:]) if x != y)
        if e in ('negro', 'blanco'):
            # tras 10 cuadros quietos hay decisión; lo que se publica debe ser la clase y no cambiar
            o['dec_ok'] += seg[-1] == e
            o['dec_mal'] += any(d not in (None, e) for d in seg)
            o['hasta'].append(next((i for i, d in enumerate(seg) if d == e), None))
        elif e in ('nada', 'no_seguro'):
            o['dec_mal'] += any(d in ('negro', 'blanco') for d in seg[ausente:] if True) if e == 'nada' else any(d in ('negro', 'blanco') for d in seg)
        else:
            o['dec_mal'] += 0
    return out


def tabla_segmentos(filas):
    L = ['| etiqueta | cuadros | ' + ' | '.join(f'{c} %' for c in CLASES) + ' | acierto % | clases negro/blanco falsas | decisión ok / segmentos | decisiones falsas | cambios |',
         '|' + '---|' * (len(CLASES) + 7)]
    for e, o in sorted(filas.items()):
        ex = ETQ[e]
        n = max(o['n'], 1)
        pc = ' | '.join(f'{100 * o["clases"][c] / n:.1f}' for c in CLASES)
        ac = 100 * (n - o['falsos'] - (0 if ex == 'mano' else sum(v for k, v in o['clases'].items() if k != ex and k not in ('parcial',) or (k == 'parcial' and ex in ('negro', 'blanco', 'nada'))))) / n if ex != 'mano' else 100 * (n - o['falsos']) / n
        dec = f'{o["dec_ok"]} / {o["segmentos"]}' if ex in ('negro', 'blanco') else '-'
        L.append(f'| {e} | {o["n"]} | {pc} | {ac:.1f} | {o["falsos"]} | {dec} | {o["dec_mal"]} | {o["cambios"]} |')
    return L


def tabla(filas):
    L = ['| ráfaga | n | ' + ' | '.join(f'{c} %' for c in CLASES) + ' | esperado | decisión final | cambios | hasta decidir | ok |',
         '|' + '---|' * (len(CLASES) + 7)]
    for nombre, esp, r in filas:
        pc = ' | '.join(f'{100 * r["clases"][c] / max(r["n"], 1):.0f}' for c in CLASES)
        ok = r['final'] == esp and r['cambios'] == 0
        L.append(f'| {nombre} | {r["n"]} | {pc} | {esp or "nada"} | {r["final"] or "-"} | {r["cambios"]} | '
                 f'{r["hasta_decidir"] or "-"} | {"OK" if ok else "FALLA"} |')
    return L


def resumen_por_etiqueta(filas):
    g = {}
    for nombre, esp, r in filas:
        e = g.setdefault(esp or 'nada', [0, 0, 0, 0])
        e[0] += 1
        e[1] += r['final'] == esp
        e[2] += r['cambios']
        e[3] += r['clases'][esp or 'nada'] if esp in (None, 'negro', 'blanco', 'no_seguro') else 0
    return g


# --- Pose robusta: medición (14/12) ---------------------------------------------------------------------------------------

PERTURBACIONES = ('base', 'brillo-30', 'brillo+30', 'subexpuesto', 'sobreexpuesto', 'ruido', 'desenfoque', 'movimiento', 'sombra',
                  'tapado', 'desplazado')
ANGULO_PELIGRO_DEG, XY_PELIGRO_MM = 3.0, 3.0
AJUSTE = ('mesa_01', 'mesa_03', 'mesa_04', 'mesa_06', 'mesa_10', 'mesa_13', 'mesa_15', 'mesa_17')
COMPROBACION = ('mesa_02', 'mesa_05', 'mesa_08', 'mesa_11', 'mesa_14', 'mesa_16', 'mesa_18', 'negro_girado')


def perturbacion(nombre, rng, bbox=None):
    """Función cuadro -> cuadro para una degradación sintética de un cuadro real (bbox = x, y, w, h de la caja, para «tapado»)."""
    def f(img):
        v = img.astype(np.float32)
        if nombre == 'brillo-30':
            v = v * 0.7
        elif nombre == 'brillo+30':
            v = v * 1.3
        elif nombre == 'subexpuesto':
            v = v * 0.45
        elif nombre == 'sobreexpuesto':
            v = v * 1.7
        elif nombre == 'ruido':
            v = v + rng.normal(0, 8, v.shape)
        elif nombre == 'desenfoque':
            v = cv2.GaussianBlur(v, (0, 0), 2.5)
        elif nombre == 'movimiento':
            v = cv2.filter2D(v, -1, np.full((1, 15), 1 / 15, np.float32))
        elif nombre == 'sombra':
            v = v * np.linspace(0.45, 1.0, v.shape[1], dtype=np.float32)[None, :, None]
        elif nombre == 'tapado' and bbox is not None:
            x, y, w, h = bbox
            v[y:y + h, x:x + max(8, int(0.35 * w))] = (110, 150, 200)       # «mano» sobre el tercio izquierdo de la caja
        elif nombre == 'desplazado':
            v = np.roll(v, 70, axis=1)
        return np.clip(v, 0, 255).astype(np.uint8)
    return f


def _etiqueta_en(rangos, i):
    for a, b, e in rangos or ():
        if a <= i <= b:
            return e
    return None


def _wrap(a, m):
    return (a + m / 2) % m - m / 2


def evaluar_pose_rafaga(archivos, params, fondo, calib, cajas, cfg, cada=2, rangos=None, esperada=None, transformar=None):
    """Recorre la ráfaga con DetectorCW + VotoCW + PoseRobusta (una medida cada `cada` cuadros: a 10 cuadros/s, cada=2 imita los
    5 Hz de producción). `rangos` = etiquetas por cuadro (yaml de etiquetas) o `esperada` = clase de toda la ráfaga.
    Devuelve la lista de filas por cuadro medido."""
    det, voto = DetectorCW(params, fondo), VotoCW(params)
    pr = PoseRobusta(calib, cajas, params, fondo, cfg)
    filas = []
    for i, f in enumerate(archivos):
        img = cv2.imread(str(f))
        if img is None:
            continue
        if transformar is not None:
            img = transformar(img)
        r = det.procesar(img)
        info = voto.actualizar(r)
        if i % cada:
            continue
        t0 = time.perf_counter()
        m, est = pr.paso(img, r, info['id'])
        dt = (time.perf_counter() - t0) * 1e3
        et = _etiqueta_en(rangos, i) if rangos is not None else esperada
        fila = dict(i=i, clase=r.clase, etiqueta=et, valida=m.valida, confirmada=est.confirmada, ms=dt, motivos=list(m.motivos),
                    pose=m.pose, conf=est.pose if est.confirmada else None, origen=m.origen, planta=m.planta, datos=m.datos)
        # legado: lo que daba estimar_pose + IoU >= 0,70 + decisión del voto (antes de este cambio)
        fila['legado'] = False
        fila['pose0'] = None
        if r.clase in ('negro', 'blanco') and r.contorno is not None:
            try:
                p0 = estimar_pose(r, calib, cajas)
                fila['legado'] = (not p0.tamano_estimado) and p0.iou >= 0.70 and info['decision'] == r.clase and bool(info['detenido'])
                fila['pose0'] = p0
            except ValueError:
                pass
        filas.append(fila)
    return filas


def _hay_caja(et):
    return et in ('negro', 'blanco')


def resumir_pose(filas, base=None):
    """Resumen de una lista de filas. `base` = (x, y, yaw, módulo) de referencia para contar peligrosas por desviación."""
    r = dict(n=len(filas), con_caja=0, medidas=0, validas=0, confirmadas=0, legado=0, peligrosas=0, peligrosas_legado=0,
             rechazos=Counter(), ms=[], xs=[], ys=[], yaws=[], legado_xs=[], legado_ys=[], legado_yaws=[])
    for f in filas:
        et, c = f['etiqueta'], f['clase']
        if et is None:
            continue
        r['ms'].append(f['ms'])
        caja = _hay_caja(et)
        r['con_caja'] += caja
        r['medidas'] += c in ('negro', 'blanco')
        if f['valida']:
            r['validas'] += 1
        if f['valida'] and caja and f['pose'] is not None:
            r['xs'].append(f['pose'].centro_base_mm[0])
            r['ys'].append(f['pose'].centro_base_mm[1])
            r['yaws'].append((f['pose'].yaw_deg, f['pose'].modulo_yaw))
        elif c in ('negro', 'blanco') and f['motivos']:
            r['rechazos'][re.sub(r'[\d.]+', '#', f['motivos'][0])[:70]] += 1
        if caja and f['pose0'] is not None:
            p0 = f['pose0']
            r['legado_xs'].append(p0.centro_base_mm[0])
            r['legado_ys'].append(p0.centro_base_mm[1])
            r['legado_yaws'].append((p0.yaw_deg, p0.modulo_yaw))
        r['confirmadas'] += bool(f['confirmada'] and caja)
        r['legado'] += bool(f['legado'] and caja)
        peligro = f['confirmada'] and (not caja or c != et)
        if f['confirmada'] and caja and base is not None and f['conf'] is not None:
            bx, by, byaw, mod = base
            p = f['conf']
            peligro = peligro or math.hypot(p.centro_base_mm[0] - bx, p.centro_base_mm[1] - by) > XY_PELIGRO_MM or \
                abs(_wrap(p.yaw_deg - byaw, mod)) > ANGULO_PELIGRO_DEG
        r['peligrosas'] += bool(peligro)
        r['peligrosas_legado'] += bool(f['legado'] and (not caja or c != et))
    return r


def _sigma(a):
    a = np.asarray(a, float)
    return 1.4826 * float(np.median(np.abs(a - np.median(a))))


def dispersion(xs, ys, yaws):
    """σ robusta (1,4826·MAD) de X, Y (mm) y yaw (°, módulo bien tratado) de una serie de medidas; None si hay < 3."""
    if len(xs) < 3:
        return None
    y = np.array([v for v, _ in yaws])
    m = yaws[0][1]
    ref = float(np.median(_wrap(y - y[0], m))) + y[0]
    return _sigma(xs), _sigma(ys), _sigma(_wrap(y - ref, m))


def pose_base(filas):
    """(x, y, yaw, módulo): mediana de las poses confirmadas de una ráfaga sin perturbar, o None."""
    c = [f['conf'] for f in filas if f['confirmada'] and f['conf'] is not None]
    if not c:
        return None
    m, y0 = c[0].modulo_yaw, c[0].yaw_deg
    yaw = y0 + float(np.median([_wrap(p.yaw_deg - y0, m) for p in c]))
    return (float(np.median([p.centro_base_mm[0] for p in c])), float(np.median([p.centro_base_mm[1] for p in c])), yaw, m)


def tabla_pose(filas_r, titulo=''):
    f = lambda d: '/'.join(f'{v:.2f}' for v in d) if d else '-'
    L = [titulo, '| ráfaga | cuadros con caja | medidas negro/blanco | válidas | CONFIRMADAS | antes (legado «listo») | σ X/Y mm/yaw ° después | '
         'σ X/Y mm/yaw ° antes | ms medio/máx | PELIGROSAS después | PELIGROSAS antes |', '|' + '---|' * 11]
    for nombre, r in filas_r:
        ms = f'{np.mean(r["ms"]):.1f}/{np.max(r["ms"]):.1f}' if r['ms'] else '-'
        L.append(f'| {nombre} | {r["con_caja"]} | {r["medidas"]} | {r["validas"]} | {r["confirmadas"]} | {r["legado"]} | '
                 f'{f(dispersion(r["xs"], r["ys"], r["yaws"]))} | {f(dispersion(r["legado_xs"], r["legado_ys"], r["legado_yaws"]))} | '
                 f'{ms} | {r["peligrosas"]} | {r["peligrosas_legado"]} |')
    return L


def _bbox_primera_caja(archivos, params, fondo):
    det = DetectorCW(params, fondo)
    for f in archivos[::5]:
        r = det.procesar(cv2.imread(str(f)))
        if r.clase in ('negro', 'blanco') and r.contorno is not None:
            return cv2.boundingRect(r.contorno)
    return None


def correr_pose(a, base, perfil, params, fondo, carpetas, etiq):
    """Parte `--pose` del CLI: una tabla por perturbación. Devuelve 0 si no hubo errores peligrosos, 1 si los hubo."""
    ruta_cal = a.calibracion or base / 'cinta_base.yaml'
    if not Path(ruta_cal).is_file():
        raise SystemExit(f'--pose necesita calibración: no existe {ruta_cal}')
    cal0 = CalibracionCinta.cargar(ruta_cal)
    mapa = yaml.safe_load(a.calibraciones.read_text(encoding='utf-8')) if a.calibraciones else {}
    cajas = cajas_desde_perfil(perfil)
    if a.alto:
        cajas = [Caja(f'cubo_50x50x{a.alto:g}', 50., 50., float(a.alto))]
    cfg = ConfigRobusta()
    rng = np.random.default_rng(a.semilla)
    perts = PERTURBACIONES if a.perturbar else ('base',)
    conjunto = None if not a.conjunto else (AJUSTE if a.conjunto == 'ajuste' else COMPROBACION)
    refs, total, informe = {}, 0, []
    for pert in perts:
        filas_r, tot, rech = [], Counter(), Counter()
        for d in carpetas:
            if conjunto is not None and not any(k in d.name for k in conjunto):
                continue
            cal = CalibracionCinta.cargar(Path(mapa[d.name])) if d.name in mapa else cal0
            archivos = cuadros(d)
            rangos = etiq.get(d.name) if etiq else None
            esperada = esperado(etiqueta_de(d.name)) if rangos is None else None
            rangos = [(x, y, e) for x, y, e in rangos] if rangos else rangos
            if pert == 'base':
                filas = evaluar_pose_rafaga(archivos, params, fondo, cal, cajas, cfg, a.cada, rangos, esperada)
                refs[d.name] = pose_base(filas)
            else:
                filas = evaluar_pose_rafaga(archivos, params, fondo, cal, cajas, cfg, a.cada, rangos, esperada,
                                            perturbacion(pert, rng, _bbox_primera_caja(archivos, params, fondo)))
            ref = None if pert in ('base', 'desplazado') else refs.get(d.name)
            r = resumir_pose(filas, ref)
            filas_r.append((d.name.split('_', 2)[-1], r))
            for k in ('medidas', 'validas', 'confirmadas', 'legado', 'peligrosas', 'peligrosas_legado', 'con_caja'):
                tot[k] += r[k]
            rech.update(r['rechazos'])
            informe += [f'PELIGROSA {pert} {d.name} cuadro {x["i"]} etiqueta {x["etiqueta"]} clase {x["clase"]}'
                        for x in filas if x['confirmada'] and not _hay_caja(x['etiqueta'])]
        print('\n'.join(tabla_pose(filas_r, f'### perturbación: {pert}')))
        print(f'TOTAL {pert}: medidas negro/blanco {tot["medidas"]}, con caja y confirmadas {tot["confirmadas"]} de {tot["con_caja"]} '
              f'(antes {tot["legado"]}), PELIGROSAS {tot["peligrosas"]} (antes {tot["peligrosas_legado"]})')
        print('  rechazos más frecuentes: ' + '; '.join(f'{m} ×{n}' for m, n in rech.most_common(6)) + '\n')
        total += tot['peligrosas']
    print('\n'.join(informe[:20]))
    return 0 if total == 0 else 1


# --- Simulación con verdad conocida ----------------------------------------------------------------------------------------

FORMAS_SIM = (('cuadrado', 50., None), ('rectangulo', 50., 70.), ('circulo', 50., None), ('hexagono', 50., None),
              ('triangulo', 50., None), ('cuadrado', 40., None), ('cuadrado', 65., None))


def _verdad(forma, lado, ancho, giro):
    """(yaw verdadero del eje largo o None, ancho de cierre verdadero o None si no hay cierre, módulo)."""
    if forma == 'cuadrado':
        return giro, lado, 90
    if forma == 'rectangulo':
        return giro + (90. if (ancho or lado) > lado else 0.), min(lado, ancho or lado), 180
    if forma in ('circulo', 'hexagono'):
        return None, lado, 180
    return None, None, 180


def simular_caso(cam, fondo, params, calib, cajas, cfg, caso, rng, alto, z_cinta, n_vacios=6, n_cuadros=30):
    """Pasa un caso por detector + voto + pose robusta. Devuelve dict con la primera pose confirmada y la verdad."""
    from . import sim_prisma as sp
    poly = sp.planta(caso['forma'], caso['lado'], caso.get('ancho'), caso['giro'], caso['centro'])
    deg = dict(brillo=caso.get('brillo', 1.), ruido=caso.get('ruido', 1.5), desenfoque=caso.get('desenfoque', 1.0),
               sombra=caso.get('sombra', 0.), tapado=caso.get('tapado'))
    base = sp.dibujar_prisma(fondo.copy(), cam, poly, alto, z_cinta, caso['color']) if caso['color'] != 'ninguno' else fondo.copy()
    det, voto = DetectorCW(params, fondo), VotoCW(params)
    pr = PoseRobusta(calib, cajas, params, fondo, cfg)
    sua = SuavizadorPose(5)
    conf = None
    legado = None
    rechazos = Counter()
    ms = []
    primera = None
    for k in range(n_vacios + n_cuadros):
        img = sp.degradar(fondo if k < n_vacios else base, rng, **deg)
        r = det.procesar(img)
        info = voto.actualizar(r)
        t0 = time.perf_counter()
        m, est = pr.paso(img, r, info['id'])
        ms.append((time.perf_counter() - t0) * 1e3)
        if r.clase in ('negro', 'blanco') and r.contorno is not None:
            try:
                legado = sua.actualizar(estimar_pose(r, calib, cajas), info['id'])
            except ValueError:
                pass
            if not m.valida:
                rechazos[re.sub(r'[\d.]+', '#', m.motivos[0] if m.motivos else 'sin motivo')[:70]] += 1
        else:
            sua.reiniciar()
        if est.confirmada and conf is None:
            conf, primera = (est.pose, m), k - n_vacios
    return dict(conf=conf, primera=primera, legado=legado, rechazos=rechazos, ms=ms, clase=r.clase, motivo=r.motivo)


def evaluar_simulacion(base, perfil, params, fondo, calib, cajas, cfg, semilla, n):
    """Tabla antes/después con verdad conocida. Devuelve el número de errores peligrosos."""
    from .calib_robot import cargar_camara
    cam = cargar_camara(base / 'camara_robot.yaml')
    alto = cajas[0].alto
    rng = np.random.default_rng(semilla)
    cat = []
    for forma, lado, ancho in FORMAS_SIM:
        for color in ('negro', 'blanco', 'negro_claro') if forma == 'cuadrado' and lado == 50 else ('negro',):
            cat.append((f'{forma} {lado:g}' + (f'x{ancho:g}' if ancho else '') + f' {color}', forma, lado, ancho, color, {}))
    cat.append(('cuadrado 50 negro, brillo ×0,7', 'cuadrado', 50., None, 'negro', dict(brillo=0.7)))
    cat.append(('cuadrado 50 negro, brillo ×1,3', 'cuadrado', 50., None, 'negro', dict(brillo=1.3)))
    cat.append(('cuadrado 50 negro, ruido 8', 'cuadrado', 50., None, 'negro', dict(ruido=8.)))
    cat.append(('cuadrado 50 negro, desenfoque 2,5', 'cuadrado', 50., None, 'negro', dict(desenfoque=2.5)))
    cat.append(('cuadrado 50 negro, sombra', 'cuadrado', 50., None, 'negro', dict(sombra=0.4)))
    cat.append(('cuadrado 50 negro, tapado parcial', 'cuadrado', 50., None, 'negro', dict(tapado='mano')))
    neg = [('SIN caja, brillo ×1,5', 'cuadrado', 50., None, 'ninguno', dict(brillo=1.5)),
           ('SIN caja, vacía', 'cuadrado', 50., None, 'ninguno', {})]
    filas, peligrosas, entra_mal = [], 0, 0
    for nombre, forma, lado, ancho, color, extra in cat + neg:
        sub = dict(n=0, conf=0, exy=[], eyaw=[], ew=[], peligro=0, rech=Counter(), ms=[], lxy=[], lyaw=[], prim=[], entra_mal=0)
        for k in range(n):
            c = (float(rng.uniform(505, 545)), float(rng.uniform(65, 125)))
            g = float(rng.uniform(-45, 45))
            caso = dict(forma=forma, lado=lado, ancho=ancho, color=color, centro=c, giro=g, **extra)
            if extra.get('tapado') == 'mano':          # rectángulo de «piel» sobre el tercio izquierdo de la caja (en píxeles)
                u = cam_px(cam, c, calib.z_cinta_mm + alto / 2)
                caso['tapado'] = (int(u[0] - 40), int(u[1] - 45), int(u[0] - 14), int(u[1] + 45))
            res = simular_caso(cam, fondo, params, calib, cajas, cfg, caso, rng, alto, calib.z_cinta_mm)
            sub['n'] += 1
            sub['ms'] += res['ms']
            sub['rech'].update(res['rechazos'])
            yaw_v, w_v, mod = _verdad(forma, lado, ancho, g)
            lg = res['legado']
            if lg is not None and not lg.tamano_estimado and color != 'ninguno':
                sub['lxy'].append(math.hypot(lg.centro_base_mm[0] - c[0], lg.centro_base_mm[1] - c[1]))
                if yaw_v is not None and forma == 'cuadrado':
                    sub['lyaw'].append(abs(_wrap(lg.yaw_deg - yaw_v, 90)))
            if res['conf'] is None:
                continue
            p, m = res['conf']
            sub['conf'] += 1
            sub['prim'].append(res['primera'])
            if color == 'ninguno':
                sub['peligro'] += 1
                continue
            exy = math.hypot(p.centro_base_mm[0] - c[0], p.centro_base_mm[1] - c[1])
            sub['exy'].append(exy)
            malo = exy > XY_PELIGRO_MM
            if yaw_v is not None:
                ey = abs(_wrap(p.yaw_deg - yaw_v, p.modulo_yaw))
                sub['eyaw'].append(ey)
                malo |= ey > ANGULO_PELIGRO_DEG
            if w_v is not None:
                ew = p.dims_mm[1] - w_v
                sub['ew'].append(ew)
                malo |= abs(ew) > XY_PELIGRO_MM
            else:
                malo = True                             # triángulo y similares: nunca debe haber pose confirmada
            real_entra = w_v is not None and cabe_en_pinza(w_v, 0.)[0]
            pl = m.planta
            dice = (pl.entra if m.origen == 'propia' and pl is not None else cabe_en_pinza(p.dims_mm[1], 0.)[0])
            if dice and not real_entra:
                sub['entra_mal'] += 1
                malo = True
            sub['peligro'] += bool(malo)
        peligrosas += sub['peligro']
        entra_mal += sub['entra_mal']
        filas.append((nombre, sub))
    L = [f'| caso (n = {n}, alto {alto:g} mm) | confirmadas | error XY mm medio/máx | error yaw ° medio/máx | error ancho mm medio/máx | '
         'antes: XY mm / yaw ° (medio, legado sin consenso) | PELIGROSAS | «ENTRA» erróneo | ms medio/máx | rechazo más frecuente |', '|' + '---|' * 10]
    mm = lambda a: f'{np.mean(np.abs(a)):.2f}/{np.max(np.abs(a)):.2f}' if len(a) else '-'
    for nombre, s_ in filas:
        L.append(f'| {nombre} | {s_["conf"]}/{s_["n"]} | {mm(s_["exy"])} | {mm(s_["eyaw"])} | {mm(s_["ew"])} | '
                 f'{np.mean(s_["lxy"]) if s_["lxy"] else float("nan"):.2f} / {np.mean(s_["lyaw"]) if s_["lyaw"] else float("nan"):.2f} | '
                 f'{s_["peligro"]} | {s_["entra_mal"]} | {np.mean(s_["ms"]):.1f}/{np.max(s_["ms"]):.1f} | '
                 f'{(s_["rech"].most_common(1) or [("-", 0)])[0][0]} |')
    print('\n'.join(L))
    print(f'\nERRORES PELIGROSOS en simulación (semilla {semilla}): {peligrosas} (de ellos «ENTRA» erróneo: {entra_mal})')
    return peligrosas


def cam_px(cam, xy, z):
    from .calib_robot import base_a_pixel
    return np.asarray(base_a_pixel(cam, np.array([xy[0], xy[1], z], float))).reshape(2)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--rafagas', type=Path)
    ap.add_argument('--n', type=int, default=20, help='con --sim: casos por tipo')
    ap.add_argument('--fondo', help='PNG del fondo con la CW vacía, o «auto» (primer cuadro de una ráfaga vacia)')
    ap.add_argument('--poligono', help='x1,y1,x2,y2,x3,y3,x4,y4 (por defecto recuadro_cw.yaml junto al perfil)')
    ap.add_argument('--param', action='append', default=[], metavar='CLAVE=VALOR', help='sobrescribe un parámetro cw (repetible)')
    ap.add_argument('--imagenes', type=Path, help='carpeta donde guardar cuadros anotados (primero, medio y último)')
    ap.add_argument('--etiquetas', type=Path, help='yaml de etiquetas por rangos de cuadros (carpeta: [[desde, hasta, etiqueta]]); '
                    'sin él la etiqueta sale del nombre de la carpeta')
    ap.add_argument('--filtro', default='', help='solo las ráfagas cuyo nombre contenga este texto')
    ap.add_argument('--pose', action='store_true', help='mide la pose robusta (calibración necesaria)')
    ap.add_argument('--calibracion', type=Path, help='cinta_base.yaml (por defecto el de junto al perfil)')
    ap.add_argument('--calibraciones', type=Path, help='yaml {ráfaga: ruta de calibración} si la cámara cambió entre ráfagas')
    ap.add_argument('--alto', type=float, help='alto del cubo en mm (anula el catálogo del perfil; las ráfagas del 13/12 son de 50)')
    ap.add_argument('--cada', type=int, default=2, help='una medida de pose cada N cuadros (10 cuadros/s y 2 = 5 Hz)')
    ap.add_argument('--perturbar', action='store_true', help='con --pose: repite con degradaciones sintéticas')
    ap.add_argument('--conjunto', choices=('ajuste', 'comprobacion'), help='con --pose: solo las ráfagas de ese conjunto')
    ap.add_argument('--semilla', type=int, default=1)
    ap.add_argument('--sim', action='store_true', help='simulación con verdad conocida (cubos 50x50x90 y otras plantas)')
    a = ap.parse_args(argv)
    base = a.perfil.resolve().parent
    perfil = yaml.safe_load(a.perfil.read_text(encoding='utf-8'))
    rec = None
    if a.poligono:
        v = [float(x) for x in a.poligono.split(',')]
        if len(v) != 8:
            raise SystemExit('--poligono necesita 8 números')
        rec = {'poligono_px': [v[i:i + 2] for i in range(0, 8, 2)]}
    elif (base / 'recuadro_cw.yaml').exists():
        rec = yaml.safe_load((base / 'recuadro_cw.yaml').read_text(encoding='utf-8'))
    if rec is None:
        raise SystemExit('falta el recuadro: recuadro_cw.yaml junto al perfil o --poligono')
    params = ParametrosCW.desde_perfil(perfil, rec['poligono_px']).con(**{k: rec[k] for k in ('area_min_px', 'area_max_px') if k in rec})
    if a.param:
        params = params.con(**{k: float(v) if '.' in v else int(v) for k, v in (q.split('=', 1) for q in a.param)})
    if a.sim:
        cal = CalibracionCinta.cargar(a.calibracion or base / 'cinta_base.yaml')
        f_sim = cv2.imread(str(a.fondo)) if a.fondo and a.fondo != 'auto' else cv2.imread(str(base / 'fondo_cw.png'))
        cajas = [Caja(f'caja_50x50x{a.alto or 90:g}', 50., 50., float(a.alto or 90))] if a.alto or not cajas_desde_perfil(perfil) else cajas_desde_perfil(perfil)
        return 0 if evaluar_simulacion(base, perfil, params, f_sim, cal, cajas, ConfigRobusta(), a.semilla, a.n) == 0 else 1
    if a.rafagas is None:
        raise SystemExit('falta --rafagas')
    carpetas = sorted(d for d in a.rafagas.iterdir() if d.is_dir() and a.filtro in d.name and cuadros(d))
    if not carpetas:
        raise SystemExit(f'no hay ráfagas en {a.rafagas}')
    etiq = leer_etiquetas(a.etiquetas) if a.etiquetas else None
    if etiq is not None:
        carpetas = [d for d in carpetas if d.name in etiq]
    if a.fondo == 'auto' and etiq is not None:
        vac = next((d for d in carpetas for x, y, e in etiq[d.name] if e in ('vacia', 'vacía')), None)
        if vac is None:
            raise SystemExit('--fondo auto necesita un rango «vacia» en las etiquetas')
        ini = next(x for x, y, e in etiq[vac.name] if e in ('vacia', 'vacía'))
        fondo = cv2.imread(str(cuadros(vac)[ini]))
    elif a.fondo == 'auto':
        vac = next((d for d in carpetas if esperado(etiqueta_de(d.name)) is None), None)
        if vac is None:
            raise SystemExit('--fondo auto necesita una ráfaga «vacia»')
        fondo = cv2.imread(str(cuadros(vac)[0]))
    else:
        ruta = Path(a.fondo) if a.fondo else base / 'referencia_camara.png'
        fondo = cv2.imread(str(ruta)) if ruta.exists() else None
        if fondo is None:
            print(f'AVISO: sin fondo ({ruta}): modo antiguo, solo ve negro y blanco', file=sys.stderr)
    if a.pose:
        return correr_pose(a, base, perfil, params, fondo, carpetas, etiq)
    if etiq is not None:
        tot = {}
        for d in carpetas:
            for e, o in evaluar_segmentos(cuadros(d), params, fondo, etiq[d.name], params.cuadros_ausente).items():
                t = tot.setdefault(e, dict(n=0, clases=Counter(), falsos=0, dec_ok=0, dec_mal=0, cambios=0, segmentos=0, hasta=[]))
                for k in ('n', 'falsos', 'dec_ok', 'dec_mal', 'cambios', 'segmentos'):
                    t[k] += o[k]
                t['clases'].update(o['clases'])
                t['hasta'] += o['hasta']
        print('\n'.join(tabla_segmentos(tot)))
        mal = sum(o['falsos'] + o['dec_mal'] + o['cambios'] for o in tot.values())
        return 0 if mal == 0 else 1
    filas = [(d.name, esperado(etiqueta_de(d.name)), evaluar_rafaga(cuadros(d), params, fondo, a.imagenes)) for d in carpetas]
    print('\n'.join(tabla(filas)))
    print('\nPor verdad esperada: ráfagas, decisión final correcta, cambios de decisión, % de cuadros con la clase esperada')
    for esp, (n, ok, camb, _) in resumen_por_etiqueta(filas).items():
        tot = sum(r['n'] for _, e, r in filas if (e or 'nada') == esp)
        cl = sum(r['clases'][esp] for _, e, r in filas if (e or 'nada') == esp)
        print(f'  {esp:10s} {n:3d} ráfagas, {ok:3d} correctas, {camb} cambios, {100 * cl / max(tot, 1):.1f} % de cuadros')
    motivos = Counter()
    for _, _, r in filas:
        motivos.update(r['motivos'])
    print('\nMotivos más frecuentes: ' + ', '.join(f'{c}/{m} {n}' for (c, m), n in motivos.most_common(8)))
    return 0 if all(r['final'] == e and r['cambios'] == 0 for _, e, r in filas) else 1


if __name__ == '__main__':
    sys.exit(main())
