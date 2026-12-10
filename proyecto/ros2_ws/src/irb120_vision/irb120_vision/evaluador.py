"""Evaluador y estadísticas del detector móvil sobre un conjunto de tomas grabadas.

Los cuadros se leen de disco de a uno (nunca se carga una ráfaga entera). Sin ROS ni cámara.
"""
import csv
import json
import time
from pathlib import Path

import cv2
import numpy as np

from .detector_movil import (Fondo, SeguidorObjeto, analizar, balancear, medir_color,
                             parametros_detector)
from .perfil import cargar, leer_imagen

AJUSTE = ('est_', 'mov_', 'neg_vacia_', 'neg_mixto_01', 'neg_mixto_02', 'neg_mixto_03', 'neg_mixto_05')
RESERVADO = ('res_', 'resmov_', 'neg_mixto_04', 'neg_mixto_06')
ESPERADO_POR_ETIQUETA = {'negro': 'negro', 'movimiento_negro': 'negro', 'blanco': 'blanco',
                         'movimiento_blanco': 'blanco', 'vacia': 'nada_o_no_seguro',
                         'otro_objeto': 'nada_o_no_seguro'}
CLASE_ESTADISTICA = {'negro': 'negro', 'movimiento_negro': 'negro', 'blanco': 'blanco',
                     'movimiento_blanco': 'blanco', 'otro_objeto': 'otro_objeto', 'vacia': 'vacia'}


def pertenece(nombre, conjunto):
    def en(grupo):
        return any(nombre.startswith(pref) for pref in grupo)
    if nombre.startswith('descartado_'):
        return False
    if conjunto == 'ajuste':
        return en(AJUSTE)
    if conjunto == 'reservado':
        return en(RESERVADO)
    return en(AJUSTE) or en(RESERVADO)


def carpetas(dataset, conjunto):
    dataset = Path(dataset)
    if not dataset.is_dir():
        raise ValueError(f'no existe el dataset {dataset}')
    return [d for d in sorted(dataset.iterdir()) if d.is_dir() and pertenece(d.name, conjunto)]


def prefijo_de(nombre, p):
    """Prefijo más largo de `detector.fondos` que coincide con el nombre de la carpeta."""
    coinciden = [k for k in p['fondos'] if nombre.startswith(k)]
    if not coinciden:
        raise ValueError(f'ningún prefijo de detector.fondos cubre {nombre}')
    return max(coinciden, key=len)


def etiqueta_de(carpeta):
    ruta = Path(carpeta) / 'etiqueta.txt'
    if not ruta.is_file():
        raise ValueError(f'falta etiqueta.txt en {carpeta}')
    return ruta.read_text(encoding='utf-8').strip()


def tiempos_de(carpeta, fps):
    ruta = Path(carpeta) / 'tiempos.csv'
    t = {}
    if ruta.is_file():
        with ruta.open(newline='', encoding='utf-8') as f:
            for fila in csv.DictReader(f):
                try:
                    t[int(fila['indice'])] = float(fila['t_monotonic_s'])
                except (KeyError, ValueError):
                    t = {}
                    break
    return t, fps


def cuadros(carpeta, cada, fps):
    """Genera (indice, t_relativo_s, imagen) en streaming."""
    archivos = sorted(Path(carpeta).glob('*.png'))
    if not archivos:
        raise ValueError(f'no hay PNG en {carpeta}')
    tiempos, _ = tiempos_de(carpeta, fps)
    for k, ruta in enumerate(archivos):
        if k % cada:
            continue
        indice = int(ruta.stem) if ruta.stem.isdigit() else k
        t0 = tiempos.get(int(archivos[0].stem)) if tiempos and archivos[0].stem.isdigit() else None
        t = tiempos[indice] - t0 if tiempos and t0 is not None and indice in tiempos else k / fps
        imagen = cv2.imread(str(ruta), cv2.IMREAD_COLOR)
        if imagen is None:
            raise ValueError(f'no se pudo leer {ruta}')
        yield indice, t, imagen, len(archivos)


class Fondos:
    def __init__(self, p, base):
        self.p, self.base, self.cache = p, base, {}

    def para(self, nombre):
        archivo = self.p['fondos'][prefijo_de(nombre, self.p)]
        if archivo not in self.cache:
            self.cache[archivo] = Fondo(leer_imagen(self.base, archivo), self.p)
        # Copia por toma: el fondo adaptable no debe contaminar a las demás tomas.
        f = self.cache[archivo]
        copia = Fondo.__new__(Fondo)
        copia.forma, copia.bgr, copia.lab = f.forma, f.bgr.copy(), f.lab.copy()
        return copia


# ----------------------------------------------------------------- anotación

def anotar(frame, roi, cand, color, resumen, esperado=None, fallo=False):
    img = frame.copy()
    x0, y0, x1, y1 = roi
    cv2.rectangle(img, (x0, y0), (x1 - 1, y1 - 1), (255, 200, 0), 1)
    lineas = []
    if cand is not None:
        contornos, _ = cv2.findContours(cand.mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, contornos, -1, (0, 255, 0), 1)
        cv2.drawContours(img, [np.intp(cv2.boxPoints(cand.rect))], -1, (0, 0, 255), 1)
        cx, cy = int(round(cand.centroide[0])), int(round(cand.centroide[1]))
        cv2.drawMarker(img, (cx, cy), (0, 255, 255), cv2.MARKER_CROSS, 12, 1)
    if resumen is not None:
        lineas.append(f"{resumen['clase']} conf={resumen['confianza']:.2f} motivo={resumen['motivo']}")
        par = resumen.get('parada')
        if par:
            lineas.append(f"parada ({par['x_px']:.1f},{par['y_px']:.1f}) ancho={par['agarre']['ancho_mm']:.1f}mm")
    if color is not None and color.L is not None:
        lineas.append(f'L*={color.L:.1f} croma={color.croma:.1f} util={color.fraccion_util:.2f}')
    if fallo:
        lineas.insert(0, f'FALLO esperado={esperado}')
    for i, t in enumerate(lineas):
        y = 14 + 14 * i
        cv2.putText(img, t, (6, y), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, t, (6, y), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 255) if fallo else (255, 255, 255), 1, cv2.LINE_AA)
    return img


# ---------------------------------------------------------------- por toma

def combinar_pistas(resumenes):
    """Resultado de la toma a partir de las pistas: decisiones opuestas -> no_seguro."""
    if not resumenes:
        return None, {'clase': 'nada', 'confianza': 0., 'motivo': 'sin_objeto', 'parada': None,
                      'indice_decision': None, 't_decision': None, 'antes_de_parada': None}
    con_color = [r for r in resumenes if r['clase'] in ('negro', 'blanco')]
    clases = {r['clase'] for r in con_color}
    if len(clases) > 1:
        r = max(con_color, key=lambda r: r['cuadros'])
        return r, {**{k: v for k, v in r.items() if k != 'mejor'}, 'clase': 'no_seguro',
                   'confianza': 0., 'motivo': 'decisiones_contrarias'}
    if con_color:
        r = max(con_color, key=lambda r: (r['parada'] is not None, r['cuadros']))
    else:
        r = max(resumenes, key=lambda r: r['cuadros'])
    return r, {k: v for k, v in r.items() if k != 'mejor'}


def veredicto(esperado, resultado):
    if esperado == 'nada_o_no_seguro':
        return 'error' if resultado in ('negro', 'blanco') else 'acierto'
    if resultado == esperado:
        return 'acierto'
    return 'rechazo' if resultado in ('no_seguro', 'nada') else 'error'


def evaluar_toma(carpeta, p, fondo, cada, fps, exigir):
    seg = SeguidorObjeto(fondo, p, exigir_movimiento=exigir)
    latencias, guardados, n_total = [], {}, 0
    medio, frame_medio = None, None
    roi = None
    for indice, t, img, n_total in cuadros(carpeta, cada, fps):
        t0 = time.perf_counter()
        paso = seg.actualizar(img, t, indice)
        latencias.append((time.perf_counter() - t0) * 1000.)
        if roi is None:
            roi = (int(p['roi_xyxy_relativa'][0] * img.shape[1]), int(p['roi_xyxy_relativa'][1] * img.shape[0]),
                   int(p['roi_xyxy_relativa'][2] * img.shape[1]), int(p['roi_xyxy_relativa'][3] * img.shape[0]))
        pista = seg.pista
        if pista is not None and pista.mejor is not None and pista.mejor[1] == indice:
            guardados[id(pista)] = (indice, img.copy())
            if len(guardados) > 6:
                vivos = {id(q) for q in seg.pistas if q.n >= 5} | {id(pista)}
                for k in [k for k in guardados if k not in vivos][:len(guardados) - 6]:
                    del guardados[k]
        if frame_medio is None or indice <= n_total // 2:
            frame_medio = img.copy()
    pistas = {id(q): q for q in seg.pistas}
    res_pistas = seg.resumenes()
    for q, r in zip(seg.pistas, res_pistas):
        r['_id'] = id(q)
    elegido, final = combinar_pistas(res_pistas)
    rep = None
    if elegido is not None and elegido.get('mejor') is not None and elegido['_id'] in guardados:
        _, _, cand, color = elegido['mejor']
        rep = (guardados[elegido['_id']][1], cand, color)
    elif frame_medio is not None:
        rep = (frame_medio, None, None)
    return final, latencias, rep, roi, n_total


def aplanar(final, nombre, esperado, etiqueta, latencias, cada, n_cuadros, exigir):
    par = final.get('parada') or {}
    lat = np.asarray(latencias or [0.])
    agarre = par.get('agarre') or {}
    return {
        'toma': nombre, 'etiqueta': etiqueta, 'esperado': esperado, 'resultado': final['clase'],
        'veredicto': veredicto(esperado, final['clase']), 'confianza': round(final['confianza'], 3),
        'motivo': final['motivo'], 'exigir_movimiento': exigir,
        'cuadro_decision': final.get('indice_decision'),
        't_decision_s': None if final.get('t_decision') is None else round(final['t_decision'], 3),
        'antes_de_parada': final.get('antes_de_parada'),
        'x_px': par.get('x_px'), 'y_px': par.get('y_px'), 'dispersion_px': par.get('dispersion_px'),
        'angulo_grados': par.get('angulo_grados'), 'ancho_agarre_mm': agarre.get('ancho_mm'),
        'cabe_pinza': agarre.get('cabe'), 'cuadros_procesados': len(latencias), 'cuadros_toma': n_cuadros,
        'cada': cada, 'latencia_media_ms': round(float(lat.mean()), 2),
        'latencia_p95_ms': round(float(np.percentile(lat, 95)), 2),
    }


def tabla_resumen(filas):
    clases = ('negro', 'blanco', 'nada_o_no_seguro')
    lineas = ['| esperado | tomas | aciertos | errores | rechazos |', '| --- | ---: | ---: | ---: | ---: |']
    for c in clases:
        sub = [f for f in filas if f['esperado'] == c]
        lineas.append(f"| {c} | {len(sub)} | {sum(f['veredicto'] == 'acierto' for f in sub)} | "
                      f"{sum(f['veredicto'] == 'error' for f in sub)} | {sum(f['veredicto'] == 'rechazo' for f in sub)} |")
    lineas.append(f"| total | {len(filas)} | {sum(f['veredicto'] == 'acierto' for f in filas)} | "
                  f"{sum(f['veredicto'] == 'error' for f in filas)} | {sum(f['veredicto'] == 'rechazo' for f in filas)} |")
    return '\n'.join(lineas)


def evaluar(args):
    cada = max(1, int(getattr(args, 'cada', 1) or 1))
    datos, base = cargar(args.perfil)
    p = parametros_detector(datos)
    fps = float(datos['captura']['fps'])
    salida = Path(args.salida)
    salida.mkdir(parents=True, exist_ok=False)
    (salida / 'imagenes').mkdir()
    fondos = Fondos(p, base)
    filas = []
    for carpeta in carpetas(args.dataset, args.conjunto):
        etiqueta = etiqueta_de(carpeta)
        if etiqueta not in ESPERADO_POR_ETIQUETA:
            raise ValueError(f'etiqueta sin mapa de resultado esperado en {carpeta.name}: {etiqueta}')
        esperado = ESPERADO_POR_ETIQUETA[etiqueta]
        quieta = any(carpeta.name.startswith(k) for k in p['prefijos_quietos'])
        exigir = False if quieta else p['exigir_movimiento']
        final, lat, rep, roi, n = evaluar_toma(carpeta, p, fondos.para(carpeta.name), cada, fps, exigir)
        fila = aplanar(final, carpeta.name, esperado, etiqueta, lat, cada, n, exigir)
        fila['fondo'] = p['fondos'][prefijo_de(carpeta.name, p)]
        filas.append(fila)
        if rep is not None:
            fallo = fila['veredicto'] == 'error' or fila['veredicto'] == 'rechazo' and esperado != 'nada_o_no_seguro'
            cv2.imwrite(str(salida / 'imagenes' / f'{carpeta.name}.png'),
                        anotar(rep[0], roi, rep[1], rep[2], final, esperado))
            if fallo:
                cv2.imwrite(str(salida / 'imagenes' / f'fallo_{carpeta.name}.png'),
                            anotar(rep[0], roi, rep[1], rep[2], final, esperado, True))
        print(f"{carpeta.name:18s} esperado={esperado:17s} -> {fila['resultado']:10s} {fila['veredicto']:8s} {fila['motivo']}", flush=True)
    with (salida / 'resultados.jsonl').open('w', encoding='utf-8') as f:
        for fila in filas:
            f.write(json.dumps(fila, ensure_ascii=False) + '\n')
    lat_m = [f['latencia_media_ms'] for f in filas] or [0.]
    lat_p = [f['latencia_p95_ms'] for f in filas] or [0.]
    tabla = tabla_resumen(filas)
    fallos = [f for f in filas if f['veredicto'] != 'acierto']
    texto = [f'# Evaluación del detector móvil ({args.conjunto})', '', f'Perfil: {Path(args.perfil).resolve()}',
             f'Dataset: {Path(args.dataset).resolve()}  ·  1 de cada {cada} cuadros', '', tabla, '',
             f'Latencia por cuadro (solo cómputo): media de medias {np.mean(lat_m):.1f} ms, '
             f'peor p95 {max(lat_p):.1f} ms.', '', '## Tomas no acertadas', '']
    texto += [f"- {f['toma']}: esperado {f['esperado']}, resultado {f['resultado']} ({f['veredicto']}, {f['motivo']})"
              for f in fallos] or ['- ninguna']
    (salida / 'resumen.md').write_text('\n'.join(texto) + '\n', encoding='utf-8')
    print('\n' + tabla)
    print(f'Latencia media {np.mean(lat_m):.1f} ms, peor p95 {max(lat_p):.1f} ms. Salida: {salida}')
    return 0


# -------------------------------------------------------------- estadísticas

def _dist(valores):
    v = np.asarray(valores, float)
    if v.size == 0:
        return None
    q = np.percentile(v, [1, 5, 50, 95, 99])
    return {'n': int(v.size), 'p1': round(float(q[0]), 2), 'p5': round(float(q[1]), 2),
            'p50': round(float(q[2]), 2), 'p95': round(float(q[3]), 2), 'p99': round(float(q[4]), 2)}


def proponer(acum, p):
    """Umbrales con banda de duda a partir de las distribuciones (solo propone)."""
    notas = []
    neg, bla, otro = acum.get('negro'), acum.get('blanco'), acum.get('otro_objeto')
    if not neg or not bla or not neg['L'] or not bla['L']:
        return {'notas': ['faltan cuadros de negro o blanco']}
    neg_p99 = float(np.percentile(neg['L'], 99))
    bla_p1 = float(np.percentile(bla['L'], 1))
    hueco = bla_p1 - neg_p99
    if hueco <= 0:
        notas.append('L* de negro y blanco se solapan: no hay umbral posible')
        return {'notas': notas}
    negro_L, blanco_L = neg_p99 + .2 * hueco, bla_p1 - .2 * hueco
    ref = max(float(np.percentile(neg['croma'], 99)), float(np.percentile(bla['croma'], 99)))
    if otro and otro['croma']:
        otro_p5 = float(np.percentile(otro['croma'], 5))
        if otro_p5 > ref:
            croma = ref + .4 * (otro_p5 - ref)
        else:
            croma = ref * 1.3 + 1
            notas.append('el croma de otros objetos se solapa con negro/blanco; croma_max no los separa')
    else:
        croma = ref * 1.5 + 2
        notas.append('sin muestras de otros objetos: croma_max es solo ref*1.5+2')

    def clasifica(L, c):
        return 'negro' if c <= croma and L <= negro_L else 'blanco' if c <= croma and L >= blanco_L else 'no_seguro'
    cobertura = {}
    for clase, d in acum.items():
        if d['L']:
            res = [clasifica(L, c) for L, c in zip(d['L'], d['croma'])]
            cobertura[clase] = {k: round(res.count(k) / len(res), 3) for k in ('negro', 'blanco', 'no_seguro')}
    return {'negro_L_max': round(negro_L, 1), 'blanco_L_min': round(blanco_L, 1), 'croma_max': round(croma, 1),
            'banda_de_duda_L': [round(negro_L, 1), round(blanco_L, 1)],
            'base': {'negro_L_p99': round(neg_p99, 2), 'blanco_L_p1': round(bla_p1, 2),
                     'croma_maximo_negro_blanco_p99': round(ref, 2)},
            'fraccion_de_cuadros_por_clase_con_esos_umbrales': cobertura, 'notas': notas}


def estadisticas(args):
    cada = max(1, int(getattr(args, 'cada', 1) or 1))
    datos, base = cargar(args.perfil)
    p = parametros_detector(datos)
    fps = float(datos['captura']['fps'])
    destino = Path(args.salida)
    if destino.exists():
        raise ValueError(f'ya existe {destino}')
    fondos = Fondos(p, base)
    acum = {}
    for carpeta in carpetas(args.dataset, 'ajuste'):
        clase = CLASE_ESTADISTICA.get(etiqueta_de(carpeta))
        if clase is None:
            continue
        d = acum.setdefault(clase, {'tomas': [], 'cuadros': 0, 'con_candidato': 0, 'L': [], 'croma': [],
                                    'area': [], 'lado_menor': [], 'sombra_dE': []})
        d['tomas'].append(carpeta.name)
        fondo = fondos.para(carpeta.name)
        for indice, t, img, n in cuadros(carpeta, cada, fps):
            d['cuadros'] += 1
            bal = balancear(img, p)
            an = analizar(bal, fondo, p)
            if an.sombra_dE.size >= 20:
                d['sombra_dE'].append(float(np.median(an.sombra_dE)))
            validos = [c for c in an.candidatos if c.area_px >= p['area_min_px'] and not c.toca_borde
                       and c.area_px <= p['area_max_px']]
            if not validos:
                continue
            c = validos[0]
            d['con_candidato'] += 1
            d['area'].append(c.area_px)
            d['lado_menor'].append(c.lado_menor_px)
            col = medir_color(bal, c.mascara, p)
            if col.L is not None:
                d['L'].append(col.L)
                d['croma'].append(col.croma)
    salida = {'perfil': str(Path(args.perfil).resolve()), 'conjunto': 'ajuste', 'cada': cada, 'clases': {}}
    for clase, d in acum.items():
        salida['clases'][clase] = {
            'tomas': d['tomas'], 'cuadros': d['cuadros'], 'cuadros_con_candidato_valido': d['con_candidato'],
            'L': _dist(d['L']), 'croma': _dist(d['croma']), 'area_px': _dist(d['area']),
            'lado_menor_px': _dist(d['lado_menor']), 'sombra_dE_mediana_por_cuadro': _dist(d['sombra_dE'])}
    salida['propuesta'] = proponer(acum, p)
    destino.write_text(json.dumps(salida, ensure_ascii=False, indent=2), encoding='utf-8')
    for clase, d in salida['clases'].items():
        L, c, a, s = d['L'], d['croma'], d['area_px'], d['sombra_dE_mediana_por_cuadro']
        print(f"{clase:12s} cuadros={d['cuadros']} validos={d['cuadros_con_candidato_valido']} "
              f"L p1/p50/p99={L and (L['p1'], L['p50'], L['p99'])} croma p50/p99={c and (c['p50'], c['p99'])} "
              f"area p50={a and a['p50']} sombraΔE p50={s and s['p50']}")
    pr = salida['propuesta']
    print('propuesta:', {k: pr[k] for k in ('negro_L_max', 'blanco_L_min', 'croma_max') if k in pr}, pr.get('notas'))
    print(f'Salida: {destino}')
    return 0
