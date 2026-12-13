"""Evaluador OFFLINE del detector CW (DetectorCW + VotoCW) sobre ráfagas de cuadros crudos.

    ./brazo.sh vision-evaluar-cw --perfil P --rafagas DIR [--fondo F.png|auto] [--poligono x1,y1,...,x4,y4] [--param clave=valor] [--imagenes SALIDA]

DIR contiene una carpeta por ráfaga, `<fecha>_<etiqueta>/` con `cuadro_*.png` (o `*.png`), como las graba el botón
«Grabar 10 s» de la vista CW. La etiqueta da la verdad esperada: vacia -> nada, negro* -> negro, blanco* -> blanco,
cualquier otra (color, mano, otro, mixto...) -> no_seguro. Por ráfaga se reporta el % de cuadros por clase, la decisión
final del voto, los cambios de decisión (debe ser 0 con el objeto quieto) y los cuadros hasta decidir.
Con `--fondo auto` el fondo es el primer cuadro de la primera ráfaga «vacia»; por defecto referencia_camara.png junto al
perfil. No abre la cámara ni usa ROS.
"""
import argparse
from collections import Counter
from pathlib import Path
import re
import sys

import cv2
import yaml

from .detector_cw import DetectorCW, ParametrosCW, VotoCW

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


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--rafagas', type=Path, required=True)
    ap.add_argument('--fondo', help='PNG del fondo con la CW vacía, o «auto» (primer cuadro de una ráfaga vacia)')
    ap.add_argument('--poligono', help='x1,y1,x2,y2,x3,y3,x4,y4 (por defecto recuadro_cw.yaml junto al perfil)')
    ap.add_argument('--param', action='append', default=[], metavar='CLAVE=VALOR', help='sobrescribe un parámetro cw (repetible)')
    ap.add_argument('--imagenes', type=Path, help='carpeta donde guardar cuadros anotados (primero, medio y último)')
    ap.add_argument('--etiquetas', type=Path, help='yaml de etiquetas por rangos de cuadros (carpeta: [[desde, hasta, etiqueta]]); '
                    'sin él la etiqueta sale del nombre de la carpeta')
    ap.add_argument('--filtro', default='', help='solo las ráfagas cuyo nombre contenga este texto')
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
