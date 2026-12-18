#!/usr/bin/env python3
"""Extrae de los registros de la celda (salidas/tablero/registros, no versionados) los datos que usa el informe final.

Salida en datos/: ordenes.csv (una fila por orden articular enviada al IRC5: objetivo y última lectura de los seis ejes),
ciclo_2026-12-16_0350.csv (todas las lecturas del primer ciclo completo) y cajas.csv (una fila por caja leída en la CW).
Solo se usan registros con el controlador real 120-101516."""
import csv
import re
from pathlib import Path

AQUI = Path(__file__).resolve().parent
REG = AQUI.parent / 'salidas' / 'tablero' / 'registros'
ORDEN = re.compile(r'Orden (\d+)/(\d+) → ([-\d., ]+)')
LECT = re.compile(r'J1=\s*(\S+) J2=\s*(\S+) J3=\s*(\S+) J4=\s*(\S+) J5=\s*(\S+) J6=\s*(\S+) \| falta')


def ordenes(lineas):
    """[(nº de línea, objetivo, [lecturas])]"""
    salida = []
    for n, l in enumerate(lineas):
        m = ORDEN.search(l)
        if m:
            salida.append((n, [float(v) for v in m.group(3).split(',')], []))
            continue
        m = LECT.search(l)
        if m and salida:
            salida[-1][2].append([float(v) for v in m.groups()])
    return salida


def cajas(nombre, lineas):
    """Lo que pasó con cada caja a la que la cámara contestó algo."""
    filas, f = [], None
    for l in lineas:
        m = re.search(r'resultado: resultado «(\w+)»', l)
        if m:
            f = {'registro': nombre, 'color': m.group(1), 'x': '', 'y': '', 'giro': '', 'desenlace': '', 'soltada_s': '', 'centrado_mm': ''}
            filas.append(f)
        if f is None:
            continue
        m = re.search(r'retira \(negro X (\S+) Y (\S+) yaw (\S+);', l)
        if m:
            f['x'], f['y'], f['giro'] = m.groups()
        m = re.search(r'\[centrado\] pinza respecto de la caja: X (\S+) Y (\S+) mm.*centrada', l)
        if m:
            f['centrado_mm'] = f'{(float(m.group(1)) ** 2 + float(m.group(2)) ** 2) ** .5:.2f}'
        m = re.search(r'caja soltada en (\d+) s', l)
        if m:
            f['desenlace'], f['soltada_s'] = 'en el recipiente', m.group(1)
        m = re.search(r'falla: FALLA: (.*)', l)
        if m and not f['desenlace']:
            f['desenlace'] = m.group(1).strip()[:160]
    return filas


def main():
    todas, filas = [], []
    for ruta in sorted(REG.glob('presentacion_*.log')):
        lineas = ruta.read_text(encoding='utf-8', errors='replace').splitlines()
        if not any('Controlador 120-101516' in l for l in lineas):
            continue
        nombre = ruta.stem.replace('presentacion_', '')
        os_ = ordenes(lineas)
        for n, obj, lec in os_:
            if len(lec) > 1:
                todas.append([nombre, n, *obj, *lec[-1]])
        filas += cajas(nombre, lineas)
        if nombre == '20261216_035002':
            fin = next(i for i, l in enumerate(lineas) if 'listo para la siguiente' in l)
            etapa, etapas = '', {}
            for i, l in enumerate(lineas):
                m = re.search(r'\[(\w+?)\] SECUENCIA', l)
                if m:
                    etapa = m.group(1).split('_')[-1] if not m.group(1).startswith('apart') else 'apartar'
                etapas[i] = etapa
            with open(AQUI / 'datos' / 'ciclo_2026-12-16_0350.csv', 'w', newline='') as s:
                w = csv.writer(s)
                w.writerow(['etapa', 'orden', *(f'obj{i}' for i in range(1, 7)), *(f'q{i}' for i in range(1, 7))])
                for k, (n, obj, lec) in enumerate(o for o in os_ if o[0] < fin):
                    w.writerows([[etapas[n], k, *obj, *q] for q in lec])
    with open(AQUI / 'datos' / 'ordenes.csv', 'w', newline='') as s:
        w = csv.writer(s)
        w.writerow(['registro', 'linea', *(f'obj{i}' for i in range(1, 7)), *(f'q{i}' for i in range(1, 7))])
        w.writerows(todas)
    with open(AQUI / 'datos' / 'cajas.csv', 'w', newline='') as s:
        w = csv.DictWriter(s, filas[0].keys())
        w.writeheader()
        w.writerows(filas)
    print(len(todas), 'órdenes;', len(filas), 'cajas leídas')


if __name__ == '__main__':
    main()
