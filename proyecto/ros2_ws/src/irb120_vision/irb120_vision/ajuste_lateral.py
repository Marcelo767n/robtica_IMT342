#!/usr/bin/env python3
"""Ajuste lateral guardado de la pinza (sin red, sin robot): centra la caja entre los dedos y lo recuerda.

Uso: tras la verificación en alto el operador mira la pinza y la corre a izquierda o derecha hasta centrar la caja.
IZQUIERDA y DERECHA se definen mirando DESDE EL ROBOT HACIA LA CAJA, en la dirección horizontal de entrada de la pinza
(la proyección horizontal del eje z de la herramienta): izquierda = esa dirección girada +90° alrededor de Z.
Si la pinza entra por +X, izquierda es +Y (base_link).

    brazo vision-ajuste-lateral mover --izquierda MM | --derecha MM [--perfil P] [--escribir COLA]
    brazo vision-ajuste-lateral guardar [--perfil P]
    brazo vision-ajuste-lateral ver [--perfil P]
    brazo vision-ajuste-lateral borrar [--inclinacion G] [--perfil P]

`mover` parte de la última postura MEDIDA (cola_resultados.jsonl), mantiene orientación y altura exactas y corre el TCP
a lo largo de la línea de los dedos (eje y de la herramienta): a lo sumo 2 mm por propuesta y 8 mm acumulados (valor
absoluto). Se niega si los dedos están a menos de 40 mm sobre la tapa (solo se ajusta en alto). Sin --escribir es un
ensayo y no guarda nada; con --escribir agrega la propuesta a la cola y anota el valor PENDIENTE en ajuste_agarre.yaml.
`guardar` comprueba en la cola que cada movimiento pendiente terminó en «llegada» y pasa el pendiente a definitivo para
esa inclinación, SUMADO al definitivo que hubiera (la verificación ya lo usaba). `ver` y `borrar` (el pendiente o, con
--inclinacion, el definitivo).

El valor se guarda como desfase en y de la HERRAMIENTA (propiedad de la pinza, como desfase_dedos_mm[1]), no en
coordenadas de base: vale con la caja girada y con cualquiera de los dos giros de 180°. proponer_retiro lo suma a
desfase_dedos_mm[1] para esa inclinación."""
import argparse
import json
import math
import os
import shutil
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

from irb120_vision import mover_cola as M
from irb120_vision import pose_caja as PC
from irb120_vision import proponer_retiro as P

ARCHIVO = 'ajuste_agarre.yaml'
MAX_PASO_MM = 2.
MAX_TOTAL_MM = 8.
ALTURA_MIN_MM = 40.        # esquina más baja de los dedos sobre la tapa: más abajo no se ajusta
MIN_HORIZONTAL = 0.2       # componente horizontal mínima del eje z de la herramienta para definir «entrada»
TOL_IK_MM = 0.05


def ruta_ajuste(ruta_perfil):
    return Path(ruta_perfil).parent / ARCHIVO


def clave(inclinacion):
    return str(int(round(float(inclinacion))))


# --- Archivo ---------------------------------------------------------------------------

def cargar(ruta):
    """→ {'pendiente': dict|None, 'definitivo': {clave: dict}}; archivo ausente = vacío."""
    ruta = Path(ruta)
    datos = yaml.safe_load(ruta.read_text(encoding='utf-8')) if ruta.exists() else None
    datos = datos or {}
    if not isinstance(datos, dict) or not isinstance(datos.get('definitivo') or {}, dict):
        raise P.ErrorPropuesta(f'{ruta} está mal formado (se esperaba pendiente: y definitivo:)')
    return {'pendiente': datos.get('pendiente'), 'definitivo': dict(datos.get('definitivo') or {})}


def guardar_archivo(ruta, datos):
    """Respaldo .bak del anterior y escritura atómica (archivo temporal + os.replace)."""
    ruta = Path(ruta)
    if ruta.exists():
        shutil.copy2(ruta, ruta.with_name(ruta.name + '.bak'))
    tmp = ruta.with_name(ruta.name + '.tmp')
    tmp.write_text('# Ajuste lateral de la pinza (vision-ajuste-lateral). Desfase en y de la HERRAMIENTA, mm, que\n'
                   '# proponer_retiro suma a agarre.desfase_dedos_mm[1] para esa inclinación.\n'
                   + yaml.safe_dump(datos, sort_keys=False, allow_unicode=True), encoding='utf-8')
    os.replace(tmp, ruta)


def desfase_definitivo(ruta, inclinacion):
    """Desfase y (mm, herramienta) guardado para esa inclinación, o None."""
    fila = cargar(ruta)['definitivo'].get(clave(inclinacion))
    return None if fila is None else float(fila['desfase_y_mm'])


# --- Geometría -------------------------------------------------------------------------

def direccion_entrada(R):
    """Vector unitario horizontal (x, y) por el que entra la pinza, o None si el eje z de la herramienta es casi vertical."""
    z = np.asarray(R)[:, 2]
    n = math.hypot(z[0], z[1])
    return None if n < MIN_HORIZONTAL else np.array([z[0] / n, z[1] / n])


def izquierda(e):
    """Izquierda mirando desde el robot hacia la caja: la entrada girada +90° alrededor de Z."""
    return np.array([-e[1], e[0]])


def signo_y_herramienta(R, u):
    """+1 si el eje y de la herramienta apunta a la izquierda u (horizontal), -1 si apunta a la derecha."""
    return 1. if float(np.asarray(R)[:2, 1] @ u) >= 0 else -1.


def desfase_y_de(izq_mm, R):
    """Cambio del desfase de dedos en y de la herramienta que corresponde a correr la pinza `izq_mm` a la izquierda.
    Dedos reales = TCP + R·(0, dy_real, ·); para que la pinza ya centrada quede donde quedó tras correrla L a la
    izquierda, dy_real = dy − s·L (s = signo_y_herramienta). Con el giro de 180° s cambia de signo y el efecto en el
    mundo es el mismo."""
    e = direccion_entrada(R)
    return -signo_y_herramienta(R, izquierda(e)) * float(izq_mm)


def z_esquina_baja(R, p_tcp, extra=PC.ConfigAgarre().punta_desde_brida_mm - PC.TCP_DESDE_BRIDA_MM):
    esq = [np.asarray(R) @ np.array([sx * PC.PUNTA_MEDIA_X_MM, sy * PC.PUNTA_MEDIA_Y_MM, extra]) for sx in (-1, 1) for sy in (-1, 1)]
    return float(p_tcp[2] + min(e[2] for e in esq))


def _fk_tcp(q):
    from irb120_control.panel.verificacion import fk_matriz
    T = np.asarray(fk_matriz(list(q), 'tcp'))
    return T[:3, :3], T[:3, 3] * 1000.


def inclinacion_de(R):
    return math.degrees(math.acos(max(-1., min(1., -float(np.asarray(R)[2, 2])))))


# --- mover -----------------------------------------------------------------------------

def _comprobar_terminados(ruta_resultados, ids):
    """Cada id pendiente debe tener, como última fila, resultado «llegada» en cola_resultados.jsonl."""
    ultimo = {}
    if Path(ruta_resultados).exists():
        for linea in Path(ruta_resultados).read_text(encoding='utf-8').splitlines():
            try:
                f = json.loads(linea)
            except ValueError:
                continue
            if isinstance(f, dict) and f.get('id') in ids:
                ultimo[f['id']] = f.get('resultado')
    malos = [f'{i} ({ultimo.get(i, "sin resultado: la cola no lo ejecutó")})' for i in ids if ultimo.get(i) != 'llegada']
    if malos:
        raise P.ErrorPropuesta('movimientos pendientes que NO terminaron en «llegada»: ' + ', '.join(malos)
                               + '. Ejecútalos con vision-cola o descarta el pendiente con «borrar»')


def proponer_movimiento(q, izq_mm, pendiente_izq_mm, *, z_tapa, sello, ik=None):
    """→ (propuesta, info) para correr la pinza `izq_mm` (izquierda +, derecha −) desde la postura medida q."""
    if not (math.isfinite(izq_mm) and 0 < abs(izq_mm) <= MAX_PASO_MM + 1e-9):
        raise P.ErrorPropuesta(f'cada propuesta mueve de 0 a {MAX_PASO_MM:g} mm (pedido: {izq_mm:g})')
    if abs(pendiente_izq_mm + izq_mm) > MAX_TOTAL_MM + 1e-9:
        raise P.ErrorPropuesta(f'el ajuste acumulado ({pendiente_izq_mm + izq_mm:+.2f} mm) pasaría de {MAX_TOTAL_MM:g} mm: '
                               'si hace falta más, la caja o la cámara están mal; revisa antes de seguir')
    R, p = _fk_tcp(q)
    e = direccion_entrada(R)
    if e is None:
        raise P.ErrorPropuesta('la herramienta está casi vertical: no hay dirección de entrada para definir izquierda y derecha')
    zc = z_esquina_baja(R, p)
    if zc < z_tapa + ALTURA_MIN_MM:
        raise P.ErrorPropuesta(f'los dedos están a {zc - z_tapa:.0f} mm sobre la tapa (< {ALTURA_MIN_MM:g}): el ajuste lateral se hace solo en alto')
    u = izquierda(e)
    destino = [float(p[0] + izq_mm * u[0]), float(p[1] + izq_mm * u[1]), float(p[2]), *PC._R_a_rpy(R)]
    from irb120_control.celda_profinet.retiro_vision import ik_panel
    qn, motivo = (ik or ik_panel)(destino, list(q), 'tcp')
    if qn is None:
        raise P.ErrorPropuesta(f'IK del ajuste: {motivo}')
    qn = P._redondear(qn)
    motivo = M.validar(qn, list(q))
    if motivo:
        raise P.ErrorPropuesta(f'ajuste: {motivo}')
    Rn, pn = _fk_tcp(qn)
    if np.linalg.norm(pn - np.array(destino[:3])) > TOL_IK_MM or np.abs(Rn - R).max() > 1e-4:
        raise P.ErrorPropuesta('la IK no conserva la orientación o la altura: no se propone')
    zt = M.tramo_z_min(list(q), qn, 168.)
    lado = 'izquierda' if izq_mm > 0 else 'derecha'
    nota = (f'AJUSTE LATERAL {abs(izq_mm):g} mm a la {lado} (mirando desde el robot hacia la caja; entrada por '
            f'({e[0]:+.2f}, {e[1]:+.2f}), izquierda = ({u[0]:+.2f}, {u[1]:+.2f}) en base_link). Misma orientación y altura')
    prop = {'id': f'lat_{sello}', 'z_min': int(math.floor(zt)), 'nota': nota, 'secuencia': [{'q': qn}], 'partida': P._redondear(q)}
    info = {'inclinacion': inclinacion_de(R), 'desfase_y_mm': desfase_y_de(izq_mm, R), 'entrada': e, 'izquierda': u, 'nota': nota}
    return prop, info


def _sumar_pendiente(datos, prop, info, izq_mm):
    pend = datos['pendiente']
    if pend and clave(pend['inclinacion']) != clave(info['inclinacion']):
        raise P.ErrorPropuesta(f'hay un ajuste pendiente a {pend["inclinacion"]}° y esta postura está a {info["inclinacion"]:.0f}°: bórralo o guárdalo antes')
    pend = pend or {'inclinacion': int(round(info['inclinacion'])), 'izquierda_mm': 0., 'desfase_y_mm': 0., 'ids': []}
    pend['izquierda_mm'] = round(pend['izquierda_mm'] + izq_mm, 6)
    pend['desfase_y_mm'] = round(pend['desfase_y_mm'] + info['desfase_y_mm'], 6)
    pend['ids'] = [*pend['ids'], prop['id']]
    pend['fecha'] = datetime.now().isoformat(timespec='seconds')
    datos['pendiente'] = pend


def cmd_mover(a):
    perfil = P._ruta_perfil(a.perfil)
    if perfil is None:
        raise P.ErrorPropuesta('no se encuentra perfil.yaml: indica --perfil')
    ruta = ruta_ajuste(perfil)
    resultados = a.resultados or perfil.parent / M.RESULTADOS
    datos = cargar(ruta)
    if datos['pendiente']:
        _comprobar_terminados(resultados, datos['pendiente']['ids'])
    fecha, ident, q = P.ultima_postura(resultados)
    print(f'parte de la postura de {ident} ({fecha}): {q}', file=sys.stderr)
    izq = a.izquierda if a.izquierda is not None else -a.derecha
    pend = float(datos['pendiente']['izquierda_mm']) if datos['pendiente'] else 0.
    z_tapa, _, _, texto = P.medidas_caja(perfil, a.z_cinta if a.z_cinta is not None else P.z_cinta_de(perfil), a.z_tapa)
    print(texto, file=sys.stderr)
    prop, info = proponer_movimiento(q, izq, pend, z_tapa=z_tapa, sello=a.sello or datetime.now().strftime('%d%H%M%S%f'))
    if a.escribir:
        P.escribir(a.escribir, [prop])
        _sumar_pendiente(datos, prop, info, izq)
        guardar_archivo(ruta, datos)
    print(json.dumps(prop, ensure_ascii=True) if not a.escribir else f'{prop["id"]:30s} z_min={prop["z_min"]}  AGREGADA a {a.escribir}')
    print(info['nota'], file=sys.stderr)
    total = pend + izq
    print(f'acumulado pendiente tras esto: {total:+.2f} mm a la izquierda (negativo = derecha; tope {MAX_TOTAL_MM:g})'
          + ('' if a.escribir else '  [ENSAYO: nada escrito ni guardado; use --escribir COLA]'), file=sys.stderr)


# --- guardar / ver / borrar --------------------------------------------------------------

def cmd_guardar(a):
    perfil = P._ruta_perfil(a.perfil)
    ruta = ruta_ajuste(perfil)
    datos = cargar(ruta)
    pend = datos['pendiente']
    if not pend:
        raise P.ErrorPropuesta('no hay ajuste pendiente que guardar')
    _comprobar_terminados(a.resultados or perfil.parent / M.RESULTADOS, pend['ids'])
    k = clave(pend['inclinacion'])
    previo = float((datos['definitivo'].get(k) or {}).get('desfase_y_mm', 0.))
    datos['definitivo'][k] = {'desfase_y_mm': round(previo + float(pend['desfase_y_mm']), 6),
                              'fecha': datetime.now().isoformat(timespec='seconds')}
    datos['pendiente'] = None
    guardar_archivo(ruta, datos)
    print(f'guardado para {k}°: desfase y de la herramienta {datos["definitivo"][k]["desfase_y_mm"]:+.3f} mm '
          f'(antes {previo:+.3f}); lo usará vision-proponer-retiro', file=sys.stderr)


def cmd_ver(a):
    perfil = P._ruta_perfil(a.perfil)
    ruta = ruta_ajuste(perfil)
    print(f'{ruta}:\n' + (yaml.safe_dump(cargar(ruta), sort_keys=False, allow_unicode=True) if ruta.exists() else '(no existe: sin ajustes)'))


def cmd_borrar(a):
    perfil = P._ruta_perfil(a.perfil)
    ruta = ruta_ajuste(perfil)
    datos = cargar(ruta)
    if a.inclinacion is None:
        if not datos['pendiente']:
            raise P.ErrorPropuesta('no hay ajuste pendiente')
        datos['pendiente'] = None
        print('ajuste pendiente borrado', file=sys.stderr)
    else:
        if datos['definitivo'].pop(clave(a.inclinacion), None) is None:
            raise P.ErrorPropuesta(f'no hay ajuste definitivo para {clave(a.inclinacion)}°')
        print(f'ajuste definitivo de {clave(a.inclinacion)}° borrado', file=sys.stderr)
    guardar_archivo(ruta, datos)


# --- Línea de órdenes -----------------------------------------------------------------

def _argumentos(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='orden', required=True)
    comun = argparse.ArgumentParser(add_help=False)
    comun.add_argument('--perfil', type=Path, help='perfil.yaml (por defecto salidas/vision/sesion_cw); el ajuste va junto a él')
    comun.add_argument('--resultados', type=Path, help='cola_resultados.jsonl (por defecto junto al perfil)')
    m = sub.add_parser('mover', parents=[comun], help='correr la pinza a izquierda o derecha (mirando desde el robot hacia la caja)')
    g = m.add_mutually_exclusive_group(required=True)
    g.add_argument('--izquierda', type=float, metavar='MM', help='mm a la izquierda (0 a 2)')
    g.add_argument('--derecha', type=float, metavar='MM', help='mm a la derecha (0 a 2)')
    m.add_argument('--escribir', type=Path, metavar='COLA', help='agrega la propuesta a este cola_movimientos.jsonl y anota el pendiente')
    m.add_argument('--z-tapa', type=float, help='Z de la tapa (mm); por defecto z-cinta + alto de la caja del perfil')
    m.add_argument('--z-cinta', type=float, help='Z de la cinta (mm); por defecto cinta_z_mm del perfil')
    m.add_argument('--sello')
    sub.add_parser('guardar', parents=[comun], help='pasa el pendiente a definitivo (tras comprobar «llegada» en la cola)')
    sub.add_parser('ver', parents=[comun], help='muestra pendiente y definitivos')
    b = sub.add_parser('borrar', parents=[comun], help='borra el pendiente o, con --inclinacion, el definitivo')
    b.add_argument('--inclinacion', type=float)
    return ap.parse_args(argv)


def main(argv=None):
    a = _argumentos(argv)
    try:
        if a.orden == 'mover' and not 0 < (a.izquierda if a.izquierda is not None else a.derecha) <= MAX_PASO_MM:
            raise P.ErrorPropuesta(f'--izquierda/--derecha: de 0 (excluido) a {MAX_PASO_MM:g} mm por propuesta')
        {'mover': cmd_mover, 'guardar': cmd_guardar, 'ver': cmd_ver, 'borrar': cmd_borrar}[a.orden](a)
    except (P.ErrorPropuesta, ValueError) as exc:
        print(f'RECHAZADO (no se escribió nada): {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
