"""Ciclo automático de la celda para la presentación (15/12): caja en la CW → recipiente, con un «si» por ETAPA.

Corre como hilo dentro de la cola (`mover_cola --ciclo`): la cola sigue siendo la única que mueve el robot y pregunta «si».
Por cada caja:
  0. lee la postura del brazo (no mueve)
  1. espera la pose CONFIRMADA de la vista CW (negro/blanco, consenso, agarre alcanzable) y quieta 2 s
  2. VERIFICACIÓN en alto (60 mm sobre la tapa)                                       → 1 «si»
  3. cuando llega: agarre + recipiente, agrupado en 5 etapas:
       bajar (aprox + bajadas) · agarrar (cerrar + subir) · al recipiente (ir alto + bajar en vertical) · soltar · volver
     Si la verificación no quedó centrada, responder «no» a «bajar»: la cola descarta lo demás.
  4. vuelve a 0 con la caja siguiente.
Ante cualquier «no», rechazo o error: si la pinza quedó CERRADA (caja agarrada) el ciclo se detiene (terminar a mano); si no,
empieza de nuevo por 0. Todas las comprobaciones de proponer_retiro y de la cola siguen igual.
"""
import contextlib
import io
import json
import time
import urllib.request
from datetime import datetime
from pathlib import Path

from irb120_vision import mover_cola as M

URL_VISION = 'http://127.0.0.1:8091/estado'
PASO_AGARRE_MM = 10       # 16/12: bajada al agarre de a 10 mm (antes 5, pensada para mirar cada paso): menos paradas
ESTABLE_S = 2.
ESTABLE_AUTO_S = 3.      # sin operador: la caja (y la mano que la puso) debe estar quieta/fuera 3 s antes de mover
TOL_MM, TOL_DEG = 1.5, 3.     # 16/12: la caja lisa oscila ±1,5° de giro
HUECO_S = 1.                  # un parpadeo de la confirmación de hasta este tiempo no reinicia la espera
OK = ('llegada', 'leido')
# etapas del agarre: (nombre, sufijos de id que la forman)
ETAPAS = (('bajar', ('_aprox', '_bajar')), ('agarrar', ('_cerrar', '_subir')),
          ('al_recipiente', ('_al_recipiente', '_bajar_recipiente')), ('soltar', ('_soltar',)),
          ('salir', ('_subir_recipiente',)), ('volver', ('_a_reposo',)))   # 16/12: «salir» = fuera de la zona (aviso al PLC)


def pose_vision(url=URL_VISION, timeout=2.):
    """(x, y, yaw, texto) de la pose confirmada y con agarre alcanzable, o (None, motivo)."""
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            d = json.loads(r.read().decode())
    except Exception as exc:
        return None, f'sin vista CW ({exc})'
    if d.get('clase') not in ('negro', 'blanco') or d.get('decision') != d.get('clase'):
        return None, f'esperando caja ({d.get("clase")}/{d.get("motivo")})'
    rob, p, ag = d.get('robusta') or {}, d.get('pose') or {}, d.get('agarre') or {}
    if not rob.get('confirmada'):
        return None, 'midiendo la caja (consenso)'
    if ag.get('cabe') is False:
        return None, f'la caja no cabe en la pinza: {ag.get("veredicto")}'
    # 16/12: «alcanzable» de la vista prueba UN solo giro; el generador prueba todos (con IK, saltos y pisos) y, si no hay
    # agarre posible, lo rechaza sin mover nada. Por eso aquí ya no se exige.
    return (float(p['x']), float(p['y']), float(p['yaw'])), f'{d["clase"]} X {p["x"]:.1f} Y {p["y"]:.1f} yaw {p["yaw"]:.1f}'


def esperar_pose(leer=pose_vision, estable_s=ESTABLE_S, imprimir=print, dormir=time.sleep, parar=lambda: False):
    """Espera una pose confirmada que no cambie (TOL) durante `estable_s`."""
    previa, desde, ultimo, t_vista = None, None, '', None
    while not parar():
        pose, texto = leer()
        if texto != ultimo:
            imprimir(f'[ciclo] {texto}')
            ultimo = texto
        if pose is None:
            if previa is not None and t_vista is not None and time.monotonic() - t_vista <= HUECO_S:
                dormir(0.3)              # parpadeo corto de la confirmación: se sigue contando
                continue
            previa = None
            dormir(0.3)
            continue
        t_vista = time.monotonic()
        if previa is not None and abs(pose[0] - previa[0]) <= TOL_MM and abs(pose[1] - previa[1]) <= TOL_MM \
                and abs((pose[2] - previa[2] + 45) % 90 - 45) <= TOL_DEG:
            if time.monotonic() - desde >= estable_s:
                return pose
        else:
            previa, desde = pose, time.monotonic()
        dormir(0.3)
    return None


def generar(argv):
    """Propuestas de proponer_retiro (mismo CLI y validaciones) sin escribirlas → (lista, avisos)."""
    from irb120_vision import proponer_retiro as P
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        r = P.main(list(argv))
    props = [json.loads(l) for l in out.getvalue().splitlines() if l.startswith('{')]
    if r != 0 or not props:
        raise RuntimeError(err.getvalue().strip().splitlines()[-1] if err.getvalue().strip() else 'sin propuestas')
    return props, err.getvalue()


def agrupar(props, etapas=ETAPAS):
    """Une propuestas consecutivas de una misma etapa en UNA secuencia (un «si»). Lo que no encaja queda como está."""
    def etapa_de(ident):
        for nombre, sufijos in etapas:
            if any(ident.endswith(s) or (s.endswith('_bajar') and s in ident and ident[ident.rfind(s) + len(s):].isdigit())
                   for s in sufijos):
                return nombre
        return None
    salida = []
    for p in props:
        e = etapa_de(p['id'])
        if salida and e is not None and salida[-1].get('_etapa') == e:
            g = salida[-1]
            g['secuencia'] = g['secuencia'] + p['secuencia']
            pisos = [z for z in (g['z_min'], p['z_min']) if z]          # 0 = paso solo de pinza: no baja el piso
            g['z_min'] = min(pisos) if pisos else 0
            g['_n'] += 1
        else:
            g = dict(p)
            g['_etapa'], g['_n'] = e, 1
            if e is not None:
                g['id'] = '_'.join(p['id'].split('_')[:2]) + f'_{e}'      # prefijo_sello_etapa
                g['nota'] = f'ETAPA «{e}»: ' + p.get('nota', '')
            salida.append(g)
    for g in salida:
        if g['_n'] > 1:
            g['nota'] += f' (+{g["_n"] - 1} pasos más en el mismo «si»)'
        g.pop('_etapa'), g.pop('_n')
    return salida


def _escribir(carpeta, props):
    with open(carpeta / M.COLA, 'a', encoding='utf-8') as f:
        for p in props:
            f.write(json.dumps(p, ensure_ascii=False) + '\n')


def esperar(carpeta, ids, dormir=time.sleep, parar=lambda: False):
    """Espera el resultado de cada id en orden. → (True, None) si todos OK; (False, fila) al primer fallo."""
    ruta = carpeta / M.RESULTADOS
    pendientes = list(ids)
    while pendientes and not parar():
        filas = {}
        if ruta.exists():
            for linea in ruta.read_text(encoding='utf-8').splitlines():
                try:
                    f = json.loads(linea)
                except ValueError:
                    continue
                filas[f.get('id')] = f
        while pendientes and pendientes[0] in filas:
            f = filas[pendientes.pop(0)]
            if f.get('resultado') not in OK:
                return False, f
        dormir(0.3)
    return not pendientes, None


def pinza_cerrada(carpeta):
    from irb120_vision.proponer_retiro import cargar_celda, ultima_pinza
    c = cargar_celda()
    pz = c.get('pinza') or {}
    v = ultima_pinza(carpeta / M.RESULTADOS, pz.get('senal', 'DO7')) if (carpeta / M.RESULTADOS).exists() else None
    return v is not None and int(v) == int(pz.get('valor_cerrar', 1))


def leer_brazo(carpeta, *, dormir=time.sleep, parar=lambda: False):
    """Pide a la cola que lea la postura (no mueve). → (True, None) o (False, fila)."""
    ident = f'ciclo{datetime.now().strftime("%H%M%S%f")[:8]}_leer'
    _escribir(Path(carpeta), [{'id': ident, 'leer': ident}])
    return esperar(Path(carpeta), [ident], dormir, parar)


def retirar(carpeta, perfil, pose, *, imprimir=print, dormir=time.sleep, parar=lambda: False, automatico=True, al_salir=None):
    """Una caja: lee la postura, verificación en alto, agarre y recipiente (etapas agrupadas). Lo usan el ciclo con cámara y el
    puente con el PLC. → ('ok' | 'fallo' | 'pinza_cerrada' | 'parado', detalle)."""
    carpeta = Path(carpeta)
    if pinza_cerrada(carpeta):
        return 'pinza_cerrada', 'la pinza quedó CERRADA (caja agarrada): terminar a mano (RViz) y abrir la pinza'
    ok, fila = leer_brazo(carpeta, dormir=dormir, parar=parar)
    if not ok:
        return ('parado' if parar() else 'fallo'), f'no se pudo leer la postura: {fila and fila.get("motivo")}'
    x, y, yaw = pose
    base = ['--x', f'{x:.1f}', '--y', f'{y:.1f}', '--yaw', f'{yaw:.1f}', '--perfil', str(perfil), '--desde-ultima']
    try:
        verif, _ = generar(base + ['--aprox-mm', '60', '--solo-aprox'])
    except Exception as exc:
        return 'fallo', f'la verificación no se puede proponer: {exc}'
    verif[0]['nota'] = 'ETAPA «verificar»: ' + verif[0].get('nota', '') + ' — mira que quede CENTRADA sobre la caja'
    _escribir(carpeta, verif)
    imprimir(f'[ciclo] caja en X {x:.1f} Y {y:.1f} yaw {yaw:.1f}: '
             + ('EL ROBOT SE MUEVE AHORA (manos fuera)' if automatico else 'verificación en alto: responde «si» en la cola'))
    ok, fila = esperar(carpeta, [p['id'] for p in verif], dormir, parar)
    if not ok:
        return ('parado' if parar() else 'fallo'), f'verificación sin completar ({fila and fila.get("resultado")})'
    try:
        agarre, _ = generar(base + ['--paso-mm', str(PASO_AGARRE_MM)])
    except Exception as exc:
        return 'fallo', f'el agarre no se puede proponer: {exc}'
    etapas = agrupar(agarre)
    _escribir(carpeta, etapas)
    imprimir('[ciclo] agarre y recipiente en ' + str(len(etapas)) + ' etapas: '
             + ' → '.join(p['id'].rsplit('_', 1)[-1] for p in etapas)
             + ('' if automatico else '. Si no quedó centrada, «no» a «bajar».'))
    ids = [p['id'] for p in etapas]
    corte = next((k + 1 for k, i in enumerate(ids) if i.endswith('_salir')), len(ids))
    ok, fila = esperar(carpeta, ids[:corte], dormir, parar)
    if ok and al_salir is not None and corte < len(ids):
        al_salir()                       # 16/12: caja soltada y brazo fuera de la zona: el PLC puede seguir
    if ok:
        ok, fila = esperar(carpeta, ids[corte:], dormir, parar)
    if ok:
        return 'ok', 'en el recipiente'
    return ('parado' if parar() else 'fallo'), f'interrumpida en {fila and fila.get("id")} ({fila and fila.get("resultado")})'


def ciclo(carpeta, perfil, *, leer=pose_vision, imprimir=print, parar=lambda: False, una_vez=False, dormir=time.sleep,
          automatico=False):
    """Caja tras caja, la cámara decide cuándo hay caja. Con `automatico` cualquier fallo DETIENE el ciclo."""
    carpeta = Path(carpeta)
    n = 0
    while not parar():
        n += 1
        if pinza_cerrada(carpeta):
            imprimir('[ciclo] DETENIDO: la pinza quedó CERRADA (caja agarrada). Termínalo a mano (RViz) y abre la pinza; '
                     'luego reinicia.')
            return 'pinza_cerrada'
        imprimir(f'[ciclo] caja {n}: pon la caja en la CW y espera la medida...')
        pose = esperar_pose(leer, estable_s=ESTABLE_AUTO_S if automatico else ESTABLE_S, imprimir=imprimir, dormir=dormir,
                            parar=parar)
        if pose is None:
            return 'parado'
        r, detalle = retirar(carpeta, perfil, pose, imprimir=imprimir, dormir=dormir, parar=parar, automatico=automatico)
        imprimir(f'[ciclo] caja {n} ' + ('EN EL RECIPIENTE ✔' if r == 'ok' else f'{detalle}' + (' — DETENIDO' if automatico else '')))
        if r in ('pinza_cerrada', 'parado'):
            return r
        if una_vez or (automatico and r != 'ok'):
            return 'ok' if r == 'ok' else 'fallo'
    return 'parado'
