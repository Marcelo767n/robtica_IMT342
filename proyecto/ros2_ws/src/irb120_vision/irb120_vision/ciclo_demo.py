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
import math
import time
import urllib.request
from datetime import datetime
from pathlib import Path

import numpy as np

from irb120_vision import mover_cola as M

URL_VISION = 'http://127.0.0.1:8091/estado'
PASO_AGARRE_MM = 10       # 16/12: bajada al agarre de a 10 mm (antes 5, pensada para mirar cada paso): menos paradas
ESTABLE_S = 2.
ESTABLE_AUTO_S = 3.      # sin operador: la caja (y la mano que la puso) debe estar quieta/fuera 3 s antes de mover
TOL_MM, TOL_DEG = 1.5, 3.     # 16/12: la caja lisa oscila ±1,5° de giro
HUECO_S = 1.                  # un parpadeo de la confirmación de hasta este tiempo no reinicia la espera
PUNTA_MM = 168.
SALTO_DIRECTO_DEG = 29.       # por orden y eje al quitar paradas (la cola admite 30 y el módulo v4, 40)
TOL_CERCA = (1.0, 1.5)        # (mm, °) junto a la caja: holgura real ~1–3 mm por lado
TOL_AIRE = (6., 6.)           # (mm, °) por el aire y sobre el recipiente
MARGEN_LENTO_MM = 60.         # últimos mm al entrar al recipiente y primeros al salir: velocidad lenta
TOL_REPOSO_DEG = 1.5
OK = ('llegada', 'leido', 'escrita')
# etapas del agarre: (nombre, sufijos de id que la forman)
ETAPAS = (('bajar', ('_aprox', '_bajar')), ('agarrar', ('_cerrar', '_subir')),
          ('al_recipiente', ('_al_recipiente', '_bajar_recipiente')), ('soltar', ('_soltar',)),
          ('salir', ('_subir_recipiente',)), ('volver', ('_a_reposo',)))   # 16/12: «salir» = fuera de la zona (aviso al PLC)


def pose_vision(url=URL_VISION, timeout=2., exigir_medida=True):
    """(x, y, yaw, texto) de la pose confirmada y con agarre alcanzable, o (None, motivo). `exigir_medida=False` (solo el ajuste de la
    herramienta, que se queda EN ALTO y no agarra) acepta una caja que no mide 50 x 50: sirve justamente para ver si la cámara se equivoca."""
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            d = json.loads(r.read().decode())
    except Exception as exc:
        return None, f'sin vista CW ({exc})'
    return interpretar_pose(d, exigir_medida)


def interpretar_pose(d, exigir_medida=True):
    """Lo mismo a partir del estado de la visión ya leído (HTTP /estado o el tópico /celda/vision/estado)."""
    if d.get('acomodando'):
        return None, 'la cámara se movió: ubicándola con los ArUco'
    if d.get('clase') not in ('negro', 'blanco') or d.get('decision') != d.get('clase'):
        return None, f'esperando caja ({d.get("clase")}/{d.get("motivo")})'
    rob, p, ag = d.get('robusta') or {}, d.get('pose') or {}, d.get('agarre') or {}
    if not rob.get('confirmada'):
        return None, 'midiendo la caja (consenso)'
    if exigir_medida and p.get('nombre') == 'medida_propia':       # 15/12: solo cajas del catálogo (50 x 50 x 90): otra medida = mal medida (sombra, pistón)
        return None, f'la medida no cuadra con la caja de 50 x 50: {" x ".join(f"{v:.0f}" for v in (p.get("dims") or [])[:2])} mm'
    if exigir_medida and ag.get('cabe') is False:
        return None, f'la caja no cabe en la pinza: {ag.get("veredicto")}'
    # 16/12: «alcanzable» de la vista prueba UN solo giro; el generador prueba todos (con IK, saltos y pisos) y, si no hay
    # agarre posible, lo rechaza sin mover nada. Por eso aquí ya no se exige.
    return (float(p['x']), float(p['y']), float(p['yaw'])), f'{d["clase"]} X {p["x"]:.1f} Y {p["y"]:.1f} yaw {p["yaw"]:.1f}'


def esperar_pose(leer=pose_vision, estable_s=ESTABLE_S, imprimir=print, dormir=time.sleep, parar=lambda: False, max_s=None):
    """Espera una pose confirmada que no cambie (TOL) durante `estable_s`. None si hay que parar o si pasan `max_s`."""
    previa, desde, ultimo, t_vista, t0 = None, None, '', None, time.monotonic()
    while not parar() and (max_s is None or time.monotonic() - t0 < max_s):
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


def _tip(q):
    from irb120_control.panel.verificacion import fk_matriz
    T = fk_matriz(list(q), 'brida')
    return np.r_[T[:3, 3] * 1000. + T[:3, 2] * PUNTA_MM], T[:3, :3]


def _desvio(a, b, medios):
    """(mm, °) máximos de la punta yendo directo de `a` a `b` (MoveAbsJ) respecto del camino original a → medios → b."""
    poli = [_tip(q) for q in [a, *medios, b]]
    mm = deg = 0.
    for k in range(1, 12):
        p, R = _tip([x + (y - x) * k / 12 for x, y in zip(a, b)])
        mejor = (1e9, 0.)
        for (p0, R0), (p1, R1) in zip(poli, poli[1:]):
            d = p1 - p0
            t = float(np.clip((p - p0) @ d / max(d @ d, 1e-9), 0., 1.))
            ang = min(math.degrees(math.acos(np.clip((np.trace(Rk.T @ R) - 1) / 2, -1, 1))) for Rk in (R0, R1))
            mejor = min(mejor, (float(np.linalg.norm(p - (p0 + t * d))), ang))
        mm, deg = max(mm, mejor[0]), max(deg, mejor[1])
    return mm, deg


def aligerar(q0, pasos, tol_mm, tol_deg, salto=SALTO_DIRECTO_DEG):
    """15/12: cada orden cuesta ~1,5 s fijos (RWS + parada). Salta las posturas intermedias que no hacen falta: solo si ir directo
    se aparta del camino original <= tol_mm y tol_deg y ningún eje cambia más de `salto`. La pinza y las pausas no se tocan."""
    salida, actual, i = [], list(q0), 0
    while i < len(pasos):
        if 'q' not in pasos[i]:
            salida.append(pasos[i])
            i += 1
            continue
        j = i
        while j + 1 < len(pasos) and 'q' in pasos[j + 1] and not pasos[j].get('pausa_s') \
                and bool(pasos[j].get('libre')) == bool(pasos[j + 1].get('libre')):
            b = pasos[j + 1]['q']
            if max(abs(x - y) for x, y in zip(b, actual)) > salto:
                break
            mm, deg = _desvio(actual, b, [p['q'] for p in pasos[i:j + 1]])
            if mm > tol_mm or deg > tol_deg:
                break
            j += 1
        salida.append(pasos[j])
        actual, i = pasos[j]['q'], j + 1
    return salida


def preparar_rapido(etapas, q0):
    """Marca los tramos por el aire («libre»: la cola usa --velocidad-viaje) y quita paradas que sobran. `etapas`: salida de agrupar."""
    actual = list(q0)
    for e in etapas:
        nombre = e['id'].rsplit('_', 1)[-1]
        z_fin = None
        for s in e['secuencia']:
            if 'q' not in s:
                continue
            s.pop('registrar', None)                        # era para mirar cada paso a mano: con la v6 obligaría a parar
            z = M.fk_punta(s['q'], PUNTA_MM)[0][2]
            if nombre == 'recipiente':                      # viaje y bajada: lento al entrar en el recipiente
                z_fin = M.fk_punta(e['secuencia'][-1]['q'], PUNTA_MM)[0][2]
                s['libre'] = bool(z > z_fin + MARGEN_LENTO_MM)
            elif nombre == 'salir':
                s['libre'] = bool(z > M.fk_punta(actual, PUNTA_MM)[0][2] + MARGEN_LENTO_MM)
            elif nombre in ('verificar', 'aprox', 'volver'):
                s['libre'] = True
        if nombre == 'bajar':        # llegando a la caja, la velocidad más lenta; 15/12 22:45: el 1.er tramo (por el aire, de 60 a
            qs_b = [s for s in e['secuencia'] if 'q' in s]   # 25 mm sobre la tapa) y la subida con la caja van a la normal
            for s in qs_b[1:] if len(qs_b) > 1 else qs_b:
                s['lento'] = True
        tol = TOL_CERCA if nombre in ('bajar', 'agarrar') else TOL_AIRE
        e['secuencia'] = aligerar(actual, e['secuencia'], *tol)
        qs = [s['q'] for s in e['secuencia'] if 'q' in s]
        actual = qs[-1] if qs else actual
    return etapas


def duracion_s(etapas, q0, velocidad, libre, orden_s=1.5, lento=None):
    """Tiempo estimado de las etapas (vMax 250 mm/s y 60°/s; ~1,5 s fijos por orden el 15/12; 16/12 con los nodos ROS 2, ~0,3 s)."""
    from irb120_control.panel.verificacion import fk_matriz
    t, a = 0., list(q0)
    for e in etapas:
        for s in e['secuencia']:
            t += float(s.get('pausa_s') or 0.)
            if 'q' in s:
                A, B, v = fk_matriz(list(a), 'brida'), fk_matriz(list(s['q']), 'brida'), (lento or velocidad) if s.get('lento') else libre if s.get('libre') else velocidad
                d = float(np.linalg.norm(A[:3, 3] - B[:3, 3])) * 1000.
                w = max(abs(x - y) for x, y in zip(a, s['q']))
                t += orden_s + max(d / (2.5 * v), w / (.6 * v))
                a = s['q']
    return t


TRANSPORTE = None      # 16/12: en los nodos ROS 2, función(carpeta, props) que las manda por la acción /celda/mover (None = archivo de la cola)
FOTO = None            # en los nodos ROS 2, función() → último cuadro crudo de /celda/vision/imagen (None = la vista web)
ESPERA_S = 0.3         # cada cuánto se mira si llegó un resultado


def _escribir(carpeta, props):
    if TRANSPORTE is not None:
        return TRANSPORTE(Path(carpeta), props)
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
        dormir(ESPERA_S)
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


FUERA_DE_CW = ('_al_recipiente', '_bajar_recipiente', '_soltar', '_subir_recipiente', '_a_reposo')


def _agarre_desde(base, q_alto, carpeta):
    """Propuestas del agarre como si el brazo ya estuviera en q_alto (en una carpeta temporal: no toca la cola)."""
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        r = Path(d) / M.RESULTADOS
        r.write_text(json.dumps({'id': 'previsto', 'resultado': 'leido', 'ejes': list(q_alto), 'pinza_leida': {'senal': 'DO7', 'valor': 0}}) + '\n')
        return generar(base + ['--paso-mm', str(PASO_AGARRE_MM), '--resultados', str(r)])[0]


def revisar_inicio(carpeta, *, dormir=time.sleep, parar=lambda: False):
    """Antes del ciclo automático: lee el brazo (no mueve) y exige que esté en el reposo. Otra persona pudo dejarlo en cualquier lado y
    el primer traslado va directo: desde abajo podría cruzar el motor. → '' si se puede empezar, o el motivo."""
    from irb120_vision.proponer_retiro import ultima_postura
    ok, fila = leer_brazo(carpeta, dormir=dormir, parar=parar)
    if not ok:
        return f'no se pudo leer el brazo ({fila and fila.get("motivo")})'
    return fuera_de_reposo(ultima_postura(Path(carpeta) / M.RESULTADOS)[2])


def fuera_de_reposo(q):
    """'' si el brazo está en el reposo (todo 0) o en la espera de antes (ruta_recipiente.Q_ESPERA_ANTERIOR), o el motivo."""
    from irb120_vision.ruta_recipiente import Q_ESPERA_ANTERIOR as Q_ESPERA
    if all(max(abs(v - r) for v, r in zip(q, ref)) > TOL_REPOSO_DEG for ref in ([0.] * 6, Q_ESPERA)):
        return ('el brazo NO está en el reposo (ejes ' + ', '.join(f'{v:.1f}' for v in q) + '): llévalo a cero con el FlexPendant, '
                'subiendo primero, y vuelve a lanzar')
    return ''


Z_ENTRE_DEDOS_MM = 325.      # 18/12: un Stop a media bajada deja la caja entre los dedos ABIERTOS: de ahí también se sale subiendo recto
Z_VUELTA_SOLA_MM = 440.     # por encima de la caja (tapa 385) y de la varilla: desde aquí se puede subir recto sin tocar nada


def volver_a_cero(carpeta, *, imprimir=print, dormir=time.sleep, parar=lambda: False, z_min=Z_VUELTA_SOLA_MM):
    """16/12 03:35: lleva a cero un brazo que quedó EN ALTO sobre la CW con la pinza abierta (un freno impidió bajar). Sube recto con la muñeca
    quieta y va a cero. → '' o el motivo por el que no se mueve."""
    from irb120_vision import ajuste_agarre as AJ
    from irb120_vision.proponer_retiro import ultima_postura
    carpeta = Path(carpeta)
    if not leer_brazo(carpeta, dormir=dormir, parar=parar)[0]:
        return 'no se pudo leer el brazo'
    q = ultima_postura(carpeta / M.RESULTADOS)[2]
    if not fuera_de_reposo(q):
        return ''
    x, y, z = M.fk_punta(q, PUNTA_MM)[0]
    if pinza_cerrada(carpeta):
        return 'la pinza está cerrada (¿caja agarrada?)'
    if z < z_min or x < 400. or not -60. < y < 260.:
        return f'el brazo no está en alto sobre la CW (punta X {x:.0f} Y {y:.0f} Z {z:.0f}): llévalo a cero con el FlexPendant'
    imprimir('[ciclo] el brazo sube recto y vuelve a cero')
    if z < Z_TRAS_AGARRE_MM:              # entre los dedos puede estar la caja: primero arriba, despacio y sin girar la pinza
        from irb120_vision import ruta_recipiente as RR
        try:
            sube = RR.vertical_ik(q, Z_VUELTA_SOLA_MM, PUNTA_MM, 15.)
        except Exception as exc:
            return f'no puede subir recto: {exc}'
        ident = f'sube{datetime.now().strftime("%H%M%S%f")[:8]}_recto'
        _escribir(carpeta, [{'id': ident, 'z_min': int(z) - 3, 'partida': list(q), 'nota': 'SUBIR recto, pinza abierta', 'secuencia': [{'q': v, 'lento': True} for v in sube]}])
        if not esperar(carpeta, [ident], dormir, parar)[0]:
            return 'no terminó de subir'
    return '' if AJ._a_la_espera(carpeta, dormir, parar) else 'no llegó a cero'


def foto_vista(url='http://127.0.0.1:8091/flujo', timeout=4.):
    """Un cuadro reciente de la vista CW (BGR), o None."""
    import cv2
    if FOTO is not None:
        return FOTO()
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            buf, n = b'', 0
            while True:
                buf += r.read(8192)
                i = buf.find(b'\xff\xd8')
                j = buf.find(b'\xff\xd9', i + 2)
                if i >= 0 and j > 0:
                    n += 1
                    if n >= 3:                    # los primeros pueden ser anteriores a la orden
                        return cv2.imdecode(np.frombuffer(buf[i:j + 2], np.uint8), 1)
                    buf = buf[j + 2:]
    except Exception:
        return None


def probar_apertura(carpeta, *, dormir=time.sleep, parar=lambda: False, foto=foto_vista):
    """En alto sobre la caja: cerrar → foto → abrir → foto. → '' si los dedos abren de verdad, o el motivo. Termina con la pinza abierta."""
    from irb120_vision import seguridad_pinza as S
    from irb120_vision.calib_robot import cargar_camara
    from irb120_vision.proponer_retiro import ultima_postura
    q, fotos = ultima_postura(carpeta / M.RESULTADOS)[2], []
    for v in (1, 0):
        ident = f'apertura{datetime.now().strftime("%H%M%S%f")[:9]}_{v}'
        _escribir(carpeta, [{'id': ident, 'pinza': {'senal': 'DO7', 'valor': v}, 'partida': q, 'nota': 'prueba de apertura en alto'}])
        ok, fila = esperar(carpeta, [ident], dormir, parar)
        if not ok:
            return f'la pinza no respondió ({fila and fila.get("motivo")})'
        dormir(1.2)
        fotos.append(foto())
    if any(f is None for f in fotos):
        return 'sin foto de la pinza (¿vista CW cerrada?): no se puede confirmar que abre'
    import cv2                                   # quedan guardadas: si falla, se ve por qué
    for n, f in zip(('cerrada', 'abierta'), fotos):
        cv2.imwrite(str(Path(carpeta) / f'apertura_{n}.png'), f)
    ok, texto = S.comparar_apertura(fotos[0], fotos[1], cargar_camara(carpeta / 'camara_robot.yaml'), q)
    return '' if ok else texto


def revisar_piston(carpeta, foto=foto_vista, minimo=0.6):
    """Motivo si la cámara no ve el pistón recogido, o ''."""
    import cv2
    from irb120_vision import seguridad_pinza as S
    fondo, ok, texto = cv2.imread(str(Path(carpeta) / 'fondo_cw.png')), False, ''
    votos = []
    for _ in range(3):                           # dos de tres fotos: una mano que pasa o un parpadeo no deciden
        img = foto()
        if img is None or fondo is None or img.shape != fondo.shape:
            return 'sin foto para ver si el pistón está recogido'
        b, t = S.piston_recogido(img, fondo, minimo)
        votos.append(b)
        texto = texto if b else t
    ok = sum(votos) >= 2
    return '' if ok else texto


def _zonas(props, q0, perfil):
    """Motivo si los dedos entran en una zona prohibida hasta tener la caja levantada, o ''."""
    from irb120_vision import seguridad_pinza as S
    from irb120_vision.perfil import cargar
    from irb120_vision.proponer_retiro import cargar_celda
    desfase = ((cargar(perfil)[0].get('agarre') or {}).get('desfase_dedos_mm')) or (0., 0.)
    return S.revisar_zonas(q0, [s['q'] for p in props for s in p['secuencia'] if 'q' in s], S.obstaculos_hoy(Path(perfil).parent, cargar_celda().get('obstaculos')), desfase)


def _varilla(props):
    """Motivo si la pinza entera (no solo los dedos) pasa a menos de HOLGURA_ESTIMADA_MM de la varilla metálica, o ''. Su altura está estimada."""
    from irb120_vision import varilla as V
    h, _ = V.holgura_recorrido(V.qs_de_propuestas(props), V.VARILLA_Z_ESTIMADA_MM)
    return '' if h >= V.HOLGURA_CICLO_MM else f'la pinza pasaría a {h:.0f} mm de la varilla (mínimo {V.HOLGURA_CICLO_MM:g})'


# mm bajo la tapa; gana la primera que no toca nada (~0,9 s de cálculo cada una). Se cambian en perfil.yaml → ciclo.
# SUJETAR = primera bajada, con la caja pegada al pistón: el dedo pasa por encima de la cabeza verde (Z 345). 16/12: 32 → 37
# AGARRE = segunda bajada, la que se la lleva. 16/12: 47 → 57
SUJETAR_MM, AGARRE_MM = (37., 32.), (57., 52., 47.)
# 18/12 (mesa, video): la punta llegaba al CENTRO de la caja: los dedos la tomaban por media cara y al alzarla giraba y se soltaba. Se meten
# METER_MM más, hacia delante de la pinza. Calculado en 6 posiciones: no acerca la pinza ni a la varilla ni al pistón
# 18/12 19:15: en 0, SIN PROBAR: los 5 agarres buenos seguidos (16 y 17/12) fueron con la punta en el centro; el primer intento a 15 quedó a medias
METER_MM = 0.
# 18/12 19:25 (usuario, mirando la imagen: «la de arriba es la que falla, mándala más arriba»). Medido en el video cuando los dedos cruzan la altura de
# la tapa: 20:12 (falló) el dedo de arriba pisa 3 mm de caja y al de abajo le sobran ~11; 23:22 (agarró) 0 y ~7. Con 5 pasan los dos en ambos casos
LATERAL_MM = 5.            # hacia -Y (arriba en la imagen, lejos del pistón), a lo ancho de la pinza; después del centrado
CERRAR_S = 2.              # cerrada la pinza, espera antes de levantar (la presión sigue subiendo después de tocar la caja)
SOLO_HONDO = False         # True (modo solo robot): nunca se la lleva tomada de arriba; si está junto al pistón la alza y la aleja, y si no se mueve pide separarla
APERTURA_CADA = 10        # cajas entre pruebas de apertura con fotos
_APERTURA = {'ok': False, 'cajas': 0}
Y_MAX_PISTON_MM = 100.   # 15/12: calculado con las zonas de celda_profinet.yaml (X 520–545, yaw 0): Y 99 pasa, Y 102 no


LEER = None             # en los nodos ROS 2, función() como pose_vision
ESTADO = None           # 18/12: en los nodos ROS 2, función() → el estado entero de la visión (o None)
MISMO_SITIO_MM = 40.


def sigue_en_la_cw(xy, dormir=time.sleep, lecturas=3):
    """True si la cámara ve la caja todavía en la CW: donde estaba o, con los nodos ROS 2, en cualquier parte (18/12 18:53: se soltó al alzarla,
    quedó 32 mm más allá y se dio por entregada)."""
    if M.ROBOT_ACTUAL.get('simulado'):
        return False
    votos = 0
    for _ in range(lecturas):
        pose, _t = (LEER or pose_vision)()
        d = ESTADO() if ESTADO is not None else None
        votos += (d is not None and d.get('clase') == 'negro') \
            or (pose is not None and math.hypot(pose[0] - xy[0], pose[1] - xy[1]) < MISMO_SITIO_MM)
        dormir(0.25)
    return votos * 2 > lecturas


CENTRADO_VUELTAS = 4
REINTENTOS = 5               # 17/12 (usuario: «que se reajuste siempre hasta que agarre la caja»): intentos de más por caja
REINTENTO_MAX_S = 50.        # con PLC: no se empieza otro intento más tarde que esto (un intento tarda ~45 s y el PLC espera 100)
# 18/12 (mesa, con video): contra el pistón solo se puede tomar a 37 mm (el dedo pasa 2 mm sobre la cabeza verde) y así la caja se cae en el
# viaje. Se levanta, se apoya lejos del pistón y se toma honda. Arrastrada se inclina; alzada 12 mm, despacio y recién cerrada la pinza, se
# soltaba; alzada 46 mm a velocidad normal unos 2,5 s después de cerrar, salió (10:56): se hace así
APARTAR = True
APARTAR_VECES = 2            # si la caja sigue junto al pistón se prueba otra vez antes de llevársela tomada de arriba
APARTAR_OTRA_MAX_S = 52.     # ... solo si van menos segundos que estos (otra vuelta son ~20 y el PLC espera 100)
APRETAR_S = 2.5              # cerrada la pinza, lo que se espera antes de alzar: la presión sube después de tocar la caja
# 18/12 19:15: 0 = la arrastra sobre la cinta, como en los 5 agarres buenos a velocidad LENTA (16/12 03:51–03:55 y 17/12 19:07–19:08). Alzándola 12 y
# 40 mm a velocidad normal no se movió ninguna vez de las que midió la cámara. Lo que cambió entre lo que salía y lo que no fue la velocidad
ALZAR_MM = 0.
MIRAR_APARTADA_S = 4.        # lo que se espera a ver dónde quedó la caja tras apartarla del pistón
REMEDIR_MAX_S = 25.          # (None = sin límite, en el modo solo robot) lo que se espera a que la cámara vuelva a confirmar la caja entre intentos
Z_TRAS_AGARRE_MM = 405.      # tras cerrar en el aire la punta queda a ~420: por encima de la caja (385), se puede subir recto
Y_APARTADA_MM = (128., 122.) # dónde se deja la caja para poder bajar al lado de la cabeza verde. A Y 130 la pinza ya bajó a 50 mm (01:27)
APARTAR_MAX_MM = 35.


def profundidades(perfil):
    """→ (sujetar, agarre): profundidades a probar, de la pedida en el perfil a las de respaldo (ya usadas en la mesa)."""
    from irb120_vision.perfil import cargar
    ag = cargar(perfil)[0].get('ciclo') or {}

    def lista(clave, base):
        v = float(ag.get(clave) or base[0])
        return (v, *(b for b in base if b < v))
    return lista('profundidad_sujetar_mm', SUJETAR_MM), lista('profundidad_agarre_mm', AGARRE_MM)


def plan_apartar(args, q_alto, caja_y, perfil, carpeta):
    """La caja está contra el pistón y con el dedo por encima de la cabeza verde el agarre es flojo. Plan: agarrarla arriba, alzarla ALZAR_MM,
    correrla hacia -Y, apoyarla, abrir y subir (18/12: arrastrándola sobre la cinta se inclinaba y volvía a caer en su sitio); después se agarra de verdad, más abajo. `args`: argumentos del generador con la posición ya centrada.
    → (secuencia, postura final, argumentos nuevos, dy) o (None, motivo). Todo se comprueba antes de mover."""
    from irb120_vision import ruta_recipiente as RR
    motivo = ''
    arriba, hondas = list(args), profundidades(perfil)[1]       # `args` ya trae la profundidad de la primera bajada
    x, y = float(args[1]), float(args[3])
    previsto = _agarre_desde(arriba, q_alto, carpeta)
    corte = next(i for i, p in enumerate(previsto) if p['id'].endswith('_cerrar'))
    baja = [s for p in previsto[:corte] for s in p['secuencia'] if 'q' in s]
    cerrar = {**previsto[corte]['secuencia'][0], 'pausa_s': APRETAR_S}
    abrir = {'pinza': {'senal': cerrar['pinza']['senal'], 'valor': 1 - cerrar['pinza']['valor']}, 'pausa_s': 1.}
    for y_meta, prof in [(y_m, p) for p in hondas for y_m in Y_APARTADA_MM]:
        dy = y_meta - caja_y
        if not -APARTAR_MAX_MM <= dy < 0:
            motivo = f'habría que correrla {-dy:.0f} mm'
            continue
        nuevos = ['--x', f'{x:.1f}', '--y', f'{y + dy:.1f}', *args[4:8], '--desde-ultima', '--profundidad-mm', f'{prof:g}']
        try:
            z_caja = M.fk_punta(baja[-1]['q'], PUNTA_MM)[0][2]
            alza = RR.vertical_ik(baja[-1]['q'], z_caja + ALZAR_MM, PUNTA_MM, 15.) if ALZAR_MM else []
            arrastre = RR.horizontal_ik(alza[-1] if alza else baja[-1]['q'], 0., dy)
            apoya = RR.vertical_ik(arrastre[-1], z_caja, PUNTA_MM, 15.) if ALZAR_MM else []
            sube = RR.vertical_ik((apoya or arrastre)[-1], M.fk_punta(q_alto, PUNTA_MM)[0][2], PUNTA_MM, 15.)
            cerca = [p for p in _agarre_desde(nuevos, sube[-1], carpeta) if not p['id'].endswith(FUERA_DE_CW)]
        except Exception as exc:
            motivo = str(exc)
            continue
        sec = [{'q': s['q'], **({'lento': True} if i else {})} for i, s in enumerate(baja)] + [cerrar] \
            + [{'q': q, 'lento': True} for q in (*alza, *arrastre, *apoya)] + [abrir] + [{'q': q} for q in sube]
        sec = aligerar(q_alto, sec, *TOL_CERCA)
        motivo = _zonas([{'secuencia': sec}], q_alto, perfil) or _zonas(cerca, sube[-1], perfil) or _varilla(cerca)
        if not motivo:
            return (sec, sube[-1], nuevos, dy), ''
    return None, motivo


def donde_quedo(x, y, *, dormir=time.sleep, parar=lambda: False, max_s=None, n=8, disp_mm=2.):      # 8 mensajes a 10 Hz: ~4 medidas
    """18/12: la caja con la pinza encima. El dedo tapa parte de la tapa y la confirmación completa casi nunca llega: vale la confirmada o, si no,
    la mediana de `n` medidas seguidas de la caja del catálogo que coincidan a `disp_mm`. Solo cerca de donde puede estar: `x` ± 10 mm y entre
    los dos valores de `y` ± 8 mm. → (x, y, yaw) o None."""
    t0, v, ultima = time.monotonic(), [], None
    cabe = lambda p: abs(p[0] - x) <= 10. and min(y) - 8. <= p[1] <= max(y) + 8.
    while not parar() and time.monotonic() - t0 < (MIRAR_APARTADA_S if max_s is None else max_s):
        p = (LEER or pose_vision)()[0]
        if p is not None and cabe(p):
            return p
        d = ESTADO() if ESTADO is not None else None
        q = (d or {}).get('pose') or {}
        if d is not None and d is not ultima and not d.get('acomodando') and d.get('clase') == 'negro' and q.get('x') is not None and q.get('nombre') != 'medida_propia':
            p = (float(q['x']), float(q['y']), float(q['yaw']))
            v = (v + [p])[-n:] if cabe(p) else []
            a = [[w[i] for w in v] for i in (0, 1)]
            giro = [(w[2] - v[0][2] + 45) % 90 - 45 for w in v] if v else [0.]
            if len(v) == n and all(max(b) - min(b) <= disp_mm for b in a) and max(giro) - min(giro) <= 4.:
                m = lambda b: sorted(b)[n // 2]
                return m(a[0]), m(a[1]), v[0][2] + m(giro)
        ultima = d                        # cada mensaje de la visión, una vez (con la caja quieta los valores se repiten)
        dormir(0.1)
    return None


def apartar(carpeta, perfil, base, caja_y, *, caja_x=None, imprimir=print, dormir=time.sleep, parar=lambda: False, van=lambda: 0., vez=1):
    """Ejecuta plan_apartar. → ('ok', detalle, argumentos nuevos) o ('fallo' | 'parado', detalle, base). Si no hay plan, sigue como antes."""
    from irb120_vision.proponer_retiro import ultima_postura
    q = ultima_postura(Path(carpeta) / M.RESULTADOS)[2]
    caja_x = float(base[1]) if caja_x is None else caja_x
    ox, oy = float(base[1]) - caja_x, float(base[3]) - caja_y      # lo que la orden va corrida de la caja: el centrado y METER_MM
    plan, motivo = plan_apartar(base, q, caja_y, perfil, carpeta)
    if plan is None:
        if SOLO_HONDO:
            v = volver_a_cero(carpeta, imprimir=imprimir, dormir=dormir, parar=parar, z_min=Z_TRAS_AGARRE_MM)
            return ('fallo' if v else 'acomodar'), f'no se puede alejar del pistón ({motivo}). Sepárala 2 cm o más' + (f' ({v})' if v else ''), base
        imprimir(f'[ciclo] la caja no se puede apartar del pistón ({motivo}): se agarra arriba')
        return 'ok', '', base
    sec, _, nuevos, dy = plan
    z = min(M.fk_punta(s['q'], PUNTA_MM)[0][2] for s in sec if 'q' in s)
    ident = f'apartar{datetime.now().strftime("%H%M%S%f")[:8]}_caja'
    imprimir(f'[ciclo] caja contra el pistón: se sujeta y se corre {-dy:.0f} mm, y se agarra {nuevos[-1]} mm bajo la tapa')
    _escribir(carpeta, [{'id': ident, 'z_min': int(z) - 3, 'partida': list(q), 'nota': 'APARTAR la caja del pistón', 'secuencia': sec}])
    ok, fila = esperar(carpeta, [ident], dormir, parar)
    if not ok:
        return ('parado' if parar() else 'fallo'), f'al apartar la caja ({fila and fila.get("motivo")})', base
    # 17/12 (mesa): 3 de 4 veces la caja NO se movió (Y 147,8 → 147,1) y la pinza bajaba igual 20 mm a la izquierda, donde «debía» estar,
    # y cerraba en el aire. Se mira dónde quedó de verdad; solo si la cámara no la confirma se supone que se movió.
    pose = None
    if not M.ROBOT_ACTUAL.get('simulado') and LEER is not None:
        dormir(0.8)
        pose = donde_quedo(x=caja_x, y=(caja_y + dy, caja_y), dormir=dormir, parar=parar)
        if pose is None:              # 18/12 10:16: se bajó a ciegas y un dedo cayó sobre la caja. Nunca más sin verla
            v = '' if parar() else volver_a_cero(carpeta, imprimir=imprimir, dormir=dormir, parar=parar, z_min=Z_TRAS_AGARRE_MM)
            return ('parado' if parar() else 'fallo' if v else 'reintentar'), 'tras apartar la caja la cámara no ve dónde quedó: no se baja a ciegas', base
    if pose is None:                  # robot ficticio: la caja de mentira queda donde debía
        return 'ok', '', nuevos
    x2, y2, yaw2 = pose
    imprimir(f'[ciclo] la caja quedó en X {x2:.1f} Y {y2:.1f} (se corrió {caja_y - y2:.0f} de {-dy:.0f} mm): se agarra ahí')
    sin = ['--x', f'{x2 + ox:.1f}', '--y', f'{y2 + oy:.1f}', '--yaw', f'{yaw2:.1f}', *base[6:8], '--desde-ultima']
    sujetar, hondas = profundidades(perfil)
    extra, motivo = _elegir_profundidad(sin, [['--profundidad-mm', f'{v:g}'] for v in (*hondas, *sujetar)], sujetar[0],
                                        ultima_postura(Path(carpeta) / M.RESULTADOS)[2], carpeta, perfil)
    if not motivo and float(extra[1]) <= sujetar[0]:                       # sigue donde solo se puede tomar de arriba
        if vez < APARTAR_VECES and van() < APARTAR_OTRA_MAX_S:
            return apartar(carpeta, perfil, sin + extra, float(y2), caja_x=float(x2), imprimir=imprimir, dormir=dormir, parar=parar, van=van, vez=vez + 1)
        if SOLO_HONDO:
            v = volver_a_cero(carpeta, imprimir=imprimir, dormir=dormir, parar=parar, z_min=Z_TRAS_AGARRE_MM)
            return ('fallo' if v else 'acomodar'), 'no se pudo alejar la caja del pistón verde. Sepárala 2 cm o más' + (f' ({v})' if v else ''), base
        imprimir('[ciclo] AVISO: sigue junto al pistón: se la lleva tomada de arriba (se puede caer)')
    if motivo:
        v = volver_a_cero(carpeta, imprimir=imprimir, dormir=dormir, parar=parar, z_min=Z_TRAS_AGARRE_MM)
        return ('fallo' if v else 'reintentar'), f'la caja quedó donde no se puede agarrar ({motivo})', base
    return 'ok', '', sin + extra


def centrar(carpeta, perfil, base, pose, antes, *, imprimir=print, dormir=time.sleep, parar=lambda: False):
    """En alto sobre la caja: la cámara mira las dos puntas (centrado.py) y, si la pinza está corrida, se recoloca en alto y se vuelve a mirar.
    → ('ok' | 'fallo' | 'parado', detalle, argumentos del generador con la posición corregida)."""
    if M.ROBOT_ACTUAL.get('simulado') or antes is None:
        return 'ok', '', base
    from irb120_vision import centrado as Z
    from irb120_vision.calib_robot import cargar_camara
    from irb120_vision.perfil import cargar
    from irb120_vision.proponer_retiro import ultima_postura
    carpeta = Path(carpeta)
    desfase = ((cargar(perfil)[0].get('agarre') or {}).get('desfase_dedos_mm')) or (0., 0.)
    caja = tuple(pose)
    x, y, yaw = caja
    for vuelta in range(CENTRADO_VUELTAS):
        dormir(0.4)                                         # que deje de vibrar
        q, ds, texto = ultima_postura(carpeta / M.RESULTADOS)[2], [], ''
        cam = cargar_camara(carpeta / 'camara_robot.yaml')  # 17/12: en cada vuelta; si la cámara se corrió, la visión ya la ubicó de nuevo
        for k in range(8):                                  # 17/12: hasta 8 fotos para juntar 3 buenas (antes 3 y a ciegas si fallaban)
            if len(ds) >= 3:
                break
            foto = foto_vista()
            d, t = Z.desvio(foto, antes, cam, q, desfase[1]) if foto is not None else (None, 'sin foto')
            ds, texto = (ds + [d], texto) if d is not None else (ds, t)
            dormir(0.12)
        if len(ds) < 2:
            imprimir(f'[centrado] la cámara no pudo medir la pinza ({texto}): se sigue con la calibración')
            return 'ok', '', base
        # `desvio` es cámara contra cinemática: NO cambia al mover el brazo (mesa, 03:39: tres veces +3,0 / -2,0 con dos correcciones de por
        # medio). Lo que falta para quedar centrada sobre la CAJA es eso más lo que ya se corrió la orden respecto de la caja
        dx, dy, giro = (float(v) for v in np.median(np.array(ds), axis=0))
        dx, dy, giro = dx + (x - caja[0]), dy + (y - caja[1]), giro + (yaw - caja[2])
        final = vuelta == CENTRADO_VUELTAS - 1
        bien = math.hypot(dx, dy) <= (Z.TOLERABLE_MM if final else Z.ACEPTABLE_MM) and abs(giro) <= Z.GIRO_ACEPTABLE_DEG * (2 if final else 1)
        imprimir(f'[centrado] pinza respecto de la caja: X {dx:+.1f} Y {dy:+.1f} mm, girada {giro:+.1f}°' + (': centrada y paralela ✔' if bien else ''))
        if bien:
            return 'ok', '', base
        if final:
            return 'fallo', f'NO se baja: la pinza sigue corrida X {dx:+.1f} Y {dy:+.1f} mm tras {vuelta} correcciones', base
        x, y, yaw = x - dx, y - dy, yaw - (giro if abs(giro) > Z.GIRO_ACEPTABLE_DEG else 0.)
        base = ['--x', f'{x:.1f}', '--y', f'{y:.1f}', '--yaw', f'{yaw:.1f}'] + base[6:]
        try:
            props, _ = generar(base + ['--aprox-mm', '60', '--solo-aprox'])
        except Exception as exc:
            return 'fallo', f'no se puede recolocar la pinza: {exc}', base
        motivo = _zonas(props, q, perfil)
        if motivo:
            return 'fallo', motivo, base
        for p in props:
            p['id'] = f'centrado{datetime.now().strftime("%H%M%S%f")[:8]}_{vuelta}_aprox'
        _escribir(carpeta, props)
        ok, fila = esperar(carpeta, [p['id'] for p in props], dormir, parar)
        if not ok:
            return ('parado' if parar() else 'fallo'), f'al recolocar la pinza ({fila and fila.get("motivo")})', base
    return 'ok', '', base


def meter(args, q, mm=None, lateral=None):
    """Los argumentos con la punta `mm` más adentro de la caja (hacia donde apunta la pinza en `q`) y corrida `lateral` mm a lo ancho, hacia -Y."""
    from irb120_vision.seguridad_pinza import _marco
    R = _marco(q)[1]
    z, a = R[:2, 2], R[:2, 1] * (-1. if R[1, 1] > 0 else 1.)
    d = (METER_MM if mm is None else mm) * z / max(float(np.linalg.norm(z)), 1e-6) \
        + (LATERAL_MM if lateral is None else lateral) * a / max(float(np.linalg.norm(a)), 1e-6)
    return ['--x', f'{float(args[1]) + d[0]:.1f}', '--y', f'{float(args[3]) + d[1]:.1f}', *args[4:]]


def _elegir_profundidad(base0, opciones, encima_mm, q_alto, carpeta, perfil):
    """La primera de `opciones` (argumentos de profundidad, de la más honda a la menos) con la que el agarre entero, desde q_alto, no toca ninguna
    zona prohibida. → (opción, '') o (la última, motivo)."""
    motivo = ''
    for extra in opciones:
        if 'pistón' in motivo and extra and float(extra[1]) > encima_mm:
            continue                      # contra la cabeza verde da igual cuánto más abajo: solo vale pasar por encima
        try:
            cerca = [p for p in _agarre_desde(base0 + extra, q_alto, carpeta) if not p['id'].endswith(FUERA_DE_CW)]
            motivo = _zonas(cerca, q_alto, perfil) or _varilla(cerca)
        except Exception as exc:
            motivo = f'no se pudo comprobar el agarre antes de mover: {exc}'
        if not motivo:
            return extra, ''
    return extra, motivo


BAILE = {'activo': False}     # 16/12: de camino al recipiente el brazo baila con la caja (baile.py). Lo activa nodo_ciclo --baile


def _baile(etapas, q0, transcurrido_s, carpeta, perfil, velocidades):
    """Las etapas con una o dos rutinas de baile en el viaje al recipiente, si caben en el espacio y en el tiempo del PLC.
    → (etapas, texto). Sin hueco devuelve las mismas etapas. `velocidades`: (normal, libre, lenta) en % ya con el selector."""
    from irb120_vision import baile as B
    from irb120_vision.perfil import cargar
    from irb120_vision.proponer_retiro import cargar_celda
    v, libre, lento = velocidades
    k = next((i for i, e in enumerate(etapas) if e['id'].endswith('recipiente')), None)
    baja = next((e for e in etapas if e['id'].endswith('_bajar')), None)
    z_viaje = (cargar_celda().get('recipiente') or {}).get('z_viaje_mm')
    if k is None or baja is None or z_viaje is None:
        return etapas, 'sin baile: el viaje no es el normal'
    q_agarre, motivo = [s['q'] for s in baja['secuencia'] if 'q' in s][-1], ''
    corte = next((i + 1 for i, e in enumerate(etapas) if e['id'].endswith('_salir')), len(etapas))
    for cuantas in (2, 1):
        sec, quien = B.insertar(etapas[k]['secuencia'], q_agarre, z_cinta=float(cargar(perfil)[0].get('cinta_z_mm') or 295.), z_viaje=float(z_viaje),
                                camara=B.posicion_camara(Path(carpeta) / 'camara_robot.yaml'), cuantas=cuantas)
        if sec is None:
            return etapas, f'sin baile: {quien}'
        nuevas = [*etapas[:k], {**etapas[k], 'secuencia': sec}, *etapas[k + 1:]]
        total = transcurrido_s + 1.15 * duracion_s(nuevas[:corte], q0, v, libre, 0.4, lento)
        if total <= B.T_LIMITE_S:
            return nuevas, f'de camino al recipiente el brazo baila: {quien} (caja soltada a los ~{total:.0f} s)'
        motivo = f'sin baile: la caja se soltaría a los ~{total:.0f} s y el PLC espera 100'
    return etapas, motivo


def _agarro(carpeta, perfil, dormir):
    """(True | False | None, texto): ¿la cámara ve una caja entre los dedos, recién levantada? None = no se puede saber (se sigue)."""
    from irb120_vision import agarre_visto as G
    from irb120_vision.calib_robot import cargar_camara
    from irb120_vision.perfil import cargar
    from irb120_vision.proponer_retiro import ultima_postura
    if M.ROBOT_ACTUAL.get('simulado'):
        return None, 'ensayo'
    desfase = ((cargar(perfil)[0].get('agarre') or {}).get('desfase_dedos_mm')) or (0., 0.)
    dormir(0.3)
    fotos = [foto_vista() for _ in range(G.FOTOS)]
    c = G.cierre_mm(fotos, cargar_camara(Path(carpeta) / 'camara_robot.yaml'), ultima_postura(Path(carpeta) / M.RESULTADOS)[2], desfase[1])
    v = G.vacia(c)
    return (None if v is None else not v), 'no se ven los dedos' if c is None else f'los dedos se cerraron {c:.1f} mm'


def _abrir_y_volver(carpeta, *, imprimir, dormir, parar):
    """La pinza cerró en el aire: abre, sube recto y vuelve a cero para que la cámara vea la caja. → '' o el motivo."""
    ident = f'abrir{datetime.now().strftime("%H%M%S%f")[:9]}_vacia'
    _escribir(Path(carpeta), [{'id': ident, 'pinza': {'senal': 'DO7', 'valor': 0}, 'nota': 'la pinza cerró sin caja: abrir'}])
    ok, fila = esperar(Path(carpeta), [ident], dormir, parar)
    if not ok:
        return f'la pinza no abrió ({fila and fila.get("motivo")})'
    return volver_a_cero(carpeta, imprimir=imprimir, dormir=dormir, parar=parar, z_min=Z_TRAS_AGARRE_MM)


def _esperar_movida(antes, *, imprimir, dormir, parar):
    """Espera a que la caja quede quieta en OTRO sitio (la movieron a mano). → pose o None si hay que parar."""
    while not parar():
        p = esperar_pose(LEER or pose_vision, estable_s=ESTABLE_AUTO_S, imprimir=imprimir, dormir=dormir, parar=parar)
        if p is None:
            return None
        if math.hypot(p[0] - antes[0], p[1] - antes[1]) > 4. or abs((p[2] - antes[2] + 45) % 90 - 45) > 5.:
            return p
        dormir(0.5)
    return None


def retirar(carpeta, perfil, pose, *, imprimir=print, dormir=time.sleep, parar=lambda: False, automatico=True, al_salir=None, apertura=None,
            reintentos=REINTENTOS, limite_s=None, seguir=lambda: ''):
    """Una caja, con todos los intentos que hagan falta (17/12). Cada intento vuelve a MEDIR la caja desde cero: si la pinza no quedó centrada, cerró
    en el aire o la caja sigue en la CW, el brazo vuelve al reposo, la cámara mide otra vez y se repite. Un error del robot, la pinza que no
    abre o una parada NO se reintentan. `limite_s`: no se empieza otro intento después (el PLC deja de esperar). `seguir()`: '' o por qué no
    reintentar (emergencia). → ('ok' | 'fallo' | 'pinza_cerrada' | 'parado', detalle)."""
    t0, n = time.monotonic(), 0
    while True:
        r, detalle = _intento(carpeta, perfil, pose, imprimir=imprimir, dormir=dormir, parar=parar, automatico=automatico, al_salir=al_salir,
                              apertura=apertura)
        if r == 'acomodar':                       # no cuenta como intento: el brazo está en el reposo y se espera a que muevan la caja
            imprimir(f'[ciclo] NO SE AGARRA: {detalle}')
            pose = _esperar_movida(pose, imprimir=imprimir, dormir=dormir, parar=parar)
            if pose is None:
                return 'parado', detalle
            continue
        if r != 'reintentar':
            return r, detalle
        if parar():
            return 'parado', detalle
        van = time.monotonic() - t0
        motivo = seguir() or ('' if n < reintentos else f'van {n + 1} intentos') \
            or ('' if limite_s is None or van < limite_s else f'van {van:.0f} s y el PLC no espera otro intento')
        if motivo:
            return 'fallo', detalle + (f'. No se reintenta: {motivo}' if reintentos else '')
        n += 1
        imprimir(f'[ciclo] {detalle}. Intento {n + 1}: se mide la caja otra vez')
        nueva = esperar_pose(LEER or pose_vision, estable_s=1., imprimir=imprimir, dormir=dormir, parar=parar, max_s=REMEDIR_MAX_S)
        if nueva is None:
            return ('parado', 'parado antes de reintentar') if parar() else ('fallo', f'{detalle}, y la cámara ya no confirma la caja en {REMEDIR_MAX_S:g} s')
        motivo = seguir()
        if motivo:
            return 'fallo', f'{detalle}. No se reintenta: {motivo}'
        pose = nueva


def _intento(carpeta, perfil, pose, *, imprimir=print, dormir=time.sleep, parar=lambda: False, automatico=True, al_salir=None, apertura=None):
    """Un intento: lee la postura, verificación en alto, agarre y recipiente (etapas agrupadas). Lo usan el ciclo con cámara y el
    puente con el PLC. → ('ok' | 'reintentar' | 'fallo' | 'pinza_cerrada' | 'parado', detalle). 'reintentar' solo con la pinza abierta, la caja
    en la CW y el brazo en el reposo."""
    carpeta, t0 = Path(carpeta), time.monotonic()
    ok, fila = leer_brazo(carpeta, dormir=dormir, parar=parar)      # también lee la pinza de verdad
    if not ok:
        return ('parado' if parar() else 'fallo'), f'no se pudo leer la postura: {fila and fila.get("motivo")}'
    if pinza_cerrada(carpeta):
        return 'pinza_cerrada', 'la pinza está CERRADA (¿caja agarrada?): terminar a mano y abrir la pinza'
    if automatico:
        from irb120_vision.proponer_retiro import ultima_postura as _ultima
        motivo = fuera_de_reposo(_ultima(carpeta / M.RESULTADOS)[2])
        if motivo:
            return 'fallo', motivo
    x, y, yaw = pose
    x0, y0 = x, y
    from irb120_vision import correccion as K
    x, y, (cx, cy) = K.aplicar(carpeta, x, y)       # 15/12 22:30: corrección fina guardada desde el panel
    if cx or cy:
        imprimir(f'[ciclo] corrección del agarre: {K.texto(cx, cy)} (mirando de frente al brazo) → X {x:.1f} Y {y:.1f}')
    base0 = ['--x', f'{x:.1f}', '--y', f'{y:.1f}', '--yaw', f'{yaw:.1f}', '--perfil', str(perfil), '--desde-ultima']
    from irb120_vision.proponer_retiro import ultima_postura
    ruta_res = carpeta / M.RESULTADOS
    q_ini = ultima_postura(ruta_res)[2]
    # 15/12 22:55: pistón medido (cabeza Z 305–345). Si a la profundidad del perfil el dedo de ese lado baja junto a la cabeza,
    # se agarra más arriba (SUJETAR_MM): el dedo pasa por encima. Todo ANTES de mover nada.
    prof = K.leer_profundidad(carpeta)          # 16/12 01:10: la del panel (si se guardó), si no la del perfil
    primera = [] if prof is None else ['--profundidad-mm', f'{prof:g}']
    if prof is not None:
        imprimir(f'[ciclo] profundidad del agarre: {prof:g} mm bajo la tapa (guardada desde el panel)')
    # 16/12: de la más profunda (mejor agarre) a la que pasa por encima de la cabeza verde; gana la primera que no toca nada
    try:                                  # la llegada en alto es la misma con cualquier profundidad
        verif, _ = generar(base0 + primera + ['--aprox-mm', '60', '--solo-aprox'])
    except Exception as exc:
        return 'fallo', f'la verificación no se puede proponer: {exc}'
    sujetar, hondas = profundidades(perfil)
    opciones = [primera, *(['--profundidad-mm', f'{min(v, prof or 99):g}'] for v in (*hondas, *sujetar))]
    q_alto = [s['q'] for p in verif for s in p['secuencia'] if 'q' in s][-1]
    extra, motivo = _elegir_profundidad(meter(base0, q_alto), opciones, sujetar[0], q_alto, carpeta, perfil)        # ANTES de mover nada
    if SOLO_HONDO and motivo:
        return 'acomodar', f'la caja (X {x:.0f} Y {y:.0f}) está muy cerca del pistón verde o de la varilla: no se puede tomar de abajo. Sepárala 2 cm o más' + (f' ({motivo})' if motivo else '')
    motivo, base = _zonas(verif, q_ini, perfil) or motivo, base0 + extra
    # 18/12: «!=» y no «is not»: en la celda ROS 2 `extra` vuelve COPIADA de otro proceso (celda_ros/calculo.py); con la caja lejos del pistón
    # ([] = la profundidad del perfil) entraba aquí y `extra[1]` cortaba el retiro con IndexError (mesa 17/12 19:14)
    if extra != primera and not motivo:
        imprimir(f'[ciclo] caja junto al pistón o la varilla (X {x:.1f} Y {y:.1f}): se agarra a {extra[1]} mm bajo la tapa')
    antes = None if M.ROBOT_ACTUAL.get('simulado') else foto_vista()       # la mesa sin el brazo, con la caja: referencia del autocentrado
    verif[0]['nota'] = 'ETAPA «verificar»: ' + verif[0].get('nota', '') + ' — mira que quede CENTRADA sobre la caja'
    if motivo and 'pistón' in motivo:
        # 15/12 22:15: con la pinza a 75° los dedos quedan a los costados de la caja (±Y): el frente del pistón está en Y 143 y el dedo
        # de ese lado no cabe si la caja pasa de Y ≈ 100. La entrada de costado agarra, pero el brazo no sube la caja a la altura de viaje.
        motivo += (f'. La caja está en Y {y:.1f}: ni agarrando a {sujetar[-1]:g} mm bajo la tapa libra el pistón. '
                   'Empújala hacia el lado contrario al pistón verde')
    if not motivo and not M.ROBOT_ACTUAL.get('simulado'):
        motivo = revisar_piston(carpeta)
    if motivo:
        return 'reintentar', motivo                  # el brazo no se movió
    # 15/12 22:55 (usuario: «no aceleres tanto en la aproximación») y 16/12 («mucho tarda»): por el aire a la velocidad de viaje; el último
    # tramo, el que llega encima de la caja, a la normal
    if automatico:
        movs = [s for p in verif for s in p['secuencia'] if 'q' in s]
        for s in movs[:-1]:
            s['libre'] = True
    _escribir(carpeta, verif)
    imprimir(f'[ciclo] caja en X {x:.1f} Y {y:.1f} yaw {yaw:.1f}: '
             + ('EL ROBOT SE MUEVE AHORA (manos fuera)' if automatico else 'verificación en alto: responde «si» en la cola'))
    ok, fila = esperar(carpeta, [p['id'] for p in verif], dormir, parar)
    if not ok:
        return ('parado' if parar() else 'fallo'), f'verificación sin completar ({fila and fila.get("resultado")})'
    if apertura is None:                  # solo el robot FICTICIO se salta la comprobación (no hay pinza que mirar)
        apertura = False if M.ROBOT_ACTUAL.get('simulado') else probar_apertura
    if apertura is not False and _APERTURA['ok'] and _APERTURA['cajas'] < APERTURA_CADA:
        motivo = ''                    # 15/12 22:45: la prueba con fotos solo en la 1.ª caja (y cada APERTURA_CADA); DO7 se lee siempre
        _APERTURA['cajas'] += 1
        imprimir('[ciclo] apertura de la pinza ya comprobada en esta sesión')
    else:
        motivo = apertura(carpeta, dormir=dormir, parar=parar) if apertura is not False else ''
        if apertura is not False:
            _APERTURA.update(ok=not motivo, cajas=1)
            if not motivo:
                imprimir('[ciclo] la pinza abre ✔ (visto con la cámara)')
    abre = not motivo
    if not motivo and apertura is not False:
        # otra vez, justo antes de bajar. Con la pinza encima se tapa parte de la cabeza verde (queda >= 30 %); extendido da 0 %
        motivo = revisar_piston(carpeta, minimo=0.15)
    if motivo:
        v = volver_a_cero(carpeta, imprimir=imprimir, dormir=dormir, parar=parar)
        return ('reintentar' if abre and not v else 'fallo'), f'NO se baja: {motivo}. ' + ('El brazo volvió a cero' if not v else f'El brazo queda en alto: {v}')
    if apertura is False:
        imprimir('[ciclo] apertura sin comprobar (ensayo)')
    r, detalle, base = centrar(carpeta, perfil, base, (x, y, yaw), antes, imprimir=imprimir, dormir=dormir, parar=parar)
    if r != 'ok':
        v = '' if r == 'parado' else volver_a_cero(carpeta, imprimir=imprimir, dormir=dormir, parar=parar)
        return ('reintentar' if r == 'fallo' and not v else r), detalle + (f' (el brazo queda en alto: {v})' if v else '')
    n = len(extra)
    sin = meter(base[:len(base) - n] if n else base, ultima_postura(ruta_res)[2])        # ya centrada (unos mm corrida): la profundidad elegida antes puede no caber en el sitio final
    extra, motivo = _elegir_profundidad(sin, opciones[opciones.index(extra):], sujetar[0], ultima_postura(ruta_res)[2], carpeta, perfil)
    if motivo:
        v = volver_a_cero(carpeta, imprimir=imprimir, dormir=dormir, parar=parar)
        return ('reintentar' if abre and not v else 'fallo'), f'NO se baja: {motivo}. ' + ('El brazo volvió a cero' if not v else f'El brazo queda en alto: {v}')
    base = sin + extra
    if APARTAR and extra[1:] and float(extra[1]) <= sujetar[0]:
        r, detalle, base = apartar(carpeta, perfil, base, float(y), caja_x=float(x), imprimir=imprimir, dormir=dormir, parar=parar, van=lambda: time.monotonic() - t0)
        if r != 'ok':
            return r, detalle
    try:
        agarre, _ = generar(base + ['--paso-mm', str(PASO_AGARRE_MM)])
        motivo = _zonas([p for p in agarre if not p['id'].endswith(FUERA_DE_CW)], ultima_postura(ruta_res)[2], perfil)   # con la posición final
    except Exception as exc:
        return 'fallo', f'el agarre no se puede proponer: {exc}'
    if motivo:
        return 'fallo', f'NO se baja: {motivo}'
    etapas = agrupar(agarre)
    for e in etapas:
        if e['id'].endswith('_agarrar') and 'pinza' in e['secuencia'][0]:
            e['secuencia'][0]['pausa_s'] = max(CERRAR_S, float(e['secuencia'][0].get('pausa_s') or 0.))
    if automatico:
        q_ahora = ultima_postura(ruta_res)[2]
        etapas = preparar_rapido(etapas, q_ahora)
        if BAILE['activo']:
            try:
                etapas, texto = _baile(etapas, q_ahora, time.monotonic() - t0, str(carpeta), str(perfil), M.ROBOT_ACTUAL.get('velocidades') or (30., 70., 10.))
            except Exception as exc:              # un adorno no detiene la celda
                texto = f'sin baile: {exc}'
            imprimir('[ciclo] ' + texto)
    imprimir('[ciclo] agarre y recipiente en ' + str(len(etapas)) + ' etapas: '
             + ' → '.join(p['id'].rsplit('_', 1)[-1] for p in etapas)
             + ('' if automatico else '. Si no quedó centrada, «no» a «bajar».'))
    ids = [p['id'] for p in etapas]
    corte = next((k + 1 for k, i in enumerate(ids) if i.endswith('_salir')), len(ids))
    alto = next((k + 1 for k, i in enumerate(ids) if i.endswith('_agarrar')), 0) if automatico else 0
    _escribir(carpeta, etapas[:alto] or etapas)
    ok, fila = esperar(carpeta, ids[:alto or corte], dormir, parar)
    if ok and alto:                                         # 17/12: con la caja recién levantada la cámara ve si está entre los dedos
        tiene, texto = _agarro(carpeta, perfil, dormir)
        if tiene is False:
            v = _abrir_y_volver(carpeta, imprimir=imprimir, dormir=dormir, parar=parar)
            return ('fallo' if v else 'reintentar'), f'la pinza cerró sin la caja ({texto})' + (f' (el brazo queda en alto: {v})' if v else '')
        if tiene:
            imprimir(f'[ciclo] caja agarrada ✔ ({texto})')
        _escribir(carpeta, etapas[alto:])
        ok, fila = esperar(carpeta, ids[alto:corte], dormir, parar)
    quedo = ok and sigue_en_la_cw((x0, y0), dormir)          # el brazo está sobre el recipiente: la CW se ve entera
    if ok and not quedo and al_salir is not None and corte < len(ids):
        al_salir()                       # 16/12: caja soltada y brazo fuera de la zona: el PLC puede seguir
    if ok:
        ok, fila = esperar(carpeta, ids[corte:], dormir, parar)
    if ok and quedo:
        return 'reintentar', 'la caja sigue en la CW: la pinza no la agarró'
    if ok:
        return 'ok', 'en el recipiente'
    return ('parado' if parar() else 'fallo'), f'interrumpida en {fila and fila.get("id")} ({fila and fila.get("resultado")})'


def ciclo(carpeta, perfil, *, leer=pose_vision, imprimir=print, parar=lambda: False, una_vez=False, dormir=time.sleep,
          automatico=False):
    """Caja tras caja, la cámara decide cuándo hay caja. Con `automatico` cualquier fallo DETIENE el ciclo."""
    carpeta = Path(carpeta)
    n = 0
    if automatico:
        motivo = revisar_inicio(carpeta, dormir=dormir, parar=parar)
        if motivo:
            imprimir(f'[ciclo] NO EMPIEZA: {motivo}')
            return 'parado' if parar() else 'fallo'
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
        t0 = time.monotonic()
        r, detalle = retirar(carpeta, perfil, pose, imprimir=imprimir, dormir=dormir, parar=parar, automatico=automatico)
        imprimir(f'[ciclo] caja {n} ' + (f'EN EL RECIPIENTE ✔ ({time.monotonic() - t0:.0f} s)' if r == 'ok' else f'{detalle}' + (' — DETENIDO' if automatico else '')))
        if r in ('pinza_cerrada', 'parado'):
            return r
        if una_vez or (automatico and r != 'ok'):
            return 'ok' if r == 'ok' else 'fallo'
    return 'parado'
