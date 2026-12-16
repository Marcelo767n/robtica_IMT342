"""Fase de calibración de la herramienta, una vez por sesión (15/12 23:00, usuario: «calibraremos con los ArUco y haremos aproximaciones
para la herramienta; te diré dónde cayó y te moverás a la izquierda o derecha, como un sumador, para que entre en la caja»).

Con UNA caja negra quieta en la CW, el brazo se pone ENCIMA de ella (en alto, 60 mm sobre la tapa). El operador la mira DE FRENTE al
brazo y corrige con las flechas del panel (correccion.py: cada flecha suma 1 mm y se guarda); el brazo se vuelve a poner encima con la
corrección nueva. «Más cerca» baja a 25 mm sobre la tapa (como el 1.er tramo de la bajada del ciclo) para ver mejor; «Más alto» vuelve a
60. «Terminar ajuste» lleva el brazo a la espera y la corrección queda para toda la sesión (y las siguientes, hasta que se cambie).

Órdenes del panel: archivo `ajuste_agarre_orden.json` = {"n": contador, "accion": "cerca" | "alto" | "terminar"}. Nunca baja más de
25 mm sobre la tapa, y cada postura pasa por las mismas comprobaciones que el ciclo (zonas prohibidas, saltos, llegada)."""
import json
import time
from pathlib import Path

from irb120_vision import ciclo_demo as C
from irb120_vision import correccion as K
from irb120_vision import mover_cola as M

ORDEN = 'ajuste_agarre_orden.json'
ALTURAS = {'alto': 60, 'cerca': 25}
ESPERA_MAX_S = 1800.
Z_TRASLADO_MM = 445.     # por debajo, para corregir de lado primero se sube (el traslado no baja de 425)


def leer_orden(carpeta):
    try:
        d = json.loads((Path(carpeta) / ORDEN).read_text(encoding='utf-8'))
        return int(d.get('n', 0)), str(d.get('accion', ''))
    except (OSError, ValueError, TypeError, AttributeError):
        return 0, ''


def escribir_orden(carpeta, accion):
    if accion not in ('cerca', 'alto', 'terminar', 'agarrar'):
        raise ValueError('acción del ajuste: cerca, alto, terminar o agarrar')
    n, _ = leer_orden(carpeta)
    (Path(carpeta) / ORDEN).write_text(json.dumps({'n': n + 1, 'accion': accion}), encoding='utf-8')
    return n + 1


def _encima(carpeta, perfil, pose, altura, imprimir, dormir, parar):
    """Lleva la pinza encima de la caja (corrección aplicada) a `altura` mm sobre la tapa. → '' o el motivo."""
    from irb120_vision.proponer_retiro import ultima_postura
    from irb120_vision import ruta_recipiente as RR
    q_ahora = ultima_postura(Path(carpeta) / M.RESULTADOS)[2]
    if M.fk_punta(q_ahora, 168.)[0][2] < Z_TRASLADO_MM:
        # 16/12 00:55: estando «cerca» (25 mm), el traslado lateral pasaba bajo el piso (425) y se rechazaba: primero sube recto
        ident = f'ajuste{time.strftime("%H%M%S")}_sube'
        try:
            qs = RR.vertical_muneca_fija(q_ahora, Z_TRASLADO_MM + 10., 168., 10.)
        except Exception as exc:
            return f'no puede subir antes de recolocarse: {exc}'
        C._escribir(carpeta, [{'id': ident, 'z_min': 400, 'nota': 'AJUSTE: subir antes de recolocar', 'secuencia': [{'q': v} for v in qs]}])
        if not C.esperar(carpeta, [ident], dormir, parar)[0]:
            return 'no subió antes de recolocarse'
    x, y, (cx, cy) = K.aplicar(carpeta, pose[0], pose[1])
    base = ['--x', f'{x:.1f}', '--y', f'{y:.1f}', '--yaw', f'{pose[2]:.1f}', '--perfil', str(perfil), '--desde-ultima']
    try:
        props, _ = C.generar(base + ['--aprox-mm', str(altura), '--solo-aprox'])
    except Exception as exc:
        return f'no se puede poner encima: {exc}'
    q_ini = ultima_postura(Path(carpeta) / M.RESULTADOS)[2]
    motivo = C._zonas(props, q_ini, perfil)
    if motivo:
        return motivo
    for p in props:
        p['id'] = f'ajuste{time.strftime("%H%M%S")}_{p["id"]}'
        p['nota'] = f'AJUSTE de la herramienta: pinza a {altura} mm sobre la tapa ({K.texto(cx, cy)})'
    C._escribir(carpeta, props)
    ok, fila = C.esperar(carpeta, [p['id'] for p in props], dormir, parar)
    if not ok:
        return f'el brazo no llegó ({fila and fila.get("resultado")})'
    imprimir(f'[ajuste] pinza a {altura} mm sobre la caja, corrección: {K.texto(cx, cy)}. Mírala DE FRENTE al brazo: '
             'si no queda centrada, usa las flechas del panel; si queda bien, «Terminar ajuste».')
    return ''


def _a_la_espera(carpeta, dormir, parar):
    from irb120_vision import ruta_recipiente as RR
    from irb120_vision.proponer_retiro import ultima_postura
    q = ultima_postura(Path(carpeta) / M.RESULTADOS)[2]
    # primero sube recto con la MUÑECA FIJA (16/12 00:47: la subida con la misma orientación eligió otra rama de la IK y giraba la
    # muñeca 172°; la cola lo rechazó por el salto), luego a la espera
    alza = RR.vertical_muneca_fija(q, 560., 168., RR.PASO_RECIPIENTE_MM)
    qs = alza + RR.tramos(alza[-1] if alza else q, RR.Q_ESPERA)
    previo = q
    for v in qs:
        if max(abs(a - b) for a, b in zip(v, previo)) > RR.SALTO_TRAMO_DEG + 1.:
            return False
        previo = v
    ident = f'ajuste{time.strftime("%H%M%S")}_espera'
    C._escribir(carpeta, [{'id': ident, 'z_min': 400, 'nota': 'AJUSTE terminado: subir y a la espera', 'secuencia': [{'q': v} for v in qs]}])
    return C.esperar(carpeta, [ident], dormir, parar)[0]


def sesion(carpeta, perfil, *, leer=None, imprimir=print, dormir=time.sleep, parar=lambda: False):
    """→ 'ok' | 'fallo' | 'parado'. Ver el docstring del módulo."""
    carpeta = Path(carpeta)
    leer = leer or (lambda: C.pose_vision(exigir_medida=False))      # en alto: no hace falta la medida exacta (ver pose_vision)
    imprimir('[ajuste] CALIBRACIÓN DE LA HERRAMIENTA: pon UNA caja negra quieta en la CW (cinta parada).')
    pose = C.esperar_pose(leer, C.ESTABLE_AUTO_S, imprimir=imprimir, dormir=dormir, parar=parar)
    if pose is None:
        return 'parado'
    ok, fila = C.leer_brazo(carpeta, dormir=dormir, parar=parar)
    if not ok:
        return 'fallo'
    altura, visto = 'alto', (K.leer(carpeta), leer_orden(carpeta)[0])
    motivo = _encima(carpeta, perfil, pose, ALTURAS[altura], imprimir, dormir, parar)
    if motivo:
        imprimir(f'[ajuste] FALLA: {motivo}')
        return 'fallo'
    t0 = time.monotonic()
    while not parar() and time.monotonic() - t0 < ESPERA_MAX_S:
        dormir(0.4)
        corr, (n, accion) = K.leer(carpeta), leer_orden(carpeta)
        if (corr, n) == visto:
            continue
        nueva_orden = n != visto[1]
        visto = (corr, n)
        if nueva_orden and accion == 'agarrar':
            # 16/12 00:55 (usuario: «apretemos y hagamos un agarre»): con la corrección que dejó el operador, el agarre COMPLETO de
            # esta caja (las mismas etapas y frenos que el ciclo: zonas, pistón, apertura, bajada al 5 %, recipiente, espera)
            imprimir(f'[ajuste] AGARRAR esta caja con la corrección {K.texto(*corr)}: el brazo sube a la espera y empieza el agarre.')
            if not _a_la_espera(carpeta, dormir, parar):
                imprimir('[ajuste] FALLA: el brazo no llegó a la espera')
                return 'fallo'
            r, detalle = C.retirar(carpeta, perfil, pose, imprimir=imprimir, dormir=dormir, parar=parar, automatico=True)
            imprimir(f'[ajuste] agarre: {r}' + (f' ({detalle})' if detalle else ''))
            return 'ok' if r == 'ok' else 'fallo'
        if nueva_orden and accion == 'terminar':
            imprimir(f'[ajuste] TERMINADO: corrección guardada ({K.texto(*corr)}). El brazo va a la espera.')
            if not _a_la_espera(carpeta, dormir, parar):
                imprimir('[ajuste] FALLA: el brazo no llegó a la espera')
                return 'fallo'
            return 'ok'
        if nueva_orden and accion in ALTURAS:
            altura = accion
        motivo = _encima(carpeta, perfil, pose, ALTURAS[altura], imprimir, dormir, parar)
        if motivo:
            imprimir(f'[ajuste] no se mueve: {motivo}')
    return 'parado'
