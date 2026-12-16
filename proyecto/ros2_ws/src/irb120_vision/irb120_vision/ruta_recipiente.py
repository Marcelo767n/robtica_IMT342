"""Ruta de la caja agarrada hasta el recipiente (15/12, mesa real).

El recipiente está MÁS BAJO que la cinta y la caja cuelga ~75 mm por debajo de las puntas: ir directo de la CW a `dejar`
interpolando ejes arrastraría la caja. La ruta es:
    al_recipiente      (si la caja está baja, primero sube en vertical) → `sobre_dejar` (alta) en tramos <= 24°: la punta nunca
                       por debajo de z_cinta + colgando + margen (el fondo de la caja libra la cinta)
    bajar_recipiente   `sobre_dejar` → `dejar` en VERTICAL, de a 10 mm con la IK (misma orientación de la pinza)
    soltar             abre la pinza
    subir_recipiente   el camino inverso hasta `sobre_dejar`
    a_reposo           a Q_REPOSO (todo 0) en tramos <= 24°
Si la bajada vertical no termina en `dejar` (otra rama de la IK) o algún salto es grande, se rechaza todo (ErrorRuta).
"""
import math

import numpy as np

from irb120_vision import mover_cola as M

COLGANDO_MM = 75.      # fondo de la caja bajo las puntas (caja de 90 mm agarrada 15 mm bajo la tapa)
MARGEN_MM = 20.
PASO_VERTICAL_MM = 10.
PASO_RECIPIENTE_MM = 20.   # 16/12: bajada/subida en el recipiente (vacío alrededor): la mitad de paradas; el PLC espera T_Retiro
Z_VIAJE_HOLGURA_MM = 20.   # si el brazo no llega a z_viaje_mm se acepta hasta esto menos; más abajo se RECHAZA (hay un motor en el camino)
SALTO_TRAMO_DEG = 29.       # la cola admite 30 por eje y orden
Q_REPOSO = [0., 0., 0., 0., 0., 0.]
# 16/12 02:40 (usuario: «cuando termine el recorrido colocarlo en posición 0»): entre cajas el brazo espera en CERO. La espera anterior, con la
# muñeca ya girada, solo se acepta como punto de partida (el brazo pudo quedar ahí en la sesión anterior).
Q_ESPERA = list(Q_REPOSO)
Q_ESPERA_ANTERIOR = [0., 0., 0., 70., -25., -60.]
TOL_FIN_DEG = 0.5


class ErrorRuta(Exception):
    pass


def tramos(a, b, maximo=SALTO_TRAMO_DEG):
    n = max(1, int(math.ceil(max(abs(x - y) for x, y in zip(a, b)) / maximo - 1e-9)))
    return [[round(x + (y - x) * k / n, 3) for x, y in zip(a, b)] for k in range(1, n + 1)]


def vertical(q_ini, q_fin, paso_mm=PASO_VERTICAL_MM):
    """Posturas de q_ini a q_fin moviendo la punta en vertical (misma orientación): IK de a `paso_mm` desde la anterior."""
    from irb120_control.celda_profinet.retiro_vision import ik_panel
    from irb120_control.panel.cinematica import pose_of
    p0, p1 = pose_of(list(q_ini), 'tcp'), pose_of(list(q_fin), 'tcp')
    if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 3.:
        raise ErrorRuta(f'sobre_dejar y dejar no están en la misma vertical ({math.hypot(p1[0] - p0[0], p1[1] - p0[1]):.1f} mm en XY)')
    dz = p1[2] - p0[2]
    n = max(1, int(math.ceil(abs(dz) / paso_mm)))
    qs, q = [], list(q_ini)
    for k in range(1, n + 1):
        qn, motivo = ik_panel([p0[0], p0[1], p0[2] + dz * k / n, *p0[3:]], q)
        if qn is None:
            raise ErrorRuta(f'la bajada vertical no tiene IK a {abs(dz) * k / n:.0f} mm: {motivo}')
        qs.append([round(v, 3) for v in qn])
        q = qn
    if max(abs(a - b) for a, b in zip(qs[-1], q_fin)) > TOL_FIN_DEG:
        raise ErrorRuta('la bajada vertical termina en otra rama de la IK que la postura guardada (vuelve a guardar dejar)')
    qs[-1] = [float(v) for v in q_fin]
    return qs


def subir_a(q_ini, z_punta, punta_mm=168., paso_mm=PASO_VERTICAL_MM):
    """Posturas subiendo la punta en vertical (misma orientación) hasta Z = z_punta. [] si ya está a esa altura o más."""
    if z_punta - M.fk_punta(q_ini, punta_mm)[0][2] <= 0:
        return []
    return vertical_ik(q_ini, z_punta, punta_mm, paso_mm)


def vertical_ik(q_ini, z_punta, punta_mm=168., paso_mm=PASO_VERTICAL_MM):
    """Posturas en vertical (arriba o abajo) hasta la punta en Z = z_punta, con la MISMA orientación de la pinza (IK)."""
    from irb120_control.celda_profinet.retiro_vision import ik_panel
    from irb120_control.panel.cinematica import pose_of
    dz = z_punta - M.fk_punta(q_ini, punta_mm)[0][2]
    p0, n = pose_of(list(q_ini), 'tcp'), max(1, int(math.ceil(abs(dz) / paso_mm)))
    qs, q = [], list(q_ini)
    for k in range(1, n + 1):
        qn, motivo = ik_panel([p0[0], p0[1], p0[2] + dz * k / n, *p0[3:]], q)
        if qn is None:
            raise ErrorRuta(f'no se puede llevar la caja en vertical a Z={z_punta:.0f}: {motivo}')
        qs.append([round(v, 3) for v in qn])
        q = qn
    return qs


def horizontal_ik(q_ini, dx, dy, paso_mm=8.):
    """Posturas corriendo la pinza en horizontal (dx, dy) mm con la MISMA orientación y altura (IK encadenada)."""
    from irb120_control.celda_profinet.retiro_vision import ik_panel
    from irb120_control.panel.cinematica import pose_of
    p0, n = pose_of(list(q_ini), 'tcp'), max(1, int(math.ceil(math.hypot(dx, dy) / paso_mm)))
    qs, q = [], list(q_ini)
    for k in range(1, n + 1):
        qn, motivo = ik_panel([p0[0] + dx * k / n, p0[1] + dy * k / n, *p0[2:]], q)
        if qn is None:
            raise ErrorRuta(f'no se puede correr la caja: {motivo}')
        qs.append([round(v, 3) for v in qn])
        q = qn
    return qs


def brazo_a(xyz, q_ref, punta_mm=168., tol_mm=0.05, iteraciones=60):
    """16/12: postura con la MUÑECA FIJA (J4..J6 = los de q_ref) y J1..J3 tales que la punta quede en xyz (Newton numérico con
    la FK del proyecto). ErrorRuta si no converge o se sale de los límites."""
    import numpy as np
    fijos = [float(v) for v in q_ref[3:]]
    q = np.array(q_ref[:3], float)
    for _ in range(iteraciones):
        p = np.array(M.fk_punta([*q, *fijos], punta_mm)[0])
        e = np.asarray(xyz, float) - p
        if np.linalg.norm(e) < tol_mm:
            break
        J = np.zeros((3, 3))
        for i in range(3):
            dq = q.copy()
            dq[i] += 1e-3
            J[:, i] = (np.array(M.fk_punta([*dq, *fijos], punta_mm)[0]) - p) / 1e-3
        paso = np.linalg.lstsq(J, e, rcond=None)[0]
        q += np.clip(paso, -5., 5.)
    else:
        raise ErrorRuta(f'con la muñeca fija no se alcanza la punta en {[round(v) for v in xyz]}')
    qf = [round(float(v), 3) for v in q] + fijos
    for k, (v, (lo, hi)) in enumerate(zip(qf, M.LIMITES)):
        if not lo <= v <= hi:
            raise ErrorRuta(f'con la muñeca fija J{k + 1}={v:.1f} sale de [{lo}, {hi}]')
    return qf


def vertical_muneca_fija(q_ini, z_fin, punta_mm=168., paso_mm=PASO_VERTICAL_MM):
    """Posturas de q_ini a la punta en Z = z_fin, misma XY, MUÑECA FIJA (solo J1..J3), de a `paso_mm`."""
    x, y, z0 = M.fk_punta(q_ini, punta_mm)[0]
    n = max(1, int(math.ceil(abs(z_fin - z0) / paso_mm)))
    qs, q = [], list(q_ini)
    for k in range(1, n + 1):
        q = brazo_a([x, y, z0 + (z_fin - z0) * k / n], q, punta_mm)
        qs.append(q)
    return qs


def proponer_punto(q_previa, recipiente, *, z_cinta, pinza_abrir, prefijo, punta_mm=168.):
    """16/12: la caja va al recipiente SIN MOVER LA MUÑECA (J4..J6 quedan como al agarrar). `recipiente` = {'punta_mm': [x, y, z]
    de las puntas al soltar, 'alto_sobre_mm': cuánto más arriba se llega antes de bajar en vertical}.
    15/12 (mesa): con 'z_viaje_mm' la caja primero SUBE RECTA hasta esa altura, viaja a esa altura y recién ahí baja: a Z 425 casi
    toca un motor que está entre la CW y el recipiente. La vuelta vacía sale por la misma vertical hasta esa altura."""
    x, y, z = [float(v) for v in recipiente['punta_mm']]
    alto = float(recipiente.get('alto_sobre_mm', 180.))
    piso_caja = z_cinta + COLGANDO_MM + MARGEN_MM
    z_viaje = recipiente.get('z_viaje_mm')
    z_viaje = None if z_viaje is None else float(z_viaje)
    if z_viaje is None:
        alza = subir_a(q_previa, piso_caja + MARGEN_MM, punta_mm)
    else:
        z_min_viaje = z_viaje - Z_VIAJE_HOLGURA_MM
        while True:                      # si el brazo no llega tan alto ahí, lo más alto que alcance (nunca menos de z_min_viaje)
            try:
                # muñeca quieta también al subir (J1..J3): girarla para guardar la inclinación movía J4 ~80° y era lo más lento
                alza = vertical_muneca_fija(q_previa, z_viaje, punta_mm, PASO_RECIPIENTE_MM)
                break
            except ErrorRuta:
                if z_viaje - 10. < z_min_viaje:
                    raise
                z_viaje -= 10.
    desde = alza[-1] if alza else [float(v) for v in q_previa]
    if alza:
        _comprobar(q_previa, alza, None, 'subir la caja', punta_mm)
    sobre = brazo_a([x, y, z + alto if z_viaje is None else max(z_viaje, z + alto)], desde, punta_mm)
    ida = tramos(desde, sobre)
    z_ida = _comprobar(desde, ida, piso_caja if z_viaje is None else z_viaje - MARGEN_MM, 'al recipiente', punta_mm)
    if alza:
        z_ida = min(z_ida, M.tramo_z_min(q_previa, alza[0], punta_mm))
    baja = vertical_muneca_fija(sobre, z, punta_mm, PASO_RECIPIENTE_MM)
    z_baja = _comprobar(sobre, baja, None, 'bajar al recipiente', punta_mm)
    sube = baja[-2::-1] + [sobre]             # sale por donde bajó
    _comprobar(baja[-1], sube, None, 'subir del recipiente', punta_mm)
    vuelta = tramos(sube[-1], Q_ESPERA)
    z_vuelta = _comprobar(sube[-1], vuelta, z_cinta + MARGEN_MM, 'al reposo', punta_mm)
    zt = lambda v: int(math.floor(v))
    return [
        {'id': f'{prefijo}_al_recipiente', 'z_min': zt(z_ida), 'nota': 'CICLO 5 llevar la caja ALTA hasta encima del recipiente, '
         f'muñeca quieta (punta >= {piso_caja:.0f} mm)', 'secuencia': [{'q': q} for q in alza + ida]},
        {'id': f'{prefijo}_bajar_recipiente', 'z_min': zt(z_baja), 'nota': f'CICLO 6 bajar en vertical hasta Z={z:.0f} (muñeca quieta)',
         'secuencia': [{'q': q} for q in baja]},
        {'id': f'{prefijo}_soltar', 'z_min': 0, 'nota': 'CICLO 7 abrir la pinza: soltar la caja en el recipiente', 'secuencia': [pinza_abrir]},
        {'id': f'{prefijo}_subir_recipiente', 'z_min': zt(z_baja), 'nota': 'CICLO 8 subir en vertical vacía', 'secuencia': [{'q': q} for q in sube]},
        {'id': f'{prefijo}_a_reposo', 'z_min': zt(z_vuelta), 'nota': 'CICLO 9 volver a cero', 'secuencia': [{'q': q} for q in vuelta]},
    ]


def _comprobar(a, qs, piso, nombre, punta_mm):
    zmin, previo = 1e9, list(a)
    for k, q in enumerate(qs, 1):
        e = M.validar(q, previo)
        if e:
            raise ErrorRuta(f'{nombre} tramo {k}: {e}')
        z = M.tramo_z_min(previo, q, punta_mm)
        if piso is not None and z < piso:
            raise ErrorRuta(f'{nombre} tramo {k}: la punta bajaría a Z={z:.0f} < {piso:.0f} mm (la caja colgando tocaría la cinta)')
        zmin, previo = min(zmin, z), q
    return zmin


def proponer(q_previa, posturas, *, z_cinta, pinza_abrir, prefijo, punta_mm=168.):
    """→ lista de propuestas (dicts para la cola) desde q_previa (caja levantada) hasta el reposo. `pinza_abrir` = paso de pinza
    ({'pinza': {...}, 'pausa_s': s}). ErrorRuta si algo no vale (no se escribe nada)."""
    sobre, dejar = posturas.get('sobre_dejar'), posturas.get('dejar')
    if not (isinstance(sobre, list) and isinstance(dejar, list) and len(sobre) == len(dejar) == 6):
        raise ErrorRuta('faltan posturas.dejar y posturas.sobre_dejar en celda_profinet.yaml')
    sobre, dejar = [float(v) for v in sobre], [float(v) for v in dejar]
    piso_caja = z_cinta + COLGANDO_MM + MARGEN_MM
    alza = subir_a(q_previa, piso_caja + MARGEN_MM, punta_mm)        # caja levantada poco (tapa baja): primero en vertical
    _comprobar(q_previa, alza, None, 'subir la caja', punta_mm)
    desde = alza[-1] if alza else list(q_previa)
    ida = alza + tramos(desde, sobre)
    z_ida = _comprobar(desde, ida[len(alza):], piso_caja, 'al recipiente', punta_mm)
    baja = vertical(sobre, dejar)
    z_baja = _comprobar(sobre, baja, None, 'bajar al recipiente', punta_mm)
    sube = vertical(dejar, sobre)
    _comprobar(dejar, sube, None, 'subir del recipiente', punta_mm)
    vuelta = tramos(sobre, Q_REPOSO)
    z_vuelta = _comprobar(sobre, vuelta, z_cinta + MARGEN_MM, 'al reposo', punta_mm)
    zt = lambda z: int(math.floor(z))
    return [
        {'id': f'{prefijo}_al_recipiente', 'z_min': zt(z_ida), 'nota': 'CICLO 5 llevar la caja ALTA hasta encima del recipiente '
         f'(punta >= {piso_caja:.0f} mm: el fondo de la caja libra la cinta)', 'secuencia': [{'q': q} for q in ida]},
        {'id': f'{prefijo}_bajar_recipiente', 'z_min': zt(z_baja), 'nota': 'CICLO 6 bajar en vertical dentro del recipiente (postura dejar)',
         'secuencia': [{'q': q} for q in baja]},
        {'id': f'{prefijo}_soltar', 'z_min': 0, 'nota': 'CICLO 7 abrir la pinza: soltar la caja en el recipiente', 'secuencia': [pinza_abrir]},
        {'id': f'{prefijo}_subir_recipiente', 'z_min': zt(z_baja), 'nota': 'CICLO 8 subir en vertical vacía', 'secuencia': [{'q': q} for q in sube]},
        {'id': f'{prefijo}_a_reposo', 'z_min': zt(z_vuelta), 'nota': 'CICLO 9 volver al reposo (todo 0)', 'secuencia': [{'q': q} for q in vuelta]},
    ]
