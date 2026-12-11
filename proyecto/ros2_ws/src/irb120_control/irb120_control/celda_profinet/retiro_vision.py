"""Retiro de la caja negra con la cámara: objetivo congelado y plan de poses articulares. Sin ROS ni red.

El objetivo sale de la lectura de visión (`/irb120/vision/lectura`) en el instante del resultado negro. Solo vale si
la lectura es negra, detenida, alcanzable, cabe en la pinza, es fresca y la calibración está medida (salvo brazo
simulado). El plan (aproximar, bajar, subir) se calcula COMPLETO con IK antes de mover: «bajar» y «subir» se parten
en pasos de ~20 mm en Z con la misma orientación y, si algún IK falla o el salto articular entre dos poses
consecutivas supera `salto_max_deg` en algún eje, no se mueve nada."""
import math


class ErrorRetiro(Exception):
    """El retiro con visión no se puede hacer (mensaje en español, sin mover el robot)."""


def _seis(v):
    return isinstance(v, (list, tuple)) and len(v) == 6 and all(
        type(x) in (int, float) and math.isfinite(x) for x in v)


def objetivo_desde_lectura(lectura, edad_s, simulado, edad_max_s=1.):
    """(objetivo, None) o (None, motivo). `edad_s` es la edad TOTAL de la lectura (la que trae + el tiempo desde que
    llegó). Lo no medido bloquea: nada se inventa."""
    if not isinstance(lectura, dict):
        return None, 'sin lectura de visión (¿está `brazo vision cw` en marcha?)'
    if edad_s is None or not math.isfinite(edad_s) or edad_s < 0 or edad_s >= edad_max_s:
        return None, 'lectura de visión vieja o sin cuadros nuevos' + ('' if edad_s is None else f' ({edad_s:.1f} s)')
    if lectura.get('decision') != 'negro':
        return None, f'la visión no ve una caja negra (decisión «{lectura.get("decision")}»)'
    if lectura.get('detenido') is not True:
        return None, 'la caja no está detenida para la visión'
    if lectura.get('camara_movida') is True:
        return None, 'la cámara se movió'
    if lectura.get('calibracion') != 'medida' and not simulado:
        return None, f'calibración {lectura.get("calibracion")!r} (se exige «medida» con robot real)'
    ag, pose = lectura.get('agarre'), lectura.get('pose')
    if not isinstance(ag, dict) or not isinstance(pose, dict):
        return None, 'la visión no dio pose y objetivo de agarre'
    if ag.get('alcanzable') is not True:
        return None, 'el objetivo de agarre no es alcanzable por el IK'
    if ag.get('cabe') is not True:
        return None, 'la caja no cabe en la pinza'
    if pose.get('estimado'):
        return None, 'tamaño de la caja estimado (no coincide con el catálogo)'
    if not (_seis(ag.get('aprox')) and _seis(ag.get('agarre'))):
        return None, 'poses de aproximación y agarre inválidas'
    return {'aprox': [float(v) for v in ag['aprox']], 'agarre': [float(v) for v in ag['agarre']],
            'id_pasada': lectura.get('id_pasada'), 'simulado': bool(simulado),
            'calibracion': lectura.get('calibracion')}, None


def ik_panel(pose, referencia, herramienta='tcp'):
    """(q°, None) o (None, motivo) con la IK de producción del panel (Pieper) respecto a `referencia`."""
    from irb120_control.panel.cinematica import solve_pose
    from irb120_control.rws_j6 import Refused
    try:
        r = solve_pose(list(pose), list(referencia), herramienta)
    except Refused as exc:
        return None, str(exc)
    fila = next((f for f in r['ramas'] if f['rama'] == r['elegida']), None) if r['elegida'] is not None else None
    if fila is None or fila['q'] is None:
        return None, r['veredicto']
    return [float(v) for v in fila['q']], None


def _pasos_z(desde, hasta, paso_mm):
    """Poses entre `desde` (excluida) y `hasta` (incluida), solo cambia Z, en pasos de a lo sumo `paso_mm`."""
    dz = hasta[2] - desde[2]
    n = max(1, math.ceil(abs(dz) / paso_mm - 1e-9))
    return [[*desde[:2], desde[2] + dz * (k / n), *desde[3:]] for k in range(1, n + 1)]


def _salto(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def planificar(objetivo, q0, ik=ik_panel, paso_z_mm=20., salto_max_deg=25.):
    """{'aproximar': [q], 'bajar': [q…], 'subir': [q…]} (grados). `q0` es la postura medida (referencia del IK).
    ErrorRetiro si algo falla: entonces no se movió nada porque esto se llama antes del primer movimiento."""
    if not _seis(q0):
        raise ErrorRetiro('no hay postura medida del brazo para calcular el retiro')
    aprox, agarre = objetivo['aprox'], objetivo['agarre']
    if agarre[2] >= aprox[2]:
        raise ErrorRetiro('el agarre no está más abajo que la aproximación')
    q_aprox, motivo = ik(aprox, q0)
    if q_aprox is None:
        raise ErrorRetiro(f'IK de la aproximación: {motivo}')
    plan = {'aproximar': [q_aprox], 'bajar': [], 'subir': []}
    ref = q_aprox
    for nombre, poses in (('bajar', _pasos_z(aprox, agarre, paso_z_mm)), ('subir', _pasos_z(agarre, aprox, paso_z_mm))):
        for i, pose in enumerate(poses, 1):
            q, motivo = ik(pose, ref)
            if q is None:
                raise ErrorRetiro(f'IK de «{nombre}» paso {i}/{len(poses)} (Z {pose[2]:.0f} mm): {motivo}')
            if _salto(q, ref) > salto_max_deg:
                raise ErrorRetiro(f'salto articular de {_salto(q, ref):.0f}° (> {salto_max_deg:g}°) en «{nombre}» '
                                  f'paso {i}/{len(poses)}: la trayectoria no sería casi recta')
            plan[nombre].append(q)
            ref = q            # «subir» parte de la postura final de «bajar»
    return plan
