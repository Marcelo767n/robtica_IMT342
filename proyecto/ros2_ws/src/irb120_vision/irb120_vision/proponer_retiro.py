#!/usr/bin/env python3
"""Propone, por etapas, el retiro de una caja para la cola de `brazo vision-cola` (sin red, sin robot).

Dada la pose de la caja en base_link (x, y en mm; yaw en °) genera una propuesta JSONL por etapa, cada una para
aprobarla con «si» en mover_cola:
    aprox          sobre la caja, dedos a --aprox-mm (25) sobre la tapa (con --senal o la del YAML: abre la pinza antes)
    bajar_NN       un paso de --paso-mm (5) por propuesta hasta la altura de agarre (si roza, el operador dice «no»)
    cerrar         pinza a valor_cerrar + pausa
    subir          vertical hasta --z-seguridad (esquina más baja de los dedos; por defecto la altura de la aproximación)
    dejar          SOLO si celda_profinet.yaml → posturas.dejar no es null (abre la pinza)
    fuera_de_zona  SOLO si posturas.fuera_de_zona no es null
Reutiliza la IK de producción (retiro_vision.ik_panel / planificar), el objetivo de agarre de pose_caja y las
validaciones de mover_cola (límites, salto articular, tramo_z_min). Si algo falla NO se escribe nada (todo o nada).
Por defecto imprime el JSONL en stdout («ensayo»); con --escribir RUTA lo AGREGA al archivo de la cola.

    brazo vision-proponer-retiro --x 513.5 --y 101.3 --yaw -44 [--q-previa J1 … J6] [--senal DO7] [--escribir RUTA]

Con --q-previa (la postura actual del brazo) se elige entre los giros equivalentes de la caja el que menos mueve
las articulaciones y se valida también el tramo desde esa postura. 12/12: p3_z320 salió con el agarre «radial»
(--inclinar-sobre-dedos no) y yaw TCP equivalente de 136°, no con la caja de la posición 2."""

import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import yaml

from irb120_vision import mover_cola as M
from irb120_vision import pose_caja as PC

SALTO_INTERPOLADO_DEG = 25.   # dejar/fuera_de_zona son posturas articulares: se parten en tramos de a lo sumo esto
Q_REFERENCIA = [0., 20., 0., 0., 45., 0.]


class ErrorPropuesta(Exception):
    """No se puede proponer (mensaje en español); nada se escribe."""


def _buscar(relativa, base=None):
    for p in Path(base or __file__).resolve().parents:
        if (p / relativa).exists():
            return p / relativa
    return None


def cargar_celda(ruta=None):
    # 15/12: antes la búsqueda se saltaba src/, no encontraba el YAML y devolvía {} en silencio: el agarre salía SIN abrir ni
    # cerrar la pinza. Sin configuración no se propone nada.
    ruta = Path(ruta) if ruta else _buscar('irb120_control/config/celda_profinet.yaml')
    if ruta is None or not Path(ruta).exists():
        raise ErrorPropuesta('no se encuentra celda_profinet.yaml (pinza y posturas): indícalo con --celda')
    celda = (yaml.safe_load(Path(ruta).read_text(encoding='utf-8')) or {}).get('celda_profinet')
    if not isinstance(celda, dict):
        raise ErrorPropuesta(f'{ruta} no tiene la sección celda_profinet')
    return celda


def cargar_agarre(ruta=None, avisos=None):
    """ConfigAgarre del perfil (sección agarre); sin perfil se usan los valores por defecto y se avisa."""
    ruta = Path(ruta) if ruta else _buscar('salidas/vision/sesion_cw/perfil.yaml')
    if ruta is None or not Path(ruta).exists():
        if avisos is not None:
            avisos.append('sin perfil.yaml: agarre con valores por defecto (¿--perfil?)')
        return PC.ConfigAgarre()
    return PC.ConfigAgarre.desde_perfil(yaml.safe_load(Path(ruta).read_text(encoding='utf-8')) or {})


def _redondear(q):
    return [round(float(v), 3) for v in q]


def _interpolar(qa, qb, maximo=SALTO_INTERPOLADO_DEG):
    n = max(1, math.ceil(max(abs(a - b) for a, b in zip(qa, qb)) / maximo - 1e-9))
    return [[a + (b - a) * k / n for a, b in zip(qa, qb)] for k in range(1, n + 1)]


class Constructor:
    """Va encadenando posturas: cada paso se valida contra la anterior con las reglas de mover_cola."""

    def __init__(self, q_previa, z_piso, punta_mm=168.):
        self.q, self.z_piso, self.punta_mm, self.verificado = q_previa, z_piso, punta_mm, q_previa is not None

    def paso(self, q, piso=None, nombre='paso'):
        q = _redondear(q)
        if self.q is None:                       # sin postura previa: el primer destino no se puede encadenar
            self.q = q
        motivo = M.validar(q, self.q)
        if motivo:
            raise ErrorPropuesta(f'{nombre}: {motivo}')
        zt = M.tramo_z_min(self.q, q, self.punta_mm)
        lim = self.z_piso if piso is None else piso
        if zt < lim:
            raise ErrorPropuesta(f'{nombre}: la punta bajaría a Z={zt:.1f} < piso {lim:.1f} mm')
        self.q = q
        return q, zt


def _ik(pose, ref, nombre):
    from irb120_control.celda_profinet.retiro_vision import ik_panel
    q, motivo = ik_panel(list(pose), list(ref), 'tcp')
    if q is None:
        raise ErrorPropuesta(f'IK de {nombre}: {motivo}')
    return q


def proponer(x, y, yaw, *, z_cinta=295., z_tapa=345., lado=50., aprox_mm=25., paso_mm=5., z_seguridad=None,
             margen_cinta=10., q_previa=None, cfg=None, celda=None, senal=None, cerrar_con=None, pausa_s=1.,
             prefijo='ret', sello=None, paso_subir_mm=20., punta_mm=168., avisos=None):
    """→ lista de propuestas (dict listos para JSON). ErrorPropuesta si algo falla. `avisos` recibe mensajes."""
    from irb120_control.celda_profinet.retiro_vision import _pasos_z, planificar
    avisos = avisos if avisos is not None else []
    celda = celda if celda is not None else {}
    cfg = cfg if cfg is not None else PC.ConfigAgarre()
    cfg = PC.ConfigAgarre(**{**cfg.__dict__, 'aproximacion_mm': float(aprox_mm)})
    pz = celda.get('pinza') or {}
    senal = senal or pz.get('senal')
    cerrar = cerrar_con if cerrar_con is not None else pz.get('valor_cerrar')
    if senal and cerrar not in (0, 1):
        raise ErrorPropuesta('falta el valor que cierra la pinza (--cerrar-con 0|1 o pinza.valor_cerrar del YAML)')
    if not senal:
        avisos.append('sin señal de pinza (--senal o pinza.senal del YAML): se omiten los pasos de pinza')
    pinza = (lambda v: {'pinza': {'senal': senal, 'valor': int(v)}, 'pausa_s': pausa_s}) if senal else None
    abrir = None if cerrar is None else 1 - int(cerrar)
    sello = sello or datetime.now().strftime('%d%H%M%S')
    z_seg = float(z_seguridad) if z_seguridad is not None else z_tapa + aprox_mm
    piso = z_cinta + margen_cinta
    if q_previa is None:
        avisos.append('sin --q-previa: el salto desde la postura actual NO se verifica aquí (mover_cola lo vuelve a validar)')
    q_ref = list(q_previa) if q_previa is not None else Q_REFERENCIA

    alto = z_tapa - z_cinta
    pose = PC.PoseCaja('caja', (lado, lado, alto), (x, y, z_cinta + alto / 2), z_tapa, yaw, 90, 1., False)

    estado = {'espera_agarre': False}

    def resolver(p):      # objetivo_agarre llama con la aproximación y, si es alcanzable, enseguida con el agarre
        from irb120_control.celda_profinet.retiro_vision import ik_panel
        q, motivo = ik_panel(p, q_ref)
        es_aprox, estado['espera_agarre'] = not estado['espera_agarre'], False
        if q is None:
            return False, motivo
        if es_aprox:
            if q_previa is not None and M.validar(_redondear(q), list(q_previa)):
                return False, 'salto desde la postura previa'
            estado['espera_agarre'] = True
        return True, None
    ag = PC.objetivo_agarre(pose, cfg, resolver)
    if not ag.alcanzable:
        raise ErrorPropuesta(f'el agarre no es alcanzable (aprox: {ag.veredicto_aprox}; agarre: {ag.veredicto_agarre})')
    if not ag.cabe_en_pinza:
        raise ErrorPropuesta('la caja no cabe en la pinza')
    objetivo = {'aprox': list(ag.pose_aproximacion), 'agarre': list(ag.pose_agarre)}
    try:
        plan = planificar(objetivo, q_ref, paso_z_mm=paso_mm, salto_max_deg=M.SALTO_MAX_DEG)
    except Exception as exc:                                     # ErrorRetiro
        raise ErrorPropuesta(str(exc))

    props, z_ag_corner = [], pose.z_tapa_mm - cfg.profundidad_mm
    z_ag_corner = max(z_ag_corner, z_cinta + cfg.holgura_cinta_mm)

    def etiqueta(pose_tcp):                  # Z de la esquina más baja de los dedos para esa pose TCP
        return z_ag_corner + (pose_tcp[2] - objetivo['agarre'][2])

    def añadir(etapa, pasos, zmin, nota):
        props.append({'id': f'{prefijo}_{sello}_{etapa}', 'z_min': int(math.floor(zmin)) if zmin < 1e8 else 0,
                      'nota': nota, 'secuencia': pasos})

    c = Constructor(list(q_previa) if q_previa is not None else None, piso, punta_mm)
    desc = (f'caja X={x:g} Y={y:g} yaw={yaw:g}°, inclinación {ag.inclinacion_deg:g}°, '
            f'yaw TCP {ag.yaw_tcp_deg:g}°')
    # 1) aprox
    q, zt = c.paso(plan['aproximar'][0], nombre='aprox')
    pasos = ([pinza(abrir)] if pinza and abrir is not None else []) + [{'q': q, 'registrar': f'{prefijo}_aprox'}]
    añadir('aprox', pasos, zt, f'RETIRO 1 aprox: dedos a {aprox_mm:g} mm sobre la tapa, {desc}'
           + ('. Abre la pinza antes' if pinza else ''))
    # 2) bajar: una propuesta por paso
    poses_bajar = _pasos_z(objetivo['aprox'], objetivo['agarre'], paso_mm)
    n = len(poses_bajar)
    for i, (pose_tcp, qb) in enumerate(zip(poses_bajar, plan['bajar']), 1):
        final = i == n
        qr = _redondear(qb)
        # la punta mínima del último tramo se permite hasta la altura de agarre − 2 mm
        if final:
            z_final = M.fk_punta(qr, punta_mm)[0][2]
            lim = z_final - 2.
        else:
            lim = None
        qb, zt = c.paso(qb, piso=lim, nombre=f'bajar {i}/{n}')
        zc = etiqueta(pose_tcp)
        añadir(f'bajar{i:02d}', [{'q': qb, 'registrar': f'{prefijo}_z{zc:.0f}'}], zt,
               f'RETIRO 2 bajar {i}/{n}: esquina de los dedos a Z={zc:.0f} mm. Si el paso ANTERIOR rozó, escribe «no»')
    # 3) cerrar
    if pinza and cerrar is not None:
        añadir('cerrar', [pinza(cerrar)], 1e9, f'RETIRO 3 cerrar la pinza ({senal} = {cerrar}); el robot no se mueve')
    # 4) subir (vertical, mismas orientación y pasos de _pasos_z, IK encadenada desde la última postura)
    dz_seg = z_seg - z_ag_corner
    pose_seg = [*objetivo['agarre'][:2], objetivo['agarre'][2] + dz_seg, *objetivo['agarre'][3:]]
    ref, pasos, zmin = list(c.q), [], 1e9
    for i, p in enumerate(_pasos_z(objetivo['agarre'], pose_seg, paso_subir_mm), 1):
        qs = _ik(p, ref, f'subir paso {i}')
        ref = qs
        qs, zt = c.paso(qs, nombre=f'subir paso {i}')
        pasos.append({'q': qs})
        zmin = min(zmin, zt)
    añadir('subir', pasos, zmin, f'RETIRO 4 subir en vertical hasta Z={z_seg:g} mm (esquina de los dedos)')
    # 5) dejar / fuera_de_zona (posturas articulares fijas del YAML; se parten en tramos de ≤25°)
    posturas = celda.get('posturas') or {}
    for etapa, titulo in (('dejar', 'dejar la caja'), ('fuera_de_zona', 'salir de la zona')):
        q_obj = posturas.get(etapa)
        if q_obj is None:
            avisos.append(f'PENDIENTE: postura {etapa} (celda_profinet.yaml → posturas.{etapa} es null): sin etapa «{etapa}»')
            if etapa == 'dejar':       # con la caja todavía agarrada no se propone ir a otra postura
                avisos.append('sin «dejar» tampoco se propone «fuera_de_zona»: el brazo termina arriba, con la caja agarrada')
                break
            continue
        if not (isinstance(q_obj, list) and len(q_obj) == 6):
            raise ErrorPropuesta(f'posturas.{etapa} debe ser una lista de 6 ángulos')
        pasos, zmin = [], 1e9
        for k, qi in enumerate(_interpolar(c.q, q_obj), 1):
            qi, zt = c.paso(qi, nombre=f'{etapa} tramo {k}')
            pasos.append({'q': qi})
            zmin = min(zmin, zt)
        if etapa == 'dejar' and pinza and abrir is not None:
            pasos.append(pinza(abrir))
        añadir(etapa, pasos, zmin, f'RETIRO 5 {titulo}' + (': abre la pinza al llegar' if etapa == 'dejar' and pinza else ''))
    ids = [p['id'] for p in props]
    if len(set(ids)) != len(ids):
        raise ErrorPropuesta('ids repetidos')
    return props


def escribir(ruta, props):
    ruta = Path(ruta)
    previos = set()
    if ruta.exists():
        for linea in ruta.read_text(encoding='utf-8').splitlines():
            try:
                previos.add(json.loads(linea).get('id'))
            except ValueError:
                pass
    repetidos = [p['id'] for p in props if p['id'] in previos]
    if repetidos:
        raise ErrorPropuesta(f'ids ya existentes en {ruta}: {repetidos}')
    with ruta.open('a', encoding='utf-8') as f:
        for p in props:
            f.write(json.dumps(p, ensure_ascii=True) + '\n')


def anteponer_traslado(props, desde, piso=400., maximo=25., punta_mm=168.):
    """13/12: agrega al comienzo de la aproximación un traslado articular desde la postura `desde` (p. ej. la posición
    inicial, todo en 0) hasta el primer q, en tramos <= `maximo` grados y con la punta siempre sobre `piso` mm. La pinza
    (si hay paso de abrir) se abre antes del traslado. Devuelve el número de tramos añadidos."""
    aprox = props[0]
    qs = [p for p in aprox['secuencia'] if 'q' in p]
    if not qs:
        raise ErrorPropuesta('la aproximación no tiene posturas')
    tramos, q, zmin = [], list(desde), float('inf')
    for qi in _interpolar(list(desde), qs[0]['q'], maximo)[:-1]:
        qi = _redondear(qi)
        motivo = M.validar(qi, q)
        if motivo:
            raise ErrorPropuesta(f'traslado: {motivo}')
        zmin = min(zmin, M.tramo_z_min(q, qi, punta_mm))
        tramos.append({'q': qi})
        q = qi
    motivo = M.validar(qs[0]['q'], q)
    if motivo:
        raise ErrorPropuesta(f'traslado (último tramo): {motivo}')
    zmin = min(zmin, M.tramo_z_min(q, qs[0]['q'], punta_mm))
    if zmin < piso:
        raise ErrorPropuesta(f'traslado: la punta bajaría a Z={zmin:.1f} < {piso:.0f} mm')
    i = aprox['secuencia'].index(qs[0])
    aprox['secuencia'][i:i] = tramos
    aprox['z_min'] = min(aprox['z_min'], int(zmin) - 2)
    aprox['nota'] += f' Antes: traslado desde {list(desde)} en {len(tramos) + 1} tramos.'
    return len(tramos)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--x', type=float, required=True, help='X de la caja en base_link (mm)')
    ap.add_argument('--y', type=float, required=True, help='Y de la caja en base_link (mm)')
    ap.add_argument('--yaw', type=float, required=True, help='giro de la caja (°)')
    ap.add_argument('--q-previa', type=float, nargs=6, metavar=('J1', 'J2', 'J3', 'J4', 'J5', 'J6'),
                    help='postura actual del brazo (°): valida el primer tramo y elige el giro equivalente')
    ap.add_argument('--perfil', type=Path, help='perfil.yaml con la sección agarre (por defecto salidas/vision/sesion_cw)')
    ap.add_argument('--celda', type=Path, help='celda_profinet.yaml (por defecto el del paquete irb120_control)')
    ap.add_argument('--senal', help='DO de la pinza (por defecto pinza.senal del YAML)')
    ap.add_argument('--cerrar-con', type=int, choices=(0, 1), help='valor que cierra (por defecto pinza.valor_cerrar)')
    ap.add_argument('--inclinar-sobre-dedos', choices=('si', 'no'), help='sustituye agarre.inclinar_sobre_dedos del perfil')
    ap.add_argument('--inclinacion', type=float, help='una sola inclinación (°) en vez de agarre.inclinaciones_deg')
    ap.add_argument('--z-cinta', type=float, default=295.)
    ap.add_argument('--z-tapa', type=float, default=345.)
    ap.add_argument('--lado', type=float, default=50., help='lado del cubo (mm)')
    ap.add_argument('--aprox-mm', type=float, default=25., help='dedos sobre la tapa en la aproximación')
    ap.add_argument('--paso-mm', type=float, default=5., help='avance en Z de cada propuesta de bajada')
    ap.add_argument('--z-seguridad', type=float, help='Z de la esquina de los dedos al subir (por defecto la de la aproximación: tapa + aprox-mm; más alto puede salir del alcance)')
    ap.add_argument('--margen-cinta', type=float, default=10., help='la punta no baja de cinta + margen salvo al agarrar')
    ap.add_argument('--pausa-s', type=float, default=1.)
    ap.add_argument('--prefijo', default='ret')
    ap.add_argument('--escribir', type=Path, metavar='RUTA', help='agrega las propuestas a este cola_movimientos.jsonl')
    ap.add_argument('--desde', type=float, nargs=6, metavar=('J1', 'J2', 'J3', 'J4', 'J5', 'J6'),
                    help='antepone un traslado en tramos de 25° desde esta postura (p. ej. 0 0 0 0 0 0) hasta la aproximación')
    ap.add_argument('--solo-aprox', action='store_true',
                    help='solo la aproximación (verificación en alto): sin bajadas, cierre ni subida')
    a = ap.parse_args(argv)
    avisos = []
    try:
        cfg = cargar_agarre(a.perfil, avisos)
        cambios = {}
        if a.inclinar_sobre_dedos:
            cambios['inclinar_sobre_dedos'] = a.inclinar_sobre_dedos == 'si'
        if a.inclinacion is not None:
            cambios['inclinaciones_deg'] = (a.inclinacion,)
        if cambios:
            cfg = PC.ConfigAgarre(**{**cfg.__dict__, **cambios})
        props = proponer(a.x, a.y, a.yaw, z_cinta=a.z_cinta, z_tapa=a.z_tapa, lado=a.lado, aprox_mm=a.aprox_mm,
                         paso_mm=a.paso_mm, z_seguridad=a.z_seguridad, margen_cinta=a.margen_cinta,
                         q_previa=a.q_previa, cfg=cfg, celda=cargar_celda(a.celda), senal=a.senal,
                         cerrar_con=a.cerrar_con, pausa_s=a.pausa_s, prefijo=a.prefijo, avisos=avisos)
        if a.desde is not None:
            anteponer_traslado(props, a.desde, piso=a.z_tapa + 40.)
        if a.solo_aprox:
            props = props[:1]
        if a.escribir:
            escribir(a.escribir, props)
    except (ErrorPropuesta, ValueError) as exc:
        print(f'RECHAZADO (no se escribió nada): {exc}', file=sys.stderr)
        return 1
    for av in avisos:
        print(f'AVISO: {av}', file=sys.stderr)
    for p in props:
        if a.escribir:
            print(f'{p["id"]:34s} z_min={p["z_min"]:>4}  {len(p["secuencia"])} paso(s)', file=sys.stderr)
        else:
            print(json.dumps(p, ensure_ascii=True))
    print(f'{len(props)} propuestas ' + (f'AGREGADAS a {a.escribir}' if a.escribir else
          '(ensayo: nada escrito; use --escribir RUTA)'), file=sys.stderr)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
