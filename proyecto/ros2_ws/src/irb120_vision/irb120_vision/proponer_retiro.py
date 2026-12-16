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
Con --devolver, en lugar de dejar/fuera_de_zona (primera prueba: la caja vuelve a donde estaba):
    devolver       baja en vertical, misma orientación, hasta la altura de agarre + --soltar-mm (2)
    soltar         abre la pinza + pausa; el robot no se mueve
    subir_vacia    vertical hasta la altura de seguridad
Reutiliza la IK de producción (retiro_vision.ik_panel / planificar), el objetivo de agarre de pose_caja y las
validaciones de mover_cola (límites, salto articular, tramo_z_min). Si algo falla NO se escribe nada (todo o nada).
Por defecto imprime el JSONL en stdout («ensayo»); con --escribir RUTA lo AGREGA al archivo de la cola.

    brazo vision-proponer-retiro --x 513.5 --y 101.3 --yaw -44 [--q-previa J1 … J6 | --desde-ultima | --desde J1 … J6]

Inclinación y giro: pose_caja.objetivo_agarre prueba los giros equivalentes de la caja (módulo 90°, primero el más
cercano al de referencia) y, para cada uno, las inclinaciones de agarre.inclinaciones_deg en orden; se queda con el
primer par cuya aproximación y agarre tienen IK (y, con postura previa, no saltan más de M.SALTO_MAX_DEG). En la orden
completa (main), entre los giros válidos que entran por la misma dirección se elige el de MENOR RECORRIDO articular desde
el reposo (Q_REPOSO, todo 0): 15/12 en la mesa, el primero giraba la muñeca ~174° y el de 180° solo ~6° (_menor_recorrido).
Sin --inclinacion, `inclinacion_comun` escoge la PRIMERA inclinación con la que existen la
verificación en alto (VERIF_MM = 60 mm) y, encadenado desde ella, el agarre completo (a 25 mm): así la orden de
verificación (--aprox-mm 60 --solo-aprox) y la del agarre dan la misma inclinación y el mismo giro (si no, la cola
rechaza el salto entre ambas). No depende de --q-previa.

Pinza «en C» (15/12): con agarre.inclinaciones_deg [75] la pinza va casi horizontal, dedos a los lados y paralelos a dos
caras. De los 4 giros equivalentes se prefiere el que hace entrar la pinza más cerca de la radial base→caja (si el primero no
tiene IK o salta, se prueba el de 180°: misma entrada, otro J6); entrar de costado es el último recurso y se avisa. Si 75°
no alcanza se RECHAZA: nunca se cae a otra inclinación. Se usa el ajuste lateral guardado (ajuste_lateral.py).

Varilla de la guarda (altura Z solo ESTIMADA por foto): con inclinación >= 45° hay que dar --varilla-z H (medida) o
--sin-varilla; sin ninguna, si la holgura contra la altura ESTIMADA es >= 20 mm se escribe con aviso; si es menor solo se
puede escribir la verificación en alto (--solo-aprox) y --escribir de las bajadas se rechaza. Con la altura medida, una holgura < 5 mm entre la pinza y la varilla en todo el recorrido rechaza la propuesta.

Cada propuesta lleva «partida»: los 6 ángulos de la postura desde la que debe salir (la primera, --q-previa,
--desde o --desde-ultima; las siguientes, la última q de la anterior). La cola la rechaza si el robot no está ahí."""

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
VERIF_MM = 60.                # altura (dedos sobre la tapa) de la verificación en alto
APROX_AGARRE_MM = 25.         # aproximación de referencia del agarre cuando la orden pide la verificación (>= VERIF_MM)
PASO_DEVOLVER_MM = 20.        # pasos de la bajada vertical de «devolver»
SOLTAR_MM = 2.                # «devolver» baja hasta la altura de agarre + esto (la caja pudo resbalar)
CLAVES_PROPIAS = ('q_previa', 'q_ref', 'aprox_mm', 'cfg', 'prefijo', 'sello', 'avisos', 'giro_tcp')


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


def _ruta_perfil(ruta=None):
    ruta = Path(ruta) if ruta else _buscar('salidas/vision/sesion_cw/perfil.yaml')
    return ruta if ruta is not None and Path(ruta).exists() else None


def cargar_agarre(ruta=None, avisos=None):
    """ConfigAgarre del perfil (sección agarre); sin perfil se usan los valores por defecto y se avisa."""
    ruta = _ruta_perfil(ruta)
    if ruta is None:
        if avisos is not None:
            avisos.append('sin perfil.yaml: agarre con valores por defecto (¿--perfil?)')
        return PC.ConfigAgarre()
    return PC.ConfigAgarre.desde_perfil(yaml.safe_load(ruta.read_text(encoding='utf-8')) or {})


def _con(cfg, **cambios):
    return PC.ConfigAgarre(**{**cfg.__dict__, **cambios})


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

    def paso_bajo(self, q, nombre):
        """Último tramo de una bajada: la punta mínima se permite hasta la altura de llegada − 2 mm."""
        z_final = M.fk_punta(_redondear(q), self.punta_mm)[0][2]
        return self.paso(q, piso=z_final - 2., nombre=nombre)


def _ik(pose, ref, nombre):
    from irb120_control.celda_profinet.retiro_vision import ik_panel
    q, motivo = ik_panel(list(pose), list(ref), 'tcp')
    if q is None:
        raise ErrorPropuesta(f'IK de {nombre}: {motivo}')
    return q


def _dif360(a, b):
    """Diferencia angular módulo 360° (en [-180, 180))."""
    return (a - b + 180.) % 360. - 180.


# --- Objetivo de agarre ------------------------------------------------------------

def _planta(lado, largo, ancho):
    """(largo, ancho) de la base: --largo/--ancho mandan; --lado vale para cuadradas; por defecto el cubo de 50 mm."""
    lado = 50. if lado is None and largo is None and ancho is None else lado
    return float(largo if largo is not None else lado if lado is not None else ancho), \
        float(ancho if ancho is not None else lado if lado is not None else largo)


def _objetivo(x, y, yaw, cfg, aprox_mm, *, z_cinta, z_tapa, lado=None, largo=None, ancho=None, q_ref, q_previa=None, giro_tcp=None, excluir=()):
    """→ (pose, ag, objetivo). Usa la IK de producción como resolvedor de pose_caja.objetivo_agarre."""
    from irb120_control.celda_profinet.retiro_vision import ik_panel
    cfg = _con(cfg, aproximacion_mm=float(aprox_mm))
    alto = z_tapa - z_cinta
    largo, ancho = _planta(lado, largo, ancho)
    modulo = 90 if abs(largo - ancho) <= PC.TOL_CUADRADA * max(largo, ancho) else 180
    pose = PC.PoseCaja('caja', (largo, ancho, alto), (x, y, z_cinta + alto / 2), z_tapa, yaw, modulo, 1., False)
    estado = {'espera_agarre': False}

    def resolver(p):      # objetivo_agarre llama con la aproximación y, si es alcanzable, enseguida con el agarre
        q, motivo = ik_panel(p, q_ref)
        es_aprox, estado['espera_agarre'] = not estado['espera_agarre'], False
        if q is None:
            return False, motivo
        if any(abs(_dif360(p[5], g)) < 1e-3 for g in excluir):
            return False, 'giro descartado: la bajada no es continua con él'
        if giro_tcp is not None and abs(_dif360(p[5], giro_tcp)) > 1e-3:
            return False, 'otro giro equivalente de la caja (±90° mueve J6 más que el salto máximo)'
        if es_aprox:
            if q_previa is not None and M.validar(_redondear(q), list(q_previa)):
                return False, 'salto desde la postura previa'
            estado['espera_agarre'] = True
        return True, None
    ag = PC.objetivo_agarre(pose, cfg, resolver)
    if not ag.alcanzable:
        raise ErrorPropuesta(f'el agarre no es alcanzable (aprox: {ag.veredicto_aprox}; agarre: {ag.veredicto_agarre})')
    if not ag.cabe_en_pinza:
        raise ErrorPropuesta(f'la caja no cabe en la pinza ({ag.motivo_cabe})')
    return pose, ag, {'aprox': list(ag.pose_aproximacion), 'agarre': list(ag.pose_agarre)}


def _objetivo_y_plan(x, y, yaw, cfg, aprox_mm, *, giro_tcp, paso_mm, **kw):
    """→ (pose, ag, objetivo, plan). Si la bajada de un giro no es continua (p. ej. el IK salta de rama porque J4 llega a su
    límite), y el giro no viene fijado, prueba el siguiente giro equivalente (el de 180°, luego los de costado)."""
    from irb120_control.celda_profinet.retiro_vision import planificar
    excluir, ultimo = [], None
    while len(excluir) < 4:
        try:
            pose, ag, objetivo = _objetivo(x, y, yaw, cfg, aprox_mm, giro_tcp=giro_tcp, excluir=excluir, **kw)
        except ErrorPropuesta as exc:
            raise ErrorPropuesta(f'{ultimo}' if ultimo else str(exc))
        try:
            return pose, ag, objetivo, planificar(objetivo, kw['q_ref'], paso_z_mm=paso_mm, salto_max_deg=M.SALTO_MAX_DEG)
        except Exception as exc:                                 # ErrorRetiro
            ultimo = str(exc)
            if giro_tcp is not None:
                break
            excluir.append(ag.yaw_tcp_deg)
    raise ErrorPropuesta(ultimo)


def _pinza_de(celda, senal, cerrar_con, pausa_s, avisos):
    """→ (senal, cerrar, abrir, pinza) con `pinza(v)` = paso de pinza o None si no hay señal."""
    pz = celda.get('pinza') or {}
    senal = senal or pz.get('senal')
    cerrar = cerrar_con if cerrar_con is not None else pz.get('valor_cerrar')
    if senal and cerrar not in (0, 1):
        raise ErrorPropuesta('falta el valor que cierra la pinza (--cerrar-con 0|1 o pinza.valor_cerrar del YAML)')
    if not senal:
        avisos.append('sin señal de pinza (--senal o pinza.senal del YAML): se omiten los pasos de pinza')
    pinza = (lambda v: {'pinza': {'senal': senal, 'valor': int(v)}, 'pausa_s': pausa_s}) if senal else None
    abrir = None if cerrar is None else 1 - int(cerrar)
    return senal, cerrar, abrir, pinza


# --- Etapas ------------------------------------------------------------------------

class _Etapas:
    """Propuesta en construcción: cada método agrega las propuestas de una etapa (todas validadas con el Constructor)."""

    def __init__(self, *, pose, ag, objetivo, cfg, c, plan, prefijo, sello, z_cinta, z_seg, aprox_mm, paso_mm,
                 paso_subir_mm, punta_mm, pinza, abrir, cerrar, senal):
        self.__dict__.update(locals())
        del self.__dict__['self']
        self.props = []
        self.z_ag = max(pose.z_tapa_mm - cfg.profundidad_mm, z_cinta + cfg.holgura_cinta_mm)   # esquina de los dedos

    def añadir(self, etapa, pasos, zmin, nota):
        self.props.append({'id': f'{self.prefijo}_{self.sello}_{etapa}',
                           'z_min': int(math.floor(zmin)) if zmin < 1e8 else 0, 'nota': nota, 'secuencia': pasos})

    def _vertical(self, p_ini, p_fin, paso_mm, nombre, bajo=False):
        """Pasos verticales (misma orientación) de la pose TCP p_ini a p_fin, IK encadenada desde la última postura.
        Con `bajo`, el último paso se trata como el último de la bajada de agarre."""
        ref, pasos, zmin = list(self.c.q), [], 1e9
        from irb120_control.celda_profinet.retiro_vision import _pasos_z
        poses = _pasos_z(p_ini, p_fin, paso_mm)
        for i, p in enumerate(poses, 1):
            nom = f'{nombre} paso {i}'
            qs = _ik(p, ref, nom)
            ref = qs
            qs, zt = (self.c.paso_bajo if bajo and i == len(poses) else self.c.paso)(qs, nombre=nom)
            pasos.append({'q': qs})
            zmin = min(zmin, zt)
        return pasos, zmin

    def _pose_en(self, dz_corner):
        """Pose TCP de agarre desplazada en Z (dz respecto de la altura de agarre)."""
        ag = self.objetivo['agarre']
        return [*ag[:2], ag[2] + dz_corner, *ag[3:]]

    def aprox(self, x, y, yaw):
        desc = (f'caja X={x:g} Y={y:g} yaw={yaw:g}°, inclinación {self.ag.inclinacion_deg:g}°, '
                f'yaw TCP {self.ag.yaw_tcp_deg:g}°')
        q, zt = self.c.paso(self.plan['aproximar'][0], nombre='aprox')
        pasos = ([self.pinza(self.abrir)] if self.pinza and self.abrir is not None else []) + \
                [{'q': q, 'registrar': f'{self.prefijo}_aprox'}]
        self.añadir('aprox', pasos, zt, f'RETIRO 1 aprox: dedos a {self.aprox_mm:g} mm sobre la tapa, {desc}'
                    + ('. Abre la pinza antes' if self.pinza else ''))

    def bajar(self):
        from irb120_control.celda_profinet.retiro_vision import _pasos_z
        poses = _pasos_z(self.objetivo['aprox'], self.objetivo['agarre'], self.paso_mm)
        n = len(poses)
        for i, (pose_tcp, qb) in enumerate(zip(poses, self.plan['bajar']), 1):
            nom = f'bajar {i}/{n}'
            qb, zt = self.c.paso_bajo(qb, nom) if i == n else self.c.paso(qb, nombre=nom)
            zc = self.z_ag + (pose_tcp[2] - self.objetivo['agarre'][2])
            self.añadir(f'bajar{i:02d}', [{'q': qb, 'registrar': f'{self.prefijo}_z{zc:.0f}'}], zt,
                        f'RETIRO 2 bajar {i}/{n}: esquina de los dedos a Z={zc:.0f} mm. Si el paso ANTERIOR rozó, escribe «no»')

    def cerrar_pinza(self):
        if self.pinza and self.cerrar is not None:
            self.añadir('cerrar', [self.pinza(self.cerrar)], 1e9,
                        f'RETIRO 3 cerrar la pinza ({self.senal} = {self.cerrar}); el robot no se mueve')

    @property
    def pose_seguridad(self):
        return self._pose_en(self.z_seg - self.z_ag)

    def subir(self):
        pasos, zmin = self._vertical(self.objetivo['agarre'], self.pose_seguridad, self.paso_subir_mm, 'subir')
        self.añadir('subir', pasos, zmin, f'RETIRO 4 subir en vertical hasta Z={self.z_seg:g} mm (esquina de los dedos)')

    def devolver(self, soltar_mm):
        """Deja la caja donde estaba: baja hasta agarre + soltar_mm, abre la pinza y sube vacía."""
        p_soltar = self._pose_en(float(soltar_mm))
        pasos, zmin = self._vertical(self.pose_seguridad, p_soltar, PASO_DEVOLVER_MM, 'devolver', bajo=True)
        self.añadir('devolver', pasos, zmin, f'RETIRO 5 devolver: baja en vertical hasta {soltar_mm:g} mm sobre la altura '
                    f'de agarre (la caja pudo resbalar; no aplastarla contra la cinta)')
        self.añadir('soltar', [self.pinza(self.abrir)], 1e9, f'RETIRO 6 soltar: abre la pinza ({self.senal} = {self.abrir}); '
                    'el robot no se mueve')
        pasos, zmin = self._vertical(p_soltar, self.pose_seguridad, self.paso_subir_mm, 'subir_vacia')
        self.añadir('subir_vacia', pasos, zmin, f'RETIRO 7 subir sin caja en vertical hasta Z={self.z_seg:g} mm')

    def posturas_finales(self, celda, avisos):
        """dejar / fuera_de_zona (posturas articulares fijas del YAML; se parten en tramos de ≤25°)."""
        posturas = celda.get('posturas') or {}
        rec = celda.get('recipiente') or {}
        if rec.get('punta_mm'):
            # 16/12: recipiente por PUNTO con la muñeca quieta (J4..J6 como al agarrar)
            from irb120_vision import ruta_recipiente as RR
            if not (self.pinza and self.abrir is not None):
                raise ErrorPropuesta('sin señal de pinza no se puede soltar en el recipiente')
            try:
                self.props += RR.proponer_punto(self.c.q, rec, z_cinta=self.z_cinta, pinza_abrir=self.pinza(self.abrir),
                                                prefijo=f'{self.prefijo}_{self.sello}', punta_mm=self.c.punta_mm)
            except RR.ErrorRuta as exc:
                raise ErrorPropuesta(f'ruta al recipiente: {exc}')
            return
        if posturas.get('sobre_dejar') is not None and posturas.get('dejar') is not None:
            # 15/12: recipiente MÁS BAJO que la cinta: ir alto a sobre_dejar, bajar en vertical, soltar, subir y al reposo
            from irb120_vision import ruta_recipiente as RR
            if not (self.pinza and self.abrir is not None):
                raise ErrorPropuesta('sin señal de pinza no se puede soltar en el recipiente')
            try:
                for prop in RR.proponer(self.c.q, posturas, z_cinta=self.z_cinta, pinza_abrir=self.pinza(self.abrir),
                                        prefijo=f'{self.prefijo}_{self.sello}', punta_mm=self.c.punta_mm):
                    self.props.append(prop)
            except RR.ErrorRuta as exc:
                raise ErrorPropuesta(f'ruta al recipiente: {exc}')
            return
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
            for k, qi in enumerate(_interpolar(self.c.q, q_obj), 1):
                qi, zt = self.c.paso(qi, nombre=f'{etapa} tramo {k}')
                pasos.append({'q': qi})
                zmin = min(zmin, zt)
            if etapa == 'dejar' and self.pinza and self.abrir is not None:
                pasos.append(self.pinza(self.abrir))
            self.añadir(etapa, pasos, zmin, f'RETIRO 5 {titulo}'
                        + (': abre la pinza al llegar' if etapa == 'dejar' and self.pinza else ''))


def _poner_partidas(props, q0):
    """«partida» = postura desde la que sale cada propuesta: q0 la primera (si se conoce) y después la última q anterior."""
    ultima = None if q0 is None else _redondear(q0)
    for p in props:
        if ultima is not None:
            p['partida'] = list(ultima)
        qs = [s['q'] for s in p['secuencia'] if 'q' in s]
        if qs:
            ultima = _redondear(qs[-1])


def _generar(x, y, yaw, *, z_cinta=295., z_tapa=345., lado=None, largo=None, ancho=None, aprox_mm=25., paso_mm=5., z_seguridad=None,
             margen_cinta=10., q_previa=None, cfg=None, celda=None, senal=None, cerrar_con=None, pausa_s=1.,
             prefijo='ret', sello=None, paso_subir_mm=20., punta_mm=168., avisos=None, devolver=False,
             soltar_mm=SOLTAR_MM, giro_tcp=None, q_ref=None):
    """→ (propuestas, agarre elegido). Ver `proponer`."""
    from irb120_control.celda_profinet.retiro_vision import planificar
    avisos = avisos if avisos is not None else []
    celda = celda if celda is not None else {}
    cfg = cfg if cfg is not None else PC.ConfigAgarre()
    senal, cerrar, abrir, pinza = _pinza_de(celda, senal, cerrar_con, pausa_s, avisos)
    if devolver and not (pinza and abrir is not None):
        raise ErrorPropuesta('--devolver necesita la señal de la pinza (--senal o pinza.senal del YAML) para abrirla')
    if q_previa is None:
        avisos.append('sin --q-previa: el salto desde la postura actual NO se verifica aquí (mover_cola lo vuelve a validar)')
    q_ref = list(q_previa) if q_previa is not None else list(q_ref) if q_ref is not None else Q_REFERENCIA
    pose, ag, objetivo, plan = _objetivo_y_plan(x, y, yaw, cfg, aprox_mm, z_cinta=z_cinta, z_tapa=z_tapa, lado=lado, largo=largo,
                                                ancho=ancho, q_ref=q_ref, q_previa=q_previa, giro_tcp=giro_tcp, paso_mm=paso_mm)
    z_seg = float(z_seguridad) if z_seguridad is not None else z_tapa + aprox_mm
    e = _Etapas(pose=pose, ag=ag, objetivo=objetivo, cfg=cfg, plan=plan, prefijo=prefijo,
                sello=sello or datetime.now().strftime('%d%H%M%S'), z_cinta=z_cinta, z_seg=z_seg, aprox_mm=aprox_mm,
                paso_mm=paso_mm, paso_subir_mm=paso_subir_mm, punta_mm=punta_mm, pinza=pinza, abrir=abrir,
                cerrar=cerrar, senal=senal,
                c=Constructor(list(q_previa) if q_previa is not None else None, z_cinta + margen_cinta, punta_mm))
    if ag.aviso:
        avisos.append(ag.aviso)
    e.aprox(x, y, yaw)
    e.bajar()
    e.cerrar_pinza()
    e.subir()
    if devolver:
        e.devolver(soltar_mm)
    else:
        e.posturas_finales(celda, avisos)
    ids = [p['id'] for p in e.props]
    if len(set(ids)) != len(ids):
        raise ErrorPropuesta('ids repetidos')
    _poner_partidas(e.props, q_previa)
    return e.props, ag


def proponer(x, y, yaw, **kw):
    """→ lista de propuestas (dict listos para JSON). ErrorPropuesta si algo falla. `avisos` recibe mensajes.
    Parámetros: z_cinta, z_tapa, lado (o largo y ancho: ancho = la dimensión que cierran los dedos), aprox_mm, paso_mm, z_seguridad, margen_cinta, q_previa, cfg, celda, senal,
    cerrar_con, pausa_s, prefijo, sello, paso_subir_mm, punta_mm, avisos, devolver, soltar_mm, giro_tcp (si se da, solo
    el giro equivalente cuyo yaw TCP es ese: el de la verificación), q_ref (referencia de la IK cuando no hay q_previa:
    la agarre se calcula desde la postura de la verificación, que es donde estará el brazo; no se valida ni se anota)."""
    return _generar(x, y, yaw, **kw)[0]


# --- Inclinación común a verificación y agarre --------------------------------------

def _aprox_verificacion(x, y, yaw, cfg, verif_mm, resto, excluir=()):
    """→ (q_verif, yaw TCP) de la aproximación en alto con esa inclinación (referencia del IK: Q_REFERENCIA)."""
    _, ag, objetivo = _objetivo(x, y, yaw, cfg, verif_mm, z_cinta=resto.get('z_cinta', 295.),
                                z_tapa=resto.get('z_tapa', 345.), lado=resto.get('lado'), largo=resto.get('largo'),
                                ancho=resto.get('ancho'), q_ref=Q_REFERENCIA, excluir=excluir)
    return _redondear(_ik(objetivo['aprox'], Q_REFERENCIA, 'verificación')), ag.yaw_tcp_deg


Q_REPOSO = [0., 0., 0., 0., 0., 0.]   # donde espera el brazo entre cajas: el recorrido del giro se mide desde aquí
TOL_ENTRADA_DEG = 5.                  # giros cuya entrada difiere menos que esto de la mejor cuentan como «misma entrada»


def _entrada_deg(q, x, y):
    """Ángulo (°) entre la dirección horizontal por la que entra la pinza (eje z de la herramienta, FK) y la radial base→caja."""
    from irb120_control.panel.verificacion import fk_matriz
    z = fk_matriz(list(q), 'brida')[:3, 2]
    if math.hypot(z[0], z[1]) < 1e-9:
        return 0.
    return abs(_dif360(math.degrees(math.atan2(z[1], z[0])), math.degrees(math.atan2(y, x))))


def _recorrido(q, ref=Q_REPOSO):
    return sum(abs(a - b) for a, b in zip(q, ref))


def _menor_recorrido(validos, x, y):
    """15/12: entre los giros equivalentes con IK y bajada válidas, los que entran por la mejor dirección (± TOL_ENTRADA_DEG) y,
    de ellos, el de menor recorrido articular desde Q_REPOSO hasta la verificación. Con el cubo en X 552 Y 101,5 el primero
    (yaw TCP −1,2°) giraba la muñeca ~174° (J4 −104°, J6 −70°) y el de 180° solo ~6° (J4 +76°, J6 −70°): misma entrada y
    misma pinza (simétrica). No depende de la postura actual: verificación (B) y agarre (C) eligen el mismo."""
    ent = [_entrada_deg(v[1], x, y) for v in validos]
    mejor = min(ent)
    cand = [v for v, e in zip(validos, ent) if e <= mejor + TOL_ENTRADA_DEG]
    return min(cand, key=lambda v: _recorrido(v[1]))


def _comun(x, y, yaw, *, cfg, celda, aprox_mm, verif_mm=VERIF_MM, **resto):
    """→ (inclinación, q_verif, q_aprox, yaw TCP). Ver `inclinacion_comun`."""
    resto = {k: v for k, v in resto.items() if k not in CLAVES_PROPIAS}
    motivos = []
    for inc in cfg.inclinaciones_deg:
        cfg_i = _con(cfg, inclinaciones_deg=(inc,))
        excluir, validos = [], []          # giros equivalentes cuya bajada no sirve: se prueba el siguiente
        while len(excluir) < 4:
            giro = None
            try:
                q_verif, giro = _aprox_verificacion(x, y, yaw, cfg_i, verif_mm, resto, excluir)
                props, ag = _generar(x, y, yaw, cfg=cfg_i, celda=celda, aprox_mm=aprox_mm, q_previa=q_verif,
                                     giro_tcp=giro, avisos=[], **resto)
            except ErrorPropuesta as exc:
                motivos.append(f'{inc:g}°: {exc}')
                if giro is None:           # ni la verificación tiene giro posible: no hay más que probar
                    break
                excluir.append(giro)
                continue
            q_aprox = [s['q'] for s in props[0]['secuencia'] if 'q' in s][-1]
            validos.append((inc, q_verif, q_aprox, giro))
            excluir.append(giro)            # 15/12: se siguen probando los demás giros para elegir el que menos mueve
        if validos:
            return _menor_recorrido(validos, x, y)
    raise ErrorPropuesta(f'ninguna inclinación sirve a la vez para la verificación a {verif_mm:g} mm y el agarre a '
                         f'{aprox_mm:g} mm (con saltos ≤ {M.SALTO_MAX_DEG:g}°): ' + '; '.join(motivos))


def inclinacion_comun(x, y, yaw, *, cfg, celda, aprox_mm, verif_mm=VERIF_MM, **resto_de_alturas):
    """→ (inclinación, q_verif, q_aprox): la PRIMERA inclinación de cfg.inclinaciones_deg para la que existen la
    aproximación a `verif_mm` y, encadenada desde ella (q_previa = q_verif), la secuencia completa a `aprox_mm`, con
    todos los saltos válidos y el mismo giro equivalente de la caja. No depende de la postura previa del usuario.
    ErrorPropuesta si ninguna sirve."""
    return _comun(x, y, yaw, cfg=cfg, celda=celda, aprox_mm=aprox_mm, verif_mm=verif_mm, **resto_de_alturas)[:3]


# --- Postura inicial ------------------------------------------------------------------

def ultima_postura(ruta):
    """→ (fecha, id, q) de la última postura MEDIDA en cola_resultados.jsonl: los `ejes` de la fila (llegada, lectura o
    «no llegó») o, en una secuencia terminada, los de su último paso. Si lo último fue un error o una interrupción sin
    lectura, el brazo pudo quedar a medio tramo: ErrorPropuesta, nunca una postura más vieja."""
    ruta = Path(ruta)
    if not ruta.exists():
        raise ErrorPropuesta(f'no existe {ruta} (--resultados)')
    filas = []
    for linea in ruta.read_text(encoding='utf-8').splitlines():
        try:
            filas.append(json.loads(linea))
        except ValueError:
            continue
    for fila in reversed(filas):
        if not isinstance(fila, dict):
            continue
        if M.seis_numeros(fila.get('ejes')):
            return fila.get('fecha', '?'), fila.get('id', '?'), _redondear(fila['ejes'])
        if fila.get('resultado') in ('error', 'interrumpida'):
            raise ErrorPropuesta(f'lo último de la cola ({fila.get("id")}, {fila.get("fecha")}) quedó en «{fila["resultado"]}» sin postura '
                                 'medida: agrega {"id": "...", "leer": "..."} a la cola y vuelve a proponer')
        medidos = [h['ejes'] for h in fila.get('hechos') or [] if isinstance(h, dict) and M.seis_numeros(h.get('ejes'))]
        if medidos:
            return fila.get('fecha', '?'), fila.get('id', '?'), _redondear(medidos[-1])
    raise ErrorPropuesta(f'{ruta} no tiene ninguna llegada ni lectura con ejes')


def ultima_pinza(ruta, senal):
    """Último valor de `senal` escrito por la cola según cola_resultados.jsonl, o None si no consta."""
    valor = None
    for linea in Path(ruta).read_text(encoding='utf-8').splitlines():
        try:
            fila = json.loads(linea)
        except ValueError:
            continue
        if not isinstance(fila, dict):
            continue
        leida = fila.get('pinza_leida')          # 15/12: lectura real de la salida (otra persona pudo abrirla o cerrarla)
        if isinstance(leida, dict) and leida.get('senal') == senal:
            valor = leida.get('valor')
        hechos = fila.get('hechos') or []
        for h in hechos:
            pz = h.get('pinza') if isinstance(h, dict) else None
            if isinstance(pz, dict) and pz.get('senal') == senal:
                valor = pz.get('valor')
        if not hechos and fila.get('resultado') == 'escrita' and fila.get('leido') in (0, 1):
            valor = fila['leido']        # 16/12: formato viejo de una orden de pinza suelta (sin «hechos»): vale lo leído
    return valor


def _revisar_caja_agarrada(a, celda):
    """Con --desde-ultima: si la cola dejó la pinza cerrada, abrirla al aproximar soltaría la caja en el aire."""
    if not a.desde_ultima or a.pinza_vacia:
        return
    pz = celda.get('pinza') or {}
    senal, cerrar = a.senal or pz.get('senal'), a.cerrar_con if a.cerrar_con is not None else pz.get('valor_cerrar')
    if senal and cerrar is not None and ultima_pinza(_ruta_resultados(a), senal) == cerrar:
        raise ErrorPropuesta(f'la cola dejó la pinza CERRADA ({senal} = {cerrar}): puede tener la caja, y la aproximación la abre '
                             'en el aire. Si a la vista está vacía, repite con --pinza-vacia')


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


def anteponer_traslado(props, desde, piso=400., maximo=29., punta_mm=168.):
    """13/12: agrega al comienzo de la aproximación un traslado articular desde la postura `desde` (p. ej. la posición
    inicial, todo en 0) hasta el primer q, en tramos <= `maximo` grados y con la punta siempre sobre `piso` mm. La pinza
    (si hay paso de abrir) se abre antes del traslado. La partida de la aproximación pasa a ser `desde`. Devuelve el
    número de tramos añadidos."""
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
    aprox['partida'] = _redondear(desde)
    aprox['nota'] += f' Antes: traslado desde {list(desde)} en {len(tramos) + 1} tramos.'
    return len(tramos)


# --- Línea de órdenes -----------------------------------------------------------------

def _argumentos(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--x', type=float, required=True, help='X de la caja en base_link (mm)')
    ap.add_argument('--y', type=float, required=True, help='Y de la caja en base_link (mm)')
    ap.add_argument('--yaw', type=float, required=True, help='giro de la caja (°)')
    ap.add_argument('--q-previa', type=float, nargs=6, metavar=('J1', 'J2', 'J3', 'J4', 'J5', 'J6'),
                    help='postura actual del brazo (°): valida el primer tramo y descarta giros que saltarían')
    ap.add_argument('--desde-ultima', action='store_true',
                    help='parte de la última postura medida en cola_resultados.jsonl: en alto (--aprox-mm >= 60) hace de --desde; en el agarre, de --q-previa')
    ap.add_argument('--resultados', type=Path, help='cola_resultados.jsonl (por defecto junto al --perfil)')
    ap.add_argument('--perfil', type=Path, help='perfil.yaml con la sección agarre (por defecto salidas/vision/sesion_cw)')
    ap.add_argument('--celda', type=Path, help='celda_profinet.yaml (por defecto el del paquete irb120_control)')
    ap.add_argument('--senal', help='DO de la pinza (por defecto pinza.senal del YAML)')
    ap.add_argument('--cerrar-con', type=int, choices=(0, 1), help='valor que cierra (por defecto pinza.valor_cerrar)')
    ap.add_argument('--inclinar-sobre-dedos', choices=('si', 'no'), help='sustituye agarre.inclinar_sobre_dedos del perfil')
    ap.add_argument('--profundidad-mm', type=float, help='15/12: cuánto bajo la tapa agarran los dedos (por defecto el del perfil)')
    ap.add_argument('--inclinacion', type=float, help='una sola inclinación (°) en vez de la común a verificación y agarre')
    ap.add_argument('--z-cinta', type=float, help='Z de la cinta (mm); por defecto cinta_z_mm del perfil')
    ap.add_argument('--z-tapa', type=float, help='Z de la tapa (mm); por defecto z-cinta + alto de la caja del perfil (cajas:)')
    ap.add_argument('--lado', type=float, help='lado de una caja cuadrada (mm); por defecto la del perfil')
    ap.add_argument('--largo', type=float, help='largo de la caja (mm, a lo largo del yaw)')
    ap.add_argument('--ancho', type=float, help='ancho (mm) en la dirección de cierre de los dedos; si no cabe y el largo sí, se cierra sobre el largo')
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
    ap.add_argument('--devolver', action='store_true',
                    help='tras subir: devolver la caja a su sitio (devolver, soltar, subir_vacia) en vez de dejar/fuera_de_zona')
    ap.add_argument('--pinza-vacia', action='store_true',
                    help='con --desde-ultima: el operador VIO la pinza vacía aunque la cola la dejó cerrada')
    ap.add_argument('--varilla-z', type=float, metavar='H',
                    help='altura Z (base_link, mm, MEDIDA) de la varilla de la guarda: holgura < 5 mm con la pinza rechaza')
    ap.add_argument('--sin-varilla', action='store_true', help='la varilla ya no está: no se comprueba')
    ap.add_argument('--soltar-mm', type=float, default=SOLTAR_MM,
                    help='--devolver baja hasta la altura de agarre + esto (mm; la caja pudo resbalar)')
    return ap.parse_args(argv)


def _revisar_combinaciones(a):
    if a.desde is not None and a.q_previa is not None:
        raise ErrorPropuesta('--desde y --q-previa son incompatibles: --desde antepone un traslado, --q-previa dice dónde está el brazo')
    if a.desde_ultima and (a.desde is not None or a.q_previa is not None):
        raise ErrorPropuesta('--desde-ultima es incompatible con --desde y --q-previa')
    if a.devolver and a.solo_aprox:
        raise ErrorPropuesta('--devolver es incompatible con --solo-aprox (la devolución viene después de agarrar)')
    if a.varilla_z is not None and a.sin_varilla:
        raise ErrorPropuesta('--varilla-z y --sin-varilla son incompatibles')
    if a.soltar_mm < 0:
        raise ErrorPropuesta('--soltar-mm no puede ser negativo')


def _ruta_resultados(a):
    if a.resultados:
        return a.resultados
    perfil = _ruta_perfil(a.perfil)
    if perfil is None:
        raise ErrorPropuesta('--desde-ultima no encuentra cola_resultados.jsonl: indica --perfil o --resultados')
    return perfil.parent / M.RESULTADOS


def _postura_previa(a):
    """→ q_previa (o None) según --q-previa o --desde-ultima (imprime la usada)."""
    if not a.desde_ultima:
        return a.q_previa
    fecha, ident, q = ultima_postura(_ruta_resultados(a))
    print(f'--desde-ultima: postura de {ident} ({fecha}): {q}', file=sys.stderr)
    return q


def z_cinta_de(perfil):
    """Z de la cinta (mm) según cinta_z_mm del perfil; sin la clave, 295 (perfiles anteriores al 15/12)."""
    datos = yaml.safe_load(Path(perfil).read_text(encoding='utf-8')) or {} if perfil is not None else {}
    return float(datos.get('cinta_z_mm', 295.))


def medidas_caja(perfil, z_cinta, z_tapa=None, lado=None, largo=None, ancho=None):
    """→ (z_tapa, largo, ancho, texto): la caja del perfil (cajas:, la primera; sin sección, el cubo de 50) con --lado,
    --largo y --ancho encima; z_tapa = z_cinta + alto salvo que se dé."""
    datos = yaml.safe_load(Path(perfil).read_text(encoding='utf-8')) or {} if perfil is not None else {}
    caja = PC.cajas_desde_perfil(datos)[0]
    L, A, alto = caja.dims
    if lado is not None:
        L = A = float(lado)
    L, A = (float(largo) if largo is not None else L), (float(ancho) if ancho is not None else A)
    tapa = float(z_tapa) if z_tapa is not None else z_cinta + alto
    origen = '--z-tapa' if z_tapa is not None else f'cinta {z_cinta:g} + alto {alto:g} de «{caja.nombre}»'
    return tapa, L, A, f'tapa a Z={tapa:g} mm ({origen}); base {L:g} × {A:g} mm (ancho = cierre de los dedos)'


def _configurar_agarre(a, avisos):
    cfg = cargar_agarre(a.perfil, avisos)
    if a.inclinar_sobre_dedos:
        cfg = _con(cfg, inclinar_sobre_dedos=a.inclinar_sobre_dedos == 'si')
    if a.inclinacion is not None:
        cfg = _con(cfg, inclinaciones_deg=(a.inclinacion,))
    if a.profundidad_mm is not None:
        if not 15. <= a.profundidad_mm <= 65.:
            raise ErrorPropuesta('--profundidad-mm fuera de 15–65')
        cfg = _con(cfg, profundidad_mm=float(a.profundidad_mm))
    return cfg


def _aplicar_ajuste(a, cfg, avisos):
    """Suma el ajuste lateral guardado para la inclinación (si hay) a desfase_dedos_mm[1] e imprime cuál usa."""
    from irb120_vision import ajuste_lateral as A
    if len(cfg.inclinaciones_deg) != 1:
        return cfg
    inc, perfil = cfg.inclinaciones_deg[0], _ruta_perfil(a.perfil)
    valor = A.desfase_definitivo(A.ruta_ajuste(perfil), inc) if perfil is not None else None
    if valor is None:
        if round(inc) == 75:
            avisos.append('sin ajuste lateral guardado para 75°: el desfase 1,71 mm se midió a 30° y no se ha comprobado a 75° '
                          '(centra con vision-ajuste-lateral tras la verificación en alto)')
        return cfg
    dx, dy = cfg.desfase_dedos_mm
    print(f'ajuste lateral guardado para {inc:g}°: {valor:+.3f} mm en y de la herramienta '
          f'(desfase_dedos_mm[1] {dy:g} → {dy + valor:g})', file=sys.stderr)
    return _con(cfg, desfase_dedos_mm=(dx, dy + valor))


def _revisar_varilla(a, props, inclinacion, avisos):
    """Holgura pinza–varilla en todo el recorrido. Con altura medida < 5 mm rechaza; sin medir y con inclinación >= 45°
    solo deja escribir la verificación en alto."""
    from irb120_vision import varilla as V
    if a.sin_varilla:
        return
    qs = V.qs_de_propuestas(props)
    if a.varilla_z is not None:
        h, _ = V.holgura_recorrido(qs, a.varilla_z)
        print(f'holgura pinza–varilla (Z={a.varilla_z:g} medida): {h:.1f} mm (mínimo {V.HOLGURA_MIN_MM:g})', file=sys.stderr)
        if h < V.HOLGURA_MIN_MM:
            raise ErrorPropuesta(f'la pinza pasa a {h:.1f} mm de la varilla (< {V.HOLGURA_MIN_MM:g} mm)')
        return
    if abs(inclinacion) < PC.INCLINACION_C_DEG:
        return
    h, _ = V.holgura_recorrido(qs, V.VARILLA_Z_ESTIMADA_MM)
    avisos.append(f'varilla a Z={V.VARILLA_Z_ESTIMADA_MM:g} ESTIMADA por foto, NO medida: holgura de ensayo {h:.1f} mm; mide su altura '
                  'y usa --varilla-z H (o --sin-varilla si la quitaron)')
    if a.escribir and not a.solo_aprox and h < V.HOLGURA_ESTIMADA_MM:
        raise ErrorPropuesta(f'con la pinza inclinada >= 45° y la varilla solo ESTIMADA la holgura es {h:.1f} mm (< {V.HOLGURA_ESTIMADA_MM:g}): '
                             'no se escriben las bajadas sin la altura MEDIDA; mídela y usa --varilla-z H (o --sin-varilla). '
                             'Solo se puede escribir la verificación (--solo-aprox)')


def _elegir_inclinacion(a, cfg, celda, resto):
    """Sin --inclinacion: la común a verificación y agarre → (cfg con una sola inclinación, giro TCP, referencia de la IK)."""
    if a.inclinacion is not None:
        return cfg, None, None
    ref_mm = APROX_AGARRE_MM if a.aprox_mm >= VERIF_MM else a.aprox_mm
    inc, q_verif, q_aprox, giro = _comun(a.x, a.y, a.yaw, cfg=cfg, celda=celda, aprox_mm=ref_mm, **resto)
    print(f'inclinación común a verificación ({VERIF_MM:g} mm) y agarre ({ref_mm:g} mm): {inc:g}°, yaw TCP {giro:g}°',
          file=sys.stderr)
    # el agarre parte de donde dejó al brazo la verificación; la verificación misma, de la referencia fija
    return _con(cfg, inclinaciones_deg=(inc,)), giro, (q_verif if a.aprox_mm < VERIF_MM else None)


def main(argv=None):
    a = _argumentos(argv)
    avisos = []
    try:
        _revisar_combinaciones(a)
        q_previa = _postura_previa(a)
        if a.desde_ultima and a.aprox_mm >= VERIF_MM:      # en alto: traslado por tramos; el agarre exige venir de la verificación
            a.desde, q_previa = q_previa, None
        celda = cargar_celda(a.celda)
        a.z_cinta = a.z_cinta if a.z_cinta is not None else z_cinta_de(_ruta_perfil(a.perfil))
        a.z_tapa, a.largo, a.ancho, texto = medidas_caja(_ruta_perfil(a.perfil), a.z_cinta, a.z_tapa, a.lado, a.largo, a.ancho)
        print(texto, file=sys.stderr)
        _revisar_caja_agarrada(a, celda)
        cfg = _configurar_agarre(a, avisos)
        resto = dict(z_cinta=a.z_cinta, z_tapa=a.z_tapa, largo=a.largo, ancho=a.ancho, paso_mm=a.paso_mm, z_seguridad=a.z_seguridad,
                     margen_cinta=a.margen_cinta, senal=a.senal, cerrar_con=a.cerrar_con, pausa_s=a.pausa_s,
                     devolver=a.devolver, soltar_mm=a.soltar_mm)
        cfg, giro, q_ref = _elegir_inclinacion(a, cfg, celda, resto)
        cfg = _aplicar_ajuste(a, cfg, avisos)
        props = proponer(a.x, a.y, a.yaw, aprox_mm=a.aprox_mm, q_previa=q_previa, cfg=cfg, celda=celda,
                         prefijo=a.prefijo, avisos=avisos, giro_tcp=giro, q_ref=q_ref, **resto)
        if a.desde is not None:
            anteponer_traslado(props, a.desde, piso=a.z_tapa + 40.)
        if a.solo_aprox:
            props = props[:1]
        _revisar_varilla(a, props, cfg.inclinaciones_deg[0], avisos)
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
