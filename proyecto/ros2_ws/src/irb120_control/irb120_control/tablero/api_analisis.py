"""API de análisis del tablero (SOLO LECTURA, nada mueve el robot): transformadas, matemática, trayectorias, plan y validación.

  GET /api/transformadas[?x=&y=&yaw=]      cadena cámara → base → caja → TCP → IK con la sesión real de la visión
  GET /api/transformadas/png?id=T_bk[&oscuro=1]   imagen LaTeX de una matriz de la cadena
  GET /api/matematica?grupo=cinematica|jacobiano|lspb|dinamica&q=J1,..,J6[&qf=..&vel=..&qd=..&qdd=..]
  GET /api/matematica/png?grupo=..&q=..&i=N[&oscuro=1]   PNG del bloque N
  GET /api/trayectorias                    biblioteca (salidas/trayectorias; si está vacía, la del checkout principal)
  GET /api/trayectoria?nombre=ARCHIVO      puntos de una trayectoria
  GET /api/plan?nombre=ARCHIVO&velocidad=30[&q=J1,..,J6]   planifica y evalúa las reglas (solo análisis)
  GET /api/validacion                      tablas y figuras del Hito 3 (hito3/resultados)
  GET /api/validacion/figura?nombre=X.png · /api/validacion/detalle?tabla=fk&fila=N

Las funciones son puras (reciben el estado del tablero como dict); `responder` es el único punto de entrada HTTP.
matplotlib falta en el Python de ROS 2: entonces la matemática/PNG se calcula en /usr/bin/python3 (subproceso, con caché).
"""
import base64
import json
import math
import os
import pathlib
import subprocess
import sys
import threading
from collections import OrderedDict
from urllib.parse import parse_qs, urlparse

import numpy as np

PY_ESTUDIO = os.environ.get('IRB120_PY_ESTUDIO', '/usr/bin/python3')
MAX_PUNTOS_SERIE = 700
GRUPOS = ('cinematica', 'jacobiano', 'lspb', 'dinamica')
NOMBRES_J = ('J1', 'J2', 'J3', 'J4', 'J5', 'J6')


# ------------------------------------------------------------------ utilidades

class Cache:
    """LRU pequeña con un candado por clave: dos peticiones iguales calculan una sola vez."""

    def __init__(self, maximo=64):
        self.maximo, self._d, self._cand, self._g = maximo, OrderedDict(), {}, threading.Lock()

    def obtener(self, clave, fn):
        with self._g:
            if clave in self._d:
                self._d.move_to_end(clave)
                return self._d[clave]
            cand = self._cand.setdefault(clave, threading.Lock())
        with cand:
            with self._g:
                if clave in self._d:
                    return self._d[clave]
            valor = fn()
            with self._g:
                self._d[clave] = valor
                while len(self._d) > self.maximo:
                    self._d.popitem(last=False)
                self._cand.pop(clave, None)
            return valor


CACHE = Cache()


class ErrorApi(Exception):
    def __init__(self, mensaje, codigo=400):
        super().__init__(mensaje)
        self.codigo = codigo


def limpio(x):
    """Estructura JSON segura: arrays → listas, NaN/inf → None, numpy escalares → float/int."""
    if isinstance(x, np.ndarray):
        return limpio(x.tolist())
    if isinstance(x, dict):
        return {str(k): limpio(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [limpio(v) for v in x]
    if isinstance(x, (np.floating, float)):
        return float(x) if math.isfinite(x) else None
    if isinstance(x, np.integer):
        return int(x)
    if isinstance(x, np.bool_):
        return bool(x)
    return x


def vec6(texto, defecto=None, nombre='q'):
    if texto is None or texto == '':
        return None if defecto is None else list(defecto)
    try:
        v = [float(p) for p in str(texto).split(',')]
    except ValueError:
        raise ErrorApi(f'{nombre}: se esperan 6 números separados por comas.')
    if len(v) != 6 or not all(math.isfinite(a) for a in v):
        raise ErrorApi(f'{nombre}: se esperan 6 números finitos separados por comas.')
    return v


def numero(texto, defecto, minimo=None, maximo=None, nombre='valor'):
    if texto is None or texto == '':
        return defecto
    try:
        v = float(texto)
    except ValueError:
        raise ErrorApi(f'{nombre}: no es un número.')
    if not math.isfinite(v) or (minimo is not None and v < minimo) or (maximo is not None and v > maximo):
        raise ErrorApi(f'{nombre}: fuera de rango.')
    return v


def raiz_proyecto():
    try:
        from irb120_conexion.rutas import PROJECT
        return pathlib.Path(PROJECT)
    except Exception:
        return pathlib.Path(__file__).resolve().parents[5]


def raiz_principal():
    """Checkout principal si el tablero corre en un worktree (.claude/worktrees/X/proyecto), o None."""
    p = raiz_proyecto().resolve()
    partes = p.parts
    if '.claude' in partes:
        i = partes.index('.claude')
        c = pathlib.Path(*partes[:i]) / 'proyecto'
        if c.is_dir() and c.resolve() != p:
            return c
    return None


def estado_de(tablero):
    if tablero is None:
        return {}
    try:
        with tablero.cond:
            return tablero._estado or {}
    except Exception:
        return {}


def q_medida(estado):
    q = ((estado or {}).get('robot') or {}).get('q_deg')
    if q and len(q) == 6:
        return [float(v) for v in q]
    return None


# ------------------------------------------------------------------ matemática (necesita matplotlib en matematica.py)

def _matplotlib_ok():
    try:
        import matplotlib  # noqa: F401
        return True
    except Exception:
        return False


def _bloque_dict(b):
    return {'titulo': b.titulo, 'latex': b.latex, 'explicacion': b.explicacion}


def _numerico_matematica(grupo, q, extra):
    from irb120_control.analisis.modelo import hito2
    h = hito2()
    dh = h['dh']
    qr = np.deg2rad(np.asarray(q, float))
    mm = lambda T: np.concatenate([np.concatenate([T[:3, :3], T[:3, 3:] * 1000.], axis=1), T[3:]], axis=0)
    if grupo == 'cinematica':
        tabla, A, T = [], [], np.eye(4)
        for i, (p, qi) in enumerate(zip(dh.DH_PARAMETERS, q), 1):
            off = float(np.rad2deg(p.theta_offset_rad))
            tabla.append({'i': i, 'a_mm': p.a_m * 1000, 'alpha_deg': float(np.rad2deg(p.alpha_rad)), 'd_mm': p.d_m * 1000,
                          'offset_deg': off, 'theta_deg': float(qi) + off})
            M = dh.dh_transform(float(qr[i - 1]), p)
            A.append(mm(M))
            T = T @ M
        return {'dh': tabla, 'A': A, 'T06': mm(dh.forward_kinematics(qr)), 'T_tcp': mm(dh.forward_kinematics_tcp(qr)),
                'T6_tcp': mm(dh.tcp_transform()), 'q_deg': list(q)}
    if grupo == 'jacobiano':
        J = h['jacobian'].geometric_jacobian(qr)
        sig = np.linalg.svd(J, compute_uv=False)
        smin = float(sig[-1])
        estado = 'ok' if smin >= 0.04 else ('aviso' if smin >= 0.02 else 'falla')
        return {'J': J, 'sigma': sig, 'sigma_min': smin, 'kappa': None if smin == 0 else float(sig[0] / smin),
                'det': float(np.linalg.det(J)), 'estado': estado, 'aviso': 0.04, 'bloqueo': 0.02, 'q_deg': list(q)}
    if grupo == 'lspb':
        lspb = h['lspb']
        vmax, amax = lspb.default_limits(float(extra['vel']) / 100.)
        tr = lspb.plan_lspb(qr, np.deg2rad(np.asarray(extra['qf'], float)), vmax, amax)
        return {'tb': float(tr.tb), 'tf': float(tr.tf), 'V_deg_s': np.rad2deg(tr.cruise_velocity),
                'a_deg_s2': np.rad2deg(tr.blend_acceleration), 'q0': list(q), 'qf': list(extra['qf']), 'vel_pct': extra['vel']}
    if grupo == 'dinamica':
        dy = h['dynamics']
        qd, qdd = np.deg2rad(np.asarray(extra['qd'], float)), np.deg2rad(np.asarray(extra['qdd'], float))
        M, c, g = dy.mass_matrix(qr), dy.coriolis_vector(qr, qd), dy.gravity_vector(qr)
        return {'M': M, 'coriolis': c, 'gravedad': g, 'inercia': M @ qdd, 'tau': M @ qdd + c + g, 'q_deg': list(q)}
    raise ErrorApi('grupo desconocido')


def _calc_matematica(grupo, q, extra):
    from irb120_control.estudio import matematica as M
    if grupo == 'cinematica':
        bl = M.bloques_cinematica(q)
    elif grupo == 'jacobiano':
        bl = M.bloques_jacobiano(q)
    elif grupo == 'lspb':
        bl = M.bloques_lspb(q, extra['qf'], extra['vel'])
    elif grupo == 'dinamica':
        bl = M.bloques_dinamica(q, extra['qd'], extra['qdd'])
    else:
        raise ErrorApi('grupo desconocido')
    return limpio({'grupo': grupo, 'q': list(q), 'bloques': [_bloque_dict(b) for b in bl],
                   'numerico': _numerico_matematica(grupo, q, extra), 'latex_real': bool(M.usar_latex())})


def _calc_png(latex, oscuro):
    from irb120_control.estudio import matematica as M
    return M.png_bytes_bloque(M.Bloque('', latex, ''), oscuro=bool(oscuro))


def _subproceso(trabajo):
    src = pathlib.Path(__file__).resolve().parents[3]
    rutas = [str(src)] + [str(src.parent / n) for n in ('irb120_conexion', 'irb120_vision') if (src.parent / n).is_dir()]
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', MPLBACKEND='Agg',
               PYTHONPATH=os.pathsep.join(rutas + ([os.environ['PYTHONPATH']] if os.environ.get('PYTHONPATH') else [])))
    env.pop('XMODIFIERS', None)
    try:
        r = subprocess.run([PY_ESTUDIO, '-m', 'irb120_control.tablero.api_analisis', '--trabajo', json.dumps(trabajo)],
                           capture_output=True, text=True, timeout=120, env=env)
    except (OSError, subprocess.TimeoutExpired) as e:
        raise ErrorApi(f'no se pudo calcular la matemática ({type(e).__name__})', 503)
    if r.returncode != 0:
        raise ErrorApi('falló el cálculo de la matemática: ' + (r.stderr or '').strip()[-300:], 503)
    return json.loads(r.stdout)


def matematica(grupo, q, extra):
    if grupo not in GRUPOS:
        raise ErrorApi('grupo debe ser ' + ', '.join(GRUPOS))
    clave = ('mat', grupo, tuple(round(v, 4) for v in q), json.dumps(extra, sort_keys=True))

    def f():
        if _matplotlib_ok():
            return _calc_matematica(grupo, q, extra)
        return _subproceso({'modo': 'matematica', 'grupo': grupo, 'q': q, 'extra': extra})
    return CACHE.obtener(clave, f)


def png_latex(latex, oscuro=False):
    def f():
        if _matplotlib_ok():
            return _calc_png(latex, oscuro)
        return base64.b64decode(_subproceso({'modo': 'png', 'latex': latex, 'oscuro': bool(oscuro)})['png'])
    return CACHE.obtener(('png', latex, bool(oscuro)), f)


def _extra_matematica(grupo, q, p):
    if grupo == 'lspb':
        qf = vec6(p.get('qf'), [0.] * 6, 'qf')
        if max(abs(a - b) for a, b in zip(q, qf)) < 1e-6:
            qf = [v + 10. for v in q]
        return {'qf': qf, 'vel': numero(p.get('vel'), 30., 1., 100., 'vel')}
    if grupo == 'dinamica':
        return {'qd': vec6(p.get('qd'), [0.] * 6, 'qd'), 'qdd': vec6(p.get('qdd'), [0.] * 6, 'qdd')}
    return {}


# ------------------------------------------------------------------ transformadas

def _sesion(tablero):
    s = (getattr(tablero, 'mesa', None) or {}).get('sesion') if tablero is not None else None
    if s:
        return pathlib.Path(s)
    return raiz_proyecto() / 'salidas' / 'vision' / 'sesion_cw'


def _cargar_sesion(sesion):
    import yaml
    from irb120_vision.calib_robot import cargar_camara
    from irb120_vision.cinta_base import CalibracionCinta
    from irb120_vision.pose_caja import ConfigAgarre
    try:
        perfil = yaml.safe_load((sesion / 'perfil.yaml').read_text(encoding='utf-8')) or {}
        cam = cargar_camara(sesion / 'camara_robot.yaml')
        calib = CalibracionCinta.cargar(sesion / 'cinta_base.yaml')
        rec = yaml.safe_load((sesion / 'recuadro_cw.yaml').read_text(encoding='utf-8')) or {}
    except (OSError, ValueError, KeyError, TypeError) as e:
        raise ErrorApi(f'sesión de la visión incompleta en {sesion}: {type(e).__name__}: {e}', 503)
    return cam, calib, ConfigAgarre.desde_perfil(perfil), rec


def _firma_sesion(sesion):
    firma = []
    for n in ('perfil.yaml', 'camara_robot.yaml', 'cinta_base.yaml', 'recuadro_cw.yaml'):
        try:
            firma.append(os.stat(sesion / n).st_mtime_ns)
        except OSError:
            firma.append(0)
    return tuple(firma)


SIGNIFICADO = {
    'T_cb': ('ᶜT_b', 'base → cámara', 'Calibración extrínseca de la cámara (eye-to-hand): lleva coordenadas de base_link al marco óptico de la '
             'cámara (x derecha, y abajo, z hacia la escena). Sale de camara_robot.yaml (rvec, tvec); mm.'),
    'T_bc': ('ᵇT_c', 'cámara → base', 'Pose de la cámara en la base: la inversa [Rᵀ | −Rᵀt] de ᶜT_b. Su columna de traslación es el centro óptico.'),
    'T_bk': ('ᵇT_k', 'caja → base', 'Pose de la caja vista por la cámara: traslación al centro de la caja y giro Rz(yaw) del contorno '
             '(el yaw es módulo 90° en un cubo). El píxel de la tapa se corta con el plano Z de la tapa.'),
    'T_btcp': ('ᵇT_tcp', 'TCP → base', 'Pose del TCP (150 mm) para agarrar la caja: la pose de agarre (x, y, z, roll, pitch, yaw) con la '
               'inclinación de la pinza y el desfase de los dedos. Es la entrada de la cinemática inversa.'),
    'T_ktcp': ('ᵏT_tcp', 'TCP → caja', 'Agarre visto desde la caja: (ᵇT_k)⁻¹ · ᵇT_tcp. No depende de dónde esté la caja, solo del giro '
               'elegido entre los equivalentes de un cubo.'),
}


def _latex_matriz(clave, T):
    simb = {'T_cb': '{}^{c}T_{b}', 'T_bc': '{}^{b}T_{c}', 'T_bk': '{}^{b}T_{k}', 'T_btcp': '{}^{b}T_{\\mathrm{tcp}}',
            'T_ktcp': '{}^{k}T_{\\mathrm{tcp}}'}[clave]
    filas = r' \\ '.join(' & '.join(f'{(0.0 if abs(v) < 5e-4 else v):.3f}' for v in fila) for fila in np.asarray(T))
    return simb + r'=\begin{bmatrix} ' + filas + r' \end{bmatrix}'


def _pose_caja(estado, tablero, calib, cam, rec, x=None, y=None, yaw=None):
    """(PoseCaja, fuente, detalle). Prioridad: a mano > visión en vivo > último escaneo del diario > ejemplo marcado."""
    from irb120_vision.pose_caja import PoseCaja
    z_tapa_def = float(calib.z_cinta_mm) + 50.
    if x is not None and y is not None:
        return PoseCaja('caja', (50., 50., 50.), (x, y, z_tapa_def - 25.), z_tapa_def, yaw or 0., 90, 1., False, 'manual'), 'manual', 'ingresada a mano'
    pose = ((estado or {}).get('camara') or {}).get('pose')
    if pose and pose.get('x') is not None:
        dims = tuple(float(v) for v in (pose.get('dims') or (50., 50., 50.)))
        zt = float(pose.get('z_tapa', z_tapa_def))
        zc = float(pose.get('z', zt - dims[2] / 2.))
        return (PoseCaja('caja', dims, (float(pose['x']), float(pose['y']), zc), zt, float(pose.get('yaw', 0.)),
                         int(pose.get('modulo', 90)), float(pose.get('iou', 1.)), bool(pose.get('estimado', False)), 'vivo'),
                'vivo', 'pose actual de la visión CW')
    try:
        esc = list(tablero.diario.escaneos)
    except Exception:
        esc = []
    for e in reversed(esc):
        p = (e or {}).get('pose')
        if p and p.get('x') is not None and p.get('y') is not None:
            zt = float(p.get('z_tapa') or z_tapa_def)
            return (PoseCaja('caja', (50., 50., 50.), (float(p['x']), float(p['y']), zt - 25.), zt, float(p.get('yaw') or 0.), 90, 1.,
                             False, 'diario'), 'diario', f"último escaneo del diario (nº {e.get('n', '?')})")
    import numpy as _np
    from irb120_vision import transformadas as TR
    poli = _np.asarray(rec.get('poligono_px') or [[320, 240]], float)
    uv = poli.mean(axis=0)
    p = TR.punto_en_plano(cam, uv, z_tapa_def)
    return (PoseCaja('caja', (50., 50., 50.), (float(p[0]), float(p[1]), z_tapa_def - 25.), z_tapa_def, 0., 90, 1., False, 'ejemplo'),
            'ejemplo', 'EJEMPLO: caja en el centro del recuadro (no hay pose de la visión ni del diario)')


def transformadas(tablero, x=None, y=None, yaw=None):
    estado = estado_de(tablero)
    sesion = _sesion(tablero)
    from irb120_vision import transformadas as TR
    clave = ('cargar', str(sesion), _firma_sesion(sesion))
    cam, calib, cfg, rec = CACHE.obtener(clave, lambda: _cargar_sesion(sesion))
    pose, fuente, detalle = _pose_caja(estado, tablero, calib, cam, rec, x, y, yaw)
    alto = float(pose.dims_mm[2])
    uv = TR.proyectar(cam, [pose.centro_base_mm[0], pose.centro_base_mm[1], pose.z_tapa_mm])
    firma = ('cadena', str(sesion), _firma_sesion(sesion), tuple(round(float(v), 2) for v in (*pose.centro_base_mm, pose.z_tapa_mm,
                                                                                                pose.yaw_deg, alto)))

    def f():
        c = TR.cadena(cam, uv, pose.z_tapa_mm, alto, pose.yaw_deg, cfg, cfg.referencia_grados, pose_caja=pose)
        ag = c['agarre']
        mats = []
        for k, T in (('T_cb', c['T_cam_base']), ('T_bc', c['T_base_cam']), ('T_bk', c['T_base_caja']),
                     ('T_btcp', c['T_base_tcp']), ('T_ktcp', c['T_caja_tcp'])):
            simb, sentido, texto = SIGNIFICADO[k]
            mats.append({'id': k, 'simbolo': simb, 'sentido': sentido, 'significado': texto, 'unidades': 'mm', 'matriz': T,
                         'latex': _latex_matriz(k, T)})
        Tbc = c['T_base_cam']
        return limpio({
            'matrices': mats,
            'caja': {'centro_mm': list(pose.centro_base_mm), 'z_tapa_mm': pose.z_tapa_mm, 'dims_mm': list(pose.dims_mm),
                     'yaw_deg': pose.yaw_deg, 'modulo_yaw': pose.modulo_yaw, 'uv_px': c['uv']},
            'fuente': fuente, 'detalle': detalle, 'ejemplo': fuente == 'ejemplo',
            'agarre': {'pose': list(ag.pose_agarre), 'inclinacion_deg': ag.inclinacion_deg},
            'ik': {'q_deg': c['q'], 'ok': c['q'] is not None, 'motivo': c['motivo_ik'], 'error_fk_mm': c['error_fk_mm'],
                   'error_fk_deg': c['error_fk_deg']},
            'rayo': {'origen_mm': c['rayo'][0], 'direccion': c['rayo'][1], 'p_tapa_mm': c['p_tapa'],
                     'reproyeccion_px': c['reproyeccion_px']},
            'camara': {'f_px': float(cam.K[0, 0]), 'centro_optico_px': [float(cam.K[0, 2]), float(cam.K[1, 2])],
                       'centro_en_base_mm': Tbc[:3, 3], 'rms_px': float(getattr(cam, 'rms_px', 0.)), 'K': cam.K},
            'consistencia_homografia_mm': {'cinta': TR.consistencia_homografia(cam, calib, calib.z_cinta_mm),
                                           'a_50mm': TR.consistencia_homografia(cam, calib, calib.z_cinta_mm + 50.)},
            'sesion': str(sesion),
            'comprobaciones': {'inv_ok': float(np.abs(c['T_base_cam'] @ c['T_cam_base'] - np.eye(4)).max())},
        })
    res = dict(CACHE.obtener(firma, f))
    res['t'] = estado.get('t')
    res['clave'] = hash(firma) & 0xffffffff
    return res


# ------------------------------------------------------------------ trayectorias y plan

def carpetas_trayectorias():
    """[(carpeta, origen)] en orden de preferencia: la del checkout que corre y, si está vacía, la principal."""
    cand = [(raiz_proyecto() / 'salidas' / 'trayectorias', 'este checkout')]
    pr = raiz_principal()
    if pr is not None:
        cand.append((pr / 'salidas' / 'trayectorias', 'checkout principal (solo lectura)'))
    return cand


def _carpeta_trayectorias():
    for c, origen in carpetas_trayectorias():
        if c.is_dir() and any(c.glob('*.json')):
            return c, origen
    return carpetas_trayectorias()[0]


def lista_trayectorias():
    from irb120_control.estudio import biblioteca
    from irb120_control.trayectorias.reglas import TOLERANCIAS
    carpeta, origen = _carpeta_trayectorias()
    return {'carpeta': str(carpeta), 'origen': origen, 'tolerancias': tolerancias_dict(TOLERANCIAS),
            'trayectorias': [{'archivo': e.ruta.name, 'numero': e.numero, 'nombre': e.nombre, 'puntos': e.puntos,
                              'etiqueta': biblioteca.etiqueta(e)} for e in biblioteca.listar(carpeta)]}


def _abrir_trayectoria(nombre):
    from irb120_control.trayectorias import Trayectoria
    carpeta, _ = _carpeta_trayectorias()
    if not nombre or os.path.basename(nombre) != nombre:
        raise ErrorApi('nombre de trayectoria inválido')
    if not nombre.endswith('.json'):
        nombre += '.json'
    ruta = carpeta / nombre
    if not ruta.is_file():
        raise ErrorApi(f'no existe la trayectoria {nombre}', 404)
    try:
        return Trayectoria.cargar(ruta), ruta
    except (ValueError, OSError) as e:
        raise ErrorApi(f'trayectoria ilegible: {e}', 422)


def trayectoria(nombre):
    tray, ruta = _abrir_trayectoria(nombre)
    return limpio({'archivo': ruta.name, **tray.to_dict()})


def _submuestrear(n, maximo=MAX_PUNTOS_SERIE):
    return np.arange(n) if n <= maximo else np.unique(np.linspace(0, n - 1, maximo).round().astype(int))


def tolerancias_dict(tol):
    from dataclasses import asdict
    return asdict(tol)


def plan(nombre, velocidad, q_inicio, origen_q):
    from irb120_control.estudio.datos import concatenar
    from irb120_control.trayectorias import planificar
    from irb120_control.trayectorias.reglas import tau_ref
    tray, ruta = _abrir_trayectoria(nombre)
    clave = ('plan', ruta.name, ruta.stat().st_mtime_ns, float(velocidad), tuple(round(v, 3) for v in q_inicio))

    def f():
        try:
            pl = planificar(tray, q_inicio, velocidad)
        except ValueError as e:
            raise ErrorApi(str(e), 422)
        datos = concatenar(pl)
        tramos = []
        for tr in pl.tramos:
            ev = tr.opciones.get(tr.tipo) if tr.opciones else None
            reglas = [r.to_dict() for r in (ev.reglas if ev else [])]
            tramos.append({'indice': tr.indice, 'desde': tr.desde, 'hasta': tr.hasta, 'tipo': tr.tipo, 'motivo': tr.motivo, 'ok': tr.ok,
                           'duracion_s': ev.duracion_s if ev else 0., 'reglas': reglas, 'sugerencias': tr.sugerencias,
                           'q0': tr.q0, 'qf': tr.qf,
                           'opciones': {k: {'factible': o.factible, 'duracion_s': o.duracion_s,
                                            'peor': ('falla' if o.fallas() else 'aviso' if o.avisos() else 'ok')}
                                        for k, o in (tr.opciones or {}).items()}})
        series = None
        if datos is not None:
            idx = _submuestrear(len(datos['t']))
            tr_ = lambda a: [np.asarray(a)[idx, j] for j in range(6)]
            series = {'t': np.asarray(datos['t'])[idx], 'q': tr_(datos['q']), 'qd': tr_(datos['qd']), 'qdd': tr_(datos['qdd']),
                      'tau': tr_(datos['tau']), 'sigma': np.asarray(datos['sigma'])[idx], 'cond': np.asarray(datos['cond'])[idx],
                      'cortes': [{'t': t, 'nombre': n} for t, n in datos['cortes']], 'duracion_s': datos['duracion'],
                      'muestras': int(len(datos['t']))}
        return limpio({'archivo': ruta.name, 'nombre': tray.nombre, 'ok': pl.ok, 'resumen': pl.resumen, 'duracion_s': pl.duracion_s,
                       'velocidad_pct': float(velocidad), 'q_inicio': q_inicio, 'origen_q': origen_q, 'tramos': tramos,
                       'series': series, 'tolerancias': tolerancias_dict(pl.tolerancias), 'tau_ref': tau_ref(),
                       'puntos': [p.to_dict() for p in tray.puntos], 'q_puntos': pl.q_puntos, 'solo_analisis': True})
    return CACHE.obtener(clave, f)


# ------------------------------------------------------------------ validación (Hito 3)

def _modelo_validacion():
    from irb120_control.estudio.validacion_datos import Modelo, descubrir_carpeta
    carpeta = descubrir_carpeta()
    if not (carpeta / 'resultados').is_dir() and raiz_principal() is not None:
        alt = raiz_principal() / 'hito3'
        if (alt / 'resultados').is_dir():
            carpeta = alt
    return Modelo(carpeta), carpeta


def validacion():
    m, carpeta = _modelo_validacion()
    est, niv = m.resumen()
    tablas = {}
    from irb120_control.estudio.validacion_datos import ORDEN
    for k in ORDEN:
        t = m.tablas[k]
        tablas[k] = {'titulo': t.titulo, 'columnas': [c[0] for c in t.columnas],
                     'filas': [{'id': f.id, 'caso': f.caso, 'celdas': f.celdas, 'estado': f.estado, 'nivel': f.nivel} for f in t.filas],
                     'figuras': [p.name for p in t.figuras]}
    return limpio({'carpeta': str(carpeta), 'hay_datos': m.hay_datos, 'estados': est, 'niveles': niv, 'orden': list(ORDEN),
                   'tablas': tablas, 'solo_lectura': True})


def validacion_detalle(tabla, fila):
    m, _ = _modelo_validacion()
    t = m.tablas.get(tabla)
    if t is None or not 0 <= fila < len(t.filas):
        raise ErrorApi('fila inexistente', 404)
    return {'texto': m.detalle(t.filas[fila])}


def validacion_figura(nombre):
    m, _ = _modelo_validacion()
    for t in m.tablas.values():
        for p in t.figuras:
            if p.name == nombre:
                return p.read_bytes()
    raise ErrorApi('figura inexistente', 404)


# ------------------------------------------------------------------ enrutado HTTP

def _json(obj):
    return 200, json.dumps(limpio(obj), separators=(',', ':'), allow_nan=False, default=str).encode('utf-8'), 'application/json'


def responder(tablero, url):
    """(código, cuerpo bytes, tipo) de una petición GET /api/...; nunca lanza."""
    u = urlparse(url)
    p = {k: v[0] for k, v in parse_qs(u.query).items()}
    ruta = u.path.rstrip('/')
    try:
        oscuro = p.get('oscuro') in ('1', 'true')
        if ruta == '/api/transformadas':
            x = numero(p.get('x'), None, -2000, 2000, 'x')
            y = numero(p.get('y'), None, -2000, 2000, 'y')
            return _json(transformadas(tablero, x, y, numero(p.get('yaw'), None, -360, 360, 'yaw')))
        if ruta == '/api/transformadas/png':
            clave = p.get('id', '')
            if clave not in SIGNIFICADO:
                raise ErrorApi('id de matriz inválido')
            mats = {m['id']: m for m in transformadas(tablero, numero(p.get('x'), None), numero(p.get('y'), None),
                                                      numero(p.get('yaw'), None))['matrices']}
            return 200, png_latex(mats[clave]['latex'], oscuro), 'image/png'
        if ruta in ('/api/matematica', '/api/matematica/png'):
            grupo = p.get('grupo', 'cinematica')
            q = vec6(p.get('q'), None, 'q') or q_medida(estado_de(tablero)) or [0.] * 6
            extra = _extra_matematica(grupo, q, p)
            res = matematica(grupo, q, extra)
            if ruta == '/api/matematica/png':
                try:
                    i = int(p.get('i', '0'))
                    latex = res['bloques'][i]['latex']
                except (ValueError, IndexError):
                    raise ErrorApi('bloque inexistente', 404)
                return 200, png_latex(latex, oscuro), 'image/png'
            return _json({**res, 'origen_q': 'ingresada' if p.get('q') else ('medida' if q_medida(estado_de(tablero)) else 'cero')})
        if ruta == '/api/trayectorias':
            return _json(lista_trayectorias())
        if ruta == '/api/trayectoria':
            return _json(trayectoria(p.get('nombre', '')))
        if ruta == '/api/plan':
            q = vec6(p.get('q'), None, 'q')
            origen = 'ingresada'
            if q is None:
                q = q_medida(estado_de(tablero))
                origen = 'medida'
            if q is None:
                tray, _ = _abrir_trayectoria(p.get('nombre', ''))
                primero = next((pt.q for pt in tray.puntos if pt.q is not None), None)
                q, origen = (list(primero), 'primer punto') if primero else ([0.] * 6, 'cero')
            return _json(plan(p.get('nombre', ''), numero(p.get('velocidad'), 30., 1., 100., 'velocidad'), q, origen))
        if ruta == '/api/validacion':
            return _json(validacion())
        if ruta == '/api/validacion/detalle':
            return _json(validacion_detalle(p.get('tabla', ''), int(numero(p.get('fila'), -1, -1, 100000, 'fila'))))
        if ruta == '/api/validacion/figura':
            return 200, validacion_figura(p.get('nombre', '')), 'image/png'
        raise ErrorApi('ruta /api desconocida', 404)
    except ErrorApi as e:
        return e.codigo, json.dumps({'error': str(e)}, ensure_ascii=False).encode('utf-8'), 'application/json'
    except ImportError as e:
        return 503, json.dumps({'error': f'falta un módulo en este Python: {e}'}, ensure_ascii=False).encode('utf-8'), 'application/json'
    except Exception as e:                                  # un cálculo raro no debe tumbar el tablero
        return 500, json.dumps({'error': f'{type(e).__name__}: {e}'}, ensure_ascii=False).encode('utf-8'), 'application/json'


# ------------------------------------------------------------------ trabajador (subproceso con matplotlib)

def _main(argv=None):
    import argparse
    a = argparse.ArgumentParser()
    a.add_argument('--trabajo', required=True)
    t = json.loads(a.parse_args(argv).trabajo)
    if t['modo'] == 'matematica':
        sys.stdout.write(json.dumps(_calc_matematica(t['grupo'], t['q'], t['extra'])))
    elif t['modo'] == 'png':
        sys.stdout.write(json.dumps({'png': base64.b64encode(_calc_png(t['latex'], t.get('oscuro'))).decode('ascii')}))
    else:
        raise SystemExit('modo desconocido')


if __name__ == '__main__':
    _main()
