"""Modelo visual real del IRB 120 para el gemelo web: la cadena del URDF del Hito 1 y sus mallas STL (solo lectura).

`cargar_modelo()` lee `irb120_hito1/urdf/irb120.urdf` y devuelve, como JSON, los eslabones (malla de cada uno), las
juntas (origen xyz/rpy, eje, límites) y el montaje de la pinza SMC MHZ2-20S (el panel de RViz la monta en el marco de
tool0, sin origen propio: `panel/vista.py::montar_pinza`). `matrices(q)` encadena la misma cadena con numpy y es lo que
usan las pruebas contra `fk_matriz`; el navegador repite la cuenta con estos mismos números.
Solo se sirven las mallas de una lista blanca (`MALLAS`).
"""
import math
import pathlib
import xml.etree.ElementTree as ET

RAIZ_PAQUETE = pathlib.Path(__file__).resolve().parents[2]            # .../irb120_control (donde está meshes/)
MALLA_PINZA = RAIZ_PAQUETE / 'meshes' / 'pinza_mhz2_20s.stl'
PUNTA_PINZA_M = 0.168
TCP_Z_M = 0.15


def _hito1():
    from irb120_conexion.rutas import PROJECT
    return pathlib.Path(PROJECT) / 'ros2_ws' / 'src' / 'irb120_hito1'


def urdf_ruta():
    return _hito1() / 'urdf' / 'irb120.urdf'


def mallas_permitidas():
    """{nombre sin extensión: ruta} de las únicas mallas que sirve el tablero."""
    visual = _hito1() / 'meshes' / 'visual'
    permitidas = {n: visual / f'{n}.stl' for n in ('base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'tool0')}
    permitidas['pinza_mhz2_20s'] = MALLA_PINZA
    return permitidas


def _nums(texto, n, defecto):
    try:
        v = [float(t) for t in (texto or '').split()]
    except ValueError:
        v = []
    return v if len(v) == n else list(defecto)


def cargar_modelo():
    """Cadena del URDF: {'base', 'eslabones': {nombre: {malla, color}}, 'juntas': [...], 'pinza': {...}} (rad, m)."""
    raiz = ET.parse(urdf_ruta()).getroot()
    colores = {}
    for m in raiz.findall('material'):
        c = m.find('color')
        colores[m.get('name')] = _nums(c.get('rgba') if c is not None else None, 4, (.7, .7, .7, 1))
    eslabones = {}
    for link in raiz.findall('link'):
        malla = link.find('./visual/geometry/mesh')
        if malla is None or link.get('name') == 'gripper_link':      # la pinza genérica se cambia por la MHZ2-20S
            continue
        mat = link.find('./visual/material')
        eslabones[link.get('name')] = {'malla': pathlib.PurePosixPath(malla.get('filename')).stem,
                                       'material': mat.get('name') if mat is not None else None,
                                       'color': colores.get(mat.get('name') if mat is not None else None)}
    juntas = []
    for j in raiz.findall('joint'):
        o = j.find('origin')
        lim = j.find('limit')
        juntas.append({'nombre': j.get('name'), 'tipo': j.get('type'), 'padre': j.find('parent').get('link'), 'hijo': j.find('child').get('link'),
                       'xyz': _nums(o.get('xyz') if o is not None else None, 3, (0, 0, 0)),
                       'rpy': _nums(o.get('rpy') if o is not None else None, 3, (0, 0, 0)),
                       'eje': _nums(j.find('axis').get('xyz') if j.find('axis') is not None else None, 3, (0, 0, 1)),
                       'limite': [float(lim.get('lower')), float(lim.get('upper'))] if lim is not None and lim.get('lower') else None})
    return {'base': 'base_link', 'eslabones': eslabones, 'juntas': juntas,
            'moviles': [j['nombre'] for j in juntas if j['tipo'] == 'revolute'],
            'pinza': {'malla': 'pinza_mhz2_20s', 'padre': 'tool0', 'xyz': [0.0, 0.0, 0.0], 'rpy': [0.0, 0.0, 0.0],
                      'punta_z': PUNTA_PINZA_M, 'tcp_z': TCP_Z_M, 'dedos_y': True},
            'unidades': 'm'}


def _rot_rpy(r, p, y):
    import numpy as np
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _rot_eje(eje, q):
    import numpy as np
    k = np.array(eje, float)
    k = k / (np.linalg.norm(k) or 1.)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * (K @ K)


def matrices(q, modelo=None):
    """{nombre de eslabón: matriz 4×4 base→eslabón} con la cadena del URDF para los ángulos q (rad) de las juntas móviles."""
    import numpy as np
    modelo = modelo or cargar_modelo()
    T = {modelo['base']: np.eye(4)}
    angulos = dict(zip(modelo['moviles'], (float(v) for v in q), strict=True))
    for j in modelo['juntas']:
        A = np.eye(4)
        A[:3, :3] = _rot_rpy(*j['rpy'])
        A[:3, 3] = j['xyz']
        B = np.eye(4)
        B[:3, :3] = _rot_eje(j['eje'], angulos.get(j['nombre'], 0.))
        T[j['hijo']] = T[j['padre']] @ A @ B
    return T


def malla_bytes(nombre):
    """Contenido del STL de la lista blanca o None (nombre desconocido o archivo ausente)."""
    try:
        ruta = mallas_permitidas().get(nombre)
        return ruta.read_bytes() if ruta and ruta.is_file() else None
    except OSError:
        return None
