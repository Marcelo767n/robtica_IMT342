"""Marcadores de RViz para la caja detectada, la celda y la cámara de CW.

La geometría vive en funciones puras (listas de `Marca`, sin ROS: se prueban sin rclpy); `a_marker_array`,
`mensaje_tf` y compañía importan ROS solo al construir el mensaje. Todo en base_link, metros.
"""
from dataclasses import dataclass, field
import math
import unicodedata

import numpy as np

TOPICO_OBJETO = '/irb120/vision/objeto'
TOPICO_ESCENA = '/irb120/vision/escena'
TOPICO_IMAGEN_ANOTADA = '/irb120/vision/imagen_anotada'
TOPICO_TF_STATIC = '/irb120/control/tf_static'
MARCO_BASE, MARCO_CAMARA = 'base_link', 'camara_cw'

# Constantes de visualization_msgs/Marker (fijas por la definición del mensaje)
ARROW, CUBE, SPHERE, CYLINDER, LINE_STRIP, LINE_LIST, TEXT, MALLA, TRIANGULOS = 0, 1, 2, 3, 4, 5, 9, 10, 11
ADD, DELETE, DELETEALL = 0, 2, 3

VIDA_S = 1.0                 # lifetime de cada marcador: si el nodo muere, la caja desaparece sola
EDAD_VIEJA_S = 0.5           # medida más vieja: se dibuja gris translúcida
EDAD_BORRAR_S = 1.0          # más vieja: se borra
ESPESOR_PLACA_MM, LARGO_PLACA_MM, SEPARACION_PLACAS_MM, ANCHO_PLACA_MM = 10., 90., 60., 20.
GROSOR_CINTA_MM, MARGEN_MESA_MM = 40., 40.

COLORES_CAJA = {'negro': (0.05, 0.05, 0.05, 1.), 'blanco': (0.97, 0.97, 0.97, 1.), 'no_seguro': (1., 0.85, 0.05, 1.)}
GRIS_VIEJO = (0.55, 0.55, 0.55, 0.35)
VERDE, ROJO = (0.1, 0.8, 0.2, 0.45), (0.9, 0.1, 0.1, 0.45)
ARUCO_VISTO, ARUCO_NO_VISTO = (0.1, 0.85, 0.25, 0.9), (0.6, 0.6, 0.6, 0.8)
ESPESOR_ARUCO_MM = 1.


@dataclass
class Marca:
    """Descripción neutra de un Marker (metros)."""
    ns: str
    id: int
    tipo: int = CUBE
    accion: int = ADD
    pos: tuple = (0., 0., 0.)
    quat: tuple = (0., 0., 0., 1.)
    escala: tuple = (1., 1., 1.)
    color: tuple = (1., 1., 1., 1.)
    puntos: list = field(default_factory=list)
    texto: str = ''
    malla: str = ''
    vida_s: float = 0.


# --- Álgebra mínima ------------------------------------------------------------------

def cuaternion_desde_matriz(R):
    """(x, y, z, w) de una rotación 3x3 (método de Shepperd)."""
    R = np.asarray(R, float)
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1) * 2
        q = ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4)
    elif R[0, 0] >= R[1, 1] and R[0, 0] >= R[2, 2]:
        s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = (s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    elif R[1, 1] >= R[2, 2]:
        s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = ((R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    else:
        s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4, (R[1, 0] - R[0, 1]) / s)
    n = math.sqrt(sum(v * v for v in q))
    return tuple(float(v / n) for v in q)


def matriz_desde_cuaternion(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def cuaternion_yaw(yaw_deg):
    a = math.radians(yaw_deg) / 2
    return (0., 0., math.sin(a), math.cos(a))


def _Rz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.]])


def matriz_rpy(roll, pitch, yaw):
    """R = Rz(yaw) · Ry(pitch) · Rx(roll), grados (convención de publicar_punto / Hito 2)."""
    r, p, y = (math.radians(v) for v in (roll, pitch, yaw))
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    return _Rz(y) @ Ry @ Rx


def _m(v):
    return tuple(float(x) / 1000. for x in v)


def esquinas_base_mm(centro_mm, yaw_deg, dims_mm):
    """8 esquinas (X, Y, Z) en mm: base (z−h/2) y tapa (z+h/2) en el orden (−,−) (−,+) (+,−) (+,+) de cada capa.

    El lado «largo» (dims[0]) va a lo largo de (cos yaw, sin yaw), igual que pose_caja.esquinas_caja."""
    l, a, h = dims_mm
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    out = []
    for dz in (-h / 2, h / 2):
        for sx in (-1, 1):
            for sy in (-1, 1):
                x, y = sx * l / 2, sy * a / 2
                out.append((centro_mm[0] + x * c - y * s, centro_mm[1] + x * s + y * c, centro_mm[2] + dz))
    return out


ARISTAS = ((0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4), (0, 4), (1, 5), (2, 6), (3, 7))


# --- Caja detectada ---------------------------------------------------------------

def edad_pose(inst, ahora):
    """Segundos desde la última pose medida (None si no hay)."""
    s = inst.get('sello_pose')
    return None if s is None else max(0., ahora - s)


def borrar_todo():
    return [Marca('', 0, CUBE, DELETEALL)]


def color_caja(decision, edad_s):
    """Color por decisión estable; gris translúcido si la medida es vieja o aún no hay decisión."""
    if edad_s is not None and edad_s > EDAD_VIEJA_S:
        return GRIS_VIEJO
    return COLORES_CAJA.get(decision, GRIS_VIEJO)


def _color_aristas(decision, edad_s):
    if decision == 'negro' and not (edad_s is not None and edad_s > EDAD_VIEJA_S):
        return (1., 1., 1., 1.)
    return (0.05, 0.05, 0.05, 1.)


def texto_rviz(texto):
    """RViz descuadra el rótulo entero ante un carácter no ASCII: sin acentos ni símbolos."""
    texto = texto.replace('·', '|').replace('°', ' deg').replace('→', '->')
    return unicodedata.normalize('NFKD', texto).encode('ascii', 'ignore').decode()


def texto_caja(inst, pose):
    decision = (inst.get('decision') or {}).get('decision')
    ag, nombre = inst.get('agarre'), pose.nombre
    l1 = f"{(decision or 'MIDIENDO').replace('_', ' ').upper()} · {nombre}"
    x, y, z = pose.centro_base_mm
    lineas = [l1, f'X {x:.0f} Y {y:.0f} Z {z:.0f} mm · giro {pose.yaw_deg:.0f}°']
    if inst.get('calibracion') != 'medida':
        lineas.append('PROVISIONAL')
    if ag is not None and not ag.alcanzable:
        lineas.append('FUERA DE ALCANCE')
    if ag is not None and not ag.cabe_en_pinza:
        lineas.append('NO CABE EN LA PINZA')
    return '\n'.join(lineas)


def malla_pinza():
    """URI de la malla de la pinza SMC MHZ2-20S del equipo, o '' si el paquete irb120_control no está."""
    from importlib.util import find_spec
    from pathlib import Path
    spec = find_spec('irb120_control')
    ruta = Path(spec.origin).resolve().parents[1] / 'meshes' / 'pinza_mhz2_20s.stl' if spec and spec.origin else None
    return f'file://{ruta}' if ruta is not None and ruta.is_file() else ''


def pinza_marcas(agarre, vida_s=VIDA_S, malla=None):
    """Pinza real si está la malla; si no, esquemática en la pose de agarre: dos placas (90 × 10 mm, separadas 60 mm) y un bloque de cuerpo.

    El TCP queda en la punta; z de la herramienta apunta a la pieza, así que las placas y el cuerpo van hacia −z.
    Cierre a lo largo del eje y de la herramienta (el yaw ya alinea x con el lado largo de la caja)."""
    x, y, z, roll, pitch, yaw = agarre.pose_agarre
    R = matriz_rpy(roll, pitch, yaw)
    q = cuaternion_desde_matriz(R)
    color = VERDE if (agarre.alcanzable and agarre.cabe_en_pinza) else ROJO
    malla = malla_pinza() if malla is None else malla
    if malla:   # pinza real (CAD): su origen es la brida, 150 mm detrás del TCP
        brida = np.array([x, y, z]) + R @ np.array([0., 0., -150.])
        return [Marca('pinza', 0, MALLA, ADD, _m(brida), q, (1., 1., 1.), color, vida_s=vida_s, malla=malla)]
    paso = SEPARACION_PLACAS_MM / 2 + ESPESOR_PLACA_MM / 2
    piezas = [((0., -paso, -LARGO_PLACA_MM / 2), (ANCHO_PLACA_MM, ESPESOR_PLACA_MM, LARGO_PLACA_MM)),
              ((0., paso, -LARGO_PLACA_MM / 2), (ANCHO_PLACA_MM, ESPESOR_PLACA_MM, LARGO_PLACA_MM)),
              ((0., 0., -LARGO_PLACA_MM - 10.), (ANCHO_PLACA_MM * 2, SEPARACION_PLACAS_MM + 2 * ESPESOR_PLACA_MM, 20.))]
    marcas = []
    for i, (local, dims) in enumerate(piezas):
        c = np.array([x, y, z]) + R @ np.array(local)
        marcas.append(Marca('pinza', i, CUBE, ADD, _m(c), q, _m(dims), color, vida_s=vida_s))
    return marcas


def marcas_caja(inst, ahora):
    """Lista de `Marca` de la caja detectada; solo DELETEALL si no hay objeto o la medida pasó de 1 s."""
    pose, edad = inst.get('pose'), edad_pose(inst, ahora)
    if pose is None or edad is None or edad > EDAD_BORRAR_S:
        return borrar_todo()
    decision = (inst.get('decision') or {}).get('decision')
    col = color_caja(decision, edad)
    q = cuaternion_yaw(pose.yaw_deg)
    marcas = [Marca('caja', 0, CUBE, ADD, _m(pose.centro_base_mm), q, _m(pose.dims_mm), col, vida_s=VIDA_S)]
    e = esquinas_base_mm(pose.centro_base_mm, pose.yaw_deg, pose.dims_mm)
    pts = [_m(e[i]) for a, b in ARISTAS for i in (a, b)]
    marcas.append(Marca('caja_aristas', 0, LINE_LIST, ADD, escala=(0.003, 0., 0.), color=_color_aristas(decision, edad),
                        puntos=pts, vida_s=VIDA_S))
    arriba = pose.centro_base_mm[2] + pose.dims_mm[2] / 2
    marcas.append(Marca('caja_texto', 0, TEXT, ADD, _m((pose.centro_base_mm[0], pose.centro_base_mm[1], arriba + 70)),
                        escala=(0., 0., 0.03), color=(1., 1., 1., 1.), texto=texto_caja(inst, pose), vida_s=VIDA_S))
    ag = inst.get('agarre')
    if ag is not None:
        bueno = ag.alcanzable and ag.cabe_en_pinza
        marcas.append(Marca('agarre_flecha', 0, ARROW, ADD, escala=(0.006, 0.014, 0.02), color=VERDE[:3] + (0.9,) if bueno else ROJO[:3] + (0.9,),
                            puntos=[_m(ag.pose_aproximacion[:3]), _m(ag.pose_agarre[:3])], vida_s=VIDA_S))
        marcas += pinza_marcas(ag)
    return marcas


# --- Celda: cinta, CW, recuadro, cámara, rótulo ----------------------------------------

def celda_desde_perfil(perfil, poligono_px=None):
    """Puntos en píxeles de `celda:` (cinta_px, cw_px) y el recuadro de detección (cw.poligono_px) del perfil."""
    celda = perfil.get('celda') or {}
    if not isinstance(celda, dict) or set(celda) - {'cinta_px', 'cw_px'}:
        raise ValueError('celda debe ser un mapa con cinta_px y/o cw_px')
    out = {}
    if 'cinta_px' in celda:
        c = celda['cinta_px']
        if not isinstance(c, (list, tuple)) or len(c) != 4 or any(len(p) != 2 for p in c):
            raise ValueError('celda.cinta_px debe tener 4 esquinas [u, v]')
        out['cinta_px'] = [[float(a) for a in p] for p in c]
    if 'cw_px' in celda:
        c = celda['cw_px']
        if not isinstance(c, (list, tuple)) or len(c) != 2:
            raise ValueError('celda.cw_px debe ser [u, v]')
        out['cw_px'] = [float(a) for a in c]
    rec = poligono_px if poligono_px is not None else (perfil.get('cw') or {}).get('poligono_px')
    if rec:
        out['recuadro_px'] = [[float(a) for a in p] for p in rec]
    return out


def _rectangulo(p):
    """(centro, largo, ancho, yaw_rad) del rectángulo orientado que mejor sigue 4 esquinas perimetrales (N, 2)."""
    p = np.asarray(p, float)
    a = (p[1] - p[0] + p[2] - p[3]) / 2
    b = (p[3] - p[0] + p[2] - p[1]) / 2
    return p.mean(0), float(np.hypot(*a)), float(np.hypot(*b)), math.atan2(a[1], a[0])


def etiqueta_calibracion(calib):
    """(texto, color) del rótulo grande de estado de la calibración."""
    if calib.estado != 'medida':
        return 'CALIBRACIÓN PROVISIONAL · NO USAR CON EL ROBOT', (1., 0.1, 0.1, 1.)
    err = calib.errores.get('reserva_mm_max')
    return (f"CALIBRACIÓN MEDIDA · {str(calib.fecha)[:10]} · error de reserva {err:.1f} mm" if err is not None
            else f"CALIBRACIÓN MEDIDA · {str(calib.fecha)[:10]}"), (0.1, 0.85, 0.2, 1.)


def direccion_u(calib):
    """Dirección unitaria (X, Y) de base de +u de la imagen sobre el plano de la cinta."""
    c = calib.resolucion_px[0] / 2, calib.resolucion_px[1] / 2
    d = np.asarray(calib.pixel_a_base([[c[0] + 1, c[1]]]))[0] - np.asarray(calib.pixel_a_base([[c[0], c[1]]]))[0]
    n = float(np.hypot(*d))
    if n < 1e-9:
        raise ValueError('la homografía no tiene dirección u definida')
    return d / n


def tf_camara(calib):
    """(posición m, cuaternión) de camara_cw en base_link: eje óptico hacia abajo, x según +u proyectada al plano XY."""
    x = direccion_u(calib)
    X = np.array([x[0], x[1], 0.])
    Z = np.array([0., 0., -1.])
    Y = np.cross(Z, X)
    R = np.column_stack([X, Y, Z])
    return _m(calib.camara_mm), cuaternion_desde_matriz(R)


def escena_celda(calib, perfil_px):
    """`Marca`s de la celda: cinta, mesa, CW, recuadro de detección, cámara con su campo de visión y el rótulo de calibración.

    perfil_px: {'cinta_px': 4 esquinas, 'cw_px': [u, v], 'recuadro_px': 4 puntos}; sin cinta_px solo se dibuja
    recuadro + cámara + rótulo. Sin mensajes DELETEALL (el tópico lo comparte `brazo vision escena`)."""
    perfil_px = perfil_px or {}
    zc = calib.z_cinta_mm
    marcas = []
    centro_rotulo = np.array([calib.camara_mm[0], calib.camara_mm[1]])
    if perfil_px.get('cinta_px'):
        pts = np.asarray(calib.pixel_a_base(np.asarray(perfil_px['cinta_px'], float)))
        c, largo, ancho, yaw = _rectangulo(pts)
        centro_rotulo = c
        q = cuaternion_yaw(math.degrees(yaw))
        marcas.append(Marca('celda_cinta', 0, CUBE, ADD, _m((c[0], c[1], zc - GROSOR_CINTA_MM / 2)), q,
                            _m((largo, ancho, GROSOR_CINTA_MM)), (0.95, 0.8, 0.1, 1.)))
        contorno = [_m((p[0], p[1], zc + 1.)) for p in pts] + [_m((pts[0][0], pts[0][1], zc + 1.))]
        marcas.append(Marca('celda_cinta_borde', 0, LINE_STRIP, ADD, escala=(0.004, 0., 0.), color=(0.5, 0.35, 0., 1.), puntos=contorno))
        alto_mesa = zc - GROSOR_CINTA_MM
        if alto_mesa > 20.:
            marcas.append(Marca('celda_mesa', 0, CUBE, ADD, _m((c[0], c[1], alto_mesa / 2)), q,
                                _m((largo + 2 * MARGEN_MESA_MM, ancho + 2 * MARGEN_MESA_MM, alto_mesa)), (0.96, 0.96, 0.96, 0.55)))
        if perfil_px.get('cw_px'):
            p = np.asarray(calib.pixel_a_base(np.asarray(perfil_px['cw_px'], float)))
            marcas.append(Marca('celda_cw', 0, CYLINDER, ADD, _m((p[0], p[1], zc + 45.)), (0., 0., 0., 1.), _m((50., 50., 90.)), (0.16, 0.46, 0.92, 0.95)))
            marcas.append(Marca('celda_cw_texto', 0, TEXT, ADD, _m((p[0], p[1], zc + 120.)), escala=(0., 0., 0.04), texto='CW'))
    if perfil_px.get('recuadro_px'):
        pts = np.asarray(calib.pixel_a_base(np.asarray(perfil_px['recuadro_px'], float)))
        lazo = [_m((p[0], p[1], zc + 3.)) for p in pts] + [_m((pts[0][0], pts[0][1], zc + 3.))]
        marcas.append(Marca('celda_recuadro', 0, LINE_STRIP, ADD, escala=(0.004, 0., 0.), color=(0.1, 0.4, 1., 1.), puntos=lazo))
    # cámara y su campo de visión hasta el plano de la cinta
    cam = np.asarray(calib.camara_mm, float)
    qc = tf_camara(calib)[1]
    marcas.append(Marca('celda_camara', 0, CUBE, ADD, _m(cam), qc, _m((60., 40., 35.)), (0.95, 0.72, 0.1, 1.)))
    marcas.append(Marca('celda_camara_texto', 0, TEXT, ADD, _m((cam[0], cam[1], cam[2] + 50.)), escala=(0., 0., 0.03), texto='cámara CW'))
    w, h = calib.resolucion_px
    esq = np.asarray(calib.pixel_a_base([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]]))
    suelo = [(e[0], e[1], zc) for e in esq]
    rayos = [_m(p) for e in suelo for p in (cam, e)]
    marcas.append(Marca('celda_campo', 0, LINE_LIST, ADD, escala=(0.002, 0., 0.), color=(0.3, 0.9, 0.8, 0.7), puntos=rayos))
    marcas.append(Marca('celda_campo', 1, LINE_STRIP, ADD, escala=(0.003, 0., 0.), color=(0.3, 0.9, 0.8, 0.9),
                        puntos=[_m(p) for p in suelo + [suelo[0]]]))
    texto, color = etiqueta_calibracion(calib)
    marcas.append(Marca('celda_rotulo', 0, TEXT, ADD, _m((centro_rotulo[0], centro_rotulo[1], zc + 420.)), escala=(0., 0., 0.04),
                        color=color, texto=texto))
    return marcas


def _normal_placa(E):
    """Normal unitaria (con +Z) del cuadrado de esquinas E (4, 3)."""
    n = np.cross(E[2] - E[0], E[3] - E[1])
    n = n / (np.linalg.norm(n) or 1.)
    return n if n[2] >= 0 else -n


def marcas_aruco(marcadores, usados=()):
    """Placa fina (dos triángulos por cara) en las 4 esquinas 3D de cada ArUco registrado, su borde y su id.

    marcadores: {id: (4, 3) mm en base_link}; usados: ids vistos en la última recalibración (verde; el resto gris)."""
    marcas = []
    for i, E in sorted(marcadores.items()):
        E = np.asarray(E, float).reshape(4, 3)
        n = _normal_placa(E)
        P = [_m(p + n * ESPESOR_ARUCO_MM) for p in E]
        tri = [P[0], P[1], P[2], P[0], P[2], P[3]]
        visto = i in usados
        marcas.append(Marca('aruco_placa', int(i), TRIANGULOS, ADD, escala=(1., 1., 1.), color=ARUCO_VISTO if visto else ARUCO_NO_VISTO,
                            puntos=tri + tri[::-1]))
        marcas.append(Marca('aruco_borde', int(i), LINE_STRIP, ADD, escala=(0.002, 0., 0.), color=(0.05, 0.05, 0.05, 1.), puntos=P + [P[0]]))
        marcas.append(Marca('aruco_id', int(i), TEXT, ADD, _m(E.mean(0) + n * 30.), escala=(0., 0., 0.03),
                            color=(1., 1., 1., 1.) if visto else (0.8, 0.8, 0.8, 1.), texto=f'ID {i}'))
    return marcas


def etiqueta_aruco(estado):
    """(texto, color) del rótulo de la calibración con ArUco: origen, rms, fecha y estado (`estado` = AutoCalibAruco.estado)."""
    est = str(estado.get('estado', ''))
    rms, ultima = estado.get('rms_px'), estado.get('ultima')
    partes = ['ARUCO', f"origen {estado.get('origen', '?')}", 'rms ' + ('-' if rms is None else f'{rms:.2f} px'),
              str(ultima).replace('T', ' ')[:16] if ultima else 'sin recalibrar', est]
    color = (0.1, 0.85, 0.2, 1.) if est == 'ok' else (1., 0.5, 0.05, 1.) if est.startswith('esperando') else (1., 0.1, 0.1, 1.)
    return ' | '.join(partes), color


def escena_aruco(marcadores, estado):
    """Marcas de los ArUco registrados (verdes los de la última recalibración) y el rótulo del estado, sobre ellos."""
    if not marcadores:
        return []
    marcas = marcas_aruco(marcadores, estado.get('calibrados') or ())
    c = np.vstack([np.asarray(E, float).reshape(4, 3) for E in marcadores.values()]).mean(0)
    texto, color = etiqueta_aruco(estado)
    marcas.append(Marca('aruco_estado', 0, TEXT, ADD, _m((c[0], c[1], c[2] + 150.)), escala=(0., 0., 0.03), color=color, texto=texto))
    return marcas


# --- Mensajes ROS (importación perezosa) ------------------------------------------------

def a_marker_array(marcas, marco=MARCO_BASE):
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray
    salida = []
    for k in marcas:
        m = Marker(ns=k.ns, id=k.id, type=k.tipo, action=k.accion)
        m.header.frame_id = marco
        if k.accion == DELETEALL:
            salida.append(m)
            continue
        m.pose.position.x, m.pose.position.y, m.pose.position.z = k.pos
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = k.quat
        m.scale.x, m.scale.y, m.scale.z = k.escala
        m.color.r, m.color.g, m.color.b, m.color.a = k.color
        m.points = [Point(x=p[0], y=p[1], z=p[2]) for p in k.puntos]
        m.mesh_resource = k.malla
        m.text = texto_rviz(k.texto)
        m.scale.x = 0.45 * m.scale.z if k.texto else m.scale.x   # Jazzy: ancho del espacio entre palabras
        if k.vida_s:
            m.lifetime = Duration(sec=int(k.vida_s), nanosec=int((k.vida_s % 1) * 1e9))
        salida.append(m)
    return MarkerArray(markers=salida)


def marcadores_caja(inst, ahora):
    """MarkerArray de la caja detectada (tópico /irb120/vision/objeto); DELETEALL si no hay objeto fresco."""
    return a_marker_array(marcas_caja(inst, ahora))


def marcadores_escena(calib, perfil_px, aruco=None):
    """MarkerArray de la celda para /irb120/vision/escena (TRANSIENT_LOCAL); `aruco` = (marcadores, estado) añade los ArUco."""
    return a_marker_array(escena_celda(calib, perfil_px) + (escena_aruco(*aruco) if aruco else []))


def mensaje_tf(calib, sello=None):
    """tf2_msgs/TFMessage estático base_link → camara_cw."""
    from geometry_msgs.msg import TransformStamped
    from tf2_msgs.msg import TFMessage
    pos, q = tf_camara(calib)
    t = TransformStamped()
    if sello is not None:
        t.header.stamp = sello
    t.header.frame_id, t.child_frame_id = MARCO_BASE, MARCO_CAMARA
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = pos
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    return TFMessage(transforms=[t])
