"""Escena fija de la mesa para el gemelo digital: malla de la cinta, cámara, ArUco y recuadro de la CW.

Solo LEE los archivos de la sesión de la visión (cinta_base.yaml, camara_robot.yaml, marcadores_aruco.yaml,
recuadro_cw.yaml) y usa la calibración real del proyecto (`CalibracionCinta.pixel_a_base`). Unidades: mm en base_link.
"""
import pathlib

COLUMNAS, FILAS = 24, 18          # celdas de la malla de la imagen proyectada sobre la cinta
ARCHIVOS = ('cinta_base.yaml', 'camara_robot.yaml', 'marcadores_aruco.yaml', 'recuadro_cw.yaml')


def sesion_por_defecto():
    """salidas/vision/sesion_cw del proyecto (la misma ruta ../salidas/vision/sesion_cw relativa a ros2_ws)."""
    from irb120_conexion.rutas import PROJECT
    return pathlib.Path(PROJECT) / 'salidas' / 'vision' / 'sesion_cw'


def cargar_calibracion(sesion):
    from irb120_vision.cinta_base import CalibracionCinta
    return CalibracionCinta.cargar(pathlib.Path(sesion) / 'cinta_base.yaml')


def malla(calib, columnas=COLUMNAS, filas=FILAS):
    """Vértices [x, y, z, u, v] (mm base_link y píxeles) de una rejilla de píxeles proyectada al plano de la cinta."""
    import numpy as np
    w, h = calib.resolucion_px
    us, vs = np.linspace(0, w, columnas + 1), np.linspace(0, h, filas + 1)
    uv = np.array([[u, v] for v in vs for u in us])
    xy = calib.pixel_a_base(uv)
    return {'columnas': columnas, 'filas': filas, 'resolucion_px': [w, h],
            'vertices': [[round(float(x), 2), round(float(y), 2), round(float(calib.z_cinta_mm), 2), float(u), float(v)]
                         for (x, y), (u, v) in zip(xy, uv)]}


def datos_robot():
    """DH del Hito 2 y cotas de la pinza para que el gemelo encadene los eslabones (None si no hay Hito 2)."""
    try:
        from irb120_control.tablero import cinematica
        return {'dh': cinematica.dh_parametros(), 'punta_m': cinematica.PUNTA_PINZA_M, 'cuerpo_m': cinematica.CUERPO_PINZA_M,
                'limites_deg': cinematica.limites_deg()}
    except Exception:
        return None


def _rodrigues(rvec):
    import numpy as np
    r = np.asarray(rvec, float)
    th = float(np.linalg.norm(r))
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def orientacion_camara(cam):
    """Ejes de la cámara en base_link a partir de rvec de camara_robot.yaml (mundo→cámara): derecha, abajo y eje óptico."""
    import numpy as np
    R = _rodrigues(cam.get('rvec') or [0, 0, 0])
    return {'derecha': [round(float(v), 5) for v in R.T[:, 0]], 'abajo': [round(float(v), 5) for v in R.T[:, 1]],
            'eje': [round(float(v), 5) for v in R.T[:, 2]]}


def _caja(id_, nombre, centro, ejes, semi, color, **extra):
    return dict({'id': id_, 'nombre': nombre, 'centro_mm': [round(float(v), 1) for v in centro],
                 'ejes': [[round(float(v), 5) for v in e] for e in ejes], 'semi_mm': [round(float(v), 1) for v in semi],
                 'color': color}, **extra)


def estructura(calib):
    """Mesa, bastidor, las dos cintas y el soporte de la cámara, ESTIMADOS (no medidos): la dirección y la posición de las
    cintas salen de la huella de la cámara (la imagen muestra dos cintas paralelas, la de abajo es la de la CW) y su cara
    superior está a Z = z_cinta; la altura de la mesa y el resto de dimensiones son supuestos razonables."""
    import numpy as np
    w, h = calib.resolucion_px
    z = float(calib.z_cinta_mm)
    p0, p1 = calib.pixel_a_base(np.array([[0, h * .625], [w, h * .625]]))
    d = (p1 - p0) / np.linalg.norm(p1 - p0)                       # sentido de la cinta (eje u de la imagen)
    n = np.array([-d[1], d[0]])                                    # lateral
    if n[1] < 0:
        n = -n                                                     # +Y del robot
    c_baja = np.asarray(calib.pixel_a_base(np.array([w / 2, h * .645])))
    u3, n3 = np.array([d[0], d[1], 0.]), np.array([n[0], n[1], 0.])
    ez = np.array([0., 0., 1.])
    ancho, largo, sep = 150., 960., 280.
    c_alta = c_baja - n * sep
    c_mid = (c_baja + c_alta) / 2
    cajas = []
    cajas.append(_caja('mesa', 'Mesa (estimado)', [440, 70, -15], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [880, 600, 15], '#a89774'))
    for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
        cajas.append(_caja(f'pata_mesa_{i}', 'Pata de la mesa (estimado)', [440 + sx * 830, 70 + sy * 550, -415], [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                           [25, 25, 385], '#6e6e6e'))
    cajas.append(_caja('bastidor', 'Bastidor de las cintas (estimado)', [*c_mid, z - 55], [u3, n3, ez], [largo / 2 - 20, sep / 2 + ancho / 2 + 10, 22],
                       '#8b8d90'))
    for nombre, c in (('Cinta 1 · CW (estimado)', c_baja), ('Cinta 2 (estimado)', c_alta)):
        cajas.append(_caja('cinta_cw' if c is c_baja else 'cinta_2', nombre, [*c, z - 19], [u3, n3, ez], [largo / 2, ancho / 2, 19], '#c8a96a', cinta=True))
    for i, (su, sn) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
        c = c_mid + u3[:2] * su * (largo / 2 - 60) + n * sn * (sep / 2 + ancho / 2 - 15)
        cajas.append(_caja(f'pata_cinta_{i}', 'Pata de la cinta (estimado)', [*c, (z - 77) / 2], [u3, n3, ez], [18, 18, (z - 77) / 2], '#6e6e6e'))
    cam = np.asarray(calib.camara_mm)
    poste = np.array([cam[0], cam[1] + 110., 0.])
    cajas.append(_caja('base_soporte', 'Soporte de la cámara (estimado)', [poste[0], poste[1], 8], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [60, 60, 8], '#5c5c5c'))
    cilindros = [{'id': 'poste', 'nombre': 'Soporte de la cámara (estimado)', 'p0_mm': [poste[0], poste[1], 16], 'p1_mm': [poste[0], poste[1], cam[2] + 40],
                  'r_mm': 16, 'color': '#6e6e6e'},
                 {'id': 'brazo', 'nombre': 'Brazo de la cámara (estimado)', 'p0_mm': [poste[0], poste[1], cam[2] + 40], 'p1_mm': [cam[0], cam[1], cam[2] + 40],
                  'r_mm': 11, 'color': '#6e6e6e'}]
    return {'estimado': True, 'cajas': cajas, 'cilindros': cilindros, 'sentido_cinta': [round(float(d[0]), 5), round(float(d[1]), 5)],
            'altura_mesa_mm': 0.0}


def cargar_mesa(sesion=None):
    """Diccionario JSON de la escena fija, o {'error': ...} si falta algo (el tablero sigue sin gemelo de la mesa)."""
    import yaml
    sesion = pathlib.Path(sesion) if sesion else sesion_por_defecto()
    try:
        calib = cargar_calibracion(sesion)
        cam = yaml.safe_load((sesion / 'camara_robot.yaml').read_text(encoding='utf-8')) or {}
        aruco = yaml.safe_load((sesion / 'marcadores_aruco.yaml').read_text(encoding='utf-8')) or {}
        rec = yaml.safe_load((sesion / 'recuadro_cw.yaml').read_text(encoding='utf-8')) or {}
    except (OSError, ValueError, TypeError, ImportError) as e:
        return {'error': f'{type(e).__name__}: {e}', 'sesion': str(sesion)}
    m = malla(calib)
    w, h = calib.resolucion_px
    esquinas = [m['vertices'][i][:3] for i in (0, m['columnas'], len(m['vertices']) - 1, len(m['vertices']) - 1 - m['columnas'])]
    poligono = rec.get('poligono_px') or []
    contorno = []
    if poligono:
        import numpy as np
        xy = calib.pixel_a_base(np.array(poligono, float))
        contorno = [[round(float(x), 2), round(float(y), 2), float(calib.z_cinta_mm)] for x, y in xy]
    marcadores = [{'id': int(i), 'esquinas_mm': [[round(float(v), 2) for v in p] for p in d['esquinas_mm']]}
                  for i, d in sorted((aruco.get('marcadores') or {}).items())]
    ejes_cam = orientacion_camara(cam)
    try:
        from irb120_control.tablero import modelo_mesa
        modelo = modelo_mesa.construir(calib, aruco, calib.camara_mm, ejes_cam, sesion)
    except Exception as e:                                                    # sin modelo medido el gemelo cae al estimado antiguo
        modelo = {'error': f'{type(e).__name__}: {e}'}
    return {'modelo': modelo, 'sesion': str(sesion), 'z_cinta_mm': float(calib.z_cinta_mm), 'resolucion_px': [w, h], 'malla': m,
            'camara_mm': [float(v) for v in calib.camara_mm], 'huella_mm': esquinas, 'aruco': marcadores,
            'lado_aruco_mm': float(aruco.get('lado_mm', 50.0)), 'recuadro_mm': contorno,
            'estado_calibracion': calib.estado, 'fecha_calibracion': calib.fecha, 'cubo_mm': 50.0,
            'camara_ejes': ejes_cam, 'camara_k': cam.get('K'), 'estructura': estructura(calib), 'robot': datos_robot()}
