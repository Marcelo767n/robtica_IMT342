"""Encuadre cenital y medición de tapa para preparar una pose del TCP."""
import json
import os

import cv2
import numpy as np

from .banco_calibracion import leer_extrinsecos, leer_intrinsecos, leer_yaml


def altura_minima(ancho_mm, largo_mm, margen_mm, tangentes):
    """Distancia al plano para un eje óptico normal y centrado en la ventana."""
    dimensiones = np.asarray([ancho_mm, largo_mm, margen_mm], dtype=float)
    tangentes = np.asarray(tangentes, dtype=float)
    if not np.isfinite(dimensiones).all() or min(dimensiones[:2]) <= 0 or margen_mm < 0:
        raise ValueError('Se requieren lados positivos y un margen por lado no negativo')
    if tangentes.shape != (2,) or not np.isfinite(tangentes).all() or np.any(tangentes <= 0):
        raise ValueError('Campo de visión inválido')
    return float(np.max((dimensiones[:2] + 2 * margen_mm) / (2 * tangentes)))


def montaje(args):
    if args.intrinsecos:
        K, _, (ancho, alto) = leer_intrinsecos(leer_yaml(args.intrinsecos))
        cx, cy = K[:2, 2]
        # Abarcar de manera simétrica alrededor del eje óptico.
        tangentes = [min(cx, ancho - 1 - cx) / K[0, 0],
                     min(cy, alto - 1 - cy) / K[1, 1]]
    else:
        campo = np.asarray(args.fov_grados)
        if not np.isfinite(campo).all() or np.any(campo <= 0) or np.any(campo >= 180):
            raise ValueError('Indica FOV horizontal y vertical entre 0 y 180 grados')
        tangentes = np.tan(np.deg2rad(campo / 2))
    distancia = altura_minima(*args.zona_mm, args.margen_mm, tangentes)
    datos = {'lente_a_tapa_min_mm': round(distancia, 2), 'margen_por_lado_mm': args.margen_mm}
    if args.alto_caja_mm is not None:
        if not np.isfinite(args.alto_caja_mm) or args.alto_caja_mm <= 0:
            raise ValueError('La altura de la caja debe ser positiva')
        datos['lente_a_cinta_min_mm'] = round(distancia + args.alto_caja_mm, 2)
    print(json.dumps(datos))


def estimar_tapa(mascara, K, dist, T, z_mm, medidas_mm, tolerancia_mm):
    """Ajusta un rectángulo orientado después de proyectar el contorno a Base."""
    medidas = np.sort(np.asarray(medidas_mm, dtype=float))
    if (medidas.shape != (2,) or not np.isfinite(medidas).all() or medidas[0] <= 0
            or not np.isfinite([z_mm, tolerancia_mm]).all() or tolerancia_mm <= 0):
        raise ValueError('Indica altura de tapa, lados positivos y tolerancia en mm')
    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if len(contornos) != 1 or len(contornos[0]) < 4:
        raise ValueError('Se requiere un contorno completo de la tapa')
    uv = contornos[0].astype(np.float64)
    normales = cv2.undistortPoints(uv, K, dist).reshape(-1, 2)
    rayos = np.column_stack([normales, np.ones(len(normales))]) @ T[:3, :3].T
    if not np.isfinite(rayos).all() or np.any(np.abs(rayos[:, 2]) < 1e-10):
        raise ValueError('Rayo inválido o paralelo al plano de tapa')
    origen = T[:3, 3]
    escalas = (z_mm / 1000 - origen[2]) / rayos[:, 2]
    if np.any(escalas <= 0):
        raise ValueError('El plano de la tapa queda detrás de la cámara')
    xy = (1000 * (origen + escalas[:, None] * rayos)[:, :2]).astype(np.float32)
    rect = cv2.minAreaRect(xy)
    centro, lados, _ = rect
    if np.any(np.abs(np.sort(lados) - medidas) > tolerancia_mm):
        raise ValueError(f'La tapa mide {np.round(lados, 1).tolist()} mm y no coincide con el formato')
    area = float(lados[0] * lados[1])
    cobertura = cv2.contourArea(xy) / area if area > 0 else 0
    if cobertura < .8:
        raise ValueError('El contorno no cubre suficiente área del rectángulo')
    vertices = cv2.boxPoints(rect)
    ejes = np.roll(vertices, -1, axis=0) - vertices
    eje = ejes[np.argmax(np.linalg.norm(ejes, axis=1))]
    yaw = float(np.degrees(np.arctan2(eje[1], eje[0])) % 180)
    if lados[0] <= 0 or lados[1] <= 0 or abs(lados[0] - lados[1]) <= 2 * tolerancia_mm:
        yaw = None
    return {'marco': 'base_link', 'centro_tapa_mm': [*map(float, centro), float(z_mm)],
            'lados_mm': sorted(map(float, lados), reverse=True), 'yaw_eje_largo_mod_180_deg': yaw,
            'rectangularidad': float(cobertura), 'vertices_xy_mm': vertices.tolist()}


class ProyeccionTapa:
    def __init__(self, calibracion, z_mm, medidas_mm, tolerancia_mm):
        if (not np.isfinite([z_mm, *medidas_mm, tolerancia_mm]).all()
                or min(medidas_mm) <= 0 or tolerancia_mm <= 0):
            raise ValueError('Indica altura de tapa, lados positivos y tolerancia en mm')
        datos, self.T = leer_extrinsecos(calibracion)
        self.K, self.dist, self.resolucion = leer_intrinsecos(datos['intrinsecos'])
        self.zona = datos.get('envolvente_medida_mm')
        self.z_mm = z_mm
        self.medidas_mm = medidas_mm
        self.tolerancia_mm = tolerancia_mm

    def medir(self, mascara):
        if list(mascara.shape[::-1]) != self.resolucion:
            raise ValueError('La resolución de la imagen difiere de la calibración')
        medida = estimar_tapa(mascara, self.K, self.dist, self.T, self.z_mm,
                              self.medidas_mm, self.tolerancia_mm)
        if self.zona:
            vertices = np.asarray(medida['vertices_xy_mm'])
            if (np.any(vertices < np.asarray(self.zona['min'])[:2])
                    or np.any(vertices > np.asarray(self.zona['max'])[:2])):
                raise ValueError('La tapa excede la envolvente XY de calibración')
        return medida


class LocalizadorTapa:
    """Mide en el plano de la tapa usando la calibración fija de CW."""

    def __init__(self, ruta, z_mm, lados_mm, tolerancia_mm):
        datos, self.T = leer_extrinsecos(ruta)
        if datos.get('metodo') != 'pnp' or 'intrinsecos' not in datos:
            raise ValueError('La localización RGB requiere calibración PnP con intrínsecos')
        self.K, self.dist, self.tam = leer_intrinsecos(datos['intrinsecos'])
        self.z_mm = z_mm
        self.lados_mm = lados_mm
        self.tolerancia_mm = tolerancia_mm
        self.zona = datos.get('envolvente_medida_mm')

    def medir(self, mascara):
        if list(mascara.shape[::-1]) != self.tam:
            raise ValueError('La resolución de la imagen difiere de la calibración')
        medida = estimar_tapa(
            mascara, self.K, self.dist, self.T, self.z_mm, self.lados_mm, self.tolerancia_mm,
        )
        if self.zona:
            vertices = np.asarray(medida['vertices_xy_mm'])
            if (np.any(vertices < np.asarray(self.zona['min'])[:2])
                    or np.any(vertices > np.asarray(self.zona['max'])[:2])):
                raise ValueError('La tapa excede la envolvente XY de calibración')
        medida['T_base_camara'] = self.T.tolist()
        medida['unidad_traslacion_T'] = 'm'
        return medida


def comprobar_estabilidad(mediciones):
    centros = np.array([m['centro_tapa_mm'] for m in mediciones])
    if np.max(np.linalg.norm(centros - centros[0], axis=1)) > 3.:
        raise ValueError('El centro de la tapa varía más de 3 mm entre cuadros')
    angulos = [m['yaw_eje_largo_mod_180_deg'] for m in mediciones]
    if any(a is not None for a in angulos):
        if any(a is None for a in angulos) or any(abs((a - angulos[0] + 90) % 180 - 90) > 5
                                                  for a in angulos):
            raise ValueError('La orientación de la tapa es inestable')


def localizador_del_perfil(perfil, base):
    from .perfil import ruta_local

    geometria = perfil.get('geometria')
    if geometria is None:
        return None
    if not isinstance(geometria, dict):
        raise ValueError('geometria debe ser un mapa YAML')
    try:
        ruta = ruta_local(base, geometria['calibracion'])
        z = geometria['z_tapa_mm']
        lados = np.asarray(geometria['lados_tapa_mm'], dtype=float)
        tolerancia = geometria['tolerancia_mm']
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f'Configuración de geometría inválida: {exc}') from exc
    if (lados.shape != (2,) or not np.isfinite(lados).all() or np.any(lados <= 0)
            or type(z) not in (int, float) or not np.isfinite(z)
            or type(tolerancia) not in (int, float) or not np.isfinite(tolerancia) or tolerancia <= 0):
        raise ValueError('Geometría requiere Z finita, dos lados positivos y tolerancia positiva')
    return LocalizadorTapa(ruta, z, lados, tolerancia)


def objetivo(args):
    from .banco import detector
    from .perfil import cargar, leer_imagen

    perfil, base = cargar(args.perfil)
    localizador = LocalizadorTapa(
        args.calibracion, args.z_tapa_mm, args.tapa_mm, args.tolerancia_mm,
    )
    segmentador = detector(perfil, base)

    def estimar(imagen):
        if list(imagen.shape[:2][::-1]) != localizador.tam:
            raise ValueError('La resolución de la imagen difiere de la calibración')
        segmento = segmentador.segmentar(imagen)
        if segmento.motivo != 'ok':
            raise ValueError(f'Segmentación rechazada: {segmento.motivo}')
        return localizador.medir(segmento.mascara)

    if args.directo:
        from .camara import CamaraV4L2

        if perfil['captura']['origen'] != 'v4l2':
            raise ValueError('--directo requiere un perfil v4l2')
        camara = CamaraV4L2(perfil['captura'])
        try:
            for _ in range(8):
                camara.siguiente()
            mediciones = [estimar(camara.siguiente()) for _ in range(3)]
        finally:
            camara.cerrar()
        salida = mediciones[-1]
        comprobar_estabilidad(mediciones)
        salida['cuadros_estables'] = len(mediciones)
    else:
        salida = estimar(leer_imagen(args.imagen.parent, args.imagen.name))

    requiere_ik = args.buzon_simulado or args.rpy_grados is not None or args.desfase_z_mm is not None
    if requiere_ik and args.referencia_grados is None:
        raise ValueError('Indica --referencia-grados para evaluar la pose del TCP')
    if args.referencia_grados is not None:
        from irb120_control.panel.cinematica import solve_pose
        from irb120_control.rws_j6 import Refused

        if args.rpy_grados is None or args.desfase_z_mm is None:
            raise ValueError('La IK requiere orientación y desfase Z del TCP explícitos')
        if not np.isfinite(args.referencia_grados).all():
            raise ValueError('La referencia articular debe ser finita')
        x, y, z = salida['centro_tapa_mm']
        pose = [x, y, z + args.desfase_z_mm, *args.rpy_grados]
        try:
            solucion = solve_pose(pose, args.referencia_grados)
        except Refused as exc:
            raise ValueError(str(exc)) from exc
        salida['pose_tcp_mm_grados'] = pose
        salida['ik'] = solucion
    print(json.dumps(salida))
    if 'ik' in salida and salida['ik']['elegida'] is None:
        return 1
    if args.buzon_simulado:
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        os.environ['ROS_DOMAIN_ID'] = '121'
        from irb120_control.vision.publicar_punto import main as publicar

        return publicar([str(v) for v in salida['pose_tcp_mm_grados']])
    return 0
