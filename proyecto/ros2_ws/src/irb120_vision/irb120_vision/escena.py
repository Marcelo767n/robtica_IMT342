"""Geometría estática de CW y cámara calibrada como capas de RViz."""
import argparse
import json
import math
import os
from pathlib import Path

import yaml

TOPICO = '/irb120/vision/escena'
TIPOS = {'caja', 'cilindro', 'esfera'}


def vector(valor, n, nombre):
    if (not isinstance(valor, list) or len(valor) != n
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in valor)):
        raise ValueError(f'{nombre} debe contener {n} números finitos')
    return valor


def cargar_escena(ruta):
    datos = yaml.safe_load(Path(ruta).read_text(encoding='utf-8'))
    escena = datos.get('escena') if isinstance(datos, dict) else None
    if (not isinstance(escena, dict) or escena.get('marco') != 'base_link'
            or type(escena.get('medida')) is not bool
            or not isinstance(escena.get('objetos'), list) or not escena['objetos']):
        raise ValueError('Se requiere escena en base_link con estado de medida y objetos')
    vistos = set()
    for objeto in escena['objetos']:
        ident = objeto.get('id') if isinstance(objeto, dict) else None
        if not isinstance(ident, str) or not ident.strip() or ident in vistos:
            raise ValueError('Cada objeto debe tener un ID distinto')
        vistos.add(ident)
        if objeto.get('tipo') not in TIPOS:
            raise ValueError(f'{ident}: tipo de objeto desconocido')
        vector(objeto.get('centro_m'), 3, f'{ident}.centro_m')
        vector(objeto.get('rpy_deg'), 3, f'{ident}.rpy_deg')
        if min(vector(objeto.get('dimensiones_m'), 3, f'{ident}.dimensiones_m')) <= 0:
            raise ValueError(f'{ident}: todas las dimensiones deben ser positivas')
        color = vector(objeto.get('rgba'), 4, f'{ident}.rgba')
        if min(color) < 0 or max(color) > 1 or color[3] <= 0:
            raise ValueError(f'{ident}: valores RGBA fuera de rango o invisibles')
        if not isinstance(objeto.get('etiqueta', ''), str):
            raise ValueError(f'{ident}.etiqueta debe ser texto')
    vector(escena.get('rotulo_m', [0., 0., 1.]), 3, 'rotulo_m')
    return escena


def cuaternion(rpy_deg):
    (sr, cr), (sp, cp), (sy, cy) = [
        (math.sin(math.radians(a) / 2.), math.cos(math.radians(a) / 2.)) for a in rpy_deg
    ]
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def capa_camara(ruta, plano_mm):
    from .banco_calibracion import leer_extrinsecos, leer_intrinsecos
    from .calibracion import pixel_a_plano

    datos, T = leer_extrinsecos(ruta)
    origen = T[:3, 3]
    ejes = [(origen.tolist(), (origen + .10 * T[:3, i]).tolist()) for i in range(3)]
    huella = None
    if plano_mm is not None:
        if not math.isfinite(plano_mm):
            raise ValueError('La altura del plano debe ser finita')
        K, d, (w, h) = leer_intrinsecos(datos['intrinsecos'])
        pixeles = [(0, 0), (w-1, 0), (w-1, h-1), (0, h-1), (0, 0)]
        huella = [pixel_a_plano(uv, K, d, T, plano_mm / 1000.).tolist() for uv in pixeles]
    return origen.tolist(), ejes, huella


def mensajes(escena, sello, camara=None):
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray

    tipos = {'caja': Marker.CUBE, 'cilindro': Marker.CYLINDER, 'esfera': Marker.SPHERE}

    def marca(ns, ident, tipo):
        m = Marker(ns=ns, id=ident, type=tipo, action=Marker.ADD)
        m.header.frame_id, m.header.stamp = escena['marco'], sello
        m.pose.orientation.w = 1.
        return m

    def rotulo(ident, texto, posicion, escala=.033):
        m = marca('etiquetas', ident, Marker.TEXT_VIEW_FACING)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, posicion)
        m.scale.z = escala
        m.color.r, m.color.g, m.color.b, m.color.a = .95, .97, 1., 1.
        m.text = texto
        return m

    anterior = marca('', 0, Marker.CUBE)
    anterior.action = Marker.DELETEALL
    salida = [anterior]
    for i, o in enumerate(escena['objetos'], 1):
        m = marca('geometria', i, tipos[o['tipo']])
        x, y, z = map(float, o['centro_m'])
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = cuaternion(o['rpy_deg'])
        m.scale.x, m.scale.y, m.scale.z = map(float, o['dimensiones_m'])
        m.color.r, m.color.g, m.color.b, m.color.a = map(float, o['rgba'])
        salida.append(m)
        if o.get('etiqueta'):
            salida.append(rotulo(i, o['etiqueta'], [x, y, z + m.scale.z / 2 + .015]))
    titulo = 'Celda CW · medidas del perfil' if escena['medida'] else 'DEMO CW · geometría sin medir'
    salida.append(rotulo(0, titulo, escena.get('rotulo_m', [0., 0., 1.]), .042))
    if camara is not None:
        origen, ejes, huella = camara
        salida.append(rotulo(-1, 'Cámara calibrada', [origen[0], origen[1], origen[2] + .10]))
        for i, ((a, b), rgb) in enumerate(zip(ejes, [(1., .15, .15), (.1, 1., .2), (.3, .6, 1.)])):
            m = marca('camara_calibrada', i, Marker.ARROW)
            m.points = [Point(x=x, y=y, z=z) for x, y, z in (a, b)]
            m.scale.x, m.scale.y, m.scale.z = .006, .013, .02
            m.color.r, m.color.g, m.color.b, m.color.a = *rgb, 1.
            salida.append(m)
        if huella is not None:
            m = marca('camara_calibrada', 3, Marker.LINE_STRIP)
            m.points = [Point(x=x, y=y, z=z) for x, y, z in huella]
            m.scale.x = .005
            m.color.r, m.color.g, m.color.b, m.color.a = .24, .95, .73, .91
            salida.append(m)
    return MarkerArray(markers=salida)


def escena_demo():
    fuente = Path(__file__).resolve().parents[1] / 'config' / 'escena_demo.yaml'
    if fuente.is_file():
        return fuente
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('irb120_vision')) / 'config' / fuente.name


def main(argv=None):
    parser = argparse.ArgumentParser(prog='brazo vision escena', description=__doc__)
    parser.add_argument('--config', type=Path, help='Escena YAML. Por defecto usa la escena de ejemplo.')
    parser.add_argument('--validar', action='store_true', help='Revisar archivos sin iniciar ROS')
    parser.add_argument('--calibracion', type=Path, help='YAML cámara–base verificado')
    parser.add_argument('--plano-mm', type=float, help='Altura en Base para dibujar el borde del encuadre')
    parser.add_argument('--dominio', type=int, default=121, help='Dominio ROS del RViz que verá la escena')
    args = parser.parse_args(argv)
    try:
        if not 0 <= args.dominio <= 166:
            raise ValueError('Dominio ROS fuera de rango')
        if args.plano_mm is not None and not args.calibracion:
            raise ValueError('--plano-mm requiere --calibracion')
        escena = cargar_escena(args.config or escena_demo())
        camara = capa_camara(args.calibracion, args.plano_mm) if args.calibracion else None
        if args.validar:
            print(json.dumps({'objetos': len(escena['objetos']), 'medida': escena['medida'],
                              'camara_calibrada': camara is not None}, ensure_ascii=False))
            return 0
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = str(args.dominio)
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from visualization_msgs.msg import MarkerArray

    rclpy.init()
    nodo = rclpy.create_node('irb120_vision_escena')
    try:
        pub = nodo.create_publisher(MarkerArray, TOPICO, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        pub.publish(mensajes(escena, nodo.get_clock().now().to_msg(), camara))
        nodo.get_logger().info(f'Escena estática en {TOPICO}, dominio {args.dominio}')
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()
    return 0
