"""Calibración de cámara fija y transformación de puntos, sin acceso al robot."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from .calibracion import (
    ajustar_pnp, ajustar_rigida, pixel_a_plano, transformar_punto,
    validar_intrinsecos, validar_transformacion,
)

BASE = ('x_base_mm', 'y_base_mm', 'z_base_mm')
CAMARA = ('x_camara_mm', 'y_camara_mm', 'z_camara_mm')
PIXEL = ('u_px', 'v_px')


def leer_pares(ruta, columnas):
    filas = []
    with Path(ruta).open(encoding='utf-8-sig', newline='') as archivo:
        lector = csv.DictReader(archivo)
        if not lector.fieldnames or set(lector.fieldnames) != set(columnas):
            raise ValueError(f'{ruta}: columnas esperadas {", ".join(columnas)}')
        for fila in lector:
            try:
                datos = [float(fila[k]) for k in columnas]
            except (TypeError, ValueError) as exc:
                raise ValueError(f'{ruta}:{lector.line_num}: se requieren números con punto decimal') from exc
            if None in fila or not np.isfinite(datos).all():
                raise ValueError(f'{ruta}:{lector.line_num}: fila inválida')
            filas.append(datos)
    if not filas:
        raise ValueError(f'{ruta}: faltan correspondencias')
    valores = np.array(filas)
    return valores[:, :3] / 1000, valores[:, 3:]


def leer_yaml(ruta):
    datos = yaml.safe_load(Path(ruta).read_text(encoding='utf-8'))
    if not isinstance(datos, dict):
        raise ValueError(f'{ruta}: se requiere un mapa YAML')
    return datos


def guardar_yaml(ruta, datos):
    with Path(ruta).open('x', encoding='utf-8') as archivo:
        yaml.safe_dump(datos, archivo, allow_unicode=True, sort_keys=False)
    print(ruta)


def leer_intrinsecos(datos):
    if datos['modelo'] != 'opencv_pinhole':
        raise ValueError('Se requiere el modelo opencv_pinhole')
    K = np.array(datos['matriz_camara'], dtype=float)
    d = np.array(datos['distorsion'], dtype=float).reshape(-1)
    validar_intrinsecos(K, d)
    resolucion = datos['resolucion_px']
    if not isinstance(resolucion, list) or len(resolucion) != 2 or any(type(v) is not int or v <= 0 for v in resolucion):
        raise ValueError('resolucion_px debe contener ancho y alto positivos')
    return K, d, resolucion


def verificar_pixeles(pix, resolucion):
    if not np.isfinite(pix).all() or np.any(pix < 0) or np.any(pix >= resolucion):
        raise ValueError('Píxel fuera de la resolución de calibración')


def verificar_independencia(ajuste, comprobacion):
    if len(comprobacion) < 3:
        raise ValueError('Se requieren al menos tres puntos independientes de verificación')
    distancias = np.linalg.norm(ajuste[:, None, :] - comprobacion[None, :, :], axis=2)
    if np.any(distancias < 1e-5):
        raise ValueError('La verificación contiene puntos usados en el ajuste')
    singulares = np.linalg.svd(comprobacion - comprobacion.mean(axis=0), compute_uv=False)
    if singulares[1] < 1e-5:
        raise ValueError('Distribuya los puntos de verificación, evitando duplicados o alineación')
    if len(np.unique(comprobacion, axis=0)) != len(comprobacion):
        raise ValueError('La verificación contiene puntos repetidos')


def resumen(errores):
    return {
        'n': len(errores),
        'rms': float(np.sqrt(np.mean(errores**2))),
        'max': float(np.max(errores)),
        'por_punto': errores.tolist(),
    }


def reproyeccion(T, K, dist, puntos):
    R = T[:3, :3].T
    t = -R @ T[:3, 3]
    if np.any((puntos @ R.T + t)[:, 2] <= 0):
        raise ValueError('Un punto de verificación quedó detrás de la cámara')
    rvec, _ = cv2.Rodrigues(R)
    proyectados, _ = cv2.projectPoints(puntos, rvec, t, K, dist)
    return proyectados.reshape(-1, 2)


def extrinsecos(args):
    es_rgb = args.operacion == 'extrinsecos'
    columnas = BASE + (PIXEL if es_rgb else CAMARA)
    base_a, muestra_a = leer_pares(args.ajuste, columnas)
    base_v, muestra_v = leer_pares(args.verificacion, columnas)
    verificar_independencia(base_a, base_v)
    limite = float(args.limite_mm)
    if not np.isfinite(limite) or limite <= 0:
        raise ValueError('El límite de verificación en mm debe ser positivo')
    intrinsecos = None
    if es_rgb:
        intrinsecos = leer_yaml(args.intrinsecos)
        K, dist, tam = leer_intrinsecos(intrinsecos)
        verificar_pixeles(np.vstack([muestra_a, muestra_v]), tam)
        T, rms = ajustar_pnp(base_a, muestra_a, K, dist, max_error_px=args.limite_px)
        aproximados = np.array([pixel_a_plano(uv, K, dist, T, b[2]) for b, uv in zip(base_v, muestra_v)])
        error_mm = resumen(1000 * np.linalg.norm(aproximados[:, :2] - base_v[:, :2], axis=1))
        error_px = resumen(np.linalg.norm(reproyeccion(T, K, dist, base_v) - muestra_v, axis=1))
        ajuste = {'n': len(base_a), 'rms_px': rms}
        verificacion = {'error_xy_mm': error_mm, 'reproyeccion_px': error_px}
        if error_px['max'] > args.limite_px:
            raise ValueError(f'Reproyección independiente máxima {error_px["max"]:.3f} px, supera el límite')
    else:
        T, rms = ajustar_rigida(muestra_a / 1000, base_a)
        aproximados = np.array([transformar_punto(T, p / 1000) for p in muestra_v])
        error_mm = resumen(1000 * np.linalg.norm(aproximados - base_v, axis=1))
        ajuste = {'n': len(base_a), 'rms_mm': 1000 * rms}
        if ajuste['rms_mm'] > limite:
            raise ValueError(f'Error RMS de ajuste {ajuste["rms_mm"]:.3f} mm, supera el límite')
        verificacion = {'error_3d_mm': error_mm}
    if error_mm['max'] > limite:
        raise ValueError(f'Error máximo en verificación {error_mm["max"]:.3f} mm, supera {limite:g} mm')
    salida = {
        'version': 1, 'marco_base': 'base_link', 'marco_camara': 'camara_optica',
        'unidad_traslacion': 'm', 'metodo': 'pnp' if es_rgb else 'kabsch',
        'T_base_camara': T.tolist(), 'ajuste': ajuste, 'verificacion': verificacion,
    }
    puntos = np.vstack([base_a, base_v])
    salida['envolvente_medida_mm'] = {
        'min': (1000 * puntos.min(axis=0)).tolist(), 'max': (1000 * puntos.max(axis=0)).tolist(),
    }
    if intrinsecos is not None:
        salida['intrinsecos'] = intrinsecos
    guardar_yaml(args.salida, salida)
    print(json.dumps(verificacion, ensure_ascii=False))


def leer_extrinsecos(ruta):
    datos = leer_yaml(ruta)
    if (datos['version'], datos['marco_base'], datos['marco_camara'], datos['unidad_traslacion']) != (
        1, 'base_link', 'camara_optica', 'm'
    ):
        raise ValueError('Formato, marcos o unidades de calibración incompatibles')
    T = np.asarray(datos['T_base_camara'], dtype=float)
    validar_transformacion(T)
    return datos, T


def punto(args):
    datos, T = leer_extrinsecos(args.calibracion)
    if args.pixel is not None:
        if args.z_base_mm is None:
            raise ValueError('Un píxel requiere la altura medida --z-base-mm')
        K, dist, tam = leer_intrinsecos(datos['intrinsecos'])
        verificar_pixeles(np.asarray(args.pixel), tam)
        b = pixel_a_plano(args.pixel, K, dist, T, args.z_base_mm / 1000)
    else:
        if args.z_base_mm is not None:
            raise ValueError('--z-base-mm solo aplica a --pixel')
        b = transformar_punto(T, np.asarray(args.camara_mm) / 1000)
    print(json.dumps({'marco': 'base_link', 'punto_mm': (1000 * b).tolist()}))


def intrinsecos(args):
    from .intrinsecos import calibrar_aprilgrid, calibrar_intrinsecos

    opciones = {'min_vistas': args.min_vistas, 'rms_max_px': args.rms_max_px}
    if args.rejilla is not None:
        if args.separacion_mm is None:
            raise ValueError('AprilGrid requiere --separacion-mm')
        columnas, filas = args.rejilla
        resultado = calibrar_aprilgrid(args.imagenes, columnas, filas, args.lado_mm / 1000,
                                      args.separacion_mm / 1000, id_inicial=args.id_inicial,
                                      min_tags=args.min_tags, **opciones)
        patron = {'tipo': 'aprilgrid_36h11', 'rejilla': args.rejilla, 'lado_mm': args.lado_mm,
                  'separacion_mm': args.separacion_mm, 'id_inicial': args.id_inicial}
    else:
        if args.separacion_mm is not None:
            raise ValueError('--separacion-mm pertenece a --rejilla')
        columnas, filas = args.esquinas
        resultado = calibrar_intrinsecos(args.imagenes, columnas, filas, args.lado_mm / 1000, **opciones)
        patron = {'tipo': 'ajedrez', 'esquinas': args.esquinas, 'lado_mm': args.lado_mm}

    datos = {
        'modelo': 'opencv_pinhole',
        'matriz_camara': np.asarray(resultado.matriz_camara).tolist(),
        'distorsion': np.asarray(resultado.distorsion).reshape(-1).tolist(),
        'resolucion_px': [int(v) for v in resultado.resolucion_px],
        'rms_px': float(resultado.rms_px),
        'patron': patron,
        'vistas': [{'imagen': Path(vista.ruta).name, 'rms_px': vista.rms_px}
                   for vista in resultado.vistas],
        'omitidas': [Path(ruta).name for ruta in resultado.omitidas],
    }
    guardar_yaml(args.salida, datos)
    print(f'RMS {resultado.rms_px:.4f} px. Usadas {len(resultado.vistas)} vistas. Omitidas {len(resultado.omitidas)}.')
    for vista in resultado.vistas:
        print(f'{vista.rms_px:.4f} px  {vista.ruta}')
    for omitida in resultado.omitidas:
        print(f'Omitida: {omitida}')


ESQUINAS = {'SI': 0, 'SD': 1, 'ID': 2, 'II': 3}


def referencias(args):
    from .intrinsecos import detectar_aprilgrid

    combinaciones = []
    for imagen, medidas in args.par:
        gris = cv2.imread(imagen, cv2.IMREAD_GRAYSCALE)
        if gris is None:
            raise ValueError(f'No se pudo abrir {imagen}')
        tags = detectar_aprilgrid(gris, *args.rejilla, args.id_inicial)
        with Path(medidas).open(encoding='utf-8-sig', newline='') as archivo:
            lector = csv.DictReader(archivo)
            if set(lector.fieldnames or ()) != {'id', 'esquina', *BASE}:
                raise ValueError(f'{medidas}: se requiere id, esquina y XYZ Base en mm')
            vistos = set()
            for fila in lector:
                try:
                    ident = int(fila['id'])
                    esquina = fila['esquina'].strip().upper()
                    xyz = [float(fila[k]) for k in BASE]
                    uv = tags[ident][ESQUINAS[esquina]]
                except (ValueError, KeyError, TypeError, AttributeError) as exc:
                    raise ValueError(f'{medidas}:{lector.line_num}: etiqueta o esquina ausente o inválida') from exc
                clave = (ident, esquina)
                if clave in vistos or not np.isfinite(xyz).all():
                    raise ValueError(f'{medidas}:{lector.line_num}: duplicado o valor inválido')
                vistos.add(clave)
                combinaciones.append((*xyz, *uv.tolist()))
    if not combinaciones:
        raise ValueError('Faltan puntos medidos')
    with Path(args.salida).open('x', encoding='utf-8', newline='') as archivo:
        escritor = csv.writer(archivo)
        escritor.writerow(BASE + PIXEL)
        escritor.writerows(combinaciones)
    print(f'{args.salida}: {len(combinaciones)} puntos emparejados')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, prog='brazo vision calibrar')
    sub = parser.add_subparsers(required=True, dest='operacion')
    interior = sub.add_parser('intrinsecos', help='Calibrar la óptica con AprilGrid o ajedrez')
    interior.add_argument('--imagenes', nargs='+', required=True)
    patron = interior.add_mutually_exclusive_group(required=True)
    patron.add_argument('--esquinas', type=int, nargs=2, metavar=('COLUMNAS', 'FILAS'), help='Patrón de ajedrez')
    patron.add_argument('--rejilla', type=int, nargs=2, metavar=('COLUMNAS', 'FILAS'), help='Patrón AprilGrid')
    interior.add_argument('--separacion-mm', type=float)
    interior.add_argument('--id-inicial', type=int, default=0)
    interior.add_argument('--min-tags', type=int, default=4)
    interior.add_argument('--lado-mm', type=float, required=True)
    interior.add_argument('--min-vistas', type=int, default=8)
    interior.add_argument('--rms-max-px', type=float, default=1.0)
    interior.add_argument('--salida', required=True)
    interior.set_defaults(funcion=intrinsecos)
    for nombre in ('extrinsecos', 'rigida'):
        ajuste = sub.add_parser(nombre, help='Píxel a base con PnP' if nombre == 'extrinsecos' else 'Puntos 3D con Kabsch')
        ajuste.add_argument('--ajuste', required=True)
        ajuste.add_argument('--verificacion', required=True)
        ajuste.add_argument('--limite-mm', type=float, required=True)
        ajuste.add_argument('--salida', required=True)
        if nombre == 'extrinsecos':
            ajuste.add_argument('--intrinsecos', required=True)
            ajuste.add_argument('--limite-px', type=float, default=2.0)
        ajuste.set_defaults(funcion=extrinsecos)
    emparejar = sub.add_parser('referencias', help='Emparejar esquinas AprilTag con coordenadas de Base')
    emparejar.add_argument('--par', nargs=2, action='append', required=True, metavar=('IMAGEN', 'MEDIDAS_CSV'))
    emparejar.add_argument('--rejilla', type=int, nargs=2, default=[5, 4], metavar=('COLUMNAS', 'FILAS'))
    emparejar.add_argument('--id-inicial', type=int, default=0)
    emparejar.add_argument('--salida', required=True)
    emparejar.set_defaults(funcion=referencias)
    convertir = sub.add_parser('punto', help='Expresar un punto en base_link')
    convertir.add_argument('--calibracion', required=True)
    modo = convertir.add_mutually_exclusive_group(required=True)
    modo.add_argument('--pixel', type=float, nargs=2, metavar=('U', 'V'))
    modo.add_argument('--camara-mm', type=float, nargs=3, metavar=('X', 'Y', 'Z'))
    convertir.add_argument('--z-base-mm', type=float)
    convertir.set_defaults(funcion=punto)
    args = parser.parse_args(argv)
    try:
        args.funcion(args)
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError, cv2.error) as exc:
        parser.exit(2, f'Calibración: {exc}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
