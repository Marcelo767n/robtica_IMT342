"""Intrínsecos de una cámara fija a partir de fotos de un tablero plano."""
from dataclasses import dataclass
import math
from pathlib import Path

import cv2
import numpy as np


@dataclass(frozen=True)
class VistaIntrinsecos:
    ruta: str
    rms_px: float


@dataclass(frozen=True)
class Intrinsecos:
    matriz_camara: np.ndarray
    distorsion: np.ndarray
    resolucion_px: tuple[int, int]
    rms_px: float
    vistas: tuple[VistaIntrinsecos, ...]
    omitidas: tuple[str, ...]


def _puntos_tablero(columnas, filas, lado_m):
    esquinas = np.zeros((columnas * filas, 3), np.float32)
    esquinas[:, :2] = np.mgrid[:columnas, :filas].T.reshape(-1, 2) * lado_m
    return esquinas


def _detectar(gris, dimensiones):
    hallado, esquinas = cv2.findChessboardCorners(
        gris, dimensiones, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE,
    )
    if hallado:
        criterios = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, .01)
        return cv2.cornerSubPix(gris, esquinas, (5, 5), (-1, -1), criterios)
    hallado, esquinas = cv2.findChessboardCornersSB(gris, dimensiones, cv2.CALIB_CB_NORMALIZE_IMAGE)
    return esquinas if hallado else None


def _con_diversidad(rotaciones):
    normales = np.array([cv2.Rodrigues(vector)[0][:, 2] for vector in rotaciones])
    normales[normales[:, 2] < 0] *= -1
    normales_xy = normales[:, :2] - normales[:, :2].mean(axis=0)
    dispersion = np.linalg.svd(normales_xy, compute_uv=False) / math.sqrt(len(normales))
    # Cambios en las dos direcciones permiten identificar la proyección del plano.
    return bool(dispersion[0] >= .07 and dispersion[1] >= .035)


def calibrar_intrinsecos(fotos, columnas, filas, lado_m, *, min_vistas=8, rms_max_px=1.0):
    """Ajusta un modelo pinhole y devuelve errores de reproyección en píxeles.

    Las dimensiones cuentan esquinas interiores y el lado del cuadrado se da en
    metros. Usa imágenes de una sola resolución y configuración de enfoque.
    Los RMS evalúan las observaciones usadas en el ajuste. Se recomienda
    comprobar la calibración con puntos y fotos reservados.
    """
    if type(columnas) is not int or type(filas) is not int or min(columnas, filas) < 3:
        raise ValueError('el tablero requiere al menos tres esquinas interiores por eje')
    if type(lado_m) not in (int, float) or not math.isfinite(lado_m) or lado_m <= 0:
        raise ValueError('el lado del cuadrado en metros debe ser positivo')
    if type(min_vistas) is not int or min_vistas < 5:
        raise ValueError('min_vistas debe ser un entero mayor o igual a cinco')
    if type(rms_max_px) not in (int, float) or not math.isfinite(rms_max_px) or rms_max_px <= 0:
        raise ValueError('rms_max_px debe ser positivo')

    dimensiones = (columnas, filas)
    plantilla = _puntos_tablero(columnas, filas, lado_m)
    patron, observaciones, rutas, omitidas = [], [], [], []
    resolucion = None
    for foto in dict.fromkeys(Path(foto).expanduser().resolve() for foto in fotos):
        gris = cv2.imread(str(foto), cv2.IMREAD_GRAYSCALE) if foto.is_file() else None
        if gris is None:
            raise ValueError(f'no se pudo leer la foto {foto}')
        actual = (gris.shape[1], gris.shape[0])
        if resolucion is not None and actual != resolucion:
            raise ValueError(f'resolución incompatible en {foto}: {actual}, se esperaba {resolucion}')
        resolucion = actual
        esquinas = _detectar(gris, dimensiones)
        if esquinas is None:
            omitidas.append(str(foto))
            continue
        # OpenCV puede devolver Nx2 o Nx1x2, según la versión.
        esquinas = esquinas.reshape(-1, 1, 2)
        # Un tablero girado media vuelta puede invertir el orden de enumeración.
        if any(min(np.sqrt(np.mean(np.sum((prev - esquinas) ** 2, axis=2))),
                   np.sqrt(np.mean(np.sum((prev - esquinas[::-1]) ** 2, axis=2)))) < 1.
               for prev in observaciones):
            omitidas.append(str(foto))
            continue
        patron.append(plantilla)
        observaciones.append(esquinas)
        rutas.append(str(foto))
    if len(observaciones) < min_vistas:
        raise ValueError(f'vistas útiles insuficientes: {len(observaciones)} de {min_vistas} requeridas')

    return _ajustar(patron, observaciones, rutas, omitidas, resolucion, rms_max_px)


def _ajustar(patron, observaciones, rutas, omitidas, resolucion, rms_max_px):
    try:
        rms, k, d, rotaciones, traslaciones = cv2.calibrateCamera(patron, observaciones, resolucion, None, None)
    except cv2.error as exc:
        raise ValueError('OpenCV no pudo ajustar la calibración intrínseca') from exc
    if not (np.isfinite(k).all() and np.isfinite(d).all() and math.isfinite(rms)):
        raise ValueError('la calibración produjo coeficientes no finitos')
    ancho, alto = resolucion
    fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
    if not (.15 * ancho <= fx <= 8. * ancho and .15 * alto <= fy <= 8. * ancho
            and .5 <= fx / fy <= 2. and .05 * ancho <= cx <= .95 * ancho
            and .05 * alto <= cy <= .95 * alto
            and all(np.isfinite(t).all() and t[2, 0] > 0 for t in traslaciones)):
        raise ValueError('calibración no plausible: focal, centro óptico o poses fuera de rango')
    if not _con_diversidad(rotaciones):
        raise ValueError('faltan vistas con inclinaciones diferentes del tablero en los dos ejes')

    vistas = []
    for ruta, objeto, medida, rvec, tvec in zip(rutas, patron, observaciones, rotaciones, traslaciones):
        proyectada, _ = cv2.projectPoints(objeto, rvec, tvec, k, d)
        residual = proyectada.reshape(-1, 2) - medida.reshape(-1, 2)
        error = float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))
        if not math.isfinite(error) or error > 2. * rms_max_px:
            raise ValueError(f'error de reproyección excesivo en {ruta}: {error:.3f} px')
        vistas.append(VistaIntrinsecos(ruta, error))
    if rms > rms_max_px:
        raise ValueError(f'error RMS global {rms:.3f} px superior a {rms_max_px:.3f} px')
    return Intrinsecos(k, d.reshape(-1), resolucion, float(rms), tuple(vistas), tuple(omitidas))


def _geometria_aprilgrid(columnas, filas, lado_tag_m, separacion_m, id_inicial=0):
    """IDs por filas; esquinas de cada tag en orden TL, TR, BR, BL."""
    if type(columnas) is not int or type(filas) is not int or min(columnas, filas) < 2:
        raise ValueError('el AprilGrid requiere al menos dos tags por eje')
    if type(id_inicial) is not int or id_inicial < 0 or id_inicial + columnas*filas > 587:
        raise ValueError('IDs fuera del diccionario AprilTag 36h11')
    if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in (lado_tag_m, separacion_m)):
        raise ValueError('lado y separación del AprilGrid deben ser positivos en metros')
    paso = lado_tag_m + separacion_m
    esquinas = np.array([[0, 0, 0], [lado_tag_m, 0, 0],
                         [lado_tag_m, lado_tag_m, 0], [0, lado_tag_m, 0]], np.float32)
    return {id_inicial + y*columnas + x: esquinas + np.array([x*paso, y*paso, 0], np.float32)
            for y in range(filas) for x in range(columnas)}


def _correspondencias_april(corners, ids, geometria, min_tags):
    if ids is None:
        return None
    ids = np.asarray(ids).reshape(-1)
    if len(ids) != len(corners) or len(set(ids.tolist())) != len(ids):
        raise ValueError('detección AprilGrid con IDs repetidos o incompletos')
    pares = []
    for ident, vertices in zip(ids, corners):
        if int(ident) not in geometria:
            continue
        vertices = np.asarray(vertices, dtype=np.float32).reshape(-1, 2)
        if vertices.shape != (4, 2) or not np.isfinite(vertices).all():
            raise ValueError('esquinas AprilTag inválidas')
        pares.append((int(ident), vertices))
    if len(pares) < min_tags:
        return None
    pares.sort(key=lambda par: par[0])
    objeto = np.concatenate([geometria[ident] for ident, _ in pares]).astype(np.float32)
    imagen = np.concatenate([vertices for _, vertices in pares]).astype(np.float32).reshape(-1, 1, 2)
    return objeto, imagen


def detectar_aprilgrid(imagen_gris, columnas, filas, id_inicial=0):
    """Devuelve ID -> cuatro vértices [TL,TR,BR,BL] en coordenadas de imagen."""
    if not isinstance(imagen_gris, np.ndarray) or imagen_gris.ndim != 2 or imagen_gris.dtype != np.uint8 or not imagen_gris.size:
        raise ValueError('se requiere una imagen gris uint8')
    geometria = _geometria_aprilgrid(columnas, filas, 1., 1., id_inicial)
    if not hasattr(cv2, 'aruco') or not hasattr(cv2.aruco, 'DICT_APRILTAG_36h11'):
        raise ValueError('OpenCV requiere módulo aruco con AprilTag 36h11')
    diccionario = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    parametros = cv2.aruco.DetectorParameters()
    parametros.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    esquinas, ids, _ = cv2.aruco.ArucoDetector(diccionario, parametros).detectMarkers(imagen_gris)
    if ids is None:
        return {}
    ids = np.asarray(ids).reshape(-1)
    if len(ids) != len(esquinas) or len(set(ids.tolist())) != len(ids):
        raise ValueError('detección AprilGrid con IDs repetidos o incompletos')
    resultado = {}
    for ident, vertices in zip(ids, esquinas):
        if int(ident) not in geometria:
            continue
        vertices = np.asarray(vertices, dtype=np.float32).reshape(-1, 2)
        if vertices.shape != (4, 2) or not np.isfinite(vertices).all():
            raise ValueError('esquinas AprilTag inválidas')
        resultado[int(ident)] = vertices
    return resultado


def calibrar_aprilgrid(fotos, columnas, filas, lado_tag_m, separacion_m, *, id_inicial=0,
                       min_tags=4, min_vistas=8, rms_max_px=1.0):
    """Calibra usando vistas completas o parciales de AprilTag 36h11.

    Lado del cuadrado negro y separación libre se expresan en metros; IDs
    consecutivos por filas. Las posiciones de tags deben coincidir con el impreso.
    """
    geometria = _geometria_aprilgrid(columnas, filas, lado_tag_m, separacion_m, id_inicial)
    if type(min_tags) is not int or min_tags < 2 or min_tags > len(geometria):
        raise ValueError('min_tags debe estar entre 2 y la cantidad de tags')
    if type(min_vistas) is not int or min_vistas < 5:
        raise ValueError('min_vistas debe ser un entero mayor o igual a cinco')
    if type(rms_max_px) not in (int, float) or not math.isfinite(rms_max_px) or rms_max_px <= 0:
        raise ValueError('rms_max_px debe ser positivo')
    patron, observaciones, rutas, omitidas = [], [], [], []
    resolucion = None
    anteriores = []
    for foto in dict.fromkeys(Path(f).expanduser().resolve() for f in fotos):
        gris = cv2.imread(str(foto), cv2.IMREAD_GRAYSCALE) if foto.is_file() else None
        if gris is None:
            raise ValueError(f'no se pudo leer la foto {foto}')
        actual = (gris.shape[1], gris.shape[0])
        if resolucion is not None and actual != resolucion:
            raise ValueError(f'resolución incompatible en {foto}: {actual}, se esperaba {resolucion}')
        resolucion = actual
        detectados = detectar_aprilgrid(gris, columnas, filas, id_inicial)
        pares = _correspondencias_april(list(detectados.values()), list(detectados), geometria, min_tags)
        if pares is None:
            omitidas.append(str(foto))
            continue
        objeto, imagen = pares
        # Compara correspondencias comunes para evitar duplicar una foto incluso
        # si la detección incluye un conjunto parcial de etiquetas diferente.
        mapa = {tuple(x): y for x, y in zip(objeto, imagen.reshape(-1, 2))}
        duplicada = False
        for previo in anteriores:
            comunes = mapa.keys() & previo.keys()
            if len(comunes) >= 4 * min_tags:
                error = np.sqrt(np.mean([np.sum((mapa[k] - previo[k])**2) for k in comunes]))
                if error < 1.:
                    duplicada = True
                    break
        if duplicada:
            omitidas.append(str(foto))
            continue
        anteriores.append(mapa)
        patron.append(objeto)
        observaciones.append(imagen)
        rutas.append(str(foto))
    if len(observaciones) < min_vistas:
        raise ValueError(f'vistas útiles insuficientes: {len(observaciones)} de {min_vistas} requeridas')
    return _ajustar(patron, observaciones, rutas, omitidas, resolucion, rms_max_px)
