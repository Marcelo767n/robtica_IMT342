"""Lectura de perfiles de estación y resolución de archivos locales."""
import math
from pathlib import Path

import cv2
import yaml


def cargar(ruta):
    ruta = Path(ruta).expanduser().resolve()
    datos = yaml.safe_load(ruta.read_text(encoding='utf-8'))
    if not isinstance(datos, dict):
        raise ValueError('el perfil debe ser un mapa YAML')
    for seccion in ('captura', 'segmentacion', 'fotometria', 'lectura'):
        if not isinstance(datos.get(seccion), dict):
            raise ValueError(f'falta la sección {seccion} del perfil')
    captura = datos['captura']
    if captura.get('origen') not in ('reproduccion', 'v4l2'):
        raise ValueError('captura.origen debe ser reproduccion o v4l2')
    fps = captura.get('fps')
    if type(fps) not in (float, int) or not math.isfinite(fps) or fps <= 0:
        raise ValueError('captura.fps debe ser positivo')
    return datos, ruta.parent


def ruta_local(base, valor):
    if not isinstance(valor, str) or not valor.strip():
        raise ValueError('se esperaba una ruta de archivo')
    return base / Path(valor).expanduser()


def leer_imagen(base, valor):
    ruta = ruta_local(base, valor)
    if not ruta.is_file():
        raise ValueError(f'no existe la imagen {ruta}')
    imagen = cv2.imread(str(ruta), cv2.IMREAD_COLOR)
    if imagen is None:
        raise ValueError(f'no se pudo decodificar la imagen {ruta}')
    return imagen
