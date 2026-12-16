"""Corrección fina de la posición del agarre (15/12 22:30, usuario: «no llega al lugar correcto, se va un poco a la derecha
mirando de frente al brazo»). Se ajusta con flechas desde el panel y vale desde la caja siguiente.

Se guarda en mm de base_link en `sesion_cw/correccion_agarre.yaml` y se SUMA a la posición que mide la cámara antes de planear
(los frenos —zonas prohibidas, pistón, varilla— se comprueban con la posición ya corregida). Sentidos mirando DE FRENTE al
brazo (el operador está del lado +X, mirando hacia la base): derecha = +Y, izquierda = −Y, hacia el brazo = −X, alejándose = +X.
Si la pinza queda corrida a la derecha, se pulsa «izquierda»."""
from pathlib import Path

import yaml

NOMBRE = 'correccion_agarre.yaml'
MAX_MM = 80.          # 16/12: con la cámara movida hizo falta más de 15 (se ve en el ajuste en alto, sin riesgo)
PASO_MAX_MM = 10.


PROF_MIN_MM, PROF_MAX_MM = 20., 65.    # profundidad del agarre bajo la tapa (perfil: 40)


def leer_profundidad(carpeta):
    """Profundidad del agarre guardada desde el panel (mm bajo la tapa) o None (la del perfil)."""
    try:
        d = yaml.safe_load((Path(carpeta) / NOMBRE).read_text(encoding='utf-8')) or {}
        v = d.get('profundidad_mm')
        return None if v is None else max(PROF_MIN_MM, min(PROF_MAX_MM, float(v)))
    except (OSError, ValueError, TypeError, AttributeError, yaml.YAMLError):
        return None


def guardar_profundidad(carpeta, valor):
    d = {}
    try:
        d = yaml.safe_load((Path(carpeta) / NOMBRE).read_text(encoding='utf-8')) or {}
    except (OSError, yaml.YAMLError):
        pass
    x, y = float(d.get('x_mm', 0.)), float(d.get('y_mm', 0.))
    guardar(carpeta, x, y, profundidad=max(PROF_MIN_MM, min(PROF_MAX_MM, float(valor))))
    return leer_profundidad(carpeta)


def leer(carpeta):
    """→ (x_mm, y_mm); (0, 0) si no hay archivo o es inválido."""
    try:
        d = yaml.safe_load((Path(carpeta) / NOMBRE).read_text(encoding='utf-8')) or {}
        x, y = float(d.get('x_mm', 0.)), float(d.get('y_mm', 0.))
    except (OSError, ValueError, TypeError, AttributeError, yaml.YAMLError):
        return 0., 0.
    if abs(x) > MAX_MM or abs(y) > MAX_MM:
        return 0., 0.
    return x, y


def guardar(carpeta, x, y, profundidad=None):
    x, y = round(max(-MAX_MM, min(MAX_MM, float(x))), 1), round(max(-MAX_MM, min(MAX_MM, float(y))), 1)
    if profundidad is None:
        profundidad = leer_profundidad(carpeta)
    d = {'x_mm': x, 'y_mm': y}
    if profundidad is not None:
        d['profundidad_mm'] = round(float(profundidad), 1)
    (Path(carpeta) / NOMBRE).write_text(
        '# Corrección del agarre (mm, base_link) que se suma a la posición medida por la cámara. Ver irb120_vision/correccion.py\n'
        '# Mirando de frente al brazo: +y = derecha, -y = izquierda, +x = alejándose del brazo, -x = hacia el brazo\n'
        '# profundidad_mm: cuánto bajo la tapa cierran los dedos (si falta, la del perfil)\n'
        + yaml.safe_dump(d, sort_keys=False), encoding='utf-8')
    return x, y


def ajustar(carpeta, dx=0., dy=0.):
    """Suma (dx, dy) a lo guardado (cada paso, como mucho PASO_MAX_MM) → (x, y) nuevos."""
    for v in (dx, dy):
        if not isinstance(v, (int, float)) or abs(v) > PASO_MAX_MM:
            raise ValueError(f'paso inválido (máx. {PASO_MAX_MM:g} mm)')
    x, y = leer(carpeta)
    return guardar(carpeta, x + dx, y + dy)


def aplicar(carpeta, x, y):
    cx, cy = leer(carpeta)
    return x + cx, y + cy, (cx, cy)


def texto(cx, cy):
    partes = []
    if cy:
        partes.append(f'{abs(cy):g} mm a la {"derecha" if cy > 0 else "izquierda"}')
    if cx:
        partes.append(f'{abs(cx):g} mm {"alejándose del" if cx > 0 else "hacia el"} brazo')
    return ', '.join(partes) or 'sin corrección'
