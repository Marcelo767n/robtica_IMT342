"""Calibración de la cámara para el seguimiento: lectura del YAML y extrinsecos cámara → base_link.

  python -m irb120_control.vision.calibracion --plantilla              imprime un YAML de ejemplo (todo PENDIENTE)
  python -m irb120_control.vision.calibracion --puntos P.yaml [-o OUT] calcula T_base_cam con N ≥ 3 correspondencias

P.yaml (puntos en base_link medidos con el TCP o con el puntero del robot; de la cámara, el centro del marcador):
  camara: {matriz: [fx, fy, cx, cy], distorsion: [k1, k2, p1, p2, k3]}      # solo si hay puntos «pixel»
  puntos:
    - {base: [x, y, z], cam: [x, y, z]}     # 3D en el marco de la cámara  → Kabsch (solo numpy)
    - {base: [x, y, z], pixel: [u, v]}      # pixel → cv2.solvePnP (N ≥ 4, requiere OpenCV)
Las intrínsecas salen de calibrar la cámara con un tablero (PENDIENTE: la cámara aún no está elegida)."""
import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys

import numpy as np
import yaml

from irb120_control.vision.fuentes import CARPETA_CONFIG, matriz_desde_rpy

PLANTILLA = """# Calibración de la cámara (PENDIENTE: rellenar con medidas reales; estos números son de ejemplo).
calibrado: false          # poner true SOLO cuando intrínsecas y extrínsecas estén medidas
camara:
  matriz: [600.0, 600.0, 320.0, 240.0]   # fx, fy, cx, cy [px]
  distorsion: [0.0, 0.0, 0.0, 0.0, 0.0]  # k1, k2, p1, p2, k3
base_camara:                             # pose de la cámara en base_link (T_base_cam)
  traslacion_m: [0.0, 0.0, 0.0]
  rpy_deg: [0.0, 0.0, 0.0]
"""


@dataclass
class Calibracion:
    calibrado: bool
    K: np.ndarray            # 3x3
    dist: np.ndarray         # (n,)
    T_base_cam: np.ndarray   # 4x4


def matriz_k(fx, fy, cx, cy):
    return np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])


def cargar(ruta):
    """Lee el YAML. FileNotFoundError / ValueError con mensaje en español si falta o es inválido."""
    ruta = Path(ruta)
    if not ruta.is_absolute() and not ruta.exists():
        ruta = CARPETA_CONFIG / ruta
    if not ruta.is_file():
        raise FileNotFoundError(f'No existe la calibración {ruta}: generar con --plantilla (PENDIENTE).')
    d = yaml.safe_load(ruta.read_text(encoding='utf-8')) or {}
    try:
        K = matriz_k(*(float(v) for v in d['camara']['matriz']))
        dist = np.array([float(v) for v in d['camara'].get('distorsion', [])])
        b = d['base_camara']
        T = np.eye(4)
        T[:3, :3] = matriz_desde_rpy(*(float(v) for v in b['rpy_deg']))
        T[:3, 3] = [float(v) for v in b['traslacion_m']]
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f'Calibración {ruta} inválida ({exc!r}): ver --plantilla.') from exc
    if not np.all(np.isfinite(K)) or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError(f'Calibración {ruta}: intrínsecas no válidas.')
    return Calibracion(bool(d.get('calibrado', False)), K, dist, T)


def kabsch(cam, base):
    """T_base_cam (4x4) que lleva puntos del marco de la cámara al de la base, mínimos cuadrados (sin escala)."""
    a, b = np.asarray(cam, float), np.asarray(base, float)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 3 or len(a) < 3:
        raise ValueError('Se necesitan al menos 3 correspondencias 3D (N×3).')
    ma, mb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ma).T @ (b - mb))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    R = vt.T @ np.diag([1., 1., d]) @ u.T
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, mb - R @ ma
    return T


def error_rms(T, cam, base):
    cam, base = np.asarray(cam, float), np.asarray(base, float)
    pred = cam @ T[:3, :3].T + T[:3, 3]
    return float(np.sqrt(np.mean(np.sum((pred - base) ** 2, axis=1))))


def extrinsecos_pnp(cv2, pixeles, base, K, dist):
    """T_base_cam desde puntos de la base y sus píxeles con cv2.solvePnP (N ≥ 4)."""
    if len(pixeles) < 4:
        raise ValueError('solvePnP necesita al menos 4 correspondencias pixel ↔ base.')
    ok, rvec, tvec = cv2.solvePnP(np.asarray(base, np.float64), np.asarray(pixeles, np.float64), K,
                                  np.asarray(dist, np.float64) if len(dist) else None)
    if not ok:
        raise ValueError('solvePnP no convergió: revisar los puntos.')
    R, _ = cv2.Rodrigues(rvec)
    T_cam_base = np.eye(4)
    T_cam_base[:3, :3], T_cam_base[:3, 3] = R, tvec.ravel()
    return np.linalg.inv(T_cam_base)


def rpy_desde_matriz(R):
    """Inversa de matriz_desde_rpy (grados); en singularidad pitch ±90° se fija yaw = 0."""
    pitch = math.asin(max(-1., min(1., -R[2, 0])))
    if abs(R[2, 0]) > 1 - 1e-9:
        return [math.degrees(math.atan2(-R[1, 2], R[1, 1])), math.degrees(pitch), 0.]
    return [math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(pitch), math.degrees(math.atan2(R[1, 0], R[0, 0]))]


def volcar(T, K, dist, calibrado=True):
    rpy = rpy_desde_matriz(T[:3, :3])
    return yaml.safe_dump({'calibrado': calibrado,
                           'camara': {'matriz': [float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])],
                                      'distorsion': [float(v) for v in dist]},
                           'base_camara': {'traslacion_m': [float(v) for v in T[:3, 3]],
                                           'rpy_deg': [float(v) for v in rpy]}}, sort_keys=False)


def calcular(datos):
    """(T_base_cam, rms_m, K, dist) desde el diccionario de --puntos."""
    puntos = datos.get('puntos') or []
    cam = [p for p in puntos if 'cam' in p]
    pix = [p for p in puntos if 'pixel' in p]
    c = datos.get('camara') or {}
    K = matriz_k(*c['matriz']) if 'matriz' in c else matriz_k(600., 600., 320., 240.)
    dist = c.get('distorsion', [])
    if len(cam) >= 3:
        T = kabsch([p['cam'] for p in cam], [p['base'] for p in cam])
        return T, error_rms(T, [p['cam'] for p in cam], [p['base'] for p in cam]), K, dist
    if len(pix) >= 4:
        try:
            import cv2
        except ImportError as exc:
            raise ValueError('Los puntos «pixel» necesitan OpenCV (pip install opencv-python-headless); '
                             'con puntos 3D «cam» basta numpy.') from exc
        T = extrinsecos_pnp(cv2, [p['pixel'] for p in pix], [p['base'] for p in pix], K, dist)
        return T, float('nan'), K, dist
    raise ValueError('Faltan correspondencias: ≥ 3 con «cam» (Kabsch) o ≥ 4 con «pixel» (solvePnP).')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--plantilla', action='store_true', help='imprime el YAML de ejemplo')
    ap.add_argument('--puntos', help='YAML con las correspondencias')
    ap.add_argument('-o', '--salida', help='escribe aquí el YAML de calibración (si no, a pantalla)')
    args = ap.parse_args(argv)
    if args.plantilla:
        print(PLANTILLA, end='')
        return 0
    if not args.puntos:
        ap.print_help()
        return 2
    try:
        T, rms, K, dist = calcular(yaml.safe_load(Path(args.puntos).read_text(encoding='utf-8')) or {})
    except (OSError, ValueError, KeyError) as exc:
        print(f'Error: {exc}', file=sys.stderr)
        return 1
    texto = volcar(T, K, dist)
    print(f'Error RMS de la calibración: {rms * 1000:.2f} mm' if math.isfinite(rms) else 'Calibración por solvePnP.')
    if args.salida:
        Path(args.salida).write_text(texto, encoding='utf-8')
        print('Escrito', args.salida)
    else:
        print(texto, end='')
    return 0


if __name__ == '__main__':
    sys.exit(main())
