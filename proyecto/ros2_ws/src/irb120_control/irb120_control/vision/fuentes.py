"""Fuentes del objetivo de seguimiento EGM y lógica pura (sin ROS ni OpenCV): caja segura, orientación, trayectorias
simuladas, objetivo manual y medidor de tasa. Unidades: metros y grados; marco base_link."""
from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path

import numpy as np
import yaml

CARPETA_CONFIG = Path(__file__).resolve().parents[2] / 'config'
YAML = CARPETA_CONFIG / 'vision_seguimiento.yaml'
FORMAS = ('circulo', 'ocho', 'aleatorio')
FUENTES = ('simulado', 'marcador', 'manual')

POR_DEFECTO = {
    'fuente': 'simulado', 'hz': 30., 'hz_estado': 5., 'orientacion_rpy_deg': [180., 30., 180.],
    'caja_segura': {'x': [.32, .42], 'y': [-.10, .10], 'z': [.479, .56]},
    'simulado': {'forma': 'circulo', 'centro': [.37, 0., .52], 'periodo_s': 12., 'radio_m': .045,
                 'amplitud_m': [.08, .03], 'semilla': 1},
    'marcador': {'indice_camara': 0, 'resolucion': [640, 480], 'diccionario': 'DICT_4X4_50', 'id_marcador': -1,
                 'lado_m': .05, 'desfase_z_m': .15, 'suavizado': .4, 'caducidad_s': .3,
                 'calibracion': 'calibracion_camara.yaml', 'publicar_imagen': True},
    'manual': {'topico': '/irb120/vision/objetivo_manual'},
}


def _mezclar(base, extra):
    salida = dict(base)
    for clave, valor in (extra or {}).items():
        salida[clave] = _mezclar(base[clave], valor) if isinstance(base.get(clave), dict) and isinstance(valor, dict) \
            else valor
    return salida


def cargar_config(ruta=None):
    """Sección `vision:` del YAML sobre los valores por defecto; si el archivo falta, solo los valores por defecto."""
    ruta = Path(ruta) if ruta else YAML
    datos = {}
    if ruta.is_file():
        datos = (yaml.safe_load(ruta.read_text(encoding='utf-8')) or {}).get('vision') or {}
    return _mezclar(POR_DEFECTO, datos)


# ---------------------------------------------------------------- geometría

def cuaternion_desde_rpy(roll_deg, pitch_deg, yaw_deg):
    """Cuaternión (x, y, z, w) de R = Rz(yaw)·Ry(pitch)·Rx(roll), el convenio del Hito 2."""
    r, p, y = (math.radians(v) / 2. for v in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def matriz_desde_rpy(roll_deg, pitch_deg, yaw_deg):
    r, p, y = (math.radians(v) for v in (roll_deg, pitch_deg, yaw_deg))
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


@dataclass(frozen=True)
class CajaSegura:
    """Prisma alineado con los ejes de base_link donde se permite el TCP."""
    x: tuple
    y: tuple
    z: tuple

    @classmethod
    def desde_config(cls, d):
        return cls(*(tuple(float(v) for v in d[e]) for e in 'xyz'))

    def recortar(self, p):
        """Punto más cercano dentro de la caja; un valor no finito se rechaza (ValueError)."""
        if len(p) != 3 or not all(math.isfinite(v) for v in p):
            raise ValueError('El punto debe tener tres coordenadas finitas.')
        return tuple(min(max(float(v), lo), hi) for v, (lo, hi) in zip(p, (self.x, self.y, self.z)))

    def contiene(self, p, tol=1e-9):
        return all(lo - tol <= v <= hi + tol for v, (lo, hi) in zip(p, (self.x, self.y, self.z)))


@dataclass
class Muestra:
    """Lo que entrega una fuente en un instante."""
    xyz: tuple = None            # None = sin objetivo (no se publica pose)
    detectado: bool = False
    mensaje: str = ''
    imagen: object = field(default=None, repr=False)   # ndarray BGR anotada (solo marcador)


# ---------------------------------------------------------------- trayectorias simuladas

class TrayectoriaSimulada:
    """Punto (x, y, z) en función del tiempo; suave y recortado siempre a la caja segura."""

    def __init__(self, caja, forma='circulo', centro=(.37, 0., .52), periodo_s=12., radio_m=.045,
                 amplitud_m=(.08, .03), semilla=1):
        if forma not in FORMAS:
            raise ValueError(f'Forma desconocida «{forma}»: usar {", ".join(FORMAS)}.')
        if not periodo_s > 0:
            raise ValueError('periodo_s debe ser positivo.')
        self.caja, self.forma = caja, forma
        self.centro, self.periodo = tuple(float(v) for v in centro), float(periodo_s)
        self.radio, self.amplitud = float(radio_m), tuple(float(v) for v in amplitud_m)
        gen = np.random.default_rng(semilla)
        # «Paseo aleatorio» suave y reproducible: tres senos incomensurables por eje con fases al azar.
        self._fases = gen.uniform(0, 2 * math.pi, (3, 3))
        self._pesos = (.6, .3, .1)
        self._razones = (1., 1.618, 2.414)

    def punto(self, t):
        w = 2 * math.pi * t / self.periodo
        cx, cy, cz = self.centro
        if self.forma == 'circulo':
            p = (cx + self.radio * math.cos(w), cy + self.radio * math.sin(w), cz)
        elif self.forma == 'ocho':
            p = (cx, cy + self.amplitud[0] * math.sin(w), cz + self.amplitud[1] * math.sin(2 * w))
        else:
            amp = ((self.caja.x[1] - self.caja.x[0]) / 2, (self.caja.y[1] - self.caja.y[0]) / 2,
                   (self.caja.z[1] - self.caja.z[0]) / 2)
            p = tuple(c + .8 * a * sum(k * math.sin(r * w + f) for k, r, f in zip(self._pesos, self._razones, fases))
                      for c, a, fases in zip(self.centro, amp, self._fases))
        return self.caja.recortar(p)


class FuenteSimulada:
    nombre = 'simulado'

    def __init__(self, cfg, caja, reloj):
        s = cfg['simulado']
        self.trayectoria = TrayectoriaSimulada(caja, s['forma'], s['centro'], s['periodo_s'], s['radio_m'],
                                               s['amplitud_m'], s['semilla'])
        self.reloj, self.t0 = reloj, reloj()
        self.forma = s['forma']

    def leer(self):
        return Muestra(self.trayectoria.punto(self.reloj() - self.t0), True, f'trayectoria simulada «{self.forma}»')

    def cerrar(self):
        pass


class FuenteManual:
    """Mantiene el último punto recibido (de RViz «Publish Point» o de /irb120/vision/objetivo_manual)."""
    nombre = 'manual'

    def __init__(self, caja):
        self.caja, self.punto = caja, None

    def fijar(self, xyz):
        """Guarda el punto recortado a la caja; devuelve True si hubo que recortarlo. ValueError si no es finito."""
        recortado = self.caja.recortar(xyz)
        self.punto = recortado
        return any(abs(a - b) > 1e-9 for a, b in zip(recortado, xyz))

    def leer(self):
        if self.punto is None:
            return Muestra(None, False, 'sin punto: usar «Publish Point» de RViz o /irb120/vision/objetivo_manual')
        return Muestra(self.punto, True, 'punto manual retenido')

    def cerrar(self):
        pass


class MedidorHz:
    """Tasa real a partir de las marcas de tiempo de las últimas `n` muestras."""

    def __init__(self, n=30):
        self.marcas = deque(maxlen=n)

    def marcar(self, t):
        self.marcas.append(t)

    def hz(self):
        if len(self.marcas) < 2 or self.marcas[-1] <= self.marcas[0]:
            return 0.
        return (len(self.marcas) - 1) / (self.marcas[-1] - self.marcas[0])
