"""Autorrecalibración de la cámara con los ArUco registrados, dentro de la vista en vivo del detector CW (`vista_cw`).

Cada `cada` cuadros se detectan los ArUco y se guarda un historial corto. Si la cámara se movió (DetectorMovimiento), la
verificación no es fiable o el operador lo pide (POST /recalibrar_aruco), y hay >= 3 marcadores registrados vistos y quietos
(>= 5 detecciones seguidas con esquinas dentro de 1 px), se recalibra la pose (K fija) sobre la mediana de esos cuadros.
Se acepta solo con rms <= 1,5 px y reserva <= 5 mm (`a_cinta`); mientras tanto el bloqueo «cámara movida» de la sesión sigue activo.
La sesión cambia su calibración con `SesionCW.aplicar_calibracion` y escribe los archivos con `guardar` (origen `aruco_auto`).
"""
from collections import deque
from dataclasses import dataclass, replace
import time

import cv2
import numpy as np
import yaml

from . import aruco_cw as A
from .calib_robot import NOMBRE_CAMARA, CamaraRobot, base_a_pixel
from .cinta_base import CalibracionCinta

CADA_CUADROS = 15            # detección en reposo
CADA_CUADROS_ACTIVO = 3      # detección mientras se espera recalibrar
DETECCIONES_MIN = 5          # detecciones seguidas para considerar un marcador quieto
JITTER_MAX_PX = 1.           # desviación máxima de una esquina respecto a su mediana
RMS_MAX_PX = 1.5
RESERVA_MAX_MM = 5.
ESPERA_DEMANDA_S = 10.       # tras pedirlo, tiempo máximo esperando marcadores estables
ENTRE_INTENTOS_S = 2.
DERIVA_TAPADO_PX = 4.        # ... y si falta alguno de los que se usaron para calibrar
DERIVA_MAX_PX = 1.2          # 17/12: los ArUco registrados corridos más que esto (mediana) = la cámara se movió
ENTRE_AUTOMATICAS_S = 30.    # solo si el motivo es «verificación no fiable» (la cámara no está movida)


@dataclass
class Resultado:
    cam: CamaraRobot
    cal: CalibracionCinta
    informe: dict
    crudo: np.ndarray        # mediana de los cuadros usados: queda como referencia de cámara fija


def estables(historial, registrados, n=DETECCIONES_MIN, jitter_px=JITTER_MAX_PX):
    """{id: esquinas medianas (4, 2)} de los marcadores registrados vistos en las últimas `n` detecciones sin moverse más de `jitter_px`."""
    if len(historial) < n:
        return {}
    ultimas, out = list(historial)[-n:], {}
    for i in registrados:
        if all(i in d for d in ultimas):
            pila = np.stack([d[i] for d in ultimas])
            med = np.median(pila, 0)
            if np.linalg.norm(pila - med, axis=2).max() <= jitter_px:
                out[i] = med
    return out


def calibrar(crudo, marcadores, K, dist, z_cinta_mm, rms_max_px=RMS_MAX_PX, max_mm=RESERVA_MAX_MM, zona_mm=None):
    """(CamaraRobot, CalibracionCinta, informe) desde un cuadro con >= 3 marcadores. ValueError (o CalibracionRechazada) si no cumple."""
    cam, inf = A.recalibrar(K, marcadores, crudo, dist, max_rms_px=rms_max_px)
    return cam, A.a_cinta(cam, z_cinta_mm, inf, max_mm, zona_mm), inf


def _iso():
    return time.strftime('%Y-%m-%dT%H:%M:%S')


class AutoCalibAruco:
    """Estado y decisión de la autorrecalibración; no toca la sesión: `paso` devuelve un `Resultado` cuando hay que cambiar."""

    def __init__(self, base, marcadores, K, dist, z_cinta_mm, resolucion, origen='robot', rms_px=None, centro_mm=None,
                 cada=CADA_CUADROS, reloj=time.monotonic):
        self.base, self.marcadores, self.K, self.dist = base, marcadores, np.asarray(K, float), np.asarray(dist, float)
        self.escribir = True     # False en simulación con video/ráfaga: la calibración real del disco no se toca
        self.z_cinta_mm, self.resolucion, self.cada, self.reloj = float(z_cinta_mm), tuple(resolucion), int(cada), reloj
        self.hist, self.cuadros = deque(maxlen=DETECCIONES_MIN), deque(maxlen=DETECCIONES_MIN)
        self._desde, self.demanda_hasta, self.t_intento, self.t_ok = 10 ** 9, 0., -1e9, -1e9
        self.zona_mm = None                    # zona de la CW (mm): ahí se ajusta la homografía
        self.cam, self.movida = None, None     # cámara en uso y veredicto de los ArUco (None = no se ven bastantes para saberlo)
        self.estado = {'vistos': [], 'registrados': sorted(marcadores), 'ultima': None, 'rms_px': rms_px, 'centro_mm': centro_mm,
                       'estado': 'ok', 'origen': origen, 'calibrados': [], 'detalle': ''}

    @classmethod
    def desde_carpeta(cls, base, calib):
        """Carga marcadores_aruco.yaml y camara_robot.yaml de `base`; ValueError (o OSError) con el motivo si no se puede activar."""
        from pathlib import Path
        base = Path(base)
        ruta_m, ruta_c = base / A.NOMBRE_MARCADORES, base / NOMBRE_CAMARA
        if not ruta_m.is_file() or not ruta_c.is_file():
            raise ValueError(f'faltan {A.NOMBRE_MARCADORES} o {NOMBRE_CAMARA} en {base}')
        datos = yaml.safe_load(ruta_c.read_text(encoding='utf-8')) or {}
        cam = CamaraRobot.desde_dict(datos)
        if list(cam.resolucion) != list(calib.resolucion_px):
            raise ValueError(f'la cámara calibrada mide {cam.resolucion} y la cinta {calib.resolucion_px}')
        K, dist = A.cargar_lente(ruta_m, cam.K, cam.dist)
        ac = cls(base, A.cargar_marcadores(ruta_m), K, dist, datos.get('z_cinta_mm', calib.z_cinta_mm), cam.resolucion,
                 str(datos.get('origen', 'robot')), cam.rms_px, [float(v) for v in cam.centro_mm])
        ac.cam, ac.zona_mm = cam, A.leer_zona(base)
        return ac

    def pedir(self):
        """El operador pide recalibrar ya: durante `ESPERA_DEMANDA_S` se espera a tener marcadores estables."""
        self.demanda_hasta = self.reloj() + ESPERA_DEMANDA_S
        self._desde = 10 ** 9
        self._estado('esperando marcadores', 'pedido por el operador')
        return f'Recalibración con ArUco pedida: esperando {A.MARCADORES_MIN_RECALIBRAR} marcadores quietos'

    def _estado(self, estado, detalle='', **extra):
        self.estado = {**self.estado, 'estado': estado, 'detalle': detalle, **extra}

    def deriva_px(self, det):
        """Cuánto están corridos los marcadores vistos respecto de la calibración en uso (mediana entre marcadores), o None con menos de 2.
        17/12: mide la cámara directamente; la correlación de imagen confundía manos, cajas y el brazo con un movimiento, y no veía < 3 px."""
        if self.cam is None or len(det) < 2:
            return None
        return float(np.median([np.linalg.norm(base_a_pixel(self.cam, self.marcadores[i]) - c, axis=1).mean() for i, c in det.items()]))

    def corregir(self, mov):
        """La medida de movimiento de la sesión con el veredicto de los ArUco, que manda cuando existe."""
        if mov is None or self.movida is None or (mov.movida == self.movida and mov.fiable):
            return mov
        return replace(mov, movida=self.movida, fiable=True)

    def paso(self, crudo, mov=None):
        """Un cuadro crudo y la última medida de movimiento (o None). Devuelve un `Resultado` si hay que cambiar de calibración."""
        ahora = self.reloj()
        demanda = ahora < self.demanda_hasta
        if self.demanda_hasta and not demanda:
            self.demanda_hasta = 0.
            if self.estado['estado'].startswith('esperando'):
                self._estado('rechazada: no se vieron marcadores quietos a tiempo', self.estado['detalle'])
        movida = bool(self.movida) if self.movida is not None else mov is not None and bool(mov.movida)
        dudosa = self.movida is None and mov is not None and not mov.fiable
        activo = demanda or movida or dudosa
        self._desde += 1
        if self._desde < (CADA_CUADROS_ACTIVO if activo else self.cada):
            return None
        self._desde = 0
        det = {i: c for i, c in A.detectar(crudo).items() if i in self.marcadores}
        self.hist.append(det)
        self.cuadros.append(crudo.copy())
        deriva = self.deriva_px(det)
        if deriva is not None or self.movida is False:
            # 18/12: con un marcador que antes se veía y ahora no, lo más probable es el brazo encima (y otro a medio tapar): hace falta
            # un corrimiento claro. En la mesa recalibró a mitad del agarre por 1,x px y la caja dejó de verse
            tapado = len(det) < len(self.estado.get('calibrados') or ())
            self.movida = None if deriva is None else deriva > max(DERIVA_TAPADO_PX if tapado else DERIVA_MAX_PX, 2. * (self.estado['rms_px'] or 0.))
        self.estado = {**self.estado, 'vistos': sorted(det), 'deriva_px': None if deriva is None else round(deriva, 2)}
        if self.movida is not None:
            movida, dudosa = self.movida, False
            activo = demanda or movida
        if not activo:
            if self.estado['estado'].startswith('esperando'):
                self._estado('ok')          # una «rechazada» se queda a la vista hasta el siguiente intento
            return None
        quietos = estables(self.hist, self.marcadores)
        if len(quietos) < A.MARCADORES_MIN_RECALIBRAR:
            self._estado('esperando marcadores', f'{len(quietos)} de {A.MARCADORES_MIN_RECALIBRAR} marcadores quietos {sorted(quietos)}; '
                                                   f'se ven {sorted(det)}')
            return None
        if ahora - self.t_intento < ENTRE_INTENTOS_S or (not demanda and not movida and ahora - self.t_ok < ENTRE_AUTOMATICAS_S):
            return None
        self.t_intento = ahora
        mediana = np.median(np.stack(list(self.cuadros)), 0).astype(np.uint8)
        try:
            cam, cal, inf = calibrar(mediana, self.marcadores, self.K, self.dist, self.z_cinta_mm, zona_mm=self.zona_mm)
        except Exception as exc:   # ValueError, CalibracionRechazada o un fallo de OpenCV: se rechaza y se sigue
            self.demanda_hasta = 0.
            self._estado(f'rechazada: {str(exc).splitlines()[0] if str(exc) else type(exc).__name__}')
            return None
        self.demanda_hasta, self.t_ok = 0., ahora
        self.hist.clear()
        self.cuadros.clear()
        self.cam, self.movida = cam, False
        self._estado('ok', '' if inf.get('movido') is None else f'el marcador {inf["movido"]} se movió de su sitio: no se usa', ultima=_iso(), rms_px=float(inf['rms_px']), centro_mm=[float(v) for v in cam.centro_mm], origen='aruco_auto',
                     calibrados=list(inf['ids']), reserva_mm=float(cal.errores['reserva_mm_max']))
        return Resultado(cam, cal, inf, mediana)

    def guardar(self, res):
        """Escribe cinta_base.yaml, camara_robot.yaml y referencia_camara.png (con .bak con fecha). Devuelve el texto para el operador."""
        if not self.escribir:
            e = self.estado
            return (f'ArUco (simulación): recalibrada con {e["calibrados"]} (rms {e["rms_px"]:.2f} px) solo en memoria; '
                    'los archivos de la sesión no se tocan')
        try:
            A.escribir_calibracion(self.base, res.cam, res.cal, self.z_cinta_mm, res.crudo, origen='aruco_auto')
        except OSError as exc:
            self._estado('ok', f'calibración en uso pero NO guardada: {exc}')
            return f'ArUco: recalibrada pero no se guardó ({exc})'
        e = self.estado
        return (f'ArUco: cámara recalibrada con {e["calibrados"]} (rms {e["rms_px"]:.2f} px, reserva {e["reserva_mm"]:.1f} mm) y guardada en {self.base}')
