"""Servidor EGM: por cada paquete EgmRobot (cada 4 ms) responde con un EgmSensor. Sin ROS.

El transporte es EGMTransport (protocolo.py): solo acepta al controlador configurado y no transmite
antes del primer paquete. La consigna sale del Limitador; el estado (hz, latencia, perdidos, motivo de
retención) se lee con instantanea() desde otro hilo.
"""
import collections
import threading
import time

import numpy as np

from irb120_control.supervisor import Rejected

VENTANA_S = 1.
MAX_REGISTRO = 60000   # 4 min a 250 Hz como máximo (memoria acotada)
CAMPOS_REGISTRO = ('t', 'seq', 'q_medido', 'q_consigna', 'q_objetivo', 'mciState', 'motorState', 'rapidExecState',
                   'retenido')


class Servidor:
    def __init__(self, transporte, limitador, objetivo, cfg, reloj=time.monotonic):
        self.t, self.lim, self.obj, self.cfg, self.reloj = transporte, limitador, objetivo, cfg, reloj
        self.cerrojo = threading.Lock()
        self.activo = False                       # modo EGM pedido (orden «activar»)
        self.retenido_manual = bool(cfg['iniciar_retenido'])
        self.llegadas = collections.deque()       # instantes de los últimos paquetes
        self.latencias = collections.deque(maxlen=500)   # ms, recepción → envío
        self.paquetes = self.perdidos = 0
        self.seq_anterior = None
        self.q_medido = self.q_consigna = None
        self.error_seguimiento = None
        self.retenido, self.motivo = True, 'sin_enlace'
        self.ultimo = None                        # instante del último paquete válido
        self.sano = False
        self.irc5 = {}                            # lo que informa el IRC5 en el último EgmRobot
        self.periodos = collections.deque(maxlen=1000)   # ms entre paquetes consecutivos
        self.registro = None                      # lista de muestras por paquete mientras se graba (verificar)

    # ---- órdenes ----
    def poner_activo(self, valor):
        with self.cerrojo:
            self.activo = bool(valor)
            if not valor:
                self.retenido_manual = bool(self.cfg['iniciar_retenido'])

    def poner_retenido(self, valor):
        with self.cerrojo:
            self.retenido_manual = bool(valor)

    # ---- un ciclo ----
    def paso(self, timeout=.01):
        """Atiende como mucho un paquete. True si respondió."""
        try:
            fb = self.t.receive(timeout)
        except Rejected:
            with self.cerrojo:
                self.perdidos += 1
            return False
        if fb is None:
            return False
        q_med = np.asarray(fb.q, dtype=float)
        ahora = fb.received_at
        with self.cerrojo:
            activo, manual = self.activo, self.retenido_manual
            if self.seq_anterior is not None:
                self.perdidos += max(0, ((fb.sequence - self.seq_anterior) & 0xffffffff) - 1)
            previo, self.seq_anterior = self.ultimo, fb.sequence
        dt = min(max((ahora - previo) if previo else self.cfg['periodo_s'], .002), .02)
        objetivo, motivo_obj = self.obj.actual()
        if not activo:
            salida, motivo = self._mantener(q_med), 'inactivo'
        elif not fb.healthy:
            salida, motivo = self._mantener(q_med), 'robot_no_listo'
        elif manual:
            salida, motivo = self._mantener(q_med), 'retenido_manual'
        else:
            salida = self.lim.paso(q_med, objetivo, dt)
            motivo = (motivo_obj or salida.motivo) if salida.retenido else ''
        try:
            self.t.send(salida if isinstance(salida, np.ndarray) else salida.q)
        except Rejected:
            return False
        consigna = salida if isinstance(salida, np.ndarray) else salida.q
        retenido = isinstance(salida, np.ndarray) or salida.retenido
        fin = self.reloj()
        with self.cerrojo:
            self.paquetes += 1
            if previo is not None and ahora - previo < 1.:
                self.periodos.append((ahora - previo) * 1000.)
            self.ultimo, self.sano = ahora, fb.healthy
            self.irc5 = dict(getattr(fb, 'irc5', None) or {})
            self.llegadas.append(ahora)
            while self.llegadas and ahora - self.llegadas[0] > VENTANA_S:
                self.llegadas.popleft()
            self.latencias.append((fin - ahora) * 1000.)
            self.q_medido, self.q_consigna = q_med, np.array(consigna)
            self.retenido, self.motivo = retenido, motivo
            self.error_seguimiento = (None if objetivo is None else float(np.max(np.abs(np.asarray(objetivo) - q_med))))
            if self.registro is not None and len(self.registro) < MAX_REGISTRO:
                irc5 = self.irc5
                self.registro.append((round(ahora, 6), int(fb.sequence), [round(float(v), 5) for v in q_med],
                                      [round(float(v), 5) for v in consigna],
                                      None if objetivo is None else [round(float(v), 5) for v in objetivo],
                                      irc5.get('mciState'), irc5.get('motorState'), irc5.get('rapidExecState'),
                                      bool(retenido)))
        return True

    # ---- grabación por paquete (egm.verificar) ----
    def grabar(self, activo):
        """activo=True empieza a grabar cada paquete; False devuelve lo grabado y para."""
        with self.cerrojo:
            if activo:
                self.registro = []
                return None
            datos, self.registro = self.registro or [], None
            return datos

    def _mantener(self, q_med):
        self.lim.reiniciar(q_med)
        return q_med.copy()

    def correr(self, parar):
        while not parar.is_set():
            self.paso(.05)

    def instantanea(self):
        ahora = self.reloj()
        with self.cerrojo:
            enlace = self.ultimo is not None and ahora - self.ultimo < self.cfg['enlace_vigencia_s']
            n = len(self.llegadas)
            hz = n / VENTANA_S if enlace else 0.
            lat = (sum(self.latencias) / len(self.latencias)) if self.latencias else None
            return {'activo': self.activo, 'enlace': enlace, 'hz': round(hz, 1),
                    'latencia_ms': None if lat is None else round(lat, 3), 'paquetes': self.paquetes,
                    'perdidos': self.perdidos, 'retenido': self.retenido or not enlace,
                    'motivo_retencion': self.motivo if enlace else 'sin_enlace',
                    'error_seguimiento_deg': self.error_seguimiento,
                    'q_medido': None if self.q_medido is None else [float(v) for v in self.q_medido],
                    'q_consigna': None if self.q_consigna is None else [float(v) for v in self.q_consigna],
                    'robot_sano': self.sano, 'retenido_manual': self.retenido_manual,
                    'en_espera': self.motivo in ('sin_objetivo', 'objetivo_obsoleto', 'inactivo'), 'irc5': dict(self.irc5), 'periodo_ms': _estadistica(self.periodos)}


def _estadistica(valores):
    """{media, p99, max} en ms de los últimos periodos (None si no hay)."""
    if not valores:
        return None
    a = np.sort(np.fromiter(valores, float))
    return {'media': round(float(a.mean()), 3), 'p99': round(float(a[min(len(a) - 1, int(.99 * len(a)))]), 3),
            'max': round(float(a[-1]), 3)}
