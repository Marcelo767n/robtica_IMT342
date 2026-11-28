"""Generador de consigna articular por ciclo (4 ms). Puro: sin red ni ROS.

Cada ciclo recibe el objetivo articular y la postura medida y devuelve la siguiente consigna, siempre con:
velocidad y aceleración por eje acotadas (escaladas por velocidad_pct), límites articulares con margen,
altura mínima del TCP (FK) y rechazo de saltos. Si algo falla devuelve la postura medida (retener).
"""
from dataclasses import dataclass

import numpy as np

from irb120_control.rws_j6 import LIMITS


@dataclass
class Salida:
    q: np.ndarray            # consigna de este ciclo (grados)
    retenido: bool
    motivo: str = ''


def altura_tcp_mm(q_deg):
    """Altura z del TCP del proyecto sobre la base (mm), por la cinemática directa del Hito 2."""
    from irb120_control.panel.cinematica import kinematics
    np_, dh, _, _ = kinematics()
    return float(dh.forward_kinematics_tcp(np_.deg2rad(q_deg))[2, 3] * 1000.)


class Limitador:
    def __init__(self, cfg, altura=altura_tcp_mm):
        margen = float(cfg['margen_limites_deg'])
        self.lo = np.array([lo + margen for lo, _ in LIMITS], dtype=float)
        self.hi = np.array([hi - margen for _, hi in LIMITS], dtype=float)
        self.vel_base, self.acc_base = float(cfg['vel_max_deg_s']), float(cfg['acc_max_deg_s2'])
        self.tope = float(cfg['velocidad_tope_pct'])
        self.pct = min(float(cfg['velocidad_pct']), self.tope)
        self.altura_min, self.salto_max = float(cfg['altura_min_mm']), float(cfg['salto_max_deg'])
        self.seguimiento_max = float(cfg['error_seguimiento_max_deg'])
        self.altura = altura
        self.q = None            # última consigna
        self.v = np.zeros(6)     # velocidad de la consigna (°/s)
        self.z = None            # altura del TCP de la última consigna

    def poner_velocidad(self, pct):
        """Velocidad en %, acotada a (0, tope]."""
        pct = float(pct)
        if not np.isfinite(pct) or pct <= 0:
            raise ValueError('La velocidad debe ser mayor que 0.')
        self.pct = min(pct, self.tope)
        return self.pct

    @property
    def vel_max(self):
        return self.vel_base * self.pct / 100.

    @property
    def acc_max(self):
        return self.acc_base * self.pct / 100.

    def reiniciar(self, q_medido):
        self.q, self.v = np.array(q_medido, dtype=float), np.zeros(6)
        self.z = self.altura(self.q)

    def _retener(self, q_medido, motivo):
        self.reiniciar(q_medido)
        return Salida(self.q.copy(), True, motivo)

    def paso(self, q_medido, q_objetivo, dt):
        """Siguiente consigna. q_objetivo=None → retener («sin objetivo»)."""
        q_medido = np.asarray(q_medido, dtype=float)
        if q_objetivo is None:
            return self._retener(q_medido, 'sin_objetivo')
        q_objetivo = np.asarray(q_objetivo, dtype=float)
        if not (np.isfinite(q_objetivo).all() and np.isfinite(q_medido).all()):
            return self._retener(q_medido, 'no_finito')
        if self.q is None:
            self.reiniciar(q_medido)
        if np.max(np.abs(q_objetivo - q_medido)) > self.salto_max:
            return self._retener(q_medido, 'salto')
        if np.max(np.abs(self.q - q_medido)) > self.seguimiento_max:
            return self._retener(q_medido, 'seguimiento')
        objetivo = np.clip(q_objetivo, self.lo, self.hi)
        error = objetivo - self.q
        v_max, a_max = self.vel_max, self.acc_max
        deseada = np.sign(error) * np.minimum(np.minimum(v_max, np.sqrt(2. * a_max * np.abs(error))),
                                              np.abs(error) / dt)
        v = self.v + np.clip(deseada - self.v, -a_max * dt, a_max * dt)
        q = np.clip(self.q + v * dt, self.lo, self.hi)
        z_nueva = self.altura(q)
        if z_nueva < self.altura_min and z_nueva < self.z - 1e-9:
            self.v = np.zeros(6)       # se queda donde está; no baja más del mínimo
            return Salida(self.q.copy(), True, 'altura')
        self.q, self.v, self.z = q, v, z_nueva
        return Salida(q.copy(), False)
