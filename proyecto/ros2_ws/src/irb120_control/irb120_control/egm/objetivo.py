"""Objetivo del seguimiento: pose del TCP (IK de Pieper) o ángulos directos, con vigencia. Puro: sin ROS.

La IK se resuelve al llegar cada objetivo (≈ 30 Hz de la visión), no en el ciclo de 4 ms; el ciclo solo
pregunta `actual(ahora)`. Rama: la que elige el panel (cinemática.solve_pose) respecto a la postura medida.
"""
import threading
import time

from irb120_control.panel.cinematica import pose_desde_cuaternion, solve_pose
from irb120_control.rws_j6 import Refused


class Objetivo:
    def __init__(self, vigencia_s=.3, reloj=time.monotonic, resolver=solve_pose):
        self.vigencia_s, self.reloj, self.resolver = vigencia_s, reloj, resolver
        self.cerrojo = threading.Lock()
        self.q = None            # grados
        self.motivo = 'sin_objetivo'
        self.instante = None
        self.origen = None

    def _guardar(self, q, motivo, origen):
        with self.cerrojo:
            self.q, self.motivo, self.instante, self.origen = q, motivo, self.reloj(), origen

    def poner_pose(self, frame_id, xyz_m, quat_xyzw, q_referencia_deg):
        """Pose del TCP en base_link (m, cuaternión) → objetivo articular. Devuelve el motivo ('' si vale)."""
        try:
            pose = pose_desde_cuaternion(frame_id, xyz_m, quat_xyzw)
            resultado = self.resolver(pose, list(q_referencia_deg), 'tcp')
        except Refused as exc:
            self._guardar(None, f'pose_invalida: {exc}', 'pose')
            return self.motivo
        fila = next((r for r in resultado['ramas'] if r['rama'] == resultado['elegida']), None)
        if fila is None:
            self._guardar(None, 'inalcanzable', 'pose')
            return self.motivo
        self._guardar([float(v) for v in fila['q']], '', 'pose')
        return ''

    def poner_q(self, q_deg):
        """Objetivo articular directo (grados, 6 valores finitos)."""
        try:
            valores = [float(v) for v in q_deg]
        except (TypeError, ValueError):
            valores = []
        if len(valores) != 6 or any(v != v or abs(v) > 1e4 for v in valores):
            self._guardar(None, 'q_invalido', 'q')
            return self.motivo
        self._guardar(valores, '', 'q')
        return ''

    def edad_s(self):
        with self.cerrojo:
            return None if self.instante is None else self.reloj() - self.instante

    def actual(self):
        """(q o None, motivo): None si no hay, está caducado (> vigencia) o no era válido."""
        with self.cerrojo:
            if self.instante is None:
                return None, 'sin_objetivo'
            if self.reloj() - self.instante > self.vigencia_s:
                return None, 'objetivo_obsoleto'
            return (list(self.q), '') if self.q is not None else (None, self.motivo)
