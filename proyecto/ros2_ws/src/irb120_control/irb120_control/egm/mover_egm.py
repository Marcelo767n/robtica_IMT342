"""«Mover» por EGM con la MISMA interfaz que Mover (RWS) y SimulatedMover. Sin ROS.

Con EGM activo el panel cambia su `mover` por este: «Enviar», las trayectorias (pausar, cancelar, detener
al final), las 4 verificaciones y el registro de llegadas siguen siendo los del panel; solo cambia el canal
del movimiento. Cada `send` genera una «zanahoria» (objetivo intermedio) a 50 Hz que avanza por el tramo
(recta articular = MoveAbsJ, o recta cartesiana del TCP = MoveL con IK de Pieper) y la publica en
/irb120/egm/objetivo_q; el nodo irb120_egm la sigue a 4 ms con su limitador (red de seguridad).

Lo demás (estado, mastership, lectura del controlador, módulo instalado…) se delega en el mover interno.
"""
import math
import threading
import time

import numpy as np

from irb120_control.panel.limites import EXT, clean_target
from irb120_control.rws_j6 import Refused

VEL_ART_DEG_S = 60.       # 100 % ≈ 60 °/s, la misma convención que el RAPID v4/v5 y el simulador
VEL_LIN_MM_S = 250.       # 100 % ≈ 250 mm/s
PERIODO_S = .02           # zanahoria a 50 Hz
MEDIDA_VIGENCIA_S = .5
LLEGADA_DEG = .02         # = ARRIVAL_DEG de rws_mover
ASENTAMIENTO_S = 5.       # tiempo máximo para asentarse tras terminar la zanahoria
ADELANTO_DEG = 5.         # la zanahoria nunca va más de esto por delante de la postura medida
ATASCO_S = 3.             # si el robot no sigue a la zanahoria durante esto, se rechaza el tramo
NO_LLEGA_DEG = .5         # tras asentarse, más error que esto = no llegó (retenido, límite…)
EGM_VEL_POR_PCT = 1.      # misma escala que el panel: 100 % = 60 °/s (config/egm.yaml vel_max_deg_s)


def perfil(u):
    """Perfil suave 0→1 (velocidad nula en los extremos): s = 3u² − 2u³."""
    u = min(max(u, 0.), 1.)
    return u * u * (3. - 2. * u)


def _cinematica():
    from irb120_control.panel.cinematica import kinematics
    return kinematics()


def _slerp(q0, q1, s):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = float(np.dot(q0, q1))
    if d < 0.:
        q1, d = -q1, -d
    if d > .9995:
        q = q0 + s * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - s) * th) * q0 + math.sin(s * th) * q1) / math.sin(th)


def camino_lineal(q0_deg, pose_tool0, muestras):
    """Recta cartesiana de tool0 desde FK(q0) hasta pose_tool0 [x, y, z mm, qw, qx, qy, qz] → lista de q (°).

    Cada muestra se resuelve con la IK de Pieper eligiendo la rama más cercana a la muestra anterior
    (sin saltos de configuración). Refused si algún punto no es alcanzable."""
    np_, dh, pieper, transforms = _cinematica()
    T0 = dh.forward_kinematics(np.deg2rad(q0_deg))
    p0 = T0[:3, 3]
    x0, y0, z0, w0 = transforms.matrix_to_quaternion(T0[:3, :3])
    p1 = np.array(pose_tool0[:3], float) / 1000.
    w1, x1, y1, z1 = pose_tool0[3:7]
    c0, c1 = np.array([x0, y0, z0, w0]), np.array([x1, y1, z1, w1], float)
    c1 = c1 / np.linalg.norm(c1)
    q_prev = np.deg2rad(q0_deg)
    camino = []
    for k in range(1, muestras + 1):
        s = k / muestras
        x, y, z, w = _slerp(c0, c1, s)
        T = transforms.pose_matrix(tuple(p0 + s * (p1 - p0)), transforms.quaternion_to_matrix(x, y, z, w))
        T = T @ dh.tcp_transform()            # analyze_pose trabaja con la pose del TCP
        try:
            decisiones = pieper.rank_candidates(pieper.analyze_pose(T, q_prev), q_prev)
        except (ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
            raise Refused(f'Tramo lineal por EGM: IK falló en el {s * 100:.0f} % del recorrido: {exc}') from exc
        candidatos = [d.candidate.q for d in decisiones if d.admissible and d.candidate.q is not None]
        if not candidatos:
            raise Refused(f'Tramo lineal por EGM: el {s * 100:.0f} % del recorrido no es alcanzable.')
        q = min(candidatos, key=lambda c: float(np.max(np.abs(np.asarray(c) - q_prev))))
        q_prev = np.asarray(q, float)
        camino.append([float(v) for v in np.rad2deg(q_prev)])
    return camino


class MoverEgm:
    """Envuelve al mover del panel. publicar_q(q_deg) y publicar_orden(dict) los pone el puente ROS."""

    is_v4 = staticmethod(lambda: False)
    module_version = 'egm'

    def __init__(self, interno, publicar_q, publicar_orden, cancel=None, reloj=time.monotonic, sleep=time.sleep,
                 llegada_deg=LLEGADA_DEG, asentamiento_s=ASENTAMIENTO_S):
        self.interno, self.publicar_q, self.publicar_orden = interno, publicar_q, publicar_orden
        self.cancel = cancel or threading.Event()
        self.reloj, self.sleep = reloj, sleep
        self.llegada_deg, self.asentamiento_s = llegada_deg, asentamiento_s
        self.cerrojo = threading.Lock()
        self.q_egm, self.t_egm = None, None
        self.seq = 0
        self.pct = int(getattr(interno, 'pct', None) or 20)
        self.last_order = None

    def __getattr__(self, nombre):            # status, lock, rmmp, ready, controller_pose, finish, write…
        return getattr(self.interno, nombre)

    # ---------- medida ----------
    def medida(self, q_deg):
        """Postura medida por EGM (grados). La llama el puente ROS a 50 Hz."""
        q = [float(v) for v in q_deg]
        with self.cerrojo:
            self.q_egm, self.t_egm = q, self.reloj()
        if hasattr(self.interno, 'q') and not hasattr(self.interno, 'session'):
            self.interno.q = list(q)          # panel simulado: su robot ficticio sigue a la medida EGM

    def _q(self):
        with self.cerrojo:
            if self.q_egm is None or self.reloj() - self.t_egm > MEDIDA_VIGENCIA_S:
                raise Refused('Sin medida EGM reciente (> 0,5 s): ¿está corriendo irb120_egm y llegan paquetes '
                              'del IRC5?')
            return list(self.q_egm)

    def joints(self):
        q = self._q()
        if getattr(self.interno, 'on_joints', None) is not None:
            self.interno.on_joints(list(q))
        return [q, list(EXT)]

    def step_limit(self):
        return 360.

    def ready(self, state):
        """Con EGM solo importa lo que impide mover por EGM: motores encendidos y no manual al 100 %.

        Los avisos sobre el módulo LabJointRws (variante, AUTO…) no afectan al movimiento por EGM."""
        problemas = self.interno.ready(state)
        return [p for p in problemas if p.startswith(('motores', 'modo manual 100'))]

    # ---------- velocidad ----------
    def set_speed(self, pct):
        valor = self.interno.set_speed(pct)
        self.pct = int(valor)
        self.publicar_orden({'accion': 'velocidad', 'valor': max(1., min(100., self.pct * EGM_VEL_POR_PCT))})
        return valor

    # ---------- movimiento ----------
    def send(self, target, step=360., timeout=120., echo=print, tipo='articular', pose_tool0=None):
        """Un tramo por EGM. Misma firma y mismo resultado que Mover.send."""
        if tipo not in ('articular', 'lineal'):
            raise Refused(f"Tipo de movimiento «{tipo}»: debe ser 'articular' o 'lineal'.")
        goal = clean_target([float(v) for v in target[0]])
        q0 = self._q()
        self.last_order = {'tipo': tipo, 'pose_tool0': pose_tool0}
        vel = VEL_ART_DEG_S * self.pct / 100.
        if tipo == 'lineal':
            if pose_tool0 is None:
                raise Refused('El movimiento lineal necesita pose_tool0 [x, y, z mm, qw, qx, qy, qz].')
            np_, dh, _, _ = _cinematica()
            p0 = dh.forward_kinematics(np.deg2rad(q0))[:3, 3] * 1000.
            dist = float(np.linalg.norm(np.array(pose_tool0[:3], float) - p0))
            duracion = max(dist / (VEL_LIN_MM_S * self.pct / 100.), max(abs(a - b) for a, b in zip(goal, q0)) / vel)
            muestras = max(2, int(math.ceil(duracion / PERIODO_S)))
            camino = camino_lineal(q0, pose_tool0, muestras)
            camino[-1] = list(goal)
            def punto(s):
                i = min(len(camino) - 1, int(s * (len(camino) - 1) + 1e-9))
                return camino[i]
        else:
            duracion = max(abs(a - b) for a, b in zip(goal, q0)) / vel
            def punto(s):
                return [a + (b - a) * s for a, b in zip(q0, goal)]
        self.seq += 1
        self.publicar_orden({'accion': 'soltar'})
        echo(f'EGM {tipo}: ≈ {duracion:.1f} s al {self.pct} % → ' + ', '.join(f'{v:.3f}' for v in goal))
        # La zanahoria avanza con el tiempo, pero SOLO si el robot la va siguiendo (a ≤ ADELANTO_DEG): nunca se
        # escapa y el limitador del nodo nunca ve un salto. Si el robot no sigue (retenido, límite) se rechaza.
        s, t_previo = 0., self.reloj()
        t_avance = t_previo
        while True:
            self._cancelado(echo)
            q = self._q()
            ahora = self.reloj()
            dt, t_previo = ahora - t_previo, ahora
            actual = punto(perfil(s))
            if max(abs(a - b) for a, b in zip(actual, q)) <= ADELANTO_DEG:
                s = 1. if duracion <= 0 else min(1., s + dt / duracion)
                t_avance = ahora
            elif ahora - t_avance > ATASCO_S:
                self.publicar_q(q)              # deja de tirar: el objetivo pasa a ser donde está
                raise Refused(f'EGM: el robot no sigue la consigna desde hace {ATASCO_S:g} s (queda a '
                              f'{max(abs(a - b) for a, b in zip(actual, q)):.1f}°). Ver el motivo en la pestaña '
                              '«EGM» (retenido, límite, altura…).')
            self.publicar_q(punto(perfil(s)))
            if s >= 1.:
                break
            self.sleep(PERIODO_S)
        inicio = self.reloj()
        while True:                            # asentamiento: el objetivo ya es el destino
            self._cancelado(echo)
            self.publicar_q(list(goal))
            q = self._q()
            error = max(abs(a - b) for a, b in zip(q, goal))
            if error <= self.llegada_deg or self.reloj() - inicio > self.asentamiento_s:
                break
            self.sleep(PERIODO_S)
        echo(f'  falta {error:7.3f}° | robot: llegada (EGM)')
        if error > NO_LLEGA_DEG:
            raise Refused(f'EGM: el robot no llegó al destino (falta {error:.2f}°). Ver el motivo en la pestaña «EGM».')
        return {'seq': self.seq, 'code': 2, 'joints_deg': q, 'max_error_deg': error}

    def _cancelado(self, echo):
        if self.cancel.is_set():
            try:
                self.publicar_q(self._q())     # el objetivo pasa a ser donde está: frena con el limitador
            except Refused:
                pass
            echo('CANCELADO: el robot frena y queda donde está (EGM).')
            raise Refused('CANCELADO: el robot se detuvo donde estaba (EGM).')
