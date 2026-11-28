"""Extremo a extremo por UDP real en localhost: IRC5 simulado a 4 ms + servidor EGM siguiendo un objetivo móvil."""
import math
from pathlib import Path
import sys
import threading
import time
import unittest

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[3] / 'src/irb120_conexion')]
from irb120_control.egm import config as cfgmod
from irb120_control.egm.limitador import Limitador
from irb120_control.egm.objetivo import Objetivo
from irb120_control.egm.servidor import Servidor
from irb120_control.egm.sim_irc5 import SimIrc5
from irb120_control.protocolo import EGMTransport

Q0 = np.array([0., 0., 0., 0., 30., 0.])


def ejecutar(segundos, pct=30., amplitud=8., frecuencia=.4, altura=None):
    """Devuelve (estado final, error máximo objetivo−medido tras 0,7 s, ciclos del simulador)."""
    cfg = cfgmod.cargar(simulado=True)
    cfg.update(puerto=0, velocidad_pct=pct, iniciar_retenido=False)
    transporte = EGMTransport('127.0.0.1', 0, '127.0.0.1')
    sim = SimIrc5(transporte.address, q=Q0, periodo=.004, tau=.04)
    lim = Limitador(cfg) if altura is None else Limitador(cfg, altura=altura)
    objetivo = Objetivo(cfg['objetivo_vigencia_s'])
    servidor = Servidor(transporte, lim, objetivo, cfg)
    servidor.poner_activo(True)
    parar = threading.Event()
    hilo = threading.Thread(target=servidor.correr, args=(parar,), daemon=True)
    hilo.start()
    sim.start()
    inicio, maximo = time.monotonic(), 0.
    try:
        while time.monotonic() - inicio < segundos:
            t = time.monotonic() - inicio
            objetivo.poner_q(Q0 + [amplitud * math.sin(2 * math.pi * frecuencia * t), 0, 0, 0, 0, 0])
            time.sleep(.02)
            st = servidor.instantanea()
            if t > .7 and st['error_seguimiento_deg'] is not None:
                maximo = max(maximo, st['error_seguimiento_deg'])
        final = servidor.instantanea()
    finally:
        parar.set()
        hilo.join(2)
        sim.close()
        transporte.close()
    return final, maximo, sim.ciclos


class E2ETests(unittest.TestCase):
    def test_sigue_un_objetivo_movil_a_mas_de_200_hz(self):
        st, error_max, ciclos = ejecutar(2.)
        self.assertGreaterEqual(st['hz'], 200., st)
        self.assertTrue(st['enlace'])
        self.assertLess(st['latencia_ms'], 4.)
        self.assertLess(error_max, 8., error_max)        # amplitud 8°: no se queda quieto ni se dispara
        self.assertFalse(st['retenido'], st['motivo_retencion'])
        self.assertLess(st['perdidos'], max(5, .05 * st['paquetes']))


if __name__ == '__main__':
    unittest.main()
