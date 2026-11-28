"""IRC5 simulado para EGM: UDP real en localhost, EgmRobot cada 4 ms, sigue la consigna con retardo de 1.er orden.

Reutiliza SimulatedController (simulador.py: solo envía a 127.0.0.1, mismo protobuf). Nunca habla con un robot.
  python -m irb120_control.egm.sim_irc5 [--destino 127.0.0.1:6510] [--tau 0.04]   (proceso irb120_egm_sim)
"""
import argparse
import math
import signal
import threading
import time

import numpy as np

from irb120_control.protocolo import pb
from irb120_control.simulador import SimulatedController

INICIO = [0., 0., 0., 0., 30., 0.]   # «reposo» del panel
VEL_MAX_DEG_S = 250.


class SimIrc5(SimulatedController):
    def __init__(self, destino=('127.0.0.1', 6510), q=None, periodo=.004, tau=.04):
        super().__init__(destino, INICIO if q is None else q, periodo)
        self.tau = tau
        self.ciclos = 0

    def run(self):
        secuencia = 0
        siguiente = time.monotonic()
        paso = 1. - math.exp(-self.period / self.tau)
        while not self.stop.is_set():
            siguiente += self.period
            while True:
                try:
                    data, _ = self.socket.recvfrom(4096)
                except BlockingIOError:
                    break
                paquete = pb.EgmSensor()
                paquete.ParseFromString(data)
                comando = np.array(paquete.planned.joints.joints, dtype=float)
                if comando.shape == (6,) and np.isfinite(comando).all():
                    self.command = comando
                    self.commands.append(comando)
            if len(self.commands) > 1000:
                del self.commands[:-100]
            tope = VEL_MAX_DEG_S * self.period
            self.q = self.q + np.clip((self.command - self.q) * paso, -tope, tope)
            mensaje = pb.EgmRobot()
            mensaje.header.seqno, mensaje.header.mtype = secuencia, pb.EgmHeader.MSGTYPE_DATA
            mensaje.header.tm = int(time.monotonic() * 1000) & 0xffffffff
            mensaje.feedBack.joints.joints.extend(self.q.tolist())
            mensaje.motorState.state = pb.EgmMotorState.MOTORS_ON
            mensaje.rapidExecState.state = pb.EgmRapidCtrlExecState.RAPID_RUNNING
            mensaje.mciState.state = pb.EgmMCIState.MCI_RUNNING
            mensaje.mciConvergenceMet = bool(np.max(np.abs(self.command - self.q)) < .1)
            mensaje.utilizationRate = 10.   # % del ciclo de 4 ms usado (valor fijo en simulación)
            self.socket.sendto(mensaje.SerializeToString(), self.destination)
            secuencia = (secuencia + 1) & 0xffffffff
            self.ciclos += 1
            espera = siguiente - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            else:
                siguiente = time.monotonic()   # atrasado: no acumular deuda


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--destino', default='127.0.0.1:6510')
    parser.add_argument('--periodo', type=float, default=.004)
    parser.add_argument('--tau', type=float, default=.04)
    args = parser.parse_args(argv)
    ip, puerto = args.destino.rsplit(':', 1)
    sim = SimIrc5((ip, int(puerto)), periodo=args.periodo, tau=args.tau)
    parar = threading.Event()
    for senal in (signal.SIGINT, signal.SIGTERM):
        signal.signal(senal, lambda *_: parar.set())
    sim.start()
    print(f'IRC5 simulado: EgmRobot cada {args.periodo * 1000:g} ms hacia {args.destino} (solo localhost).', flush=True)
    parar.wait()
    sim.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
