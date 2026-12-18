"""Arranca los cuatro nodos de la celda, junta sus registros y los cierra juntos. `./brazo.sh celda-ros` y el botón INICIAR del panel.

Pide la contraseña RWS una sola vez (o la lee con --clave-stdin) y la pasa al nodo del robot por su entrada estándar: no queda en
argumentos, variables ni archivos."""
import argparse
import getpass
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

PAQUETE = 'irb120_vision.celda_ros.'


def ordenes(a):
    """{nombre: argumentos de python} de cada nodo."""
    per, sim = ['--perfil', str(a.perfil)], ['--simulado'] if a.simulado else []
    vel = ['--velocidad', str(a.velocidad), '--velocidad-viaje', str(a.velocidad_viaje), '--velocidad-agarre', str(a.velocidad_agarre)]
    d = {'robot': ['nodo_robot', *per, *vel, *sim, *(['--continuo'] if a.continuo else []), *([] if a.simulado else ['--clave-stdin'])],
         'vision': ['nodo_vision', *per, *sim, *(['--pose-fija', *map(str, a.pose_fija)] if a.simulado and a.pose_fija else [])]}
    if a.plc:
        d['plc'] = ['nodo_plc', *sim]
    d['ciclo'] = ['nodo_ciclo', *per, *(['--plc'] if a.plc else []), *(['--pinza-vacia'] if a.pinza_vacia else []),
                  *(['--calibrar-robot'] if a.calibrar_robot else []), *(['--una-vez'] if a.una_vez else []), *(['--baile'] if a.baile else [])]
    return {k: [sys.executable, '-u', '-m', PAQUETE + v[0], *v[1:]] for k, v in d.items()}


def _leer(nombre, proc):
    for linea in proc.stdout:
        print(f'{nombre:>6} | {linea.rstrip()}', flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    for n, v in (('--velocidad', 30), ('--velocidad-viaje', 70), ('--velocidad-agarre', 10)):
        ap.add_argument(n, type=int, default=v)
    for n in ('--plc', '--simulado', '--pinza-vacia', '--calibrar-robot', '--una-vez', '--baile', '--continuo', '--clave-stdin'):
        ap.add_argument(n, action='store_true')
    ap.add_argument('--pose-fija', type=float, nargs=3, metavar=('X', 'Y', 'YAW'), help='con --simulado: dónde está la caja')
    ap.add_argument('--rapido', action='store_true', help='40 / 100 / 12 %% (normal / por el aire / llegando a la caja) en vez de 30 / 70 / 10')
    ap.add_argument('--lento', action='store_true', help='15 / 30 / 5 %%, las de los primeros agarres reales (16/12)')
    a = ap.parse_args(argv)
    if a.rapido:
        a.velocidad, a.velocidad_viaje, a.velocidad_agarre = 40, 100, 12
    if a.lento:
        a.velocidad, a.velocidad_viaje, a.velocidad_agarre = 15, 30, 5
    clave = None
    if not a.simulado:
        clave = sys.stdin.readline() if a.clave_stdin else getpass.getpass('Contraseña RWS de "Default User" (no se guarda; NO se ve al escribir): ') + '\n'
    parar = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: parar.set())
    procs = {}
    try:
        for nombre, orden in ordenes(a).items():
            p = subprocess.Popen(orden, stdin=subprocess.PIPE if nombre == 'robot' and clave else subprocess.DEVNULL,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
            if nombre == 'robot' and clave:
                p.stdin.write(clave)
                p.stdin.close()
                clave = None
            procs[nombre] = p
            threading.Thread(target=_leer, args=(nombre, p), daemon=True).start()
        while not parar.wait(0.3):
            caidos = [n for n, p in procs.items() if p.poll() is not None]
            if caidos:
                print(f'[celda] terminó el nodo {", ".join(caidos)}: se cierran los demás', flush=True)
                break
    finally:
        for n in ('ciclo', 'vision', 'plc', 'robot'):
            if n in procs and procs[n].poll() is None:
                procs[n].send_signal(signal.SIGTERM)
        t0 = time.time()
        for p in procs.values():
            try:
                p.wait(max(0.1, 5 - (time.time() - t0)))
            except subprocess.TimeoutExpired:
                p.kill()
        print('[celda] nodos cerrados. Esto NO detiene el robot: Stop en el FlexPendant.', flush=True)
    return procs['ciclo'].returncode or 0 if 'ciclo' in procs else 1


if __name__ == '__main__':
    raise SystemExit(main())
