"""Verificación de que el robot se mueve de verdad por EGM (evidencia como en el Hito 3).

Con EGM activo (brazo egm), hace una prueba corta y segura: una senoidal de ±amplitud° alrededor de la postura
actual en UN eje, lenta, mientras el nodo irb120_egm graba CADA paquete de 4 ms (consigna, medida, estados que
informa el IRC5). Después analiza la grabación, escribe la evidencia y dice si EGM queda confirmado:

  docs/conexion_abb/evidencias/egm_verificacion_<fecha>.json   (resumen + muestras)
  docs/conexion_abb/evidencias/egm_verificacion_<fecha>.png    (consigna vs medida, histograma del periodo)

  python -m irb120_control.egm.verificar [--eje 6] [--amplitud 2] [--periodo 4] [--duracion 10] [--salida DIR]

El análisis (`analizar`) es puro y se prueba sin ROS.
"""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np

HZ_NOMINAL = 250.
HZ_MIN = 200.            # por debajo no es un enlace EGM sano de 4 ms
P99_MAX_MS = 8.          # dos ciclos
AMPLITUD_MAX = 5.        # la prueba nunca mueve más que esto
EJES_NOMBRE = [f'J{i + 1}' for i in range(6)]


def analizar(campos, muestras, eje, amplitud):
    """Resumen de la grabación por paquete → dict con 'confirmado' y los motivos si no."""
    i = {c: k for k, c in enumerate(campos)}
    n = len(muestras)
    if n < 10:
        return {'confirmado': False, 'paquetes': n, 'motivos': ['casi no llegaron paquetes EGM del IRC5']}
    t = np.array([m[i['t']] for m in muestras], float)
    seq = np.array([m[i['seq']] for m in muestras], np.int64)
    med = np.array([m[i['q_medido']] for m in muestras], float)
    cons = np.array([m[i['q_consigna']] for m in muestras], float)
    periodos = np.diff(t) * 1000.
    duracion = float(t[-1] - t[0])
    perdidos = int(np.sum(np.maximum(0, (np.diff(seq) & 0xffffffff) - 1)))
    hz = (n - 1) / duracion if duracion > 0 else 0.
    estados = {c: sorted({m[i[c]] for m in muestras if m[i[c]] is not None})
               for c in ('mciState', 'motorState', 'rapidExecState')}
    mci_running = sum(1 for m in muestras if m[i['mciState']] == 'MCI_RUNNING') / n
    retenido = sum(1 for m in muestras if m[i['retenido']]) / n
    error = np.abs(cons[:, eje] - med[:, eje])
    otros = [k for k in range(6) if k != eje]
    quietos = float(np.max(np.ptp(med[:, otros], axis=0))) if otros else 0.
    recorrido = float(np.ptp(med[:, eje]))
    resumen = {
        'paquetes': n, 'duracion_s': round(duracion, 3), 'hz': round(hz, 1),
        'periodo_ms': {'media': round(float(periodos.mean()), 3),
                       'p99': round(float(np.percentile(periodos, 99)), 3), 'max': round(float(periodos.max()), 3)},
        'perdidos': perdidos, 'estados_irc5': estados, 'mci_running_frac': round(mci_running, 4),
        'retenido_frac': round(retenido, 4), 'eje': EJES_NOMBRE[eje], 'amplitud_deg': amplitud,
        'recorrido_medido_deg': round(recorrido, 4), 'error_seguimiento_max_deg': round(float(error.max()), 4),
        'error_seguimiento_medio_deg': round(float(error.mean()), 4), 'otros_ejes_variacion_max_deg': round(quietos, 4),
    }
    motivos = []
    if hz < HZ_MIN:
        motivos.append(f'frecuencia {hz:.0f} Hz < {HZ_MIN:.0f} Hz')
    if resumen['periodo_ms']['p99'] > P99_MAX_MS:
        motivos.append(f"p99 del periodo {resumen['periodo_ms']['p99']:.1f} ms > {P99_MAX_MS:g} ms")
    if mci_running < .9:
        motivos.append(f'el IRC5 informó MCI_RUNNING solo en el {mci_running * 100:.0f} % de los paquetes')
    if 'MOTORS_ON' not in estados['motorState']:
        motivos.append('el IRC5 no informó motores encendidos')
    if recorrido < amplitud:            # la senoidal debía mover el eje ≈ 2·amplitud
        motivos.append(f'el eje {EJES_NOMBRE[eje]} solo se movió {recorrido:.3f}° (se esperaba ≈ {2 * amplitud:g}°)')
    if retenido > .2:
        motivos.append(f'consigna retenida en el {retenido * 100:.0f} % de los paquetes')
    resumen['confirmado'] = not motivos
    resumen['motivos'] = motivos
    return resumen


def texto_resumen(r):
    if r.get('confirmado'):
        estados = ', '.join(f"{k}={'/'.join(v)}" for k, v in r['estados_irc5'].items())
        return (f"EGM confirmado: {r['paquetes']} paquetes a {r['hz']:.0f} Hz (periodo medio {r['periodo_ms']['media']:.2f} ms, "
                f"p99 {r['periodo_ms']['p99']:.2f} ms), {estados}; {r['eje']} recorrió {r['recorrido_medido_deg']:.2f}°, "
                f"error de seguimiento máx {r['error_seguimiento_max_deg']:.3f}°, perdidos {r['perdidos']}.")
    return 'EGM NO confirmado: ' + '; '.join(r.get('motivos') or ['sin datos'])


def figura(ruta_json, ruta_png):
    """PNG con consigna vs medida del eje probado y el histograma del periodo (necesita matplotlib)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    datos = json.loads(Path(ruta_json).read_text(encoding='utf-8'))
    i = {c: k for k, c in enumerate(datos['campos'])}
    m, eje = datos['muestras'], datos['resumen'].get('eje_indice', 5)
    t = np.array([x[i['t']] for x in m])
    t = t - t[0]
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4))
    a.plot(t, [x[i['q_consigna']][eje] for x in m], label='consigna EGM (PC)')
    a.plot(t, [x[i['q_medido']][eje] for x in m], '--', label='medida (IRC5)')
    a.set_xlabel('t [s]'), a.set_ylabel(f'{EJES_NOMBRE[eje]} [°]'), a.legend(), a.grid(alpha=.3)
    a.set_title('Consigna vs medida, un punto cada paquete EGM')
    b.hist(np.diff(t) * 1000., bins=60)
    b.set_xlabel('periodo entre paquetes [ms]'), b.set_ylabel('paquetes'), b.grid(alpha=.3)
    b.set_title(f"{datos['resumen']['hz']:.0f} Hz, p99 {datos['resumen']['periodo_ms']['p99']:.2f} ms")
    fig.tight_layout()
    fig.savefig(ruta_png, dpi=110)


def _figura_segura(ruta_json, ruta_png):
    try:
        figura(ruta_json, ruta_png)
        return True
    except ImportError:          # el venv de ROS no tiene matplotlib: se usa el python del sistema
        raiz = Path(__file__).resolve().parents[2]          # src/irb120_control (+ irb120_conexion al lado)
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(raiz), str(raiz.parent / 'irb120_conexion')]))
        r = subprocess.run(['/usr/bin/python3', '-c', 'import sys; from irb120_control.egm.verificar import figura; '
                            'figura(sys.argv[1], sys.argv[2])', str(ruta_json), str(ruta_png)],
                           env=env, capture_output=True, text=True, timeout=120)
        return r.returncode == 0


def carpeta_evidencias():
    from irb120_conexion.rutas import PROJECT
    return PROJECT / 'docs/conexion_abb/evidencias'


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--eje', type=int, default=6, choices=range(1, 7), help='eje que oscila (por defecto J6)')
    p.add_argument('--amplitud', type=float, default=2., help=f'grados (máx {AMPLITUD_MAX:g})')
    p.add_argument('--periodo', type=float, default=4., help='periodo de la senoidal en s (≥ 2)')
    p.add_argument('--duracion', type=float, default=10., help='segundos de grabación (≤ 60)')
    p.add_argument('--salida', help='carpeta de la evidencia (por defecto docs/conexion_abb/evidencias)')
    a = p.parse_args(argv)
    if not 0 < a.amplitud <= AMPLITUD_MAX or a.periodo < 2. or not 2. <= a.duracion <= 60.:
        p.error(f'amplitud en (0, {AMPLITUD_MAX:g}]°, periodo ≥ 2 s y duración entre 2 y 60 s')
    eje = a.eje - 1

    import rclpy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    rclpy.init(args=[])
    nodo = rclpy.create_node('irb120_egm_verificar')
    estado = {}
    nodo.create_subscription(String, '/irb120/egm/estado', lambda m: estado.update(json.loads(m.data)), 10)
    pub_q = nodo.create_publisher(JointState, '/irb120/egm/objetivo_q', 10)
    pub_o = nodo.create_publisher(String, '/irb120/egm/orden', 10)

    def girar(segundos):
        fin = time.monotonic() + segundos
        while time.monotonic() < fin:
            rclpy.spin_once(nodo, timeout_sec=.01)

    def objetivo(q):
        m = JointState()
        m.header.stamp = nodo.get_clock().now().to_msg()
        m.name = [f'joint_{k + 1}' for k in range(6)]
        m.position = [math.radians(v) for v in q]
        pub_q.publish(m)

    def ordenar(accion, valor=None):
        pub_o.publish(String(data=json.dumps({'accion': accion, 'valor': valor})))

    try:
        fin = time.monotonic() + 10.             # descubrimiento DDS entre procesos: hasta 10 s
        while not (estado.get('activo') and estado.get('enlace')) and time.monotonic() < fin:
            girar(.2)
        if not estado:
            print('No llega /irb120/egm/estado: ¿está corriendo `brazo egm`?')
            return 2
        if not (estado.get('activo') and estado.get('enlace')):
            print(f"EGM no está activo con enlace (activo={estado.get('activo')}, enlace={estado.get('enlace')}, "
                  f"hz={estado.get('hz')}). Activar EGM en la pestaña «EGM» de RViz y repetir.")
            return 2
        q0 = list(estado['q_medido'])
        print(f'Postura inicial: ' + ', '.join(f'{v:.2f}' for v in q0))
        print(f'Prueba: {EJES_NOMBRE[eje]} ±{a.amplitud:g}° senoidal de {a.periodo:g} s durante {a.duracion:g} s.')
        tmp = Path(tempfile.mkdtemp(prefix='egm_verificar_')) / 'registro.json'
        ordenar('soltar')
        for _ in range(10):                      # mantener la postura antes de empezar
            objetivo(q0), girar(.02)
        ordenar('registrar', str(tmp))
        inicio = time.monotonic()
        while (t := time.monotonic() - inicio) < a.duracion:
            q = list(q0)
            q[eje] += a.amplitud * math.sin(2 * math.pi * t / a.periodo)
            objetivo(q)
            girar(.02)
        ordenar('registrar', None)
        for _ in range(50):                      # volver suavemente a la postura inicial
            objetivo(q0), girar(.02)
        girar(.5)
        if not tmp.exists():
            print('El nodo irb120_egm no escribió la grabación (¿versión antigua del nodo?).')
            return 2
        datos = json.loads(tmp.read_text(encoding='utf-8'))
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    resumen = analizar(datos['campos'], datos['muestras'], eje, a.amplitud)
    resumen['eje_indice'] = eje
    resumen['simulado'] = bool(estado.get('irc5', {}).get('simulado')) or os.environ.get('ROS_DOMAIN_ID') == '121'
    resumen['fecha'] = datetime.now().isoformat(timespec='seconds')
    carpeta = Path(a.salida) if a.salida else carpeta_evidencias()
    carpeta.mkdir(parents=True, exist_ok=True)
    base = carpeta / f"egm_verificacion_{datetime.now():%Y-%m-%d_%H%M%S}{'_simulado' if resumen['simulado'] else ''}"
    Path(f'{base}.json').write_text(json.dumps({'resumen': resumen, **datos}, ensure_ascii=False), encoding='utf-8')
    png = _figura_segura(f'{base}.json', f'{base}.png')
    print(texto_resumen(resumen))
    print(f'Evidencia: {base}.json' + (f' y {base}.png' if png else ' (sin figura: falta matplotlib)'))
    return 0 if resumen['confirmado'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
