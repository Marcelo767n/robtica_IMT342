"""Nodo ROS 2 `celda_robot`: el ÚNICO que mueve el robot. Acción /celda/mover (irb120_celda_msgs/Secuencia), una orden a la vez.

Cada orden pasa por las mismas comprobaciones que la cola (mover_cola.py): partida, saltos, límites, piso de la punta, llegada medida y DO7
física. El resultado queda también en cola_resultados.jsonl (registro de la mesa y postura de partida del generador).
Publica /joint_states (y el tópico del panel RViz) y /celda/robot/estado. La contraseña RWS se pide una vez o llega por la entrada estándar.
Parar el nodo NO detiene el robot: Stop o paro de emergencia en el FlexPendant."""
import argparse
import getpass
import math
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.node import Node
from sensor_msgs.msg import JointState

from irb120_celda_msgs.action import Secuencia
from irb120_vision import mover_cola as M
from irb120_vision.celda_ros import comun as C


def atender(robot, carpeta, d, punta_mm, hechos, al_paso=lambda *_: None):
    """Una orden (leer | pinza | secuencia) → fila de resultado, ya escrita en cola_resultados.jsonl."""
    res, toques, ident = carpeta / M.RESULTADOS, carpeta / M.NOMBRE_TOQUES, d.get('id')
    if not isinstance(ident, str) or not ident:
        return {'id': ident, 'resultado': 'rechazada', 'motivo': 'orden sin id'}
    if ident in hechos:
        return {'id': ident, 'resultado': 'rechazada', 'motivo': 'id repetido (ya se usó)'}
    hechos.add(ident)
    try:
        if 'leer' in d:
            p, inc, brida, q, ejes = robot.leer_punta(punta_mm)
            M.registrar_toque(toques, str(d['leer']), p, inc, brida, q, ejes, punta_mm)
            pz = robot.leer_pinza()
            fila = {'id': ident, 'resultado': 'leido', 'punta': p, 'inclinacion': inc, 'ejes': ejes, **({'pinza_leida': pz} if pz else {})}
        elif 'pinza' in d:          # una orden suelta de pinza es una secuencia de un paso: mismas comprobaciones
            fila = M.ejecutar_secuencia(robot, {**{k: v for k, v in d.items() if k != 'pinza'}, 'z_min': 0, 'secuencia': [{'pinza': d['pinza']}]},
                                        toques, res, punta_mm, M.automatica, al_paso)
            if fila['resultado'] == 'llegada':
                fila['resultado'], fila['leido'] = 'escrita', fila['hechos'][0]['leido']
        elif 'secuencia' in d:
            fila = M.ejecutar_secuencia(robot, d, toques, res, punta_mm, M.automatica, al_paso)
        else:
            fila = {'id': ident, 'resultado': 'rechazada', 'motivo': 'orden desconocida (se espera leer, pinza o secuencia)'}
    except Exception as exc:
        fila = {'id': ident, 'resultado': 'error', 'motivo': f'{type(exc).__name__}: {exc}'}
    if fila['resultado'] not in ('llegada', 'leido', 'escrita'):
        print(f'[{ident}] {fila["resultado"].upper()}: {fila.get("motivo")}', flush=True)
    M.responder(res, fila)
    return fila


class NodoRobot(Node):
    def __init__(self, robot, carpeta, punta_mm=168.):
        super().__init__('celda_robot')
        self.robot, self.carpeta, self.punta_mm = robot, Path(carpeta), punta_mm
        self.simulado = isinstance(robot, M.Simulado)
        self.hechos, self.ocupado = M.ids_con_resultado(self.carpeta / M.RESULTADOS), threading.Lock()
        self.ejes, self.t_ejes, self.datos, self.orden = None, 0., {}, None
        self.pub_q = [self.create_publisher(JointState, t, 10) for t in (C.JUNTAS, C.JUNTAS_PANEL)]
        self.pub_estado = self.create_publisher(C.String, C.ROBOT_ESTADO, 10)
        if not self.simulado:
            robot.m.on_joints = self._medido            # durante un movimiento, cada lectura se publica
        self.create_timer(0.1, self._publicar)
        threading.Thread(target=self._vigilar, daemon=True, name='leer-robot').start()
        # la acción vive en un nodo auxiliar con su propio hilo: mientras el robot se mueve, este sigue publicando
        self.mover = rclpy.create_node('celda_robot_mover')
        self.servidor = ActionServer(self.mover, Secuencia, C.MOVER, self._ejecutar, goal_callback=self._aceptar)
        self.hilo_accion = threading.Thread(target=C.girar, args=(self.mover,), daemon=True, name='accion')
        self.hilo_accion.start()
        self.get_logger().info('Robot ' + ('SIMULADO' if self.simulado else 'REAL') + f' listo en la acción {C.MOVER}')

    def _medido(self, q):
        self.ejes, self.t_ejes = [float(v) for v in q], time.monotonic()

    def _aceptar(self, _):
        if self.ocupado.locked():
            self.get_logger().warn('Orden rechazada: hay otra en curso')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _ejecutar(self, meta):
        import json
        sale = Secuencia.Result()
        if not self.ocupado.acquire(blocking=False):
            meta.abort()
            sale.resultado, sale.detalle = 'rechazada', json.dumps({'motivo': 'hay otra orden en curso'})
            return sale
        try:
            try:
                d = json.loads(meta.request.orden)
                assert isinstance(d, dict)
            except (ValueError, AssertionError):
                d = {}
            self.orden = d.get('id')

            def al_paso(i, n, que):
                meta.publish_feedback(Secuencia.Feedback(paso=i, total=n, texto=f'{d.get("id")}: {que}'))
            fila = atender(self.robot, self.carpeta, d, self.punta_mm, self.hechos, al_paso)
        finally:
            self.orden = None
            self.ocupado.release()
        sale.resultado, sale.detalle = fila['resultado'], json.dumps(fila, ensure_ascii=False)
        (meta.succeed if fila['resultado'] in ('llegada', 'leido', 'escrita') else meta.abort)()
        return sale

    def _vigilar(self):
        while rclpy.ok():
            self._leer()
            time.sleep(0.5)

    def _leer(self):
        """En reposo: ejes, estado del controlador y pinza. Durante una orden el robot lo tiene la orden."""
        if self.simulado:
            self._medido(self.robot.joints()[0])
            self.datos = {'problemas': [], 'pinza': self.robot.do7, 'selector': 100}
            return
        if self.ocupado.locked():
            return
        try:
            self._medido(self.robot.joints()[0])
            pz = self.robot.leer_pinza()
            self.datos = {'problemas': self.robot.problemas(), 'pinza': pz and pz['valor'], 'selector': self.robot.selector_velocidad()}
        except Exception as exc:
            self.datos = {**self.datos, 'problemas': [f'sin lectura del robot: {exc}']}

    def _publicar(self):
        if self.ejes is None:
            return
        m = JointState(name=C.NOMBRES, position=[math.radians(v) for v in self.ejes])
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'base_link'
        for p in self.pub_q:
            p.publish(m)
        p, inc = M.fk_punta(self.ejes, self.punta_mm)
        self.pub_estado.publish(C.texto({'t': time.time(), 'simulado': self.simulado, 'moviendo': self.ocupado.locked(), 'orden': self.orden,
                                         'ejes': [round(v, 2) for v in self.ejes], 'edad_ejes_s': round(time.monotonic() - self.t_ejes, 2),
                                         'punta': [round(v, 1) for v in p], 'inclinacion': round(inc, 1),
                                         'velocidad': self.robot.velocidad, 'velocidad_viaje': self.robot.velocidad_libre,
                                         'velocidad_agarre': self.robot.velocidad_agarre, **self.datos}))


def argumentos(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--host', default='192.168.125.1')
    ap.add_argument('--user', default='Default User')
    ap.add_argument('--modulo', choices=('v4', 'v5'), default='v4')
    ap.add_argument('--velocidad', type=int, default=30, choices=range(1, 61), metavar='1-60')
    ap.add_argument('--velocidad-viaje', type=int, default=70, choices=range(1, 101), metavar='1-100')
    ap.add_argument('--velocidad-agarre', type=int, default=10, choices=range(1, 31), metavar='1-30')
    ap.add_argument('--simulado', action='store_true')
    ap.add_argument('--continuo', action='store_true', help='con --simulado: rutas sin paradas, como con el módulo v6')
    ap.add_argument('--clave-stdin', action='store_true')
    return ap.parse_known_args(argv)


def main(argv=None):
    a, resto = argumentos(argv)
    carpeta = a.perfil.resolve().parent
    if a.simulado:
        rclpy.init(args=resto)
        ficticio = M.Simulado([0.] * 6)
        ficticio.ruta_max = 12 if a.continuo else 1
        ficticio.velocidad, ficticio.velocidad_libre, ficticio.velocidad_agarre = a.velocidad, a.velocidad_viaje, a.velocidad_agarre
        n = NodoRobot(ficticio, carpeta)
        C.girar(n)
        n.hilo_accion.join(3.)
        return 0
    bloqueo, otras = carpeta / M.BLOQUEO, M.otras_colas()
    if bloqueo.is_file():
        print(f'NO EMPIEZA: ciclo BLOQUEADO.\n{bloqueo.read_text(encoding="utf-8").strip()}')
        return 1
    if otras:
        print(f'NO EMPIEZA: ya hay otro programa con el robot (proceso {", ".join(map(str, otras))}).')
        return 1
    import requests
    from requests.auth import HTTPDigestAuth
    clave = sys.stdin.readline().rstrip('\n') if a.clave_stdin else getpass.getpass(f'Contraseña RWS de "{a.user}" (no se guarda): ')
    robot = None
    with requests.Session() as s:
        s.trust_env = False
        s.auth = HTTPDigestAuth(a.user, clave)
        del clave
        try:
            robot = M.Real(s, f'http://{a.host}', a.modulo, a.velocidad, a.velocidad_viaje, a.velocidad_agarre)
            robot.arrancar_si_hace_falta(M.automatica)
            for p in robot.problemas():
                print('FALTA:', p)
            rclpy.init(args=resto)
            n = NodoRobot(robot, carpeta)
            C.girar(n)
            n.hilo_accion.join(3.)
        finally:
            if robot is not None:
                robot.cerrar()
    print('Nodo del robot cerrado. Esto NO detiene el robot: Stop en el FlexPendant.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
