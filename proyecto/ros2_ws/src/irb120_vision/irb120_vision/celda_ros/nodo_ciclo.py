"""Nodo ROS 2 `celda_ciclo`: la máquina de estados de la celda. No toca el robot, la cámara ni el PLC: solo habla con sus nodos.

Arranque: robot listo y en reposo → cámara ubicada (ArUco o brazo) → fondo de la CW vacía → cajas.
Con --plc: CeldaPlc (puente_plc.py) con /plc/entrada y /plc/salida. Sin él: ciclo_demo.ciclo (la cámara decide cuándo hay caja).
Cada retiro es ciclo_demo.retirar; sus órdenes van por la acción /celda/mover. Publica /celda/estado. /celda/parar (Trigger) termina: la orden
en curso acaba, no empieza otra. Parar el robot de verdad: Stop en el FlexPendant."""
import argparse
import json
import queue
import threading
import time
from collections import deque
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger

from irb120_celda_msgs.action import Secuencia
from irb120_control.celda_profinet.senales import PLC_SENALES, vacias
from irb120_vision import ciclo_demo
from irb120_vision import mover_cola as M
from irb120_vision import presentacion as P
from irb120_vision import puente_plc as PP
from irb120_vision.celda_ros import comun as C

FRESCO_S = 1.0
ESPERA_ROBOT_S = 300.       # contraseña, Motors On e «Iniciar» en el FlexPendant


def resultado_anotado(ruta, ident, cola_bytes=65536):
    """La fila de `ident` en cola_resultados.jsonl (mira solo el final del archivo), o None."""
    try:
        with open(ruta, 'rb') as f:
            f.seek(max(0, f.seek(0, 2) - cola_bytes))
            lineas = f.read().decode('utf-8', 'ignore').splitlines()
    except OSError:
        return None
    for linea in reversed(lineas):
        try:
            fila = json.loads(linea)
        except ValueError:
            continue
        if isinstance(fila, dict) and fila.get('id') == ident:
            return fila
    return None


class NodoCiclo(Node):
    def __init__(self, carpeta):
        super().__init__('celda_ciclo')
        self.carpeta, self.parado = Path(carpeta), threading.Event()
        self.datos, self.t = {'vision': {}, 'robot': {}, 'plc': {}}, {'vision': -1e9, 'robot': -1e9, 'plc': -1e9}
        self.imagen, self.t_imagen, self.cond = None, -1e9, threading.Condition()
        self.celda, self.etapa, self.diario, self.orden = None, 'arrancando', deque(maxlen=30), None
        for clave, topico in (('vision', C.VISION_ESTADO), ('robot', C.ROBOT_ESTADO), ('plc', C.PLC_ENTRADA)):
            self.create_subscription(C.String, topico, lambda m, k=clave: self._dato(k, m), 10)
        self.create_subscription(CompressedImage, C.VISION_IMAGEN, self._img, C.IMAGEN)
        self.pub_estado, self.pub_plc = self.create_publisher(C.String, C.CICLO_ESTADO, 10), self.create_publisher(C.String, C.PLC_SALIDA, 10)
        self.pub_abrir = self.create_publisher(C.String, C.VISION_ABRIR, C.RETENIDO)
        self.cli, self.cli_fondo = ActionClient(self, Secuencia, C.MOVER), self.create_client(Trigger, C.VISION_FONDO)
        self.create_service(Trigger, C.CICLO_PARAR, self._parar)
        self.create_timer(0.2, self._publicar)
        self.cola = queue.Queue()
        threading.Thread(target=self._despachar, daemon=True, name='ordenes').start()

    # ---- entradas
    def _dato(self, clave, msg):
        self.datos[clave], self.t[clave] = C.leer(msg), time.monotonic()

    def fresco(self, clave):
        return time.monotonic() - self.t[clave] < FRESCO_S

    def _img(self, msg):
        with self.cond:
            self.imagen, self.t_imagen = bytes(msg.data), time.monotonic()
            self.cond.notify_all()

    def foto(self, espera_s=2.):
        """Un cuadro crudo tomado DESPUÉS de pedirlo, o None."""
        import cv2
        import numpy as np
        t0 = time.monotonic() + 0.05
        with self.cond:
            if not self.cond.wait_for(lambda: self.t_imagen > t0, timeout=espera_s):
                return None
            datos = self.imagen
        return cv2.imdecode(np.frombuffer(datos, np.uint8), 1)

    def _parar(self, _, r):
        self.parado.set()
        r.success, r.message = True, 'El ciclo termina al acabar la orden en curso. El robot se detiene con Stop en el FlexPendant.'
        return r

    # ---- órdenes al robot
    def mandar(self, _carpeta, props):
        """Transporte de ciclo_demo: encola; los resultados quedan en cola_resultados.jsonl, donde los espera ciclo_demo.esperar."""
        self.cola.put(list(props))

    def _anotar(self, d, resultado, motivo):
        M.responder(self.carpeta / M.RESULTADOS, {'id': d.get('id'), 'resultado': resultado, 'motivo': motivo})

    def _una(self, d):
        """→ True si terminó bien. Si el nodo robot no la recibió, aquí se anota el error (nunca queda sin resultado)."""
        if not self.cli.wait_for_server(timeout_sec=5.):
            self._anotar(d, 'error', 'el nodo del robot no responde')
            return False
        hecho, sale = threading.Event(), {}
        futuro = self.cli.send_goal_async(Secuencia.Goal(orden=json.dumps(d, ensure_ascii=False)),
                                          feedback_callback=lambda f: setattr(self, 'orden', f'{f.feedback.texto} {f.feedback.paso}/{f.feedback.total}'))

        def aceptada(f):
            sale['meta'] = f.result()
            if not sale['meta'].accepted:
                hecho.set()
                return
            sale['meta'].get_result_async().add_done_callback(lambda r: (sale.update(r=r.result().result), hecho.set()))
        futuro.add_done_callback(aceptada)
        while not hecho.wait(0.5):
            # 18/12 (ensayo): DDS puede perder la respuesta de la acción («client will not receive response») y la celda quedaba colgada con la caja
            # agarrada. El nodo del robot anota cada resultado ANTES de responder: si ya está en el registro, se sigue con ese
            fila = resultado_anotado(self.carpeta / M.RESULTADOS, d.get('id'))
            if fila is not None and not hecho.wait(1.):
                self.orden = None
                self.decir(f'[celda] la respuesta de {d.get("id")} se perdió en la red de nodos: se usa la del registro ({fila.get("resultado")})')
                return fila.get('resultado') in ciclo_demo.OK
            if hecho.is_set():
                break
            if not self.fresco('robot') and not self.cli.server_is_ready():
                self._anotar(d, 'error', 'se perdió el nodo del robot con la orden en curso')
                return False
        self.orden = None
        if 'r' not in sale:
            self._anotar(d, 'rechazada', 'el nodo del robot estaba ocupado')
            return False
        return sale['r'].resultado in ciclo_demo.OK

    def _despachar(self):
        while True:
            props = self.cola.get()
            for i, d in enumerate(props):
                if self.parado.is_set() or not self._una(d):
                    resto = props[i + (0 if self.parado.is_set() and d.get('id') not in M.ids_con_resultado(self.carpeta / M.RESULTADOS) else 1):]
                    while not self.cola.empty():          # lo que ya estaba pedido detrás se descarta: se replanifica
                        resto += self.cola.get()
                    for r in resto:
                        self._anotar(r, 'omitida', 'la anterior no terminó')
                    break

    # ---- salida
    def decir(self, t):
        print(t, flush=True)
        self.diario.append({'t': time.time(), 'texto': t})

    def _publicar(self):
        c = self.celda
        self.pub_estado.publish(C.texto({
            't': time.time(), 'etapa': self.etapa if c is None else c.fase, 'orden': self.orden, 'diario': list(self.diario)[-12:],
            'resultado': None if c is None else c.resultado, 'contadores': None if c is None else c.contadores,
            'texto': None if c is None else c.ultimo_texto, 'enlace': {k: self.fresco(k) for k in self.t}}))

    def robot_listo(self):
        if not self.fresco('robot'):
            return False, 'el nodo del robot no publica'
        p = self.datos['robot'].get('problemas') or []
        return not p, '; '.join(p)

    def color(self):
        return PP.interpretar_color(self.datos['vision']) if self.fresco('vision') else (None, None, 'la visión no publica')

    def pose(self):
        return ciclo_demo.interpretar_pose(self.datos['vision']) if self.fresco('vision') else (None, 'la visión no publica')

    def fondo(self, intentos=30):
        texto = 'el servicio no responde'
        for _ in range(intentos):
            if self.parado.is_set():
                return False
            if self.cli_fondo.wait_for_service(timeout_sec=1.):
                listo = threading.Event()
                f = self.cli_fondo.call_async(Trigger.Request())
                f.add_done_callback(lambda _: listo.set())
                if listo.wait(5.) and f.result() is not None:
                    texto = f.result().message
                    if f.result().success:
                        self.decir('[celda] ' + texto)
                        return True
            time.sleep(0.5)
        self.decir(f'[celda] NO se pudo tomar el fondo ({texto}): se sigue con el anterior')
        return False


HUECO_PISTON_MM = 20      # con este hueco entre la caja y el pistón se agarra honda de una vez, sin apartarla (~20 s menos)


def esperar(nodo, condicion, segundos):
    t0 = time.monotonic()
    while not nodo.parado.is_set() and time.monotonic() - t0 < segundos:
        if condicion():
            return True
        time.sleep(0.1)
    return False


def preparar(n, perfil, a):
    """→ '' si se puede trabajar, o el motivo por el que no empieza."""
    base, parar = n.carpeta, n.parado.is_set
    n.etapa = 'esperando al robot'
    if not esperar(n, lambda: n.robot_listo()[0], ESPERA_ROBOT_S):
        return f'el robot no quedó listo ({n.robot_listo()[1]})'
    simulado = bool(n.datos['robot'].get('simulado'))
    M.ROBOT_ACTUAL['simulado'] = simulado
    if ciclo_demo.revisar_inicio(base, parar=parar):
        motivo = ciclo_demo.volver_a_cero(base, imprimir=n.decir, parar=parar, z_min=ciclo_demo.Z_ENTRE_DEDOS_MM)      # quedó en alto sobre la CW: vuelve solo
        if motivo:
            return motivo
    sel = n.datos['robot'].get('selector')
    if a.plc and not simulado and sel is not None and sel < P.SELECTOR_MIN_PLC:
        return f'el selector de velocidad del FlexPendant está al {sel} %: súbelo al 100 % (mínimo {P.SELECTOR_MIN_PLC} %)'
    r = n.datos['robot']
    M.ROBOT_ACTUAL['velocidades'] = tuple(float(r.get(k) or v) * (sel or 100) / 100 for k, v in
                                          (('velocidad', 30), ('velocidad_viaje', 70), ('velocidad_agarre', 10)))
    ciclo_demo.BAILE['activo'] = a.baile
    if ciclo_demo.pinza_cerrada(base):
        if not a.pinza_vacia:
            return 'la pinza está CERRADA. Si está vacía, vuelve a lanzar con --pinza-vacia (la abre sola)'
        ident = f'abrir{time.strftime("%H%M%S")}'
        n.mandar(base, [{'id': ident, 'pinza': {'senal': 'DO7', 'valor': 0}, 'nota': 'abrir la pinza VACÍA al empezar'}])
        if not ciclo_demo.esperar(base, [ident], parar=parar)[0]:
            return 'la pinza no abrió'
    n.decir('[celda] robot listo y brazo en el reposo ✔')
    if not simulado:
        n.etapa = 'ubicando la cámara'
        if P.ubicar_camara(perfil, base, n.decir, con_robot=a.calibrar_robot) is None:
            return 'sin cámara o sin calibración'
    n.pub_abrir.publish(C.String(data='si'))
    n.etapa = 'abriendo la visión'
    if not esperar(n, lambda: n.fresco('vision'), 30.):
        return 'el nodo de visión no publica'
    n.etapa = 'fondo de la CW vacía'
    if not simulado and not P.esperar_cw_vacia(base, n.decir, foto=n.foto, parar=parar):
        return 'la CW no quedó vacía'
    n.fondo()
    return ''


def con_plc(n, perfil):
    """La celda con el PLC: un tic cada 100 ms hasta /celda/parar."""
    def seguir():                # 17/12: otro intento de agarre solo con el PLC vivo y sin emergencia
        if not (n.fresco('plc') and n.datos['plc'].get('enlace')):
            return 'sin enlace con el PLC'
        return 'emergencia' if (n.datos['plc'].get('senales') or {}).get('PLC_Emergencia') else ''
    retiro = PP.Retiro(n.carpeta, perfil, n.decir, n.parado.is_set, seguir)
    n.celda = PP.CeldaPlc(n.color, retiro.lanzar, retiro.estado, n.decir, robot_listo=n.robot_listo)
    n.decir('[celda] LISTO con PLC: el PLC detiene la caja y el robot actúa')
    antes = None
    while not n.parado.is_set():
        vivo = n.fresco('plc') and bool(n.datos['plc'].get('enlace'))
        if vivo != antes:
            n.decir('[plc] enlace con el PLC ' + ('ACTIVO ✔' if vivo else 'SIN ENLACE'))
            antes = vivo
        rb = n.celda.tick(time.monotonic(), (n.datos['plc'].get('senales') or {}) if vivo else vacias(PLC_SENALES), vivo)
        n.pub_plc.publish(C.texto({**rb, 'fase': n.celda.fase}))
        time.sleep(PP.PERIODO_S)


def solo_robot(n, perfil, una_vez=False):
    """Sin PLC (18/12): la cámara ve la caja y el robot la retira. Nadie espera al otro lado, así que no hay límite de tiempo para reintentar, y si
    hay que acomodar la caja a mano se sigue esperando en vez de terminar. Un error del robot o una parada SÍ detienen el ciclo."""
    ciclo_demo.REMEDIR_MAX_S, ciclo_demo.SOLO_HONDO = None, True
    cerca = float(n.datos['robot'].get('velocidad') or 0.)
    if cerca > 15.:
        n.decir(f'[celda] AVISO: velocidad {cerca:g} % cerca de la caja. Los agarres seguidos sin fallas fueron todos en Lenta (15 %)')
    sel = n.datos['robot'].get('selector')
    if sel is not None and sel < 100:
        n.decir(f'[celda] AVISO: el selector del FlexPendant está al {sel} %: todo irá más lento. Para ir rápido, 100 %')
    n.decir(f'[celda] LISTO, solo robot (sin PLC): pon la caja en la CW a {HUECO_PISTON_MM / 10:g} cm o más del pistón y sal del alcance: se mueve '
            f'solo {ciclo_demo.ESTABLE_AUTO_S:g} s después de verla quieta')
    return ciclo_demo.ciclo(n.carpeta, perfil, leer=n.pose, parar=n.parado.is_set, imprimir=n.decir, automatico=True, una_vez=una_vez)


def trabajar(n, perfil, a):
    try:
        motivo = preparar(n, perfil, a)
        if motivo:
            n.etapa = 'no empieza'
            n.decir(f'[celda] NO EMPIEZA: {motivo}')
            n.resultado = 1
        elif a.plc:
            con_plc(n, perfil)
        else:
            n.etapa = 'cajas'
            r = solo_robot(n, perfil, a.una_vez)
            n.resultado = 0 if r in ('ok', 'parado') else 1
    except Exception as exc:
        n.decir(f'[celda] ERROR: {type(exc).__name__}: {exc}')
        n.resultado = 1
    finally:
        time.sleep(0.5)
        rclpy.try_shutdown()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--plc', action='store_true')
    ap.add_argument('--pinza-vacia', action='store_true')
    ap.add_argument('--calibrar-robot', action='store_true')
    ap.add_argument('--baile', action='store_true', help='de camino al recipiente el brazo baila con la caja (baile.py)')
    ap.add_argument('--una-vez', action='store_true', help='sin PLC: termina tras una caja')
    a, resto = ap.parse_known_args(argv)
    perfil = a.perfil.resolve()
    from irb120_vision.celda_ros.calculo import aparte
    calculo = aparte()
    rclpy.init(args=resto)
    n = NodoCiclo(perfil.parent)
    n.resultado = 0
    ciclo_demo.ESTADO = lambda: n.datos['vision'] if n.fresco('vision') else None
    ciclo_demo.TRANSPORTE, ciclo_demo.FOTO, ciclo_demo.LEER, ciclo_demo.ESPERA_S = n.mandar, n.foto, n.pose, 0.1
    threading.Thread(target=trabajar, args=(n, perfil, a), daemon=True).start()
    C.girar(n)
    n.parado.set()
    calculo.shutdown(wait=False, cancel_futures=True)
    return n.resultado


if __name__ == '__main__':
    raise SystemExit(main())
