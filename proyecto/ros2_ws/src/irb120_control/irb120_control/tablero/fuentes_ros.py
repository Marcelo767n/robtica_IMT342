"""Hilo rclpy del tablero: solo SUSCRIBE (nunca publica ni mueve nada). Guarda el último mensaje de cada tópico."""
import collections
import json
import threading
import time

NODOS_REGISTRO = ('irb120_celda_robot', 'irb120_profinet_io', 'celda_robot', 'celda_plc', 'celda_vision', 'celda_ciclo')
TOPICOS = {'celda': '/irb120/celda/estado', 'plc': '/irb120/celda/plc_entradas', 'salidas': '/irb120/celda/robot_salidas',
           'pinza': '/irb120/celda/pinza', 'color': '/irb120/celda/color', 'panel': '/irb120/panel/estado'}
# 16/12: nodos de la celda ROS 2 (irb120_vision.celda_ros). Los del PLC alimentan las mismas claves que la celda anterior.
TOPICOS_CELDA = (('plc', '/plc/entrada'), ('salidas', '/plc/salida'), ('ciclo', '/celda/estado'), ('robot', '/celda/robot/estado'),
                 ('vision', '/celda/vision/estado'))
CLAVES = tuple(dict.fromkeys([*TOPICOS, *(k for k, _ in TOPICOS_CELDA)]))
JOINTS = {'medido': '/irb120/control/medido/joint_states', 'objetivo': '/irb120/control/objetivo/joint_states'}
NIVELES = {10: 'debug', 20: 'info', 30: 'aviso', 40: 'error', 50: 'fatal'}


def rclpy_disponible():
    """(bool, motivo)."""
    try:
        import rclpy  # noqa: F401
        from sensor_msgs.msg import JointState  # noqa: F401
        from std_msgs.msg import String  # noqa: F401
        from rcl_interfaces.msg import Log  # noqa: F401
        return True, ''
    except Exception as e:  # ImportError u otro fallo de la instalación ROS
        return False, f'{type(e).__name__}: {e}'


def ordenar_juntas(nombres, posiciones):
    """Ordena a joint_1..joint_6 si vienen con nombres; si no, deja el orden recibido."""
    pos = [float(v) for v in posiciones]
    if len(nombres) == len(pos) == 6:
        try:
            orden = sorted(range(6), key=lambda i: int(''.join(c for c in nombres[i] if c.isdigit()) or i + 1))
            return [pos[i] for i in orden]
        except ValueError:
            pass
    return pos[:6] if len(pos) >= 6 else None


class FuenteRos:
    def __init__(self):
        self.parar = threading.Event()
        self._cerrojo = threading.Lock()
        self._datos, self._t = {}, {}
        self.registro = collections.deque(maxlen=120)
        self.activo, self.error = False, ''
        self._hilo = None

    def iniciar(self):
        self._hilo = threading.Thread(target=self._girar, daemon=True, name='tablero-rclpy')
        self._hilo.start()

    def detener(self):
        self.parar.set()
        if self._hilo:
            self._hilo.join(timeout=3)

    def _guardar(self, clave, valor):
        with self._cerrojo:
            self._datos[clave], self._t[clave] = valor, time.time()

    def muestra(self):
        """{clave: dato | None, 'edad': {clave: s}, 'registro': [...]}."""
        ahora = time.time()
        with self._cerrojo:
            salida = {k: self._datos.get(k) for k in (*CLAVES, *JOINTS)}
            salida['edad'] = {k: (ahora - self._t[k] if k in self._t else None) for k in (*CLAVES, *JOINTS)}
            salida['registro'] = list(self.registro)
        return salida

    def _girar(self):
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rcl_interfaces.msg import Log
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String
            rclpy.init(args=None)
            nodo = Node('irb120_tablero')
        except Exception as e:
            self.error = f'{type(e).__name__}: {e}'
            return

        def json_de(clave):
            def cb(msg):
                try:
                    d = json.loads(msg.data)
                except ValueError:
                    return
                if isinstance(d, dict):
                    self._guardar(clave, d)
            return cb

        def juntas_de(clave):
            def cb(msg):
                p = ordenar_juntas(list(msg.name), msg.position)
                if p is not None:
                    self._guardar(clave, p)
            return cb

        def log(msg):
            if msg.name in NODOS_REGISTRO:
                with self._cerrojo:
                    self.registro.append({'t': msg.stamp.sec + msg.stamp.nanosec * 1e-9 or time.time(),
                                          'nivel': NIVELES.get(int(msg.level), 'info'), 'nodo': msg.name, 'msg': msg.msg})

        for clave, topico in (*TOPICOS.items(), *TOPICOS_CELDA):
            nodo.create_subscription(String, topico, json_de(clave), 10)
        for clave, topico in JOINTS.items():
            nodo.create_subscription(JointState, topico, juntas_de(clave), 10)
        nodo.create_subscription(Log, '/rosout', log, 50)
        ejecutor = SingleThreadedExecutor()
        ejecutor.add_node(nodo)
        self.activo = True
        try:
            while not self.parar.is_set() and rclpy.ok():
                ejecutor.spin_once(timeout_sec=0.1)
        finally:
            self.activo = False
            try:
                ejecutor.shutdown()
                nodo.destroy_node()
                rclpy.shutdown()
            except Exception:
                pass
