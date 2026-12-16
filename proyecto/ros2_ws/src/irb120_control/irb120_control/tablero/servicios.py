"""Gestor de servicios del tablero: lanza, vigila y para los procesos de la celda desde la web.

SEGURIDAD
  · Cada servicio es una entrada de una LISTA BLANCA fija en `catalogo()`; la web solo manda un `id` conocido (y, como
    mucho, opciones también de la lista blanca). Nunca se ejecuta texto que venga de la web ni se usa shell.
  · Los servicios son procesos HIJOS del tablero (grupo de procesos propio): al cerrar el tablero se paran todos.
  · Nada de aquí mueve el robot: arrancar la «celda real» solo levanta los nodos; habilitarla y mover son del panel de RViz.

Cada servicio guarda su salida: últimas ~300 líneas en memoria y un archivo en salidas/tablero/registros/.
"""
import collections
import os
import pathlib
import re
import signal
import subprocess
import threading
import time
import urllib.request
from urllib.parse import urlparse

LINEAS_MEMORIA = 300
ESPERA_TERMINAR_S = 8.0
GRACIA_INICIO_S = 25.0            # tras arrancar, un servicio con salud «sin respuesta» aún está iniciando


class ErrorServicio(Exception):
    """Un rechazo claro (nombre desconocido, ya corre, conflicto…) que la API devuelve como mensaje al usuario."""

    def __init__(self, mensaje, codigo=400):
        super().__init__(mensaje)
        self.codigo = codigo


class Definicion:
    def __init__(self, id, nombre, descripcion, argv, url_salud=None, grupos=(), opciones=None, requisito=None,
                 aviso='', robot=False, env=None, stdin=False):
        self.id, self.nombre, self.descripcion, self.argv = id, nombre, descripcion, list(argv)
        self.url_salud, self.grupos = url_salud, tuple(grupos)
        self.opciones = opciones or {}          # nombre → (etiqueta, [argumentos extra])  (lista blanca)
        self.requisito = requisito              # callable → None | texto del motivo por el que no se puede lanzar
        self.aviso = aviso                      # texto de la confirmación
        self.robot = robot                      # toca la celda del robot (confirmación reforzada)
        self.env = env or {}
        self.stdin = stdin                      # recibe un texto por la entrada estándar al lanzar (p. ej. la contraseña RWS)


# ------------------------------------------------------------------ rutas y perfil

def raiz_ws():
    return pathlib.Path(__file__).resolve().parents[4]          # …/ros2_ws


def leer_texto_perfil(perfil):
    try:
        return pathlib.Path(perfil).read_text(encoding='utf-8')
    except OSError:
        return ''


def leer_dispositivo(perfil):
    m = re.search(r'^\s*dispositivo:\s*(\S+)', leer_texto_perfil(perfil), re.M)
    return m.group(1) if m else None


def leer_balance(perfil):
    m = re.search(r'balance_bgr:\s*\[([^\]]+)\]', leer_texto_perfil(perfil))
    if not m:
        return None
    try:
        v = [float(x) for x in m.group(1).split(',')]
    except ValueError:
        return None
    return v if len(v) == 3 else None


def catalogo(ws=None, sesion=None, vision_url='http://127.0.0.1:8091'):
    """Lista blanca de servicios: {id: Definicion}. Es la ÚNICA fuente de órdenes que el tablero puede lanzar."""
    ws = pathlib.Path(ws) if ws else raiz_ws()
    if sesion is None:
        sesion = ws.parent / 'salidas' / 'vision' / 'sesion_cw'
    sesion = pathlib.Path(sesion)
    perfil = sesion / 'perfil.yaml'
    brazo = str(ws / 'brazo.sh')
    puerto_v = urlparse(vision_url).port or 8091
    extra_puerto = [] if puerto_v == 8091 else ['--puerto', str(puerto_v)]
    sim = sesion / 'sim_camara'

    def req_camara():
        d = leer_dispositivo(perfil)
        if not perfil.is_file():
            return f'falta el perfil {perfil}'
        if d and not os.path.exists(d):
            return 'la cámara no está conectada (PS Eye): conéctala y recarga'
        return None

    def req_sim():
        if not perfil.is_file():
            return f'falta el perfil {perfil}'
        if not (sim.is_dir() and any(sim.glob('cuadro_*.png'))):
            return 'falta la ráfaga simulada (sesion_cw/sim_camara); se genera con ./sistema.sh'
        return None

    def req_perfil():
        return None if perfil.is_file() else f'falta el perfil {perfil}'

    bal = leer_balance(perfil)
    base_v = [brazo, 'vision', 'cw', '--perfil', str(perfil)] + extra_puerto
    d = {}
    d['vision_cw'] = Definicion(
        'vision_cw', 'Visión CW (cámara real)', 'Detector negro/blanco con la PS Eye: calibración, recuadro y lectura en :%d.' % puerto_v,
        base_v, url_salud=vision_url.rstrip('/') + '/estado', grupos=('camara', 'vision'),
        opciones={'rviz': ('con RViz (dominio 120)', ['--rviz', '--dominio', '120'])}, requisito=req_camara,
        aviso='Abre la cámara (un solo dueño). Si la ventana de ArUco está abierta, ciérrala antes.')
    d['vision_sim'] = Definicion(
        'vision_sim', 'Visión con cámara simulada', 'La misma visión leyendo la ráfaga simulada (sin cámara ni robot).',
        base_v + ['--rafaga', str(sim)] + (['--balance'] + [f'{v:g}' for v in bal] if bal else []) + ['--simulado'],
        url_salud=vision_url.rstrip('/') + '/estado', grupos=('vision',),
        opciones={'rviz': ('con RViz (dominio 121)', ['--rviz'])}, requisito=req_sim)
    d['celda_sim'] = Definicion(
        'celda_sim', 'Celda simulada', 'Panel y RViz simulados, nodos de la celda y PLC simulado (dominio 121). Sin robot ni PLC.',
        [brazo, 'celda', '--simulado', '--color', 'camara'], grupos=('celda',),
        aviso='Abre RViz y el panel simulado en tu pantalla.')
    d['celda_real'] = Definicion(
        'celda_real', 'Celda real (lado robot)', 'Nodos de la celda con el IRC5 y el PLC reales (dominio 120). No mueve nada por sí sola.',
        [brazo, 'celda', '--color', 'camara'], grupos=('celda',), robot=True,
        aviso='Lanza los nodos del lado robot (dominio 120, PLC por TCP). NO mueve el robot: habilitar la celda y cada retiro '
              'siguen siendo del panel de RViz y de la confirmación del operador.')
    d['aruco'] = Definicion(
        'aruco', 'Ventana ArUco', 'Calibración de la cámara con los marcadores ArUco (ventana en :8092). Ocupa la cámara.',
        [brazo, 'vision-aruco-vivo', '--perfil', str(perfil)], url_salud='http://127.0.0.1:8092/estado',
        grupos=('camara', 'aruco'), requisito=req_camara,
        aviso='Abre la cámara: no puede estar la visión real corriendo a la vez.')
    py = os.environ.get('ROS_PY312') or str(pathlib.Path.home() / 'ros_py312' / 'bin' / 'python')
    d['presentacion'] = Definicion(
        'presentacion', 'Presentación automática', 'Cámara (ArUco o calibración rápida), vista CW, fondo y ciclo caja → recipiente SIN «si». '
        'Se lanza con el botón INICIAR (verifica todo antes).',
        [py, '-m', 'irb120_vision.mover_cola', '--perfil', str(perfil), '--modulo', 'v4', '--presentacion', '--clave-stdin'],
        grupos=('camara', 'vision', 'celda', 'robot'), robot=True, stdin=True, requisito=req_camara,
        opciones={**{f'v{v}': (f'velocidad {v} %', ['--velocidad', str(v), '--velocidad-viaje', str(min(30, 2 * v)), '--velocidad-agarre', '5']) for v in (10, 15, 20)},
                  'plc': ('con PLC (avisa la caja detenida)', ['--plc']),
                  'calibrar': ('calibración completa con el brazo (sin ArUco, ~4 min)', ['--calibrar-robot']),
                  'ajuste': ('calibrar la herramienta con flechas antes de las cajas', ['--ajuste-agarre'])},
        env={'PYTHONPATH': os.pathsep.join(str(ws / 'src' / x) for x in ('irb120_vision', 'irb120_control', 'irb120_conexion'))},
        aviso='MUEVE EL ROBOT SOLO: usa el botón INICIAR de arriba.')
    return d


# ------------------------------------------------------------------ gestor

class _Proceso:
    def __init__(self, definicion, popen, opciones, archivo):
        self.definicion, self.popen, self.opciones = definicion, popen, tuple(opciones)
        self.t0, self.t_fin = time.time(), None
        self.lineas = collections.deque(maxlen=LINEAS_MEMORIA)
        self.total = 0
        self.archivo = archivo
        self.detenido_por_nosotros = False
        self.hilo = None


class Servicios:
    def __init__(self, defs=None, carpeta_registros=None, ws=None, sesion=None, vision_url='http://127.0.0.1:8091', cwd=None):
        self.defs = defs if defs is not None else catalogo(ws, sesion, vision_url)
        self.carpeta = pathlib.Path(carpeta_registros) if carpeta_registros else (raiz_ws().parent / 'salidas' / 'tablero' / 'registros')
        self.cwd = str(cwd or raiz_ws())
        self._p = {}                       # id → _Proceso (el último; sigue ahí tras terminar, para ver el registro y el código)
        self._salud = {}                   # id → (t, ok, datos)
        self._g = threading.RLock()
        self._parar = threading.Event()
        self._hilo = None

    # ---------- vigilancia de la salud ----------
    def iniciar_vigilancia(self, periodo_s=2.0):
        def bucle():
            while not self._parar.wait(periodo_s):
                try:
                    self.refrescar_salud()
                except Exception:
                    pass
        self.refrescar_salud()
        self._hilo = threading.Thread(target=bucle, daemon=True, name='tablero-servicios')
        self._hilo.start()

    @staticmethod
    def _sondear(url):
        try:
            with urllib.request.urlopen(url, timeout=0.6) as r:
                return 200 <= r.status < 300
        except (OSError, ValueError):
            return False

    def refrescar_salud(self):
        for sid, d in self.defs.items():
            if d.url_salud:
                ok = self._sondear(d.url_salud)
                with self._g:
                    self._salud[sid] = (time.time(), ok)

    def _salud_ok(self, sid):
        with self._g:
            t, ok = self._salud.get(sid, (0, False))
        return ok and time.time() - t < 8.0

    # ---------- estado ----------
    def _vivo(self, p):
        return p is not None and p.popen.poll() is None

    def estado_de(self, sid):
        d = self.defs[sid]
        with self._g:
            p = self._p.get(sid)
            vivo = self._vivo(p)
            salud = self._salud_ok(sid) if d.url_salud else None
            if vivo:
                edad = time.time() - p.t0
                if d.url_salud:
                    estado = 'corriendo' if salud else ('iniciando' if edad < GRACIA_INICIO_S else 'corriendo')
                else:
                    estado = 'iniciando' if edad < 3.0 else 'corriendo'
            elif p is not None and not p.detenido_por_nosotros and p.popen.returncode not in (0, None) and not salud:
                estado = 'fallo'
            elif d.url_salud and salud:
                estado = 'externo'
            else:
                estado = 'parado'
            motivo = d.requisito() if d.requisito else None
            fin = p.t_fin if (p and not vivo) else None
            return {
                'id': sid, 'nombre': d.nombre, 'descripcion': d.descripcion, 'estado': estado,
                'pid': p.popen.pid if vivo else None,
                'segundos': (time.time() - p.t0) if vivo else None,
                'codigo_salida': None if (vivo or p is None) else p.popen.returncode,
                'terminado_hace_s': None if fin is None else round(time.time() - fin, 1),
                'salud': None if salud is None else {'ok': salud, 'texto': 'responde' if salud else 'sin respuesta'},
                'externo': estado == 'externo', 'url': (d.url_salud or '').replace('/estado', '') or None,
                'opciones': {k: v[0] for k, v in d.opciones.items()}, 'opciones_activas': list(p.opciones) if vivo else [],
                'no_disponible': motivo, 'aviso': d.aviso, 'robot': d.robot, 'grupos': list(d.grupos),
                'lineas': 0 if p is None else p.total,
                'archivo': None if p is None else str(p.archivo)}

    def estado(self):
        return [self.estado_de(sid) for sid in self.defs]

    def registro(self, sid, desde=0):
        if sid not in self.defs:
            raise ErrorServicio('servicio desconocido', 404)
        with self._g:
            p = self._p.get(sid)
            if p is None:
                return {'lineas': [], 'siguiente': 0}
            primero = p.total - len(p.lineas)
            desde = max(int(desde), primero)
            return {'lineas': list(p.lineas)[desde - primero:], 'siguiente': p.total}

    # ---------- acciones ----------
    def _lector(self, p):
        try:
            with open(p.archivo, 'a', encoding='utf-8', errors='replace') as f:
                for crudo in iter(p.popen.stdout.readline, b''):
                    linea = crudo.decode('utf-8', 'replace').rstrip('\r\n')
                    with self._g:
                        p.lineas.append(linea)
                        p.total += 1
                    f.write(linea + '\n')
                    f.flush()
                p.popen.wait()
                with self._g:
                    p.t_fin = time.time()
                    p.lineas.append(f'[terminó con código {p.popen.returncode}]')
                    p.total += 1
                f.write(f'[terminó con código {p.popen.returncode}]\n')
        except (OSError, ValueError):
            with self._g:
                p.t_fin = time.time()
        finally:
            try:
                p.popen.stdout.close()
            except OSError:
                pass

    def iniciar(self, sid, opciones=(), entrada=None):
        if sid not in self.defs:
            raise ErrorServicio(f'servicio desconocido: «{str(sid)[:40]}»', 404)
        d = self.defs[sid]
        extra = []
        opciones = list(opciones or [])
        for o in opciones:
            if o not in d.opciones:
                raise ErrorServicio(f'opción no permitida: «{str(o)[:30]}»')
            extra += d.opciones[o][1]
        with self._g:
            actual = self.estado_de(sid)
            if actual['estado'] in ('corriendo', 'iniciando'):
                raise ErrorServicio(f'«{d.nombre}» ya está en marcha (pid {actual["pid"]})', 409)
            if actual['estado'] == 'externo':
                raise ErrorServicio(f'«{d.nombre}» ya corre fuera del tablero: no se duplica (ciérrala donde la lanzaste)', 409)
            if d.requisito:
                motivo = d.requisito()
                if motivo:
                    raise ErrorServicio(f'No se puede lanzar «{d.nombre}»: {motivo}', 409)
            for otro_id, otro in self.defs.items():
                if otro_id != sid and set(otro.grupos) & set(d.grupos):
                    e = self.estado_de(otro_id)
                    if e['estado'] in ('corriendo', 'iniciando', 'externo'):
                        raise ErrorServicio(f'«{d.nombre}» choca con «{otro.nombre}» (comparten {sorted(set(otro.grupos) & set(d.grupos))[0]}): páralo antes', 409)
            self.carpeta.mkdir(parents=True, exist_ok=True)
            archivo = self.carpeta / f"{sid}_{time.strftime('%Y%m%d_%H%M%S')}.log"
            env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTHONUNBUFFERED='1')
            env.update(d.env)
            try:
                popen = subprocess.Popen(d.argv + extra, stdin=subprocess.PIPE if d.stdin else subprocess.DEVNULL,
                                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         cwd=self.cwd, env=env, start_new_session=True, shell=False)
                if d.stdin:                          # la contraseña va por la tubería: ni en argv, ni en el entorno, ni en el registro
                    popen.stdin.write(((entrada or '') + '\n').encode())
                    popen.stdin.close()
            except OSError as e:
                raise ErrorServicio(f'No se pudo lanzar «{d.nombre}»: {e.strerror or type(e).__name__}', 500)
            p = _Proceso(d, popen, opciones, archivo)
            self._p[sid] = p
            p.hilo = threading.Thread(target=self._lector, args=(p,), daemon=True, name='registro-' + sid)
            p.hilo.start()
        return f'«{d.nombre}» lanzado (pid {popen.pid}). Registro: {archivo.name}'

    def _terminar(self, p):
        p.detenido_por_nosotros = True
        try:
            pgid = os.getpgid(p.popen.pid)
        except OSError:
            return
        for senal, espera in ((signal.SIGTERM, ESPERA_TERMINAR_S), (signal.SIGKILL, 3.0)):
            try:
                os.killpg(pgid, senal)
            except OSError:
                break
            t = time.time() + espera
            while time.time() < t:
                if p.popen.poll() is not None and not self._grupo_vivo(pgid):
                    return
                time.sleep(0.1)

    @staticmethod
    def _grupo_vivo(pgid):
        try:
            os.killpg(pgid, 0)
            return True
        except OSError:
            return False

    def parar(self, sid):
        if sid not in self.defs:
            raise ErrorServicio(f'servicio desconocido: «{str(sid)[:40]}»', 404)
        d = self.defs[sid]
        with self._g:
            p = self._p.get(sid)
            vivo = self._vivo(p)
        if not vivo:
            if self.estado_de(sid)['estado'] == 'externo':
                raise ErrorServicio(f'«{d.nombre}» no lo lanzó el tablero: ciérrala donde la abriste', 409)
            raise ErrorServicio(f'«{d.nombre}» no está en marcha', 409)
        self._terminar(p)
        return f'«{d.nombre}» parado'

    def reiniciar(self, sid):
        if sid not in self.defs:
            raise ErrorServicio(f'servicio desconocido: «{str(sid)[:40]}»', 404)
        with self._g:
            p = self._p.get(sid)
            vivo = self._vivo(p)
            opciones = list(p.opciones) if vivo else []
        if not vivo:
            return self.iniciar(sid)
        self._terminar(p)
        self.refrescar_salud()
        return self.iniciar(sid, opciones).replace('lanzado', 'reiniciado')

    def propio_vivo(self, sid):
        with self._g:
            return self._vivo(self._p.get(sid))

    def cerrar(self):
        """Para todos los hijos (al cerrar el tablero)."""
        self._parar.set()
        with self._g:
            vivos = [p for p in self._p.values() if self._vivo(p)]
        for p in vivos:
            self._terminar(p)
