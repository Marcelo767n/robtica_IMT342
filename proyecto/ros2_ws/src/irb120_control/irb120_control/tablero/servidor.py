"""Servidor del tablero: junta las fuentes en un estado y lo empuja por Server-Sent Events. SOLO LECTURA.

  GET /               página (web/index.html) y sus estáticos
  GET /estado         el estado completo en JSON (alternativa a /eventos)
  GET /eventos        Server-Sent Events, ~10 Hz, un `data:` JSON por cambio
  GET /mesa           escena fija del gemelo digital (malla de la cinta, cámara, ArUco, recuadro), JSON
  GET /api/modelo_robot  cadena del URDF del IRB 120 (eslabones, juntas, pinza) · GET /mallas/NOMBRE.stl  STL de la lista blanca
  GET /camara         MJPEG reexpuesto (mismo origen); /camara.jpg un solo cuadro
  GET /miniatura/N.jpg  miniatura del escaneo N
  GET /api/...        análisis de solo lectura (ver api_analisis.py); /vistas/X.js vistas de la página
  GET/POST /api/control/...  centro de control: servicios, calibración de la cámara, evaluación y diagnóstico (api_control.py)
Los POST existen SOLO bajo /api/control/ (desde 127.0.0.1, con token por página); nada de aquí mueve el robot.
"""
import errno
import argparse
import json
import pathlib
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

from irb120_control.tablero.diario import Diario, PLC, RB

WEB = pathlib.Path(__file__).resolve().parent / 'web'
ESTATICOS = {'/': ('index.html', 'text/html; charset=utf-8'), '/index.html': ('index.html', 'text/html; charset=utf-8'),
             '/estilo.css': ('estilo.css', 'text/css; charset=utf-8'),
             '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
             '/robot3d.js': ('robot3d.js', 'text/javascript; charset=utf-8'),
             '/mascotas.js': ('mascotas.js', 'text/javascript; charset=utf-8'),
             '/hmi.js': ('hmi.js', 'text/javascript; charset=utf-8')}
CSP = "default-src 'self'; img-src 'self' data:; style-src 'self' 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'"
EDAD_VIVA_S = 3.0


def _limites():
    try:
        from irb120_control.tablero import cinematica
        return cinematica.limites_deg()
    except Exception:
        return [[-165, 165], [-110, 110], [-110, 70], [-160, 160], [-120, 120], [-400, 400]]


def pildoras(raw, modo):
    """Píldoras de la cabecera: [{'id', 'nombre', 'estado' ok|aviso|error|inactivo, 'texto'}]."""
    edad = raw.get('edad') or {}
    celda, plc, vis = raw.get('celda'), raw.get('plc'), raw.get('vision')
    ros = raw.get('ros') or {}

    def viva(k):
        e = edad.get(k)
        return e is not None and e < EDAD_VIVA_S

    # Cámara
    if vis is None:
        camara = {'estado': 'error', 'texto': 'sin visión'}
    elif vis.get('camara_movida'):
        camara = {'estado': 'aviso', 'texto': 'cámara movida'}
    else:
        camara = {'estado': 'ok', 'texto': f"{vis.get('fps', 0):g} fps"}
    # Robot
    robot_info = (celda or {}).get('robot') or {}
    if not ros.get('activo') and not raw.get('demo'):
        robot = {'estado': 'inactivo', 'texto': 'sin ROS'}
    elif not viva('celda') and not viva('medido'):
        robot = {'estado': 'error', 'texto': 'sin datos'}
    elif raw.get('demo') or robot_info.get('conectado'):
        mov = (raw.get('panel') or {}).get('ocupado') or robot_info.get('ocupado')
        robot = {'estado': 'ok', 'texto': 'moviéndose' if mov else 'quieto'}
    else:
        robot = {'estado': 'aviso', 'texto': 'simulado' if modo != 'real' else 'desconectado'}
    # PLC
    if plc is None:
        plc_p = {'estado': 'inactivo' if not ros.get('activo') else 'error', 'texto': 'sin datos'}
    elif plc.get('enlace'):
        plc_p = {'estado': 'ok', 'texto': 'enlace ok (' + str(plc.get('fuente', '')) + ')'}
    else:
        plc_p = {'estado': 'error', 'texto': 'sin enlace'}
    # Celda
    if celda is None:
        cel = {'estado': 'inactivo', 'texto': 'sin datos'}
    else:
        fase = celda.get('fase', '?')
        malo = fase in ('falla', 'emergencia', 'sin_enlace')
        cel = {'estado': 'error' if malo else ('inactivo' if fase == 'deshabilitada' else 'ok'),
               'texto': fase.replace('_', ' ')}
    return [dict(id='camara', nombre='Cámara', **camara), dict(id='robot', nombre='Robot', **robot),
            dict(id='plc', nombre='PLC', **plc_p), dict(id='celda', nombre='Celda', **cel)]


def construir_estado(raw, diario, modo, limites, t=None):
    """Estado que ve la página: función pura de la muestra cruda y el diario."""
    t = time.time() if t is None else t
    vis, celda, plc, panel = raw.get('vision'), raw.get('celda') or {}, raw.get('plc') or {}, raw.get('panel') or {}
    q = raw.get('medido')
    robot = {'q_deg': None, 'q_obj_deg': None, 'puntos': None, 'eje_z': None}
    if q:
        import math
        robot['q_deg'] = [round(math.degrees(v), 2) for v in q]
        if raw.get('objetivo'):
            robot['q_obj_deg'] = [round(math.degrees(v), 2) for v in raw['objetivo']]
        try:
            from irb120_control.tablero import cinematica
            robot.update(cinematica.puntos(q))
        except Exception as e:
            robot['error_cinematica'] = f'{type(e).__name__}'
    ri = celda.get('robot') or {}
    robot.update({'motores': panel.get('motores', ri.get('motores')), 'rapid': panel.get('rapid', ri.get('rapid')),
                  'velocidad_pct': panel.get('velocidad_pct'), 'ocupado': panel.get('ocupado', ri.get('ocupado')),
                  'progreso': panel.get('progreso'), 'trayectoria': panel.get('trayectoria') or ri.get('trayectoria'),
                  'modo': ri.get('modo'), 'conectado': ri.get('conectado'), 'faltas': panel.get('faltas') or [],
                  'servidor_activo': panel.get('servidor_activo'), 'pinza': raw.get('pinza') or celda.get('pinza')})
    camara = None
    if vis is not None:
        camara = {k: vis.get(k) for k in ('decision', 'clase', 'motivo', 'id', 'detenido', 'pose', 'agarre', 'motivos', 'listo',
                                          'fps', 'ms', 'area_px', 'aruco', 'camara_movida', 'mensaje')}
    salidas, leidas = raw.get('salidas') or {}, (plc.get('salidas_leidas') or {})
    return {'t': t, 'modo': modo, 'demo': bool(raw.get('demo')), 'ros': raw.get('ros') or {},
            'pildoras': pildoras(raw, modo), 'camara': camara,
            'robot': robot, 'limites': limites,
            'plc': {'enlace': plc.get('enlace'), 'fuente': plc.get('fuente'), 'etapa': plc.get('etapa_plc'),
                    'senales': plc.get('senales') or {}, 'enviado': leidas, 'quiere': salidas, 'error': plc.get('error'),
                    'pendientes': diario.pendientes(), 'rb': list(RB), 'plc_nombres': list(PLC)},
            'celda': {k: celda.get(k) for k in ('fase', 'detalle', 'habilitada', 'listo', 'motivos_no_listo', 'contadores', 'falla',
                                                'espera_confirmacion', 'ultimo_resultado', 'ciclico', 'enlace')} if celda else None,
            'color': raw.get('color'), 'registro': (raw.get('registro') or [])[-30:], 'diario': diario.instantanea()}


class Tablero:
    """Orquesta fuentes + diario y mantiene el último estado publicado."""

    def __init__(self, modo='simulado', ros=None, vision=None, demo=None, periodo_s=0.1, mesa=None, control=None):
        self.control = control
        self.mesa = mesa or {'error': 'sin escena de la mesa'}
        self.modo, self.ros, self.vision, self.demo, self.periodo_s = modo, ros, vision, demo, periodo_s
        self.ros_motivo = ''
        self.diario = Diario(miniatura=self._miniatura)
        self.parar = threading.Event()
        self.cond = threading.Condition()
        self.numero, self._estado, self._json = 0, None, b'{}'
        self.limites = _limites()

    def _miniatura(self):
        from irb120_control.tablero.fuente_vision import miniatura_jpeg
        return miniatura_jpeg(self.cuadro()[1])

    def cuadro(self):
        """(número, JPEG | None, edad_s) del origen que corresponda."""
        if self.demo is not None:
            return self.demo.cuadro()
        if self.vision is not None:
            return self.vision.cuadro()
        return 0, None, None

    def muestra(self):
        if self.demo is not None:
            return self.demo.muestra()
        raw = self.ros.muestra() if self.ros is not None else {'edad': {}}
        raw['ros'] = {'activo': bool(self.ros and self.ros.activo), 'motivo': self.ros_motivo or (self.ros.error if self.ros else '')}
        if self.vision is not None:
            vis, _, err = self.vision.estado()
            raw['vision'] = vis
            raw['vision_error'] = err
        return raw

    def paso(self):
        raw = self.muestra()
        self.diario.procesar(raw)
        estado = construir_estado(raw, self.diario, self.modo, self.limites)
        cuerpo = json.dumps(estado, separators=(',', ':'), allow_nan=False, default=str).encode('utf-8')
        with self.cond:
            self.numero, self._estado, self._json = self.numero + 1, estado, cuerpo
            self.cond.notify_all()

    def bucle(self):
        while not self.parar.is_set():
            t0 = time.monotonic()
            try:
                self.paso()
            except Exception as e:                          # un dato raro no debe tumbar el tablero
                print(f'tablero: error armando el estado: {type(e).__name__}: {e}', flush=True)
            self.parar.wait(max(0.01, self.periodo_s - (time.monotonic() - t0)))

    def cuerpo(self):
        with self.cond:
            return self.numero, self._json


def crear_servidor(tablero, puerto, host='127.0.0.1'):
    """Servidor HTTP solo en 127.0.0.1 (puerto 0 elige uno libre)."""
    class Manejador(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *a):
            pass

        def _cabeceras(self, codigo, tipo, largo=None, extra=(), cache='no-store'):
            self.send_response(codigo)
            self.send_header('Content-Type', tipo)
            if largo is not None:
                self.send_header('Content-Length', str(largo))
            else:
                self.send_header('Connection', 'close')           # flujos sin longitud: terminan al cerrar
            self.send_header('Cache-Control', cache)
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', CSP)
            for k, v in extra:
                self.send_header(k, v)
            self.end_headers()

        def _responder(self, codigo, cuerpo, tipo='text/plain; charset=utf-8', cache='no-store'):
            datos = cuerpo.encode('utf-8') if isinstance(cuerpo, str) else cuerpo
            self._cabeceras(codigo, tipo, len(datos), cache=cache)
            if self.command != 'HEAD':
                self.wfile.write(datos)

        def _host_ok(self):
            h = (self.headers.get('Host') or '').rsplit(':', 1)[0].strip('[]').lower()
            return h in ('127.0.0.1', 'localhost', '::1', '')

        def do_HEAD(self):
            self.do_GET()

        def do_GET(self):
            if not self._host_ok():
                return self._responder(403, 'Host no permitido')
            ruta = urlparse(self.path).path
            if ruta in ESTATICOS:
                nombre, tipo = ESTATICOS[ruta]
                try:
                    return self._responder(200, (WEB / nombre).read_bytes(), tipo, cache='no-cache')   # revalida: nunca versión vieja
                except OSError:
                    return self._responder(404, 'falta ' + nombre)
            if ruta == '/api/modelo_robot':                                        # cadena del URDF para el gemelo 3D
                from irb120_control.tablero import modelo_robot
                try:
                    return self._responder(200, json.dumps(modelo_robot.cargar_modelo(), separators=(',', ':')), 'application/json')
                except (OSError, ValueError, ImportError) as e:
                    return self._responder(404, f'sin modelo del robot: {type(e).__name__}')
            if ruta.startswith('/mallas/'):                                         # STL de la lista blanca (solo lectura)
                from irb120_control.tablero import modelo_robot
                m = re.fullmatch(r'/mallas/([a-z0-9_]+)\.stl', ruta)
                datos = modelo_robot.malla_bytes(m.group(1)) if m else None
                return self._responder(200, datos, 'model/stl', cache='public, max-age=3600') if datos else self._responder(404, 'malla no permitida')
            if ruta.startswith('/api/control/'):                           # centro de control (lecturas)
                from irb120_control.tablero import api_control
                codigo, cuerpo, tipo = api_control.responder_get(tablero, self.path)
                return self._responder(codigo, cuerpo, tipo)
            if ruta.startswith('/api/hito2/'):                              # vista «Hito 2» (solo análisis)
                from irb120_control.tablero import api_hito2
                codigo, cuerpo, tipo = api_hito2.responder(tablero, self.path)
                return self._responder(codigo, cuerpo, tipo)
            if ruta.startswith('/api/'):
                from irb120_control.tablero import api_analisis      # análisis de solo lectura (transformadas, plan, matemática…)
                codigo, cuerpo, tipo = api_analisis.responder(tablero, self.path)
                return self._responder(codigo, cuerpo, tipo)
            if ruta.startswith('/vistas/') and re.fullmatch(r'/vistas/[a-z0-9_]+\.js', ruta) and (WEB / ruta[1:]).is_file():
                return self._responder(200, (WEB / ruta[1:]).read_bytes(), 'text/javascript; charset=utf-8', cache='no-cache')
            if ruta == '/estado':
                return self._responder(200, tablero.cuerpo()[1], 'application/json')
            if ruta == '/eventos':
                return self._eventos()
            if ruta == '/mesa':
                return self._responder(200, json.dumps(tablero.mesa, separators=(',', ':')), 'application/json')
            if ruta == '/camara':
                return self._camara()
            if ruta == '/camara.jpg':
                jpg = tablero.cuadro()[1]
                return self._responder(200, jpg, 'image/jpeg') if jpg else self._responder(404, 'sin cámara')
            if ruta.startswith('/miniatura/') and ruta.endswith('.jpg'):
                try:
                    jpg = tablero.diario.miniaturas.get(int(ruta[len('/miniatura/'):-4]))
                except ValueError:
                    jpg = None
                return self._responder(200, jpg, 'image/jpeg') if jpg else self._responder(404, 'sin miniatura')
            self._responder(404, 'no encontrado')

        def do_POST(self):
            if not self._host_ok():
                return self._responder(403, 'Host no permitido')
            if not urlparse(self.path).path.startswith('/api/control/'):
                return self._responder(405, 'Solo las acciones de /api/control/ aceptan POST')
            try:
                largo = int(self.headers.get('Content-Length') or 0)
            except ValueError:
                largo = -1
            if largo < 0 or largo > 8192:
                return self._responder(413, 'Cuerpo demasiado grande')
            cuerpo = self.rfile.read(largo) if largo else b''
            from irb120_control.tablero import api_control
            codigo, datos, tipo = api_control.responder_post(tablero, self.path, self.headers, cuerpo, self.client_address[0],
                                                             self.server.server_address[1])
            return self._responder(codigo, datos, tipo)

        def do_PUT(self):
            self._responder(405, 'Método no permitido')

        do_DELETE = do_PATCH = do_PUT

        def _eventos(self):
            self._cabeceras(200, 'text/event-stream', extra=(('X-Accel-Buffering', 'no'),))
            visto = -1
            try:
                self.wfile.write(b'retry: 1500\n\n')
                while not tablero.parar.is_set():
                    with tablero.cond:
                        tablero.cond.wait_for(lambda: tablero.numero != visto or tablero.parar.is_set(), timeout=5.0)
                        nuevo, cuerpo = tablero.numero != visto, tablero._json
                        visto = tablero.numero
                    self.wfile.write((b'data: ' + cuerpo + b'\n\n') if nuevo and visto else b': latido\n\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            self.close_connection = True

        def _camara(self):
            self._cabeceras(200, 'multipart/x-mixed-replace; boundary=cuadro')
            visto = -1
            try:
                while not tablero.parar.is_set():
                    numero, jpg, _ = tablero.cuadro()
                    if jpg and numero != visto:
                        visto = numero
                        self.wfile.write(b'--cuadro\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpg)).encode()
                                         + b'\r\n\r\n' + jpg + b'\r\n')
                        self.wfile.flush()
                    tablero.parar.wait(0.04)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            self.close_connection = True

    class Servidor(ThreadingHTTPServer):
        daemon_threads = True
        allow_reuse_address = True
    return Servidor((host, puerto), Manejador)


def servir(tablero, puerto):
    servidor = crear_servidor(tablero, puerto)
    hilos = [threading.Thread(target=tablero.bucle, daemon=True, name='tablero-bucle'),
             threading.Thread(target=servidor.serve_forever, daemon=True, name='tablero-http')]
    try:
        import signal
        signal.signal(signal.SIGTERM, lambda *a: tablero.parar.set())      # kill/cierre de sesión: que también paren los servicios hijos
    except (ValueError, OSError):
        pass
    try:
        for h in hilos:
            h.start()
        print(f'Tablero en http://127.0.0.1:{servidor.server_address[1]}  (centro de control; no mueve el robot; Ctrl+C para terminar)', flush=True)
        while not tablero.parar.wait(0.3):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        tablero.parar.set()
        if getattr(tablero, 'control', None) is not None:
            tablero.control.servicios.cerrar()                  # los servicios lanzados desde la web mueren con el tablero
        servidor.shutdown()
        servidor.server_close()


def main(argv=None):
    p = argparse.ArgumentParser(description='Centro de control web de la celda IRB 120 (no mueve el robot).')
    p.add_argument('--simulado', action='store_true', help='celda simulada (dominio ROS 121)')
    p.add_argument('--real', action='store_true', help='mesa real (dominio ROS 120)')
    p.add_argument('--demo', action='store_true', help='datos sintéticos, sin ROS ni cámara')
    p.add_argument('--puerto', type=int, default=8095)
    p.add_argument('--vision', default='http://127.0.0.1:8091', help='URL de la visión CW (/estado y /flujo)')
    p.add_argument('--sesion', default=None, help='carpeta de la sesión de la visión (por defecto salidas/vision/sesion_cw del proyecto)')
    p.add_argument('--sin-ros', action='store_true', help='no usar rclpy: solo la visión')
    a = p.parse_args(argv)
    modo = 'demo' if a.demo else ('real' if a.real else 'simulado')
    ros = vision = demo = None
    from irb120_control.tablero import mesa as _mesa
    escena = _mesa.cargar_mesa(a.sesion)
    if 'error' in escena:
        print(f"AVISO: sin gemelo de la mesa ({escena['error']}).", flush=True)
    if a.demo:
        from irb120_control.tablero.demo import FuenteDemo
        try:
            calib = _mesa.cargar_calibracion(a.sesion or _mesa.sesion_por_defecto())
        except Exception:
            calib = None
        demo = FuenteDemo(calib=calib)
    else:
        from irb120_control.tablero.fuente_vision import FuenteVision
        vision = FuenteVision(a.vision)
        vision.iniciar()
        if not a.sin_ros:
            from irb120_control.tablero.fuentes_ros import FuenteRos, rclpy_disponible
            ok, motivo = rclpy_disponible()
            if ok:
                ros = FuenteRos()
                ros.iniciar()
            else:
                print(f'AVISO: rclpy no importa ({motivo}); el tablero sigue solo con la visión.', flush=True)
    from irb120_control.tablero.servicios import Servicios
    from irb120_control.tablero.api_control import Control
    servicios = Servicios(sesion=a.sesion, vision_url=a.vision)
    tablero = Tablero(modo, ros, vision, demo, mesa=escena)
    tablero.control = Control(tablero, servicios, a.vision, sesion=a.sesion)
    servicios.iniciar_vigilancia()
    import atexit
    atexit.register(servicios.cerrar)
    if not a.demo and (a.sin_ros or ros is None):
        tablero.ros_motivo = 'ROS desactivado' if a.sin_ros else 'rclpy no disponible'
    try:
        servir(tablero, a.puerto)
    except OSError as exc:
        if exc.errno != errno.EADDRINUSE:
            raise
        print(f'El puerto {a.puerto} ya está en uso: el tablero probablemente YA está abierto. Ábrelo en '
              f'http://127.0.0.1:{a.puerto} o lanza otro con --puerto N.', flush=True)
        raise SystemExit(1)
    finally:
        for f in (ros, vision):
            if f is not None:
                f.detener()


if __name__ == '__main__':
    main()
