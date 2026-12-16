"""API de control del tablero: servicios, calibración/cámara, evaluación del detector y diagnósticos.

  GET  /api/control/token                 token de la página (cada carga pide uno; las acciones lo exigen)
  GET  /api/control/estado                servicios, visión, calibración, ajustes de cámara, saturación, avisos
  GET  /api/control/registro?id=&desde=   líneas nuevas del registro de un servicio
  GET  /api/control/rafagas               ráfagas grabadas
  GET  /api/control/diagnostico           red, cámara y RAM (solo lectura; ping)
  GET  /api/control/detector              estado y tabla de la última evaluación
  POST /api/control/servicio/{iniciar|parar|reiniciar}     {id, opciones?}
  POST /api/control/vision/{recalibrar_aruco|fondo_cw|recuadro|area_ref|grabar}   proxys a la visión (:8091)
  POST /api/control/camara/ajustes        {exposicion, ganancia, reiniciar?}  (perfil.yaml con copia .bak)
  POST /api/control/detector/evaluar

SEGURIDAD: las acciones son SOLO POST, desde 127.0.0.1, con Host/Origin locales y la cabecera X-Token válida (evita CSRF);
parámetros validados; nada de shell. NINGUNA acción mueve el robot, escribe la pinza (DO7) ni carga programas al PLC.
"""
import collections
import glob
import json
import math
import os
import pathlib
import re
import secrets
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from urllib.parse import parse_qs, urlparse

from irb120_control.tablero.servicios import ErrorServicio, leer_dispositivo

LIM_EXPOSICION, LIM_GANANCIA = (0, 255), (0, 63)
IP_PC, IP_IRC5, IP_PLC = '192.168.125.69', '192.168.125.1', '192.168.125.30'
MAX_CUERPO = 8192
NO_DESDE_LA_WEB = [
    {'titulo': 'Mover el robot', 'motivo': 'Se hace en el panel «IRB 120» de RViz y en la cola de movimientos, con la contraseña RWS y el «sí» del operador.',
     'comando': './brazo.sh sesion --v4'},
    {'titulo': 'Pinza (DO7)', 'motivo': 'Escribir la señal física solo tras teclear SI en la terminal.',
     'comando': './brazo.sh pinza estado --senal DO7'},
    {'titulo': 'Programas del PLC', 'motivo': 'Se cargan desde TIA Portal; el tablero nunca escribe en el PLC.',
     'comando': './brazo.sh celda-io'},
]


def _json(codigo, datos):
    return codigo, json.dumps(datos, separators=(',', ':'), default=str, allow_nan=False).encode('utf-8'), 'application/json'


def _err(codigo, mensaje):
    return _json(codigo, {'ok': False, 'mensaje': mensaje})


def _ok(mensaje, **extra):
    return _json(200, {'ok': True, 'mensaje': mensaje, **extra})


def _num(v, nombre, bajo, alto):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ErrorServicio(f'{nombre}: debe ser un número')
    if not bajo <= v <= alto:
        raise ErrorServicio(f'{nombre}: debe estar entre {bajo} y {alto}')
    return v


def escribir_ajustes(perfil, exposicion, ganancia):
    """Cambia exposicion/ganancia en captura.controles_v4l2 conservando comentarios; deja perfil.yaml.bak. Devuelve (antes, después)."""
    perfil = pathlib.Path(perfil)
    texto = perfil.read_text(encoding='utf-8')
    lineas = texto.split('\n')
    try:
        i0 = next(i for i, l in enumerate(lineas) if re.match(r'\s*controles_v4l2:\s*$', l))
    except StopIteration:
        raise ErrorServicio('el perfil no tiene captura.controles_v4l2')
    sangria = len(lineas[i0]) - len(lineas[i0].lstrip())
    antes, despues, hechos = {}, {}, set()
    for i in range(i0 + 1, len(lineas)):
        l = lineas[i]
        if l.strip() and (len(l) - len(l.lstrip())) <= sangria:
            break
        for nombre, valor in (('exposicion', exposicion), ('ganancia', ganancia)):
            m = re.match(r'(\s*' + nombre + r':\s*)(-?\d+)(.*)$', l)
            if m and nombre not in hechos and valor is not None:
                antes[nombre], despues[nombre] = int(m.group(2)), int(valor)
                lineas[i] = f'{m.group(1)}{int(valor)}{m.group(3)}'
                hechos.add(nombre)
    faltan = [n for n, v in (('exposicion', exposicion), ('ganancia', ganancia)) if v is not None and n not in hechos]
    if faltan:
        raise ErrorServicio('el perfil no tiene ' + ', '.join(faltan) + ' en controles_v4l2')
    shutil_copia = perfil.with_name(perfil.name + '.bak')
    shutil_copia.write_text(texto, encoding='utf-8')
    tmp = perfil.with_name(perfil.name + '.tmp')
    tmp.write_text('\n'.join(lineas), encoding='utf-8')
    os.replace(tmp, perfil)
    return antes, despues


def leer_ajustes(perfil):
    try:
        texto = pathlib.Path(perfil).read_text(encoding='utf-8')
    except OSError:
        return None
    i0 = texto.find('controles_v4l2:')
    bloque = texto[i0:i0 + 700] if i0 >= 0 else ''
    r = {}
    for n in ('exposicion', 'ganancia'):
        m = re.search(r'^\s*' + n + r':\s*(-?\d+)', bloque, re.M)
        r[n] = int(m.group(1)) if m else None
    return r if any(v is not None for v in r.values()) else None


def info_calibracion(sesion):
    """Resumen de cinta_base.yaml (medida/provisional, fecha, rms, reserva, marcadores) y fecha del fondo de la CW vacía."""
    sesion = pathlib.Path(sesion)
    ruta = sesion / 'cinta_base.yaml'
    out = {'archivo': str(ruta), 'existe': ruta.is_file(), 'estado': None, 'fecha': None, 'rms_px': None, 'reserva_mm': None,
           'reserva_max_mm': None, 'marcadores': None, 'fondo_cw': None}
    fondo = sesion / 'fondo_cw.png'
    if fondo.is_file():
        out['fondo_cw'] = time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(fondo.stat().st_mtime))
    if not ruta.is_file():
        return out
    try:
        import yaml
        d = yaml.safe_load(ruta.read_text(encoding='utf-8')) or {}
    except Exception:
        d = {}
    out['estado'], out['fecha'] = d.get('estado'), str(d['fecha']) if d.get('fecha') else None
    notas = str(d.get('notas') or '')
    m = re.search(r'rms ([\d.]+) px', notas)
    out['rms_px'] = float(m.group(1)) if m else None
    m = re.search(r'marcadores \[([^\]]*)\]', notas)
    out['marcadores'] = [int(x) for x in re.findall(r'\d+', m.group(1))] if m else None
    err = d.get('errores') or {}
    out['reserva_mm'], out['reserva_max_mm'] = err.get('reserva_mm_medio'), err.get('reserva_mm_max')
    return out


def porcentaje_saturado(jpg):
    """% de píxeles con algún canal ≥ 250 y % con el rojo ≥ 250 del cuadro JPEG (None sin OpenCV o sin cuadro)."""
    if not jpg:
        return None
    try:
        import cv2
        import numpy as np
    except ImportError:
        return None
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return None
    n = img.shape[0] * img.shape[1]
    return {'alguno': round(100. * float((img.max(axis=2) >= 250).sum()) / n, 1), 'rojo': round(100. * float((img[:, :, 2] >= 250).sum()) / n, 1)}


def avisos(vision, calib):
    """Avisos útiles que aprendimos en la mesa, a partir de la visión y de la calibración guardada."""
    a = []
    if vision is None:
        return [{'nivel': 'aviso', 'texto': 'La visión no responde: lánzala en «Servicios» para calibrar y ver la cinta.'}]
    if vision.get('camara_movida'):
        a.append({'nivel': 'error', 'texto': 'La cámara se movió (el soporte se mueve): recalibra con ArUco y, si se repite, fija el soporte.'})
    ar = vision.get('aruco')
    if ar:
        vistos, reg = set(ar.get('vistos') or []), list(ar.get('registrados') or [])
        if reg and vistos and (1 in reg) and 1 not in vistos:
            a.append({'nivel': 'aviso', 'texto': 'No se ve el ArUco 1: puede estar cortado por el borde de la imagen o tapado.'})
        if reg and len(vistos) < 3:
            a.append({'nivel': 'aviso', 'texto': f'Se ven {len(vistos)} de {len(reg)} ArUco; la recalibración necesita 3 quietos.'})
        if ar.get('estado') not in (None, 'ok'):
            a.append({'nivel': 'aviso', 'texto': 'Recalibra con la CW vacía (sin cubo ni manos) para que los marcadores se vean limpios.'})
    if vision.get('calibracion') == 'provisional' or (calib and calib.get('estado') == 'provisional'):
        a.append({'nivel': 'error', 'texto': 'La calibración es PROVISIONAL: con robot real quedará bloqueado.'})
    if vision.get('camara_xy_supuesta'):
        a.append({'nivel': 'aviso', 'texto': 'El XY de la cámara es supuesto, no medido.'})
    return a


class Control:
    def __init__(self, tablero, servicios, vision_url='http://127.0.0.1:8091', sesion=None, ws=None, comando_detector=None):
        self.tablero, self.servicios = tablero, servicios
        self.vision_url = vision_url.rstrip('/')
        if sesion is None:
            from irb120_control.tablero import mesa
            sesion = mesa.sesion_por_defecto()
        self.sesion = pathlib.Path(sesion)
        self.perfil = self.sesion / 'perfil.yaml'
        self.ws = pathlib.Path(ws) if ws else pathlib.Path(__file__).resolve().parents[4]
        self._tokens = collections.OrderedDict()
        self._g = threading.Lock()
        self.comando_detector = comando_detector            # inyectable en pruebas: callable(rafagas, etiquetas) → argv
        self._det = {'estado': 'ocioso', 'texto': '', 'tabla': None, 'codigo': None, 'inicio': None, 'fin': None, 'rafagas': None, 'etiquetas': None}
        self._diag = (0.0, None)
        self._sat = (0.0, None)

    # ---------- token y comprobaciones ----------
    def nuevo_token(self):
        t = secrets.token_urlsafe(18)
        with self._g:
            self._tokens[t] = time.time()
            while len(self._tokens) > 64:
                self._tokens.popitem(last=False)
        return t

    def token_valido(self, t):
        with self._g:
            return bool(t) and t in self._tokens

    # ---------- visión ----------
    def _fetch(self, ruta, metodo='GET', timeout=2.0):
        req = urllib.request.Request(self.vision_url + ruta, method=metodo, data=b'' if metodo == 'POST' else None)
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.read()

    def vision_estado(self):
        v = getattr(self.tablero, 'vision', None)
        if v is not None:
            return v.estado()[0]
        try:
            d = json.loads(self._fetch('/estado', timeout=1.0).decode('utf-8'))
            return d if isinstance(d, dict) else None
        except (OSError, ValueError):
            return None

    def _post_vision(self, ruta):
        if self.vision_estado() is None:
            return _err(503, 'Visión no disponible: lánzala en Servicios (o ábrela fuera del tablero) y vuelve a intentarlo.')
        try:
            return _ok(self._fetch(ruta, 'POST', timeout=4.0).decode('utf-8', 'replace').strip() or 'hecho')
        except urllib.error.HTTPError as e:
            return _err(502, f'La visión rechazó la orden (HTTP {e.code}).')
        except OSError:
            return _err(503, 'Visión no disponible: no respondió a la orden.')

    # ---------- lecturas ----------
    def saturacion(self):
        t, v = self._sat
        if time.time() - t < 1.0:
            return v
        try:
            jpg = self.tablero.cuadro()[1]
        except Exception:
            jpg = None
        v = porcentaje_saturado(jpg)
        self._sat = (time.time(), v)
        return v

    def estado(self):
        vis = self.vision_estado()
        calib = info_calibracion(self.sesion)
        celda_vis = None if vis is None else {k: vis.get(k) for k in (
            'fps', 'ms', 'calibracion', 'camara_movida', 'camara_xy_supuesta', 'aruco', 'mensaje', 'midiendo', 'poligono', 'area_px',
            'area_min', 'area_max', 'decision', 'clase', 'listo', 'motivos', 'activo')}
        return {'t': time.time(), 'demo': bool(getattr(self.tablero, 'demo', None)), 'servicios': self.servicios.estado(),
                'vision': celda_vis, 'calibracion': calib, 'ajustes': leer_ajustes(self.perfil), 'saturacion': self.saturacion(),
                'avisos': avisos(vis, calib), 'no_web': NO_DESDE_LA_WEB, 'detector': self.detector_estado(),
                'sesion': str(self.sesion), 'vision_url': self.vision_url}

    def carpetas_rafagas(self):
        cands = [(self.sesion / 'rafagas', 'este checkout')]
        try:
            from irb120_control.tablero.api_analisis import raiz_principal
            pr = raiz_principal()
            if pr is not None:
                cands.append((pr / 'salidas' / 'vision' / 'sesion_cw' / 'rafagas', 'checkout principal (solo lectura)'))
        except Exception:
            pass
        return cands

    def rafagas(self):
        for carpeta, origen in self.carpetas_rafagas():
            if carpeta.is_dir():
                lista = []
                for d in sorted(p for p in carpeta.iterdir() if p.is_dir()):
                    n = len(glob.glob(str(d / 'cuadro_*.png')))
                    if n:
                        m = re.match(r'(\d{8})_(\d{6})_(.*)$', d.name)
                        lista.append({'nombre': d.name, 'cuadros': n, 'etiqueta': m.group(3) if m else d.name,
                                      'fecha': f'{m.group(1)[:4]}-{m.group(1)[4:6]}-{m.group(1)[6:]} {m.group(2)[:2]}:{m.group(2)[2:4]}:{m.group(2)[4:]}' if m else None})
                if lista:
                    et = sorted(f for c, _ in self.carpetas_rafagas() if c.is_dir() for f in c.glob('etiquetas*.yaml'))
                    return {'carpeta': str(carpeta), 'origen': origen, 'lista': lista, 'etiquetas': et[-1].name if et else None,
                            'ruta_etiquetas': str(et[-1]) if et else None}
        return {'carpeta': str(self.sesion / 'rafagas'), 'origen': 'sin ráfagas', 'lista': [], 'etiquetas': None}

    # ---------- diagnóstico (solo lectura) ----------
    @staticmethod
    def _ejecutar(argv, timeout=3.0):
        try:
            r = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, shell=False)
            return r.returncode, r.stdout
        except (OSError, subprocess.SubprocessError):
            return 127, ''

    def _ping(self, ip, salida):
        salida[ip] = self._ejecutar(['ping', '-c', '1', '-W', '1', ip], 4.0)[0] == 0

    def diagnostico(self):
        t, d = self._diag
        if d is not None and time.time() - t < 6.0:
            return d
        pings = {}
        hilos = [threading.Thread(target=self._ping, args=(ip, pings)) for ip in (IP_IRC5, IP_PLC)]
        for h in hilos:
            h.start()
        _, salida_ip = self._ejecutar(['ip', '-o', '-4', 'addr', 'show'])
        _, salida_link = self._ejecutar(['ip', '-o', 'link', 'show'])
        for h in hilos:
            h.join(5)
        m = re.search(r'\d+:\s+(enx[0-9a-f]+)', salida_link)
        adaptador = m.group(1) if m else 'enx00e04c36006d'
        items = []
        tiene_ip = (IP_PC + '/') in salida_ip
        items.append({'id': 'ip', 'titulo': f'IP de la PC {IP_PC}', 'estado': 'ok' if tiene_ip else 'error',
                      'texto': 'presente en el adaptador' if tiene_ip else 'no está asignada (se pierde al reiniciar)',
                      'ayuda': '' if tiene_ip else 'Agrégala a mano en una terminal (el tablero no la ejecuta):',
                      'comando': '' if tiene_ip else f'sudo ip addr add {IP_PC}/24 dev {adaptador}'})
        for ip, nombre in ((IP_IRC5, 'IRC5 (robot)'), (IP_PLC, 'PLC S7-1200')):
            ok = pings.get(ip)
            items.append({'id': 'ping_' + ip.split('.')[-1], 'titulo': f'Ping al {nombre} {ip}', 'estado': 'ok' if ok else 'error',
                          'texto': 'responde' if ok else 'no responde',
                          'ayuda': '' if ok else 'Revisa el cable, que el equipo esté encendido y la IP de la PC (arriba).',
                          'comando': '' if ok else f'ping -c 3 {ip}'})
        disp = leer_dispositivo(self.perfil)
        por_id = sorted(glob.glob('/dev/v4l/by-id/*'))
        cam_ok = bool(disp and os.path.exists(disp))
        items.append({'id': 'camara', 'titulo': 'Cámara PS Eye conectada', 'estado': 'ok' if cam_ok else ('aviso' if por_id else 'error'),
                      'texto': (os.path.basename(disp) if cam_ok else ('hay otra cámara, pero no la del perfil: ' + os.path.basename(por_id[0]) if por_id else 'no se ve ninguna cámara USB')),
                      'ayuda': '' if cam_ok else 'Conecta la PS Eye (USB), espera unos segundos y recarga este diagnóstico.',
                      'comando': '' if cam_ok else 'ls -l /dev/v4l/by-id/'})
        libre = None
        try:
            with open('/proc/meminfo', encoding='utf-8') as f:
                for l in f:
                    if l.startswith('MemAvailable:'):
                        libre = int(l.split()[1]) // 1024
        except (OSError, ValueError):
            pass
        items.append({'id': 'ram', 'titulo': 'RAM disponible', 'estado': 'ok' if (libre or 0) > 1500 else ('aviso' if libre else 'error'),
                      'texto': f'{libre} MB' if libre is not None else 'sin dato',
                      'ayuda': '' if (libre or 0) > 1500 else 'Poca RAM: cierra el navegador o el Estudio antes de lanzar la celda.', 'comando': ''})
        d = {'t': time.time(), 'items': items}
        self._diag = (time.time(), d)
        return d

    # ---------- evaluación del detector ----------
    def detector_estado(self):
        with self._g:
            return dict(self._det)

    def _argv_detector(self, carpeta, etiquetas):
        if self.comando_detector:
            return self.comando_detector(carpeta, etiquetas)
        py = os.environ.get('ROS_PY312') or os.path.expanduser('~/ros_py312/bin/python')
        if not os.access(py, os.X_OK):
            py = sys.executable
        argv = [py, '-m', 'irb120_vision.evaluar_cw', '--perfil', str(self.perfil), '--rafagas', str(carpeta)]
        if etiquetas:
            argv += ['--etiquetas', str(etiquetas), '--fondo', 'auto']
        return argv

    @staticmethod
    def parsear_tabla(texto):
        filas = [[c.strip() for c in l.strip().strip('|').split('|')] for l in texto.splitlines() if l.strip().startswith('|')]
        filas = [f for f in filas if not all(set(c) <= set('-: ') for c in f)]
        return {'cabecera': filas[0], 'filas': filas[1:]} if filas else None

    def evaluar(self):
        info = self.rafagas()
        if not info['lista']:
            raise ErrorServicio('No hay ráfagas grabadas para evaluar (graba alguna en «Cámara y calibración»).', 409)
        with self._g:
            if self._det['estado'] == 'corriendo':
                raise ErrorServicio('Ya hay una evaluación en curso', 409)
            etiquetas = pathlib.Path(info['ruta_etiquetas']) if info.get('ruta_etiquetas') else None
            self._det = {'estado': 'corriendo', 'texto': '', 'tabla': None, 'codigo': None, 'inicio': time.time(), 'fin': None,
                         'rafagas': len(info['lista']), 'etiquetas': info['etiquetas']}
        argv = self._argv_detector(info['carpeta'], etiquetas)
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1',
                   PYTHONPATH=os.pathsep.join(str(self.ws / 'src' / p) for p in ('irb120_vision', 'irb120_control', 'irb120_conexion')))

        def correr():
            try:
                r = subprocess.run(argv, capture_output=True, text=True, timeout=900, shell=False, env=env, cwd=str(self.ws))
                texto, codigo = (r.stdout + (('\n' + r.stderr[-1500:]) if r.returncode > 1 else '')), r.returncode
            except (OSError, subprocess.SubprocessError) as e:
                texto, codigo = f'No se pudo evaluar: {type(e).__name__}', 127
            tabla = self.parsear_tabla(texto)
            with self._g:
                self._det.update(estado='listo' if codigo in (0, 1) else 'error', texto=texto[-6000:], tabla=tabla, codigo=codigo, fin=time.time())
        threading.Thread(target=correr, daemon=True, name='tablero-evaluar').start()
        return f"Evaluando {len(info['lista'])} ráfagas" + (f" con las etiquetas {info['etiquetas']}" if info['etiquetas'] else ' (verdad por el nombre)')

    # ---------- cámara ----------
    def ajustes(self, cuerpo):
        e = cuerpo.get('exposicion')
        g = cuerpo.get('ganancia')
        if e is None and g is None:
            raise ErrorServicio('Indica exposición y/o ganancia')
        if e is not None:
            e = int(_num(e, 'exposición', *LIM_EXPOSICION))
        if g is not None:
            g = int(_num(g, 'ganancia', *LIM_GANANCIA))
        if not self.perfil.is_file():
            raise ErrorServicio(f'No existe {self.perfil}', 404)
        antes, despues = escribir_ajustes(self.perfil, e, g)
        cambio = ', '.join(f'{n} {antes[n]} → {despues[n]}' for n in despues)
        msg = f'perfil.yaml actualizado ({cambio}); copia en perfil.yaml.bak.'
        if cuerpo.get('reiniciar'):
            if self.servicios.propio_vivo('vision_cw'):
                msg += ' ' + self.servicios.reiniciar('vision_cw')
            else:
                externa = any(s['id'] == 'vision_cw' and s['estado'] == 'externo' for s in self.servicios.estado())
                msg += (' La visión corre fuera del tablero: reiníciala allí para aplicar los valores.' if externa
                        else ' La visión no está en marcha: los valores se usarán al lanzarla.')
        else:
            msg += ' Se aplican al reiniciar la visión.'
        return msg

    # ---------- despacho ----------
    def get(self, ruta, q):
        try:
            if ruta == 'celda/correccion':
                return self.correccion()
            if ruta == 'nodos':              # 16/12: último mensaje de cada nodo de la celda ROS 2 (None si no llega desde hace 2 s)
                ros = getattr(self.tablero, 'ros', None)
                m = ros.muestra() if ros is not None else {'edad': {}}
                claves = ('vision', 'robot', 'plc', 'ciclo')
                vivo = lambda k: m.get(k) is not None and (m['edad'].get(k) or 0.) < 2.
                return _json(200, {'nodos': {k: m[k] if vivo(k) else None for k in claves},
                                   'motivo': '' if ros is not None and ros.activo else 'el panel se abrió sin ROS: lánzalo sin --sin-ros'})
            if ruta == 'token':
                return _json(200, {'token': self.nuevo_token()})
            if ruta == 'estado':
                return _json(200, self.estado())
            if ruta == 'registro':
                return _json(200, self.servicios.registro(q.get('id', ''), int(q.get('desde', '0') or 0)))
            if ruta == 'rafagas':
                return _json(200, self.rafagas())
            if ruta == 'diagnostico':
                return _json(200, self.diagnostico())
            if ruta == 'detector':
                return _json(200, self.detector_estado())
        except ErrorServicio as e:
            return _err(e.codigo, str(e))
        except ValueError:
            return _err(400, 'parámetro inválido')
        return _err(404, 'ruta no encontrada')

    def presentacion(self, accion, cuerpo):
        """16/12: botón INICIAR. verificar → lista; iniciar → verifica y, si no hay errores, lanza el servicio con la contraseña
        por stdin; detener → para el servicio (NO detiene el robot: Stop en el FlexPendant)."""
        from . import presentacion_web as PW
        if accion == 'detener':
            return _ok(self.servicios.parar('presentacion') + ' — el robot se detiene con Stop en el FlexPendant.')
        clave = cuerpo.get('clave') if isinstance(cuerpo.get('clave'), str) else ''
        confirmo = cuerpo.get('confirmo') is True
        vel = cuerpo.get('velocidad', 15)
        if vel not in (15, 30, 40):
            raise ErrorServicio('velocidad: 15, 30 o 40 %')
        plc = cuerpo.get('plc') is True
        calibrar = cuerpo.get('calibrar') is True
        items, puede = PW.verificar(self, clave, confirmo, plc)
        if accion == 'verificar':
            return _ok('Todo listo para iniciar.' if puede else 'Hay puntos por resolver (en rojo).', items=items, puede=puede)
        if accion == 'iniciar':
            if not puede:
                return _json(409, {'ok': False, 'mensaje': 'No se inicia: resuelve los puntos en rojo.', 'items': items, 'puede': False})
            msg = self.servicios.iniciar('presentacion', [f'v{vel}'] + (['plc'] if plc else []) + (['calibrar'] if calibrar else [])
                                         + (['baile'] if cuerpo.get('baile') is True else []), entrada=clave)
            return _ok('INICIADO: ' + msg, items=items, puede=True)
        return _err(404, 'acción desconocida')

    def correccion(self, cuerpo=None):
        """15/12 22:30: corrección fina del agarre (mm, mirando de frente al brazo). Sin cuerpo: solo la lee. No mueve nada:
        vale desde la caja siguiente."""
        from irb120_vision import correccion as K
        carpeta = self.sesion
        if cuerpo:
            if cuerpo.get('cero') is True:
                K.guardar(carpeta, 0., 0.)
            elif 'profundidad' in cuerpo:            # 16/12: cambio de la profundidad del agarre (±5 mm)
                d = cuerpo.get('profundidad')
                if not isinstance(d, (int, float)) or isinstance(d, bool) or abs(d) > 10:
                    raise ErrorServicio('profundidad: un cambio de hasta ±10 mm')
                actual = K.leer_profundidad(carpeta) or 40.
                K.guardar_profundidad(carpeta, actual + float(d))
            elif cuerpo.get('guardar') is True:       # copia con fecha de los ajustes de esta sesión
                import shutil, time as _t
                destino = carpeta / f'correccion_agarre_guardada_{_t.strftime("%Y%m%d_%H%M%S")}.yaml'
                shutil.copy2(carpeta / K.NOMBRE, destino)
                x, y = K.leer(carpeta)
                return _ok(f'Ajustes GUARDADOS ({K.texto(x, y)}, profundidad {K.leer_profundidad(carpeta) or 40:g} mm): {destino.name}',
                           x_mm=x, y_mm=y, profundidad_mm=K.leer_profundidad(carpeta) or 40., maximo_mm=K.MAX_MM)
            else:
                dx, dy = cuerpo.get('dx', 0), cuerpo.get('dy', 0)
                if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in (dx, dy)):
                    raise ErrorServicio('dx y dy tienen que ser números (mm)')
                try:
                    K.ajustar(carpeta, float(dx), float(dy))
                except ValueError as e:
                    raise ErrorServicio(str(e))
        x, y = K.leer(carpeta)
        prof = K.leer_profundidad(carpeta) or 40.
        return _ok(f'Corrección: {K.texto(x, y)}, profundidad {prof:g} mm (vale desde la caja siguiente)', x_mm=x, y_mm=y,
                   profundidad_mm=prof, maximo_mm=K.MAX_MM)

    def post(self, ruta, cuerpo):
        try:
            if ruta.startswith('servicio/'):
                accion = ruta.split('/', 1)[1]
                sid = cuerpo.get('id')
                if not isinstance(sid, str):
                    raise ErrorServicio('falta el id del servicio')
                if accion == 'iniciar':
                    if sid == 'presentacion':
                        raise ErrorServicio('La presentación se lanza con el botón INICIAR (arriba): verifica todo y pide la contraseña.')
                    ops = cuerpo.get('opciones') or []
                    if not isinstance(ops, list) or not all(isinstance(o, str) for o in ops):
                        raise ErrorServicio('opciones inválidas')
                    return _ok(self.servicios.iniciar(sid, ops))
                if accion == 'parar':
                    return _ok(self.servicios.parar(sid))
                if accion == 'reiniciar':
                    return _ok(self.servicios.reiniciar(sid))
                return _err(404, 'acción desconocida')
            if ruta.startswith('presentacion/'):
                return self.presentacion(ruta.split('/', 1)[1], cuerpo)
            if ruta == 'celda/correccion':
                return self.correccion(cuerpo)
            if ruta == 'celda/ajuste':
                from irb120_vision import ajuste_agarre as AJ
                acc = cuerpo.get('accion')
                if acc not in ('cerca', 'alto', 'terminar', 'agarrar'):
                    raise ErrorServicio('acción del ajuste: cerca, alto, terminar o agarrar')
                AJ.escribir_orden(self.sesion, acc)
                return _ok({'cerca': 'Bajando a 25 mm sobre la tapa…', 'alto': 'Subiendo a 60 mm sobre la tapa…',
                            'terminar': 'Ajuste terminado: el brazo va a la espera y empieza la celda.',
                            'agarrar': 'Agarre de esta caja con la corrección guardada: el brazo se mueve SOLO (mano en el Stop).'}[acc])
            if ruta == 'vision/recalibrar_aruco':
                return self._post_vision('/recalibrar_aruco')
            if ruta == 'vision/fondo_cw':
                if cuerpo.get('cw_vacia') is not True:
                    raise ErrorServicio('Confirma que la CW está vacía (sin cubo, mano ni objetos).')
                return self._post_vision('/fondo_cw')
            if ruta == 'vision/area_ref':
                return self._post_vision('/area_ref')
            if ruta == 'vision/recuadro':
                pts = cuerpo.get('puntos')
                if not (isinstance(pts, list) and len(pts) == 4 and all(isinstance(p, list) and len(p) == 2 for p in pts)):
                    raise ErrorServicio('El recuadro necesita 4 puntos [x, y]')
                v = [int(round(_num(c, 'punto', 0, 4000))) for p in pts for c in p]
                return self._post_vision('/recuadro?p=' + ','.join(map(str, v)))
            if ruta == 'vision/grabar':
                et = cuerpo.get('etiqueta', 'toma')
                if not isinstance(et, str) or not re.fullmatch(r'[A-Za-z0-9_\-]{1,40}', et):
                    raise ErrorServicio('Etiqueta inválida: usa letras, números, «_» o «-» (máx. 40)')
                return self._post_vision('/grabar?etiqueta=' + et)
            if ruta == 'camara/ajustes':
                return _ok(self.ajustes(cuerpo))
            if ruta == 'detector/evaluar':
                return _ok(self.evaluar())
        except ErrorServicio as e:
            return _err(e.codigo, str(e))
        except (OSError, ValueError) as e:
            return _err(500, f'No se pudo completar: {type(e).__name__}')
        return _err(404, 'acción desconocida')


def responder_get(tablero, url):
    c = getattr(tablero, 'control', None)
    if c is None:
        return _err(404, 'El control no está activo en este tablero')
    u = urlparse(url)
    q = {k: v[0] for k, v in parse_qs(u.query).items()}
    return c.get(u.path[len('/api/control/'):].strip('/'), q)


def responder_post(tablero, url, cabeceras, cuerpo, cliente, puerto):
    """Comprueba cliente local, Origin, token y tamaño antes de despachar. cabeceras: mapeo con .get()."""
    c = getattr(tablero, 'control', None)
    if c is None:
        return _err(404, 'El control no está activo en este tablero')
    if cliente not in ('127.0.0.1', '::1', '::ffff:127.0.0.1'):
        return _err(403, 'Solo desde esta misma PC')
    origen = cabeceras.get('Origin')
    if origen and origen not in (f'http://127.0.0.1:{puerto}', f'http://localhost:{puerto}', f'http://[::1]:{puerto}'):
        return _err(403, 'Origen no permitido')
    if not c.token_valido(cabeceras.get('X-Token')):
        return _err(403, 'Falta el permiso de la página (recárgala)')
    if len(cuerpo) > MAX_CUERPO:
        return _err(413, 'Cuerpo demasiado grande')
    try:
        datos = json.loads(cuerpo.decode('utf-8')) if cuerpo.strip() else {}
    except ValueError:
        return _err(400, 'JSON inválido')
    if not isinstance(datos, dict):
        return _err(400, 'Se esperaba un objeto JSON')
    return c.post(urlparse(url).path[len('/api/control/'):].strip('/'), datos)
