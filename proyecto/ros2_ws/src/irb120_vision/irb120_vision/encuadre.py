"""Ajuste en vivo de altura, encuadre y luz de la cámara cenital (vista en el navegador)."""
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

RANGO_GANANCIA_BLANCO = (0.25, 4.0)
LIMITES = {'exposicion': (0, 255), 'ganancia': (0, 63)}


# --- Lógica pura -----------------------------------------------------------

def estadisticas(bgr):
    """L* (0-100) p5/p50/p95, fracción saturada y negra, y media BGR."""
    if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3 or bgr.size == 0:
        raise ValueError('se esperaba una imagen BGR no vacía')
    l = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[:, :, 0].astype(np.float32) * (100.0 / 255.0)
    p5, p50, p95 = (float(v) for v in np.percentile(l, (5, 50, 95)))
    return {
        'L_p5': p5, 'L_p50': p50, 'L_p95': p95,
        'saturado': float(np.mean(np.all(bgr >= 250, axis=2))),
        'negro': float(np.mean(np.all(bgr <= 5, axis=2))),
        'media_bgr': [float(v) for v in bgr.reshape(-1, 3).mean(axis=0)],
    }


def ganancias_blanco(bgr, rect):
    """Ganancias BGR normalizadas al verde desde un parche blanco (x, y, w, h)."""
    x, y, w, h = (int(v) for v in rect)
    alto, ancho = bgr.shape[:2]
    x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, ancho), min(y + h, alto)
    if x1 <= x0 or y1 <= y0:
        raise ValueError('el parche está vacío')
    parche = bgr[y0:y1, x0:x1]
    if np.mean(np.all(parche >= 250, axis=2)) > 0.05:
        raise ValueError('el parche está saturado (>5 % de píxeles ≥250): baja exposición o ganancia')
    media = parche.reshape(-1, 3).mean(axis=0)
    if media[1] < 40:
        raise ValueError('el parche está demasiado oscuro (verde medio < 40)')
    if np.any(media <= 0):
        raise ValueError('el parche tiene un canal sin señal')
    ganancias = [float(v) for v in media[1] / media]
    bajo, alto_ = RANGO_GANANCIA_BLANCO
    if any(not bajo <= g <= alto_ for g in ganancias):
        raise ValueError(f'ganancias fuera de [{bajo}, {alto_}]: {[round(g, 3) for g in ganancias]}')
    return ganancias


def dibujar(bgr, datos):
    """Copia anotada: tercios, cruz central, ROI del perfil y texto de estado.

    datos: fps, exposicion, ganancia, stats (de estadisticas), balance (lista o None),
    roi (xyxy relativa o None).
    """
    vista = bgr.copy()
    h, w = vista.shape[:2]
    for i in (1, 2):
        cv2.line(vista, (w * i // 3, 0), (w * i // 3, h - 1), (160, 160, 160), 1)
        cv2.line(vista, (0, h * i // 3), (w - 1, h * i // 3), (160, 160, 160), 1)
    cx, cy, largo = w // 2, h // 2, max(4, min(w, h) // 20)
    cv2.line(vista, (cx - largo, cy), (cx + largo, cy), (40, 40, 255), 1)
    cv2.line(vista, (cx, cy - largo), (cx, cy + largo), (40, 40, 255), 1)
    roi = datos.get('roi')
    if roi:
        x0, y0, x1, y1 = roi
        cv2.rectangle(vista, (int(x0 * w), int(y0 * h)), (max(int(x1 * w) - 1, 0), max(int(y1 * h) - 1, 0)),
                      (185, 145, 40), 1)
    s = datos['stats']
    balance = datos.get('balance')
    lineas = (
        f"{datos['fps']:.1f} fps  exp {datos['exposicion']}  gan {datos['ganancia']}",
        f"L* p5/p50/p95 {s['L_p5']:.0f}/{s['L_p50']:.0f}/{s['L_p95']:.0f}  sat {100 * s['saturado']:.1f}%",
        'balance ' + ('aplicado' if balance else 'no'),
    )
    escala = max(0.3, min(0.5, w / 640 * 0.5))
    for i, texto in enumerate(lineas):
        pos = (6, int(14 + i * 18 * escala / 0.5))
        cv2.putText(vista, texto, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vista, texto, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, (30, 220, 255), 1, cv2.LINE_AA)
    return vista


def carpeta_por_defecto():
    for base in Path(__file__).resolve().parents:
        if base.name == 'ros2_ws':
            return base.parent / 'salidas' / 'vision' / 'encuadre'
    return Path.cwd() / 'encuadre'


# --- Bucle de cámara -------------------------------------------------------

def _guardar_crudo(carpeta, crudo, efectivos, stats, balance):
    from .banco import guardar_png
    carpeta.mkdir(parents=True, exist_ok=True)
    marca = time.strftime('%Y%m%d-%H%M%S')
    for n in range(1000):
        base = carpeta / (f'encuadre_{marca}' + (f'_{n}' if n else ''))
        try:
            guardar_png(base.with_suffix('.png'), crudo)
            break
        except FileExistsError:
            continue
    else:
        raise RuntimeError('no se encontró un nombre libre para guardar')
    info = {'controles': {k: float(v) for k, v in efectivos.items()}, 'estadisticas': stats, 'balance_bgr': balance}
    with base.with_suffix('.json').open('x', encoding='utf-8') as f:
        json.dump(info, f, indent=2, ensure_ascii=False)
    return base.with_suffix('.png')


def _cambiar(camara, nativos, nombre, delta, aplicar=None):
    if aplicar is None:
        from .camara import aplicar_controles_nativos as aplicar
    bajo, alto = LIMITES[nombre]
    nuevo = min(alto, max(bajo, nativos[nombre] + delta))
    if nuevo == nativos[nombre]:
        return f'{nombre} ya está en el límite ({nuevo})'
    prueba = dict(nativos, **{nombre: nuevo})
    try:
        aplicar(camara.dispositivo, prueba)
    except RuntimeError as exc:
        return f'No se aplicó {nombre}={nuevo}: {exc}'
    nativos[nombre] = nuevo
    camara.nativos = nativos
    camara.efectivos.update(nativos)
    return f'{nombre} = {nuevo}'


def _fmt_balance(balance):
    return '[' + ', '.join(f'{g:.4f}' for g in balance) + ']'


class Sesion:
    """Dueña de la cámara: un hilo de captura y estado compartido bajo lock."""

    def __init__(self, camara, nativos, carpeta, roi=None, balance=None, aplicar=None):
        self.camara, self.nativos, self.carpeta = camara, nativos, Path(carpeta)
        self.roi, self.balance, self.aplicar = roi, balance, aplicar
        self.cond = threading.Condition()
        self.parar = threading.Event()
        self.crudo = self.jpeg = self.stats = None
        self.numero = 0
        self.fps = 0.
        self.mensaje = ''
        self.error = None

    def bucle(self):
        from .fotometria import aplicar_balance_bgr
        tiempos = deque(maxlen=30)
        try:
            while not self.parar.is_set():
                crudo = self.camara.siguiente()
                tiempos.append(time.monotonic())
                stats = estadisticas(crudo)
                with self.cond:
                    balance = self.balance
                    datos = {'fps': (len(tiempos) - 1) / (tiempos[-1] - tiempos[0]) if len(tiempos) > 1 else 0.,
                             'exposicion': self.nativos['exposicion'], 'ganancia': self.nativos['ganancia'],
                             'stats': stats, 'balance': balance, 'roi': self.roi}
                base = aplicar_balance_bgr(crudo, balance) if balance else crudo
                ok, jpg = cv2.imencode('.jpg', dibujar(base, datos), [cv2.IMWRITE_JPEG_QUALITY, 80])
                with self.cond:
                    self.crudo, self.stats, self.fps = crudo, stats, datos['fps']
                    if ok:
                        self.jpeg = jpg.tobytes()
                    self.numero += 1
                    self.cond.notify_all()
        except Exception as exc:  # el error se informa al salir
            self.error = exc
        finally:
            self.parar.set()
            with self.cond:
                self.cond.notify_all()

    def _msg(self, texto):
        self.mensaje = texto
        print(texto)
        return texto

    def guardar(self):
        with self.cond:
            crudo, stats, balance = self.crudo, self.stats, self.balance
        if crudo is None:
            return self._msg('Aún no hay cuadro')
        try:
            return self._msg(f'Guardado {_guardar_crudo(self.carpeta, crudo, self.camara.efectivos, stats, balance)}')
        except (OSError, RuntimeError, ValueError) as exc:
            return self._msg(f'No se pudo guardar: {exc}')

    def cambiar(self, nombre, delta):
        with self.cond:
            return self._msg(_cambiar(self.camara, self.nativos, nombre, delta, self.aplicar))

    def blanco(self, rect):
        with self.cond:
            crudo = self.crudo
        if crudo is None:
            return self._msg('Aún no hay cuadro')
        try:
            balance = [round(g, 4) for g in ganancias_blanco(crudo, rect)]
        except ValueError as exc:
            return self._msg(f'Sin balance: {exc}')
        with self.cond:
            self.balance = balance
        return self._msg(f'balance_bgr: {_fmt_balance(balance)}')

    def estado(self):
        with self.cond:
            return {'fps': round(self.fps, 1), 'exposicion': self.nativos['exposicion'],
                    'ganancia': self.nativos['ganancia'], 'estadisticas': self.stats,
                    'balance_bgr': self.balance, 'mensaje': self.mensaje, 'activo': not self.parar.is_set()}


PAGINA = """<!doctype html><html lang="es"><meta charset="utf-8"><title>Encuadre</title>
<style>body{font:14px sans-serif;background:#222;color:#eee;margin:8px}#v{position:relative;display:inline-block}
#img{display:block;max-width:100%;cursor:crosshair;user-select:none}
#sel{position:absolute;border:2px dashed #3f6;pointer-events:none;display:none}
button{margin:2px;padding:6px 10px}pre{background:#111;padding:8px;min-height:9em}</style>
<h3>Encuadre de la cámara cenital</h3>
<div id="v"><img id="img" src="/flujo" draggable="false"><div id="sel"></div></div><div>
<button onclick="a('/guardar')">Guardar (s)</button>
<button onclick="a('/exposicion?d=10')">Exposición + (+)</button><button onclick="a('/exposicion?d=-10')">Exposición - (-)</button>
<button onclick="a('/ganancia?d=2')">Ganancia + (])</button><button onclick="a('/ganancia?d=-2')">Ganancia - ([)</button>
<button onclick="a('/salir')">Salir (q)</button></div>
<p>Parche blanco: arrastra un rectángulo sobre la imagen.</p><pre id="t"></pre>
<script>
const im=document.getElementById('img'),sel=document.getElementById('sel');
function a(u){fetch(u,{method:'POST'}).then(r=>r.text()).then(m=>{document.getElementById('t').dataset.m=m;});}
const K={q:'/salir',Escape:'/salir',s:'/guardar','+':'/exposicion?d=10','=':'/exposicion?d=10','-':'/exposicion?d=-10',']':'/ganancia?d=2','[':'/ganancia?d=-2'};
document.addEventListener('keydown',e=>{if(K[e.key])a(K[e.key]);});
let p0=null;
im.addEventListener('mousedown',e=>{const r=im.getBoundingClientRect();p0=[e.clientX-r.left,e.clientY-r.top];});
im.addEventListener('mousemove',e=>{if(!p0)return;const r=im.getBoundingClientRect(),x=e.clientX-r.left,y=e.clientY-r.top;
 Object.assign(sel.style,{display:'block',left:Math.min(p0[0],x)+'px',top:Math.min(p0[1],y)+'px',width:Math.abs(x-p0[0])+'px',height:Math.abs(y-p0[1])+'px'});});
window.addEventListener('mouseup',e=>{if(!p0)return;const r=im.getBoundingClientRect(),x=e.clientX-r.left,y=e.clientY-r.top,k=im.naturalWidth/r.width;
 const q=[Math.min(p0[0],x),Math.min(p0[1],y),Math.abs(x-p0[0]),Math.abs(y-p0[1])].map(v=>Math.round(v*k));
 p0=null;sel.style.display='none';a('/blanco?x='+q[0]+'&y='+q[1]+'&w='+q[2]+'&h='+q[3]);});
function f(v){return v===null||v===undefined?'-':v;}
setInterval(()=>fetch('/estado').then(r=>r.json()).then(s=>{const e=s.estadisticas||{};
 document.getElementById('t').textContent='fps '+s.fps+'  exposicion '+s.exposicion+'  ganancia '+s.ganancia+
 '\\nL* p5/p50/p95 '+[e.L_p5,e.L_p50,e.L_p95].map(v=>v===undefined?'-':v.toFixed(0)).join('/')+'  saturado '+(e.saturado===undefined?'-':(100*e.saturado).toFixed(1))+' %'+
 '\\nbalance_bgr '+(s.balance_bgr?JSON.stringify(s.balance_bgr):'no aplicado')+'\\n'+s.mensaje+(s.activo?'':'\\n[sesión terminada]');}).catch(()=>{}),500);
</script></html>"""


def crear_servidor(sesion, puerto):
    """Servidor HTTP solo en 127.0.0.1 (puerto 0 elige uno libre)."""
    class Manejador(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _responder(self, codigo, cuerpo, tipo='text/plain; charset=utf-8'):
            datos = cuerpo.encode('utf-8') if isinstance(cuerpo, str) else cuerpo
            self.send_response(codigo)
            self.send_header('Content-Type', tipo)
            self.send_header('Content-Length', str(len(datos)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(datos)

        def do_GET(self):
            ruta = urlparse(self.path).path
            if ruta == '/':
                self._responder(200, getattr(sesion, 'pagina', PAGINA), 'text/html; charset=utf-8')
            elif ruta == '/estado':
                self._responder(200, json.dumps(sesion.estado()), 'application/json')
            elif ruta == '/flujo':
                self._flujo()
            else:
                self._responder(404, 'no encontrado')

        def _flujo(self):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=cuadro')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            visto = -1
            try:
                while not sesion.parar.is_set():
                    with sesion.cond:
                        sesion.cond.wait_for(lambda: sesion.numero != visto or sesion.parar.is_set(), timeout=1)
                        jpg, visto = sesion.jpeg, sesion.numero
                    if jpg is None:
                        continue
                    self.wfile.write(b'--cuadro\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def do_POST(self):
            url = urlparse(self.path)
            q = parse_qs(url.query)
            try:
                extra = sesion.manejar(url.path, q) if hasattr(sesion, 'manejar') else None
                if extra is not None:
                    texto = extra
                elif url.path == '/guardar':
                    texto = sesion.guardar()
                elif url.path in ('/exposicion', '/ganancia'):
                    texto = sesion.cambiar(url.path[1:], int(q['d'][0]))
                elif url.path == '/blanco':
                    texto = sesion.blanco([int(q[k][0]) for k in 'xywh'])
                elif url.path == '/salir':
                    sesion.parar.set()
                    texto = 'Saliendo'
                else:
                    return self._responder(404, 'no encontrado')
            except (KeyError, ValueError, IndexError):
                return self._responder(400, 'parámetros inválidos')
            self._responder(200, texto)

    class Servidor(ThreadingHTTPServer):
        daemon_threads = True
    return Servidor(('127.0.0.1', puerto), Manejador)


def servir(sesion, puerto):
    """Ejecuta captura y servidor hasta /salir o Ctrl+C; siempre libera la cámara."""
    servidor = crear_servidor(sesion, puerto)
    hilos = [threading.Thread(target=sesion.bucle, daemon=True),
             threading.Thread(target=servidor.serve_forever, daemon=True)]
    try:
        for h in hilos:
            h.start()
        print(f'Encuadre en http://127.0.0.1:{servidor.server_address[1]}  (Ctrl+C o botón Salir para terminar)')
        while not sesion.parar.wait(0.2):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        sesion.parar.set()
        servidor.shutdown()
        hilos[0].join(timeout=3)
        servidor.server_close()
        sesion.camara.cerrar()
    if sesion.error is not None:
        raise RuntimeError(f'falló la captura: {sesion.error}')


def encuadre(args):
    from .camara import CamaraV4L2
    from .perfil import cargar
    perfil, _ = cargar(args.perfil)
    captura = dict(perfil['captura'])
    if captura['origen'] != 'v4l2' or not isinstance(captura.get('controles_v4l2'), dict):
        raise ValueError('el perfil debe usar origen v4l2 con controles_v4l2')
    nativos = dict(captura['controles_v4l2'])
    for nombre, valor in (('exposicion', args.exposicion), ('ganancia', args.ganancia)):
        if valor is not None:
            bajo, alto = LIMITES[nombre]
            if not bajo <= valor <= alto:
                raise ValueError(f'--{nombre} debe estar entre {bajo} y {alto}')
            nativos[nombre] = valor
    captura['controles_v4l2'] = nativos
    carpeta = args.guardar if args.guardar is not None else carpeta_por_defecto()
    sesion = Sesion(CamaraV4L2(captura), nativos, carpeta,
                    perfil['segmentacion'].get('roi_xyxy_relativa'), perfil['fotometria'].get('balance_bgr'))
    servir(sesion, args.puerto)
    print('Valores finales para el perfil:')
    print(f"  captura.controles_v4l2.exposicion: {nativos['exposicion']}")
    print(f"  captura.controles_v4l2.ganancia: {nativos['ganancia']}")
    if sesion.balance:
        print(f'  fotometria.balance_bgr: {_fmt_balance(sesion.balance)}')
    return 0
