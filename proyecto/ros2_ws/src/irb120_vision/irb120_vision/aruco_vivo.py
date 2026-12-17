"""Ventana de calibración con ArUco (para pegarlos y apuntar la cámara): marca los que reconoce y dónde deberían verse.

    brazo vision aruco-vivo --perfil P [--puerto 8092] [--imagen f.png ...]

Sin robot ni ROS. Dibuja en verde los marcadores detectados, en amarillo discontinuo dónde deberían verse los REGISTRADOS con la
calibración actual (camara_robot.yaml), el desvío de cada uno en píxeles y una indicación para acomodar la cámara. El botón
«Recalibrar y guardar» recalibra y escribe cinta_base.yaml, camara_robot.yaml y referencia_camara.png (con .bak con fecha).
Con --imagen (repetible, en bucle) no abre la cámara: sirve para simular y NO guarda la calibración.
"""
import argparse
from collections import deque
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import yaml

from . import aruco_cw as A
from .aruco_cw import IDS_VALIDOS, NOMBRE_MARCADORES, detectar
from .autocalib_aruco import RESERVA_MAX_MM, calibrar
from .calib_robot import NOMBRE_CAMARA, CamaraRobot, base_a_pixel

TOL_PX = 4.            # desvío medio aceptable
TOL_ANGULO_DEG = 1.
TOL_ESCALA = .02
CUADROS_RECALIBRAR = 5

HTML = b"""<!doctype html><meta charset=utf-8><title>ArUco en vivo</title>
<body style="background:#222;color:#eee;font-family:sans-serif"><h3>ArUco en vivo</h3>
<img id=im src="/cuadro.jpg" style="width:640px;height:480px"><br>
<button onclick="r()" style="padding:6px 10px">Recalibrar y guardar</button><pre id=t></pre><pre id=m></pre>
<script>function r(){fetch('/recalibrar',{method:'POST'}).then(x=>x.text()).then(x=>{document.getElementById('m').textContent=x})}
setInterval(()=>{document.getElementById('im').src='/cuadro.jpg?'+Date.now()},200);setInterval(()=>fetch('/estado').then(r=>r.json()).then(s=>{document.getElementById('t').textContent=s.texto}),500)</script>"""


# --- Funciones puras: esperado vs detectado ------------------------------------------

def esperadas(cam, marcadores):
    """{id: (4, 2) píxeles} donde la calibración `cam` proyecta las esquinas registradas."""
    return {i: base_a_pixel(cam, E) for i, E in marcadores.items()}


def desviaciones(detectados, esperados):
    """{id: {'dx', 'dy', 'px'}}: desvío medio de las esquinas detectadas respecto a las esperadas (+dx = a la derecha, +dy = abajo)."""
    out = {}
    for i, c in detectados.items():
        if i in esperados:
            d = (np.asarray(c, float) - np.asarray(esperados[i], float)).mean(0)
            out[i] = {'dx': float(d[0]), 'dy': float(d[1]), 'px': float(np.hypot(*d))}
    return out


def similitud(detectados, esperados):
    """(escala, giro_deg, (dx, dy)) que lleva las esquinas esperadas a las detectadas (Umeyama 2D). Giro + = horario en la imagen. None sin marcadores."""
    ids = [i for i in detectados if i in esperados]
    if not ids:
        return None
    A_ = np.vstack([np.asarray(esperados[i], float) for i in ids])
    B_ = np.vstack([np.asarray(detectados[i], float) for i in ids])
    ca, cb = A_.mean(0), B_.mean(0)
    U, S, Vt = np.linalg.svd((A_ - ca).T @ (B_ - cb))
    D = np.diag([1., np.sign(np.linalg.det(Vt.T @ U.T)) or 1.])
    R = Vt.T @ D @ U.T
    escala = float(np.trace(np.diag(S) @ D) / ((A_ - ca) ** 2).sum())
    return escala, math.degrees(math.atan2(R[1, 0], R[0, 0])), tuple(float(v) for v in cb - ca)


def consejo(detectados, esperados):
    """Indicación para acomodar la cámara hasta que los marcadores caigan donde se calibró (las direcciones son las de la cámara)."""
    dev = desviaciones(detectados, esperados)
    if not esperados:
        return 'no hay marcadores registrados: usa «brazo vision aruco registrar»'
    if not dev:
        return 'no se ve ningún marcador registrado: apunta la cámara a la mesa'
    escala, giro, (dx, dy) = similitud(detectados, esperados)
    pasos = []
    if abs(dx) > TOL_PX:                                    # el contenido se corrió a la derecha: la cámara apunta de más a la izquierda
        pasos.append(f'gira la cámara a la {"derecha" if dx > 0 else "izquierda"} ({abs(dx):.0f} px)')
    if abs(dy) > TOL_PX:
        pasos.append(f'inclina la cámara hacia {"abajo" if dy > 0 else "arriba"} ({abs(dy):.0f} px)')
    if len(dev) >= 2:
        if abs(giro) > TOL_ANGULO_DEG:
            pasos.append(f'rota la cámara en sentido {"horario" if giro > 0 else "antihorario"} ({abs(giro):.1f}°)')
        if abs(escala - 1) > TOL_ESCALA:
            pasos.append(f'{"sube" if escala > 1 else "baja"} la cámara ({abs(escala - 1) * 100:.0f} % de escala)')
    media = float(np.mean([d['px'] for d in dev.values()]))
    return f'ok: la cámara está donde se calibró (desvío medio {media:.1f} px)' if not pasos else '; '.join(pasos)


# --- Dibujo ---------------------------------------------------------------------------

def _discontinua(img, p, q, color, grosor=1, largo=8):
    p, q = np.asarray(p, float), np.asarray(q, float)
    n = max(int(np.hypot(*(q - p)) // largo), 1)
    for k in range(0, n, 2):
        a, b = p + (q - p) * k / n, p + (q - p) * min(k + 1, n) / n
        cv2.line(img, tuple(np.rint(a).astype(int)), tuple(np.rint(b).astype(int)), color, grosor, cv2.LINE_AA)


def _ascii(t):
    """cv2.putText no dibuja tildes ni eñes: se quitan solo en el texto sobre la imagen."""
    import unicodedata
    return unicodedata.normalize('NFKD', t).encode('ascii', 'ignore').decode()


def anotar(bgr, esquinas, registrados, esperados=None, consejo_texto=''):
    out = bgr.copy()
    for i, c in (esperados or {}).items():
        for k in range(4):
            _discontinua(out, c[k], c[(k + 1) % 4], (0, 255, 255), 1)
    dev = desviaciones(esquinas, esperados or {})
    for i, c in esquinas.items():
        pts = c.reshape(-1, 2).astype(int)
        col = (0, 255, 0) if (not registrados or i in registrados) else (0, 200, 255)
        cv2.polylines(out, [pts], True, col, 2)
        txt = f'ID {i}' + (f' ({dev[i]["dx"]:+.0f},{dev[i]["dy"]:+.0f})' if i in dev else '')
        cv2.putText(out, txt, tuple(pts[0] + [0, -6]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
    if consejo_texto:
        cv2.putText(out, _ascii(consejo_texto)[:70], (8, out.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(out, _ascii(consejo_texto)[:70], (8, out.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return out


# --- Estado de la ventana ----------------------------------------------------------------

class VistaAruco:
    """Procesa cuadros (detección, esperado vs detectado, consejo) y recalibra con los últimos. Sin hilos ni red: se prueba suelta."""

    def __init__(self, base, marcadores, cam, z_cinta_mm, ref=None, registrados=None):
        self.base, self.marcadores, self.cam, self.z_cinta_mm, self.ref = Path(base), marcadores, cam, z_cinta_mm, ref
        self.registrados = set(marcadores) if registrados is None else set(registrados)
        self.cuadros, self.n, self.mov, self.texto, self.consejo = deque(maxlen=CUADROS_RECALIBRAR), 0, '', '', ''
        self.lock = threading.Lock()
        self.lente = None            # (K, dist) del ajuste con varias vistas, si los marcadores la traen

    def procesar(self, bgr):
        """Anota el cuadro y actualiza texto y consejo. Devuelve la imagen anotada."""
        self.n += 1
        esq = detectar(bgr)
        esp = esperadas(self.cam, self.marcadores) if self.cam is not None and self.marcadores else {}
        txt = f'ArUco vistos: {sorted(esq)}   (válidos {sorted(IDS_VALIDOS)}; hacen falta >= 3 bien repartidos)'
        if self.registrados:
            txt += f'\nregistrados: {sorted(self.registrados)}; vistos de esos: {sorted(set(esq) & self.registrados)}'
        cons = consejo(esq, esp) if esp else ''
        if esp:
            dev = desviaciones(esq, esp)
            txt += '\n' + '  '.join(f'id {i}: ({d["dx"]:+.1f}, {d["dy"]:+.1f}) px' for i, d in sorted(dev.items())) + f'\n>>> {cons}'
        if self.ref is not None and self.n % 5 == 0:
            g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
            (dx, dy), r = cv2.phaseCorrelate(self.ref.astype(np.float32)[:, :300], g[:, :300])
            self.mov = f'\ncámara vs referencia: {np.hypot(dx, dy):.1f} px (respuesta {r:.2f})'
        with self.lock:
            self.cuadros.append(bgr.copy())
            self.texto, self.consejo = txt + self.mov, cons
        return anotar(bgr, esq, self.registrados, esp, cons)

    def recalibrar_y_guardar(self):
        """Recalibra con la mediana de los últimos cuadros (K fija) y escribe los archivos con .bak. Devuelve el texto del resultado."""
        with self.lock:
            cuadros = list(self.cuadros)
        if not cuadros:
            return 'Aún no hay cuadros'
        if self.cam is None:
            return f'NO se recalibró: no existe {NOMBRE_CAMARA} (hace falta la K de la calibración con el robot)'
        crudo = np.median(np.stack(cuadros), 0).astype(np.uint8)
        try:
            K, dist = self.lente or (self.cam.K, self.cam.dist)
            cam, cal, inf = calibrar(crudo, self.marcadores, K, dist, self.z_cinta_mm, A.RMS_MAX_PX, RESERVA_MAX_MM, A.leer_zona(self.base))
            if getattr(self, 'escribir', True):
                A.escribir_calibracion(self.base, cam, cal, self.z_cinta_mm, crudo)
        except (ValueError, OSError) as exc:
            return f'NO se recalibró: {exc}'
        loo = max(inf['tabla'], key=lambda t: t['error_centro_mm'])
        c, c0 = cam.centro_mm, self.cam.centro_mm
        self.cam = cam
        self.ref = cv2.cvtColor(crudo, cv2.COLOR_BGR2GRAY)
        donde = (f'Recalibrada y guardada en {self.base} (con .bak con fecha)' if getattr(self, 'escribir', True)
                 else 'Recalibrada SOLO en esta ventana (simulación con --imagen: no se guarda nada)')
        return (donde + '\n'
                f'rms {inf["rms_px"]:.2f} px; dejando un marcador fuera: máx {loo["error_centro_mm"]:.1f} mm (id {loo["id"]}); '
                f'reserva de la cinta {cal.errores["reserva_mm_max"]:.1f} mm\n'
                f'centro de la cámara ({c[0]:.0f}, {c[1]:.0f}, {c[2]:.0f}) mm, antes ({c0[0]:.0f}, {c0[1]:.0f}, {c0[2]:.0f}) mm; '
                f'marcadores usados {inf["ids"]}')


def crear_vista(base):
    """VistaAruco con lo que haya en la carpeta del perfil (marcadores, camara_robot.yaml y referencia_camara.png)."""
    base = Path(base)
    reg, ruta_cam = base / NOMBRE_MARCADORES, base / NOMBRE_CAMARA
    marcadores = A.cargar_marcadores(reg) if reg.is_file() else {}
    cam, z = None, 295.
    if ruta_cam.is_file():
        datos = yaml.safe_load(ruta_cam.read_text(encoding='utf-8')) or {}
        cam, z = CamaraRobot.desde_dict(datos), float(datos.get('z_cinta_mm', z))
    ref = cv2.imread(str(base / 'referencia_camara.png'), cv2.IMREAD_GRAYSCALE)
    vista = VistaAruco(base, marcadores, cam, z, ref)
    if cam is not None and marcadores:
        vista.lente = A.cargar_lente(reg, cam.K, cam.dist)
    return vista


class FuenteImagenes:
    """Imágenes PNG en bucle (misma interfaz que la cámara)."""

    def __init__(self, rutas):
        self.imgs = [cv2.imread(str(r), cv2.IMREAD_COLOR) for r in rutas]
        if not self.imgs or any(i is None for i in self.imgs):
            raise ValueError('no se pudo leer alguna --imagen')
        self.k = 0

    def siguiente(self):
        self.k += 1
        time.sleep(0.1)
        return self.imgs[(self.k - 1) % len(self.imgs)].copy()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--puerto', type=int, default=8092)
    ap.add_argument('--imagen', type=Path, action='append', help='PNG en bucle en lugar de la cámara (repetible); simulación: no guarda nada')
    a = ap.parse_args(argv)
    perfil = yaml.safe_load(a.perfil.read_text(encoding='utf-8'))
    vista = crear_vista(a.perfil.resolve().parent)
    if a.imagen:
        cam = FuenteImagenes(a.imagen)
        vista.escribir = False      # fotos (simulación): la calibración real de la sesión no se toca
    else:
        from .camara import CamaraV4L2
        cam = CamaraV4L2(perfil['captura'])
    est = {'jpg': None, 'texto': 'abriendo cámara...'}
    lock, parar = threading.Lock(), threading.Event()

    def bucle():
        while not parar.is_set():
            bgr = cam.siguiente()
            if bgr is None:
                time.sleep(0.05)
                continue
            ok, jpg = cv2.imencode('.jpg', vista.procesar(bgr), [cv2.IMWRITE_JPEG_QUALITY, 80])
            with lock:
                est['jpg'], est['texto'] = jpg.tobytes(), vista.texto

    class H(BaseHTTPRequestHandler):
        def log_message(self, *x):
            pass

        def _responder(self, cuerpo, tipo='text/plain; charset=utf-8', codigo=200):
            self.send_response(codigo); self.send_header('Content-Type', tipo); self.send_header('Cache-Control', 'no-store'); self.end_headers()
            self.wfile.write(cuerpo)

        def do_POST(self):
            if self.path == '/recalibrar':
                self._responder(vista.recalibrar_y_guardar().encode())
            elif self.path == '/salir':
                self._responder(b'saliendo')
                parar.set()
                threading.Thread(target=self.server.shutdown, daemon=True).start()
            else:
                self._responder(b'', codigo=404)

        def do_GET(self):
            if self.path == '/':
                self._responder(HTML, 'text/html')
            elif self.path == '/estado':
                with lock:
                    b = json.dumps({'texto': est['texto']}).encode()
                self._responder(b, 'application/json')
            elif self.path.startswith('/cuadro.jpg'):
                with lock:
                    j = est['jpg'] or b''
                self._responder(j, 'image/jpeg')
            elif self.path == '/video':
                self.send_response(200); self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=c'); self.end_headers()
                try:
                    while not parar.is_set():
                        with lock:
                            j = est['jpg']
                        if j:
                            self.wfile.write(b'--c\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(j)).encode() + b'\r\n\r\n' + j + b'\r\n')
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self._responder(b'', codigo=404)

    threading.Thread(target=bucle, daemon=True).start()
    print(f'Vista ArUco en http://127.0.0.1:{a.puerto}')
    try:
        ThreadingHTTPServer(('127.0.0.1', a.puerto), H).serve_forever()
    finally:
        parar.set()
        if hasattr(cam, 'cerrar'):
            cam.cerrar()


if __name__ == '__main__':
    raise SystemExit(main())
