"""Vista web en vivo de los ArUco (para pegarlos y acomodar la cámara): marca en verde los que reconoce.

    brazo vision aruco-vivo --perfil P [--puerto 8092]

Sin robot ni ROS. Muestra cuántos marcadores registrados se ven (hacen falta 3 para recalibrar) y, si existe
referencia_camara.png, cuántos píxeles se movió la cámara.
"""
import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import yaml

from .aruco_cw import IDS_VALIDOS, NOMBRE_MARCADORES, detectar

HTML = b"""<!doctype html><meta charset=utf-8><title>ArUco en vivo</title>
<body style="background:#222;color:#eee;font-family:sans-serif"><h3>ArUco en vivo</h3>
<img id=im src="/cuadro.jpg" style="width:640px;height:480px"><pre id=t></pre>
<script>setInterval(()=>{document.getElementById('im').src='/cuadro.jpg?'+Date.now()},200);setInterval(()=>fetch('/estado').then(r=>r.json()).then(s=>{document.getElementById('t').textContent=s.texto}),500)</script>"""


def anotar(bgr, esquinas, registrados):
    out = bgr.copy()
    for i, c in esquinas.items():
        pts = c.reshape(-1, 2).astype(int)
        col = (0, 255, 0) if (not registrados or i in registrados) else (0, 200, 255)
        cv2.polylines(out, [pts], True, col, 2)
        cv2.putText(out, f'ID {i}', tuple(pts[0] + [0, -6]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--puerto', type=int, default=8092)
    a = ap.parse_args(argv)
    from .camara import CamaraV4L2
    perfil = yaml.safe_load(a.perfil.read_text(encoding='utf-8'))
    base = a.perfil.resolve().parent
    reg = base / NOMBRE_MARCADORES
    registrados = set()
    if reg.exists():
        registrados = {int(k) for k in (yaml.safe_load(reg.read_text(encoding='utf-8')).get('marcadores') or {})}
    ref = cv2.imread(str(base / 'referencia_camara.png'), cv2.IMREAD_GRAYSCALE)
    cam = CamaraV4L2(perfil['captura'])
    est = {'jpg': None, 'texto': 'abriendo cámara...'}
    lock = threading.Lock()

    def bucle():
        n = 0
        while True:
            bgr = cam.siguiente()
            if bgr is None:
                time.sleep(0.05)
                continue
            n += 1
            esq = detectar(bgr)
            txt = f'ArUco vistos: {sorted(esq)}   (válidos {sorted(IDS_VALIDOS)}; hacen falta >= 3 bien repartidos)'
            if registrados:
                txt += f'\nregistrados: {sorted(registrados)}; vistos de esos: {sorted(set(esq) & registrados)}'
            if ref is not None and n % 5 == 0:
                g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
                (dx, dy), r = cv2.phaseCorrelate(ref.astype(np.float32)[:, :300], g[:, :300])
                est['mov'] = f'\ncámara vs referencia: {np.hypot(dx, dy):.1f} px (respuesta {r:.2f})'
            txt += est.get('mov', '')
            ok, jpg = cv2.imencode('.jpg', anotar(bgr, esq, registrados), [cv2.IMWRITE_JPEG_QUALITY, 80])
            with lock:
                est['jpg'], est['texto'] = jpg.tobytes(), txt

    class H(BaseHTTPRequestHandler):
        def log_message(self, *x):
            pass

        def do_GET(self):
            if self.path == '/':
                self.send_response(200); self.send_header('Content-Type', 'text/html'); self.end_headers(); self.wfile.write(HTML)
            elif self.path == '/estado':
                import json
                with lock:
                    b = json.dumps({'texto': est['texto']}).encode()
                self.send_response(200); self.send_header('Content-Type', 'application/json'); self.end_headers(); self.wfile.write(b)
            elif self.path.startswith('/cuadro.jpg'):
                with lock:
                    j = est['jpg'] or b''
                self.send_response(200); self.send_header('Content-Type', 'image/jpeg'); self.send_header('Cache-Control', 'no-store'); self.end_headers(); self.wfile.write(j)
            elif self.path == '/video':
                self.send_response(200); self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=c'); self.end_headers()
                try:
                    while True:
                        with lock:
                            j = est['jpg']
                        if j:
                            self.wfile.write(b'--c\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(j)).encode() + b'\r\n\r\n' + j + b'\r\n')
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_response(404); self.end_headers()

    threading.Thread(target=bucle, daemon=True).start()
    print(f'Vista ArUco en http://127.0.0.1:{a.puerto}')
    ThreadingHTTPServer(('127.0.0.1', a.puerto), H).serve_forever()


if __name__ == '__main__':
    raise SystemExit(main())
