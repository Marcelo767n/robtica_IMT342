"""Cliente de la visión CW: GET /estado (JSON) y GET /flujo (MJPEG). Solo lee; la cámara tiene un único dueño."""
import json
import threading
import time
import urllib.request

# Recorte de la miniatura de cada escaneo: el recuadro de la CW (x 290–500, y 200–395) con un poco de margen.
RECORTE_MINIATURA = (270, 180, 520, 415)


def miniatura_jpeg(jpg, recorte=RECORTE_MINIATURA, ancho=200):
    """Recorta y escala un JPEG a ~`ancho` px. Sin OpenCV devuelve el cuadro tal cual."""
    if not jpg:
        return None
    try:
        import cv2
        import numpy as np
    except ImportError:
        return jpg
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return None
    h, w = img.shape[:2]
    x0, y0, x1, y1 = recorte
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
    if x1 - x0 >= 8 and y1 - y0 >= 8:
        img = img[y0:y1, x0:x1]
    alto = max(1, round(img.shape[0] * ancho / img.shape[1]))
    img = cv2.resize(img, (ancho, alto), interpolation=cv2.INTER_AREA)
    ok, datos = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    return datos.tobytes() if ok else None


class FuenteVision:
    def __init__(self, url='http://127.0.0.1:8091', periodo_s=0.2):
        self.url = url.rstrip('/')
        self.periodo_s = periodo_s
        self.parar = threading.Event()
        self._cerrojo = threading.Lock()
        self._estado, self._t_estado, self._error = None, 0., 'sin conectar'
        self._jpeg, self._numero, self._t_cuadro = None, 0, 0.
        self._hilos = []

    def iniciar(self):
        for destino in (self._bucle_estado, self._bucle_flujo):
            h = threading.Thread(target=destino, daemon=True, name='tablero-' + destino.__name__)
            h.start()
            self._hilos.append(h)

    def detener(self):
        self.parar.set()

    # ---------- lectura ----------
    def estado(self):
        """(dict | None, edad_s, error). None si la visión no responde desde hace más de 3 s."""
        with self._cerrojo:
            edad = time.time() - self._t_estado if self._t_estado else None
            ok = self._estado is not None and edad is not None and edad < 3.
            return (dict(self._estado) if ok else None), edad, self._error

    def cuadro(self):
        """(número, JPEG | None, edad_s)."""
        with self._cerrojo:
            return self._numero, self._jpeg, (time.time() - self._t_cuadro if self._t_cuadro else None)

    # ---------- hilos ----------
    def _bucle_estado(self):
        while not self.parar.is_set():
            try:
                with urllib.request.urlopen(self.url + '/estado', timeout=2) as r:
                    datos = json.loads(r.read().decode('utf-8'))
                if isinstance(datos, dict):
                    with self._cerrojo:
                        self._estado, self._t_estado, self._error = datos, time.time(), ''
            except (OSError, ValueError) as e:
                with self._cerrojo:
                    self._error = f'visión sin respuesta ({type(e).__name__})'
            self.parar.wait(self.periodo_s)

    def _bucle_flujo(self):
        while not self.parar.is_set():
            try:
                with urllib.request.urlopen(self.url + '/flujo', timeout=5) as r:
                    while not self.parar.is_set():
                        jpg = self._leer_parte(r)
                        if jpg is None:
                            break
                        with self._cerrojo:
                            self._jpeg, self._numero, self._t_cuadro = jpg, self._numero + 1, time.time()
            except OSError:
                pass
            self.parar.wait(1.0)

    @staticmethod
    def _leer_parte(r):
        """Una parte multipart: cabeceras hasta línea en blanco y Content-Length bytes de JPEG."""
        largo = None
        for _ in range(20):
            linea = r.readline()
            if not linea:
                return None
            linea = linea.strip()
            if linea.lower().startswith(b'content-length:'):
                largo = int(linea.split(b':', 1)[1])
            elif not linea and largo is not None:
                break
        if not largo or largo > 8_000_000:
            return None
        datos = r.read(largo)
        return datos if len(datos) == largo else None
