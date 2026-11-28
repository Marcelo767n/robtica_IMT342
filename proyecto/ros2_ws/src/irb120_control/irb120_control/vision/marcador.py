"""Fuente «marcador»: cámara + ArUco → objetivo del TCP en base_link. La matemática es pura (numpy); OpenCV solo
detecta y captura, y es opcional: si falta, la fuente publica detectado=false con el aviso de instalación."""
import threading
import time

import numpy as np

from irb120_control.vision import calibracion
from irb120_control.vision.fuentes import Muestra

AVISO_CV2 = ('OpenCV (cv2) no está instalado: la fuente «marcador» no puede abrir la cámara. '
             'Instalar con «pip install opencv-python-headless» en el Python de ROS (~/ros_py312/bin/python) '
             'o «sudo apt install python3-opencv». Mientras tanto usar --fuente simulado o manual.')


def importar_cv2():
    """El módulo cv2 o None (nunca lanza)."""
    try:
        import cv2
        return cv2
    except ImportError:
        return None


def esquinas_marcador(lado):
    """Esquinas del marcador en su propio plano (z = 0), en el orden de ArUco: sup-izq, sup-der, inf-der, inf-izq."""
    h = lado / 2.
    return np.array([[-h, h, 0.], [h, h, 0.], [h, -h, 0.], [-h, -h, 0.]])


def proyectar(R, t, K, puntos):
    """Píxeles de puntos 3D del marco del marcador dados R, t (marcador → cámara). Sin distorsión."""
    c = np.asarray(puntos, float) @ np.asarray(R).T + np.asarray(t).reshape(3)
    uv = c @ K.T
    return uv[:, :2] / uv[:, 2:3]


def pose_plana(esquinas_px, K, lado):
    """(R, t) del marcador en el marco de la cámara a partir de sus 4 esquinas (homografía plana, solo numpy).
    No corrige la distorsión; con OpenCV se usa solvePnP (ver `pose_marcador`)."""
    px = np.asarray(esquinas_px, float).reshape(4, 2)
    ideal = (np.c_[px, np.ones(4)] @ np.linalg.inv(K).T)[:, :2]
    plano = esquinas_marcador(lado)[:, :2]
    filas = []
    for (X, Y), (u, v) in zip(plano, ideal):
        filas.append([X, Y, 1, 0, 0, 0, -u * X, -u * Y, -u])
        filas.append([0, 0, 0, X, Y, 1, -v * X, -v * Y, -v])
    h = np.linalg.svd(np.array(filas))[2][-1].reshape(3, 3)
    h = h / np.linalg.norm(h[:, 0])
    if h[2, 2] < 0:                       # el marcador debe quedar delante de la cámara
        h = -h
    r1, r2, t = h[:, 0], h[:, 1], h[:, 2]
    u, _, vt = np.linalg.svd(np.c_[r1, r2, np.cross(r1, r2)])
    return u @ vt, t


def pose_marcador(cv2, esquinas_px, K, dist, lado):
    """(R, t) con solvePnP (IPPE_SQUARE si existe) cuando hay OpenCV, o con la homografía numpy si no."""
    if cv2 is None:
        return pose_plana(esquinas_px, K, lado)
    flag = getattr(cv2, 'SOLVEPNP_IPPE_SQUARE', getattr(cv2, 'SOLVEPNP_ITERATIVE', 0))
    ok, rvec, tvec = cv2.solvePnP(esquinas_marcador(lado), np.asarray(esquinas_px, np.float64).reshape(4, 2), K,
                                  np.asarray(dist, np.float64) if len(dist) else None, flags=flag)
    if not ok:
        raise ValueError('solvePnP no encontró la pose del marcador.')
    return cv2.Rodrigues(rvec)[0], tvec.ravel()


def objetivo_desde_pose(T_base_cam, t_cam, desfase_z, caja):
    """Posición del marcador en base_link + desfase hacia arriba (z de la base), recortada a la caja segura."""
    p = (np.asarray(T_base_cam) @ np.append(np.asarray(t_cam, float).reshape(3), 1.))[:3]
    return caja.recortar((p[0], p[1], p[2] + desfase_z)), tuple(float(v) for v in p)


def detectar_aruco(cv2, gris, nombre_dic, id_buscado=-1):
    """(ids, esquinas) del primer marcador que cumple el id (o cualquiera si -1); API nueva y antigua de OpenCV."""
    aruco = cv2.aruco
    codigo = getattr(aruco, nombre_dic, None)
    if codigo is None:
        raise ValueError(f'Diccionario ArUco desconocido: {nombre_dic}.')
    if hasattr(aruco, 'ArucoDetector'):                       # OpenCV ≥ 4.7
        diccionario = aruco.getPredefinedDictionary(codigo)
        esquinas, ids, _ = aruco.ArucoDetector(diccionario, aruco.DetectorParameters()).detectMarkers(gris)
    else:                                                     # API antigua
        diccionario = aruco.Dictionary_get(codigo)
        esquinas, ids, _ = aruco.detectMarkers(gris, diccionario, parameters=aruco.DetectorParameters_create())
    if ids is None or len(ids) == 0:
        return None
    for i, ident in enumerate(ids.ravel()):
        if id_buscado < 0 or int(ident) == id_buscado:
            return int(ident), esquinas[i].reshape(4, 2)
    return None


class FuenteMarcador:
    """Hilo de captura + detección; `leer()` no bloquea y devuelve la última medición si es reciente."""
    nombre = 'marcador'

    def __init__(self, cfg, caja, reloj=time.monotonic, cv2=None, usar_cv2=True):
        self.cfg, self.caja, self.reloj = cfg['marcador'], caja, reloj
        self.cv2 = importar_cv2() if usar_cv2 and cv2 is None else cv2
        self.calib, self.error = None, ''
        self._ultima, self._filtrado = None, None
        self._cerrojo = threading.Lock()
        self._parar = threading.Event()
        self._hilo = None
        if self.cv2 is None:
            self.error = AVISO_CV2
            return
        try:
            self.calib = calibracion.cargar(self.cfg['calibracion'])
        except (OSError, ValueError) as exc:
            self.error = str(exc)
            return
        if not self.calib.calibrado:
            self.error = 'Calibración de la cámara PENDIENTE (calibrado: false): no se puede dar un objetivo en base_link.'
            return
        self._hilo = threading.Thread(target=self._bucle, daemon=True, name='vision-marcador')
        self._hilo.start()

    def _bucle(self):
        cv2, c = self.cv2, self.cfg
        cam = cv2.VideoCapture(int(c['indice_camara']), getattr(cv2, 'CAP_V4L2', 0))
        if not cam.isOpened():
            self.error = f'No se pudo abrir la cámara V4L2 índice {c["indice_camara"]} (¿conectada? ¿permisos de /dev/video*?).'
            return
        cam.set(cv2.CAP_PROP_FRAME_WIDTH, c['resolucion'][0])
        cam.set(cv2.CAP_PROP_FRAME_HEIGHT, c['resolucion'][1])
        alfa = float(c['suavizado'])
        try:
            while not self._parar.is_set():
                ok, cuadro = cam.read()
                if not ok:
                    self.error = 'La cámara no entrega imagen.'
                    time.sleep(.05)
                    continue
                gris = cv2.cvtColor(cuadro, cv2.COLOR_BGR2GRAY)
                try:
                    hallado = detectar_aruco(cv2, gris, c['diccionario'], int(c['id_marcador']))
                except ValueError as exc:
                    self.error = str(exc)
                    return
                if hallado is None:
                    with self._cerrojo:
                        self._ultima = (self.reloj(), None, cuadro)
                    continue
                ident, esq = hallado
                R, t = pose_marcador(cv2, esq, self.calib.K, self.calib.dist, float(c['lado_m']))
                objetivo, _ = objetivo_desde_pose(self.calib.T_base_cam, t, float(c['desfase_z_m']), self.caja)
                objetivo = np.array(objetivo)
                self._filtrado = objetivo if self._filtrado is None else alfa * objetivo + (1 - alfa) * self._filtrado
                cv2.aruco.drawDetectedMarkers(cuadro, [esq.reshape(1, 4, 2).astype(np.float32)],
                                              np.array([[ident]], dtype=np.int32))
                x, y, z = self._filtrado
                cv2.putText(cuadro, f'id {ident} -> base [{x:.3f} {y:.3f} {z:.3f}] m', (8, 20),
                            cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 0), 1)
                with self._cerrojo:
                    self._ultima = (self.reloj(), tuple(float(v) for v in self._filtrado), cuadro)
        finally:
            cam.release()

    def leer(self):
        with self._cerrojo:
            ultima = self._ultima
        if self.error and ultima is None:
            return Muestra(None, False, self.error)
        if ultima is None:
            return Muestra(None, False, 'esperando la primera imagen de la cámara')
        t, xyz, imagen = ultima
        if self.reloj() - t > float(self.cfg['caducidad_s']):
            return Muestra(None, False, self.error or 'sin imágenes recientes', imagen)
        if xyz is None:
            self._filtrado = None
            return Muestra(None, False, 'marcador no visible', imagen)
        return Muestra(xyz, True, 'marcador detectado', imagen)

    def cerrar(self):
        self._parar.set()
        if self._hilo is not None:
            self._hilo.join(timeout=1.)
