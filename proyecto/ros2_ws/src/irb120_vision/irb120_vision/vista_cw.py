"""Vista web en vivo del detector CW: video anotado, panel de medidas, recuadro y área de referencia."""
from collections import deque
import os
from pathlib import Path
import secrets
import shutil
import signal
import time
from types import MappingProxyType

import cv2
import numpy as np
import yaml

from .cinta_base import (NOMBRE_CALIBRACION, NOMBRE_PUNTOS, NOMBRE_REFERENCIA, CalibracionCinta, DetectorMovimiento, agregar_punto,
                         leer_puntos, mascara_exclusion)
from . import aruco_cw, luz_aruco, zona_cw
from .detector_cw import DetectorCW, ParametrosCW, VotoCW
from .encuadre import Sesion, servir
from .pose_caja import (Caja, ConfigAgarre, cajas_desde_perfil, crear_resolver_ik, esquinas_caja, estimar_pose, motivos_bloqueo,
                        objetivo_agarre, SuavizadorPose)
from .pose_robusta import ConfigRobusta, PoseRobusta, cabe_en_pinza

NOMBRE_RECUADRO = 'recuadro_cw.yaml'
MUESTRAS_AREA = 25
PERIODO_POSE_S = 0.2
PERIODO_MOVIMIENTO_S = 1.0
NOMBRE_FONDO_CW = 'fondo_cw.png'   # foto cruda de la CW VACÍA (botón «Fondo: CW vacía»); la autocalibración no la toca
CAMBIO_CALIB_MIN_MM = 1.0          # una recalibración ArUco que mueve la CW menos que esto no se aplica (solo ruido)
DESPLAZAMIENTO_FONDO_MAX_PX = 15.0  # sin calibración con la que comparar: hasta aquí el fondo de la CW se traslada con la cámara
VACIA_S, MIRAR_VACIA_S, FOTOS_FONDO = 1., .1, 5   # CW vacía y cámara quieta este tiempo: se renueva solo un fondo aproximado
COLORES = {'negro': ((20, 20, 20), (255, 255, 255)), 'blanco': ((255, 255, 255), (20, 20, 20)),
           'no_seguro': ((0, 140, 255), (0, 0, 0)), 'parcial': ((0, 220, 255), (0, 0, 0)),
           'nada': ((170, 170, 170), (0, 0, 0))}


# --- Archivo del recuadro ---------------------------------------------------

def leer_recuadro(base):
    ruta = Path(base) / NOMBRE_RECUADRO
    if not ruta.is_file():
        return {}
    datos = yaml.safe_load(ruta.read_text(encoding='utf-8')) or {}
    if not isinstance(datos, dict):
        raise ValueError(f'{ruta} debe ser un mapa YAML')
    return datos


def guardar_recuadro(base, cambios):
    """Mezcla `cambios` en recuadro_cw.yaml (escritura atómica; el anterior queda como .bak)."""
    ruta = Path(base) / NOMBRE_RECUADRO
    datos = leer_recuadro(base)
    datos.update(cambios, fecha=time.strftime('%Y-%m-%dT%H:%M:%S'))
    if ruta.exists():
        shutil.copy2(ruta, ruta.with_name(NOMBRE_RECUADRO + '.bak'))
    tmp = ruta.with_name(NOMBRE_RECUADRO + '.tmp')
    tmp.write_text(yaml.safe_dump(datos, allow_unicode=True, default_flow_style=None), encoding='utf-8')
    os.replace(tmp, ruta)
    return ruta


def parametros_con_recuadro(perfil, base, balance=None):
    r = leer_recuadro(base)
    p = ParametrosCW.desde_perfil(perfil, r.get('poligono_px'))
    extra = {k: r[k] for k in ('area_min_px', 'area_max_px') if k in r}
    if balance is not None:
        extra['balance_bgr'] = list(balance)
    return p.con(**extra) if extra else p


# --- Fuentes de archivo ------------------------------------------------------

class FuenteArchivo:
    """Reproduce un video o una carpeta de PNG en bucle al fps del perfil (misma interfaz que la cámara)."""

    def __init__(self, ruta, fps, rafaga=False):
        self.ruta, self.paso, self.indice, self.proximo = Path(ruta), 1. / fps, 0, None
        self.efectivos, self.cap, self.archivos, self.vueltas = {}, None, None, 0   # vueltas: reinicios de la ráfaga/video
        if rafaga:
            self.archivos = sorted(self.ruta.glob('*.png'))
            if not self.archivos:
                raise ValueError(f'no hay PNG en {self.ruta}')
        elif not self.ruta.is_file():
            raise ValueError(f'no existe el video {self.ruta}')

    def siguiente(self):
        ahora = time.monotonic()
        if self.proximo is not None and self.proximo > ahora:
            time.sleep(self.proximo - ahora)
        self.proximo = max(ahora, self.proximo or ahora) + self.paso
        if self.archivos is not None:
            if self.indice and self.indice % len(self.archivos) == 0:
                self.vueltas += 1
            img = cv2.imread(str(self.archivos[self.indice % len(self.archivos)]), cv2.IMREAD_COLOR)
            self.indice += 1
        else:
            if self.cap is None:
                self.cap = cv2.VideoCapture(str(self.ruta))
            ok, img = self.cap.read()
            if not ok:
                self.vueltas += 1
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, img = self.cap.read()
            img = img if ok else None
        if img is None:
            raise RuntimeError(f'no se pudo leer un cuadro de {self.ruta}')
        return img

    def cerrar(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


# --- Anotación y sesión -------------------------------------------------------

def _anillo_planta(pose, poligono_mm=None):
    """Planta (N,2) mm en base_link: el polígono medido o, si no, el rectángulo largo×ancho de la pose."""
    if poligono_mm is not None and len(poligono_mm) >= 3:
        return np.asarray(poligono_mm, float)
    l, a, _ = pose.dims_mm
    t = np.radians(pose.yaw_deg)
    R = np.array([[np.cos(t), np.sin(t)], [-np.sin(t), np.cos(t)]])
    off = np.array([[-l / 2, -a / 2], [l / 2, -a / 2], [l / 2, a / 2], [-l / 2, a / 2]])
    return np.asarray(pose.centro_base_mm[:2]) + off @ R


def cara_frontal(calib, pose, poligono_mm=None):
    """Cara de la caja que mira a la cámara: (nombre, esquinas 3D en base (N, 3), píxeles (N, 2)).

    Candidatas: la tapa y las caras laterales (las 4 de un prisma rectangular; una por arista si `poligono_mm` trae otra
    planta). Gana la de mayor coseno entre su normal exterior y la dirección a la cámara (calib.camara_mm). Pura."""
    anillo = _anillo_planta(pose, poligono_mm)
    n = len(anillo)
    z1 = float(pose.z_tapa_mm)
    z0 = z1 - float(pose.dims_mm[2])
    cam = np.asarray(calib.camara_mm, float)
    cen = anillo.mean(0)
    cand = [('tapa', np.c_[anillo, np.full(n, z1)], np.array([0., 0., 1.]))]
    for i in range(n):
        p0, p1 = anillo[i], anillo[(i + 1) % n]
        e = p1 - p0
        nor = np.array([e[1], -e[0]])
        if np.hypot(*nor) < 1e-9:
            continue
        nor = nor / np.hypot(*nor)
        if nor @ ((p0 + p1) / 2 - cen) < 0:
            nor = -nor
        cand.append((f'lateral {i + 1}', np.array([[*p0, z0], [*p1, z0], [*p1, z1], [*p0, z1]]), np.array([*nor, 0.])))
    mejor = max(cand, key=lambda c: float(c[2] @ (cam - c[1].mean(0))) / max(np.linalg.norm(cam - c[1].mean(0)), 1e-9))
    return mejor[0], mejor[1], np.asarray(calib.base_a_pixel(mejor[1]), float)


COLOR_CONFIRMADA, COLOR_PENDIENTE = (80, 220, 80), (0, 190, 255)


def _texto(v, lineas, cuadro, esc=0.5):
    """Bloque de texto legible en la esquina libre más alejada de la caja (cuadro = x0, y0, x1, y1) y dentro de la imagen."""
    H, W = v.shape[:2]
    alto_l = int(22 * esc / 0.5)
    ancho_max = W - 12
    filas = []
    for t, col in lineas:
        while t:                                   # parte los textos largos para que no se salgan de la imagen
            n = len(t)
            while n > 1 and cv2.getTextSize(t[:n], cv2.FONT_HERSHEY_SIMPLEX, esc, 1)[0][0] > ancho_max * 0.55:
                n -= 1
            filas.append((t[:n].rstrip(), col))
            t = t[n:].lstrip()
    bw = max(cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, esc, 1)[0][0] for t, _ in filas) + 12
    bh = alto_l * len(filas) + 8
    esquinas = [(6, H - bh - 6), (W - bw - 6, H - bh - 6), (6, 56), (W - bw - 6, 56)]
    x0, y0, x1, y1 = cuadro

    def solape(e):
        ex, ey = e
        return max(0, min(ex + bw, x1) - max(ex, x0)) * max(0, min(ey + bh, y1) - max(ey, y0))
    ex, ey = min(esquinas, key=solape)
    ex, ey = int(max(0, min(ex, W - bw))), int(max(0, min(ey, H - bh)))
    zona = v[ey:ey + bh, ex:ex + bw]
    zona[:] = (zona * 0.35).astype(np.uint8)
    for k, (t, col) in enumerate(filas):
        cv2.putText(v, t, (ex + 6, ey + alto_l * (k + 1)), cv2.FONT_HERSHEY_SIMPLEX, esc, col, 1, cv2.LINE_AA)


def dibujar_cara(v, calib, pose, confirmada, poligono_mm=None, entra=None, motivo='', progreso=''):
    """Dibuja SOLO el recuadro de la cara frontal (fino, antialias; verde si la pose está CONFIRMADA, ámbar si no), una marca
    en su centro y, en un bloque de texto que no tapa la caja, X, Y, Z del centro de la cara, el yaw, las medidas y si
    la caja ENTRA en la pinza. Devuelve (nombre, centro3d, esquinas3d)."""
    nombre, c3, px = cara_frontal(calib, pose, poligono_mm)
    col = COLOR_CONFIRMADA if confirmada else COLOR_PENDIENTE
    q = np.rint(px * 16).astype(np.int32)
    cv2.polylines(v, [q], True, col, 1, cv2.LINE_AA, 4)
    cen3 = c3.mean(0)
    cen = np.asarray(calib.base_a_pixel(cen3), float)
    cv2.drawMarker(v, (int(round(cen[0])), int(round(cen[1]))), col, cv2.MARKER_CROSS, 9, 1, cv2.LINE_AA)
    l, a, h = pose.dims_mm
    lineas = [(f'{nombre}: X {cen3[0]:.1f}  Y {cen3[1]:.1f}  Z {cen3[2]:.1f} mm', (255, 255, 255)),
              (f'yaw {pose.yaw_deg:.1f} deg   {l:.0f} x {a:.0f} x {h:.0f} mm', (255, 255, 255))]
    if progreso:
        lineas.append((progreso, col))
    if entra is not None:
        lineas.append(('ENTRA' if entra else 'NO ENTRA' + (f': {motivo}' if motivo else ''), (80, 220, 80) if entra else (60, 60, 255)))
    x0, y0 = np.floor(px.min(0)).astype(int) - 6
    x1, y1 = np.ceil(px.max(0)).astype(int) + 6
    _texto(v, lineas, (x0, y0, x1, y1))
    return nombre, cen3, c3


def anotar(bgr, pol, res, estado, calib=None, pose=None, lut=None, robusto=None):
    """Video anotado: recuadro discreto de la zona CW, rótulo de la clase y, solo si hay pose, el recuadro de la cara
    frontal con sus coordenadas. `robusto` = dict(confirmada, poligono_mm, entra, motivo, progreso) o None."""
    v = bgr.copy() if lut is None else cv2.LUT(bgr, lut)
    if pol is not None:
        cv2.polylines(v, [np.rint(np.array(pol)).astype(np.int32)], True, (150, 100, 40), 1, cv2.LINE_AA)
    if calib is not None and pose is not None:
        r = robusto or {}
        dibujar_cara(v, calib, pose, bool(r.get('confirmada')), r.get('poligono_mm'), r.get('entra'), r.get('motivo', ''),
                     r.get('progreso', ''))
    clase = estado.get('decision') or (res.clase if res else 'nada')
    texto = clase.upper() if pol is not None else 'DIBUJA EL RECUADRO'
    fg, bg = COLORES.get(clase, COLORES['nada'])
    esc = max(0.8, v.shape[1] / 640 * 1.2)
    pos = (10, int(36 * esc))
    cv2.putText(v, texto, pos, cv2.FONT_HERSHEY_SIMPLEX, esc, bg, 6, cv2.LINE_AA)
    cv2.putText(v, texto, pos, cv2.FONT_HERSHEY_SIMPLEX, esc, fg, 2, cv2.LINE_AA)
    return v


def cambio_calibracion_mm(vieja, nueva, poligono_px, z_extra_mm=50.):
    """Máximo desplazamiento (mm) en base_link que la calibración nueva da a una malla de píxeles del recuadro de CW, a la
    altura de la tapa del cubo; None si no se puede comparar."""
    if vieja is None or nueva is None or poligono_px is None:
        return None
    q = np.asarray(poligono_px, float)
    us = np.linspace(q[:, 0].min(), q[:, 0].max(), 5)
    vs = np.linspace(q[:, 1].min(), q[:, 1].max(), 5)
    uv = np.stack(np.meshgrid(us, vs), -1).reshape(-1, 2)
    try:
        a = vieja.pixel_a_base(uv, vieja.z_cinta_mm + z_extra_mm)
        b = nueva.pixel_a_base(uv, nueva.z_cinta_mm + z_extra_mm)
    except Exception:
        return None
    return float(np.max(np.linalg.norm(np.asarray(a) - np.asarray(b), axis=-1)))


def desplazamiento_xy(a_bgr, b_bgr):
    """Traslación (dx, dy) en px de `b` respecto de `a` (cámara fija; correlación de fase); None si no se puede medir."""
    if a_bgr is None or b_bgr is None or a_bgr.shape != b_bgr.shape:
        return None
    a, b = (cv2.cvtColor(x, cv2.COLOR_BGR2GRAY).astype(np.float32) for x in (a_bgr, b_bgr))
    (dx, dy), _ = cv2.phaseCorrelate(a, b)
    return float(dx), float(dy)


def desplazamiento_px(a_bgr, b_bgr):
    d = desplazamiento_xy(a_bgr, b_bgr)
    return None if d is None else float(np.hypot(*d))


def trasladar(bgr, d):
    """Imagen trasladada (dx, dy) px; los bordes se rellenan replicando."""
    M = np.float32([[1, 0, d[0]], [0, 1, d[1]]])
    return cv2.warpAffine(bgr, M, (bgr.shape[1], bgr.shape[0]), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


class SesionCW(Sesion):
    def __init__(self, fuente, params, base, calib=None, cajas=None, cfg_agarre=None, referencia=None, simulado=False, autocalib=None, fondo_bgr=None,
                 robusta=True, fondo_confiado=False, zona_mm=None):
        """`calib` (CalibracionCinta) activa la pose de la caja; `referencia` es la imagen gris de la cámara fija;
        `autocalib` (AutoCalibAruco) recalibra con los ArUco cuando la cámara se mueve. `robusta` (True, False o ConfigRobusta):
        pose refinada + planta + consenso de N medidas (pose_robusta.py); sus motivos se suman a los de `listo`."""
        super().__init__(fuente, {}, base)
        # 17/12: la zona de la CW en mm de base_link. Con ella el recuadro, el tamaño esperado de la caja y el fondo siguen a la cámara
        self.zona_mm = None if calib is None or zona_mm is None else np.asarray(zona_mm, float)
        self.cajas, self.margen_base, self.blanco = cajas or [Caja('cubo_50', 50, 50, 50)], params.margen_px, None
        if fondo_bgr is not None and autocalib is not None:
            self.blanco = luz_aruco.blanco_papel(fondo_bgr, aruco_cw.detectar(fondo_bgr))
        self.fondo_origen = None if fondo_bgr is None or calib is None else (fondo_bgr, calib, self.blanco)   # foto y cámara con que se tomó
        self.fondo_aprox, self._vacia = autocalib is not None and fondo_bgr is None, []
        self._t_vacia = self._t_mira = 0.
        params = self._a_la_camara(params, calib)
        self.params, self.base = params, Path(base)
        self.grabacion = None   # ráfaga cruda en curso: {'dir', 'restantes', 'cada'} (botón «Grabar 10 s»)
        self.fondo_bgr = fondo_bgr          # foto cruda de la CW VACÍA: fondo de la sustracción de presencia del detector
        self.fondo_confiado = bool(fondo_confiado and fondo_bgr is not None)   # 16/12: fondo_cw.png = confirmado por el operador
        self.detector, self.voto = self._detector(params), VotoCW(params)
        if self.detector.aviso_fondo:
            self._msg(f'AVISO: {self.detector.aviso_fondo}')
        self.pagina = PAGINA_CW
        self.res, self.info, self.ms, self.areas, self.dim, self.error_poligono = None, {}, 0., None, None, None
        self.calib, self.simulado = calib, simulado
        self.cfg_agarre = cfg_agarre or ConfigAgarre()
        self.referencia = referencia
        self.suavizador = SuavizadorPose(5)
        self.autocalib, self.al_recalibrar = autocalib, []   # al_recalibrar: funciones(calib) que avisan del cambio (PuenteRviz)
        self.enviador, self._vueltas = None, 0     # enviador: lo instala PuenteRviz (botón «Enviar al buzón»)
        self.token_confirmar = secrets.token_hex(8)   # solo lo lee la página (/estado): una página ajena no puede confirmar
        self.confirmador, self.celda = None, None  # PuenteRviz: botón «Confirmar retiro» y estado de la celda
        self.pose = self.agarre = self.mov = self.sello = self.sello_pose = self.error_pose = None
        self.t_pose = self.t_mov = 0.
        self.ik, self.error_ik = None, None
        if calib is not None:
            try:
                self.ik = crear_resolver_ik(self.cfg_agarre.referencia_grados)
            except Exception as exc:  # el IK es opcional: sin él se muestra y se bloquea
                self.error_ik = f'IK no disponible: {exc}'
        self.cfg_robusta = None if robusta is False else (robusta if isinstance(robusta, ConfigRobusta) else ConfigRobusta())
        self._robusto = None        # (MedidaRobusta, EstadoConsenso) del último cuadro con pose
        self.robusta = None
        self._nueva_robusta()
        self.mov_det = self._crear_movimiento()

    def _a_la_camara(self, params, calib):
        """`params` con el recuadro, las áreas y el margen que corresponden a `calib`; sin zona en mm quedan como están."""
        if self.zona_mm is None or calib is None:
            return params
        try:
            return zona_cw.parametros(params.con(margen_px=self.margen_base), calib, self.zona_mm, self.cajas[0])
        except ValueError as exc:
            self._msg(f'AVISO: {exc}')
            return params

    def _renovar_fondo(self, crudo, res):
        """17/12: el fondo llevado a una cámara nueva es aproximado (el brillo cambia de sitio). En cuanto la CW se ve vacía y la cámara está
        quieta, se toma uno bueno sin pedir nada. `cw_vacia` no usa el fondo: no puede equivocarse por culpa de él."""
        if not self.fondo_aprox or self.blanco is None or self.autocalib is None or self.params.poligono_px is None:
            return
        ahora = time.monotonic()
        if ahora - self._t_mira < MIRAR_VACIA_S:
            return
        self._t_mira = ahora
        if self.autocalib.movida or not luz_aruco.cw_vacia(crudo, self.blanco, self.params.poligono_px):
            self._vacia.clear()
            return
        if not self._vacia:
            self._t_vacia = ahora
        self._vacia = [*self._vacia, crudo.copy()][-FOTOS_FONDO:]
        if ahora - self._t_vacia < VACIA_S or len(self._vacia) < FOTOS_FONDO:
            return
        foto = np.median(np.stack(self._vacia), 0).astype(np.uint8)
        self._vacia.clear()
        self._poner_fondo(foto, 'Fondo de la CW vacía renovado solo tras moverse la cámara')

    def _poner_fondo(self, foto, texto):
        blanco = luz_aruco.blanco_papel(foto, aruco_cw.detectar(foto)) if self.autocalib is not None else None
        with self.cond:
            self.blanco = blanco if blanco is not None else self.blanco
            self.fondo_bgr, self.fondo_confiado, self.fondo_aprox = foto, True, False
            self.fondo_origen = None if self.calib is None else (foto, self.calib, self.blanco)
            self.detector, self.voto = self._detector(self.params), VotoCW(self.params)
            self._nueva_robusta()
        self._guardar_seguimiento(texto)

    def _guardar_seguimiento(self, texto):
        """Recuadro y fondo a los archivos que leen el ciclo y la comprobación del pistón (nunca en simulación)."""
        if self.autocalib is not None and self.autocalib.escribir:
            try:
                if self.zona_mm is not None:
                    guardar_recuadro(self.base, {'poligono_px': self.params.poligono_px, 'area_min_px': self.params.area_min_px,
                                                 'area_max_px': self.params.area_max_px})
                if self.fondo_bgr is not None:
                    ruta, tmp = self.base / NOMBRE_FONDO_CW, self.base / 'fondo_cw_nuevo.tmp.png'
                    if ruta.is_file():
                        shutil.copy2(ruta, ruta.with_name('fondo_cw_anterior.png.bak'))
                    cv2.imwrite(str(tmp), self.fondo_bgr)
                    os.replace(tmp, ruta)
            except OSError as exc:
                texto += f' (no se guardó: {exc})'
        self._msg(texto)

    def _nueva_robusta(self):
        """Medidor + consenso nuevos (cambia la calibración, los parámetros o el fondo; o se reinicia la fuente)."""
        self._robusto = None
        self.robusta = None if self.calib is None or self.cfg_robusta is None else PoseRobusta(
            self.calib, self.cajas, self.params, self.fondo_bgr, self.cfg_robusta)

    def _crear_movimiento(self):
        if self.calib is None or self.referencia is None or self.params.poligono_px is None:
            return None
        try:
            return DetectorMovimiento(self.referencia, mascara_exclusion(self.referencia.shape, self.params.poligono_px))
        except ValueError as exc:
            self.error_pose = f'verificación de cámara: {exc}'
            return None

    def _aplicar(self, params):
        if self.zona_mm is not None:                     # recuadro dibujado a mano: esa es la zona desde ahora
            self.zona_mm = zona_cw.zona_de_poligono(self.calib, params.poligono_px)
            if self.autocalib is not None:
                self.autocalib.zona_mm = self.zona_mm
            params = self._a_la_camara(params, self.calib)
        with self.cond:
            self.params, self.detector, self.voto = params, self._detector(params), VotoCW(params)
            self.res, self.info = None, {}
            self.mov_det, self.mov = self._crear_movimiento(), None
            self._nueva_robusta()

    def bucle(self):
        tiempos = deque(maxlen=30)
        try:
            while not self.parar.is_set():
                crudo = self.camara.siguiente()
                tiempos.append(time.monotonic())
                self._si_reinicio_fuente()
                res, info, ms, err = None, {}, 0., None
                with self.cond:
                    det, voto = self.detector, self.voto
                if det.pol is None:
                    err = 'Sin recuadro: pulsa «Dibujar recuadro» y haz 4 clics'
                else:
                    t0 = time.perf_counter()
                    try:
                        res = det.procesar(crudo)
                        ms = (time.perf_counter() - t0) * 1e3
                        info = voto.actualizar(res)
                    except ValueError as exc:
                        err = str(exc)
                sello = time.monotonic()
                pose, agarre, mov, err_pose = self._paso_pose(crudo, res, info, sello) if det is self.detector else (None,) * 4
                if self._paso_autocalib(crudo, mov):          # calibración nueva: lo calculado con la anterior ya no vale
                    pose, agarre, mov, err_pose = None, None, self.mov, self.error_pose
                    res, info = None, {}
                elif self.autocalib is not None:
                    mov = self.autocalib.corregir(mov)
                    self._renovar_fondo(crudo, res)
                ok, jpg = cv2.imencode('.jpg', anotar(crudo, self.params.poligono_px, res, info, self.calib, pose, det.lut,
                                                      self._datos_dibujo(pose)),
                                       [cv2.IMWRITE_JPEG_QUALITY, 80])
                with self.cond:
                    if det is self.detector:
                        self.res, self.info, self.ms, self.error_poligono = res, info, ms, err
                        self.pose, self.agarre, self.mov, self.error_pose = pose, agarre, mov, err_pose
                        if pose is not None and sello == self.t_pose:
                            self.sello_pose = sello
                        self._muestrear(res)
                    self.crudo, self.dim, self.sello = crudo, crudo.shape[1::-1], sello
                    self._grabar(crudo)
                    self.fps = (len(tiempos) - 1) / (tiempos[-1] - tiempos[0]) if len(tiempos) > 1 else 0.
                    if ok:
                        self.jpeg = jpg.tobytes()
                    self.numero += 1
                    self.cond.notify_all()
        except Exception as exc:
            self.error = exc
        finally:
            self.parar.set()
            with self.cond:
                self.cond.notify_all()

    def _paso_autocalib(self, crudo, mov):
        """Deja que la autocalibración con ArUco mire el cuadro; si acepta una calibración nueva la aplica y la guarda (True)."""
        if self.autocalib is None or self.calib is None:
            return False
        res = self.autocalib.paso(crudo, mov)
        if res is None:
            return False
        cambio = cambio_calibracion_mm(self.calib, res.cal, self.params.poligono_px)
        if cambio is not None and cambio < CAMBIO_CALIB_MIN_MM and (self.autocalib.movida is None or cambio < .3):
            # 13/12: el soporte vibra ~3 px y cada aviso de «movida» rehacía la calibración y borraba la pose; si la CW
            # queda donde estaba (< 1 mm), solo se renueva la referencia de movimiento
            ref = cv2.cvtColor(res.crudo, cv2.COLOR_BGR2GRAY)
            with self.cond:
                self.referencia = ref
                self.mov_det = self._crear_movimiento()
                self.mov = self.mov_det.medir(ref) if self.mov_det is not None else None
                self.t_mov = time.monotonic()
            return False
        self.aplicar_calibracion(res.cal, res.crudo)
        self._msg(self.autocalib.guardar(res))
        return True

    def aplicar_calibracion(self, cal, crudo):
        """Cambia la calibración en caliente: pose y suavizado se descartan, y el detector de movimiento se rehace con `crudo`
        (cuadro BGR crudo) como referencia nueva. Solo la llama el hilo del bucle."""
        ref = cv2.cvtColor(crudo, cv2.COLOR_BGR2GRAY)
        with self.cond:
            vieja, self.calib, self.referencia, self.error_pose = self.calib, cal, ref, None
            self.params = self._a_la_camara(self.params, cal)
            blanco = luz_aruco.blanco_papel(crudo, aruco_cw.detectar(crudo)) if self.autocalib is not None else None
            self.blanco = blanco if blanco is not None else self.blanco
            self._vacia.clear()
            d = None
            if vieja is not None and self.fondo_origen is not None:
                # 17/12: la foto de la CW vacía se lleva a la cámara nueva por el plano de la cinta, siempre desde la original (antes se
                # tiraba si la cámara se corría > 15 px, y sin ella la cinta con brillo pasaba por una caja blanca)
                foto, con, blanco0 = self.fondo_origen
                luz = None if blanco0 is None or blanco is None else np.clip(np.asarray(blanco) / np.maximum(blanco0, 1.), .5, 2.)
                self.fondo_bgr, self.fondo_aprox, self.fondo_confiado = zona_cw.llevar_fondo(foto, con, cal, luz), True, True
                self.detector, self.voto = self._detector(self.params), VotoCW(self.params)
            else:
                d = desplazamiento_xy(self.fondo_bgr, crudo)
            if self.fondo_aprox and self.fondo_bgr is not None:
                pass
            elif d is not None and 0.5 < float(np.hypot(*d)) <= DESPLAZAMIENTO_FONDO_MAX_PX:
                # movimiento pequeño del soporte: se traslada el fondo de la CW vacía en vez de perderlo (13/12)
                self.fondo_bgr = trasladar(self.fondo_bgr, d)
                self.detector, self.voto = self._detector(self.params), VotoCW(self.params)
                self._msg(f'Fondo de la CW trasladado ({d[0]:+.1f}, {d[1]:+.1f}) px con la cámara')
            elif d is None or float(np.hypot(*d)) > DESPLAZAMIENTO_FONDO_MAX_PX:
                # 13/12: antes el fondo se reemplazaba por este cuadro aunque hubiera un cubo o una mano en CW
                self.fondo_bgr, self.fondo_confiado, self.fondo_aprox = None, False, True
                self.detector, self.voto = self._detector(self.params), VotoCW(self.params)
                self._msg('AVISO: la cámara se movió; el fondo de la CW ya no vale (solo se detecta negro/blanco). '
                          'Deja la CW VACÍA y pulsa «Fondo: CW vacía».')
            self.pose = self.agarre = self.sello_pose = None
            self._nueva_robusta()
            self.mov_det = self._crear_movimiento()
            self.mov = self.mov_det.medir(ref) if self.mov_det is not None else None
            self.t_mov = time.monotonic()
        if self.fondo_aprox and self.fondo_bgr is not None:
            self._guardar_seguimiento('La cámara se movió: recuadro, tamaño de caja y fondo llevados a la posición nueva')
        self.suavizador.reiniciar()
        self.t_pose = 0.
        for aviso in self.al_recalibrar:
            try:
                aviso(cal)
            except Exception as exc:   # un fallo del puente no debe parar la sesión
                self._msg(f'Aviso de recalibración falló: {exc}')

    def datos_aruco(self):
        """(marcadores registrados, estado de la autocalibración) para la escena de RViz; None sin autocalibración."""
        return None if self.autocalib is None else (self.autocalib.marcadores, dict(self.autocalib.estado))

    def _si_reinicio_fuente(self):
        """Al volver al principio de una ráfaga/video en bucle, olvida voto, pose y suavizado (el objeto «salta»)."""
        v = getattr(self.camara, 'vueltas', 0)
        if v != self._vueltas:
            self._vueltas = v
            with self.cond:
                self.voto = VotoCW(self.params)
                self.res, self.info, self.pose, self.agarre, self.sello_pose = None, {}, None, None, None
            self.suavizador.reiniciar()
            if getattr(self, 'robusta', None) is not None:
                self.robusta.reiniciar()
            self._robusto = None

    def _paso_pose(self, crudo, res, info, ahora):
        """Pose y agarre (<= 5 Hz, solo con negro/blanco) y verificación de cámara (1 Hz). Devuelve (pose, agarre, mov, error)."""
        with self.cond:
            pose, agarre, mov, err = self.pose, self.agarre, self.mov, self.error_pose
        if self.calib is None:
            return None, None, None, None
        if self.mov_det is not None and ahora - self.t_mov >= PERIODO_MOVIMIENTO_S:
            self.t_mov = ahora
            try:
                mov = self.mov_det.medir(cv2.cvtColor(crudo, cv2.COLOR_BGR2GRAY))
            except ValueError as exc:
                mov, err = None, f'verificación de cámara: {exc}'
        if res is None or res.clase not in ('negro', 'blanco'):
            self.suavizador.reiniciar()
            if self.robusta is not None:
                self.robusta.paso(crudo, res)          # reinicia el consenso (otra clase, parcial o nada)
                self._robusto = None
            return None, None, mov, err
        if ahora - self.t_pose < PERIODO_POSE_S and pose is not None:
            return pose, agarre, mov, err
        self.t_pose = ahora
        try:
            if list(crudo.shape[1::-1]) != self.calib.resolucion_px:
                raise ValueError(f'la imagen {crudo.shape[1]}x{crudo.shape[0]} no coincide con la calibración {self.calib.resolucion_px}')
            if self.robusta is not None:
                medida, est = self.robusta.paso(crudo, res, info.get('id'), bool(mov is not None and mov.movida))
                self._robusto = (medida, est)
                pose = est.pose if est.confirmada else medida.pose
                if pose is None:
                    raise ValueError('; '.join(medida.motivos) or 'sin pose')
            else:
                pose = self.suavizador.actualizar(estimar_pose(res, self.calib, self.cajas), info.get('id'))
            agarre = None if self.ik is None else objetivo_agarre(pose, self.cfg_agarre, self.ik)
            err = self.error_ik
        except (ImportError, OSError) as exc:
            self.ik, self.error_ik = None, f'IK no disponible: {exc}'
            pose, agarre, err = pose, None, self.error_ik
        except ValueError as exc:
            pose, agarre, err = None, None, f'pose: {exc}'
        return pose, agarre, mov, err

    def _datos_dibujo(self, pose):
        """Lo que el dibujo necesita de la medida robusta: confirmada, planta medida, ENTRA/NO ENTRA y progreso."""
        rb = self._robusto
        if pose is None or self.calib is None:
            return None
        if rb is None:
            return dict(confirmada=False, entra=cabe_en_pinza(float(pose.dims_mm[1]))[0] if pose.dims_mm else None)
        medida, est = rb
        pl = medida.planta
        if medida.origen == 'propia' and pl is not None:
            entra, motivo, poligono = pl.entra, pl.motivo, pl.poligono_mm
        else:
            entra, motivo = cabe_en_pinza(float(pose.dims_mm[1]))
            poligono = None
        return dict(confirmada=est.confirmada, poligono_mm=poligono, entra=entra, motivo=motivo,
                    progreso='CONFIRMADA' if est.confirmada else f'sin confirmar {est.n}/{est.n_necesarias}')

    def instantanea(self):
        """Estado completo e inmutable para otro hilo: cuadro BGR (vista de solo lectura), resultado, decisión, pose,
        agarre, motivos de bloqueo y sellos monotónicos (time.monotonic) del cuadro y de la pose."""
        with self.cond:
            crudo, res, info, pose, agarre, mov = self.crudo, self.res, dict(self.info), self.pose, self.agarre, self.mov
            sello, sello_pose, calib, err = self.sello, self.sello_pose, self.calib, self.error_pose
        cuadro = None
        if crudo is not None:
            cuadro = crudo.view()
            cuadro.flags.writeable = False
        edad = None if sello_pose is None else time.monotonic() - sello_pose
        if calib is None:
            motivos = ('sin calibración de cinta (cinta_base.yaml)',)
        else:
            motivos = tuple(motivos_bloqueo(calib, pose, agarre, clase=info.get('decision') or 'sin decisión',
                                            detenido=bool(info.get('detenido')), edad_s=edad, movimiento=mov, simulado=self.simulado,
                                            ik_disponible=self.ik is not None))
            if err:
                motivos += (err,)
            rb = self._robusto
            if self.robusta is not None and pose is not None:
                extra = tuple(m for m in (rb[1].motivos if rb is not None and not rb[1].confirmada else
                                          () if rb is not None else ('consenso: sin medida robusta',)) if m not in motivos)
                motivos += extra
        return MappingProxyType({'cuadro': cuadro, 'resultado': res, 'decision': MappingProxyType(info), 'pose': pose, 'agarre': agarre,
                                 'movimiento': mov, 'calibracion': None if calib is None else calib.estado, 'motivos': motivos,
                                 'listo': not motivos, 'sello': sello, 'sello_pose': sello_pose, 'simulado': self.simulado,
                                 'robusta': self._robusto})

    def _muestrear(self, res):
        if self.areas is None or res is None or res.clase not in ('negro', 'blanco'):
            return
        self.areas.append(res.area_px)
        if len(self.areas) >= MUESTRAS_AREA:
            a = float(np.median(self.areas))
            self.areas = None
            try:
                params = self.params.con(area_min_px=round(0.6 * a), area_max_px=round(1.6 * a))
                guardar_recuadro(self.base, {'area_referencia_px': round(a), 'area_min_px': params.area_min_px,
                                             'area_max_px': params.area_max_px})
                self.params, self.detector, self.voto = params, self._detector(params), VotoCW(params)
                self._msg(f'Área de referencia {a:.0f} px: area_min {params.area_min_px}, area_max {params.area_max_px}')
            except (ValueError, OSError) as exc:
                self._msg(f'No se guardó el área: {exc}')

    def _grabar(self, crudo):
        """Guarda cuadros CRUDOS (sin anotar ni balance) de la ráfaga pedida; se llama con self.cond tomado."""
        g = self.grabacion
        if g is None or self.numero % g['cada']:
            return
        cv2.imwrite(str(g['dir'] / f"cuadro_{g['n']:05d}.png"), crudo, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        g['n'] += 1
        if g['n'] >= g['total']:
            self.grabacion = None
            self.mensaje = f"Ráfaga guardada: {g['dir']} ({g['n']} cuadros)"

    def _detector(self, params):
        return DetectorCW(params, self.fondo_bgr, confiado=getattr(self, 'fondo_confiado', False), blanco_papel=getattr(self, 'blanco', None),
                          aproximado=getattr(self, 'fondo_aprox', False))

    def capturar_fondo(self):
        """Toma el cuadro actual como fondo de la CW VACÍA (lo decide el operador) y lo guarda en fondo_cw.png (.bak)."""
        with self.cond:
            crudo = None if self.crudo is None else self.crudo.copy()
        if crudo is None:
            return 'Aún no hay cuadro'
        # 16/12 00:45: se tomó un fondo con la caja encima (la caja pasó a ser «fondo» y no se veía): no si hay algo oscuro en la CW
        if self.params.poligono_px is not None:
            m = np.zeros(crudo.shape[:2], np.uint8)
            cv2.fillPoly(m, [np.asarray(self.params.poligono_px, np.int32).reshape(-1, 2)], 1)
            L = cv2.cvtColor(crudo, cv2.COLOR_BGR2LAB)[..., 0].astype(float) * 100. / 255.
            f = float((L[m.astype(bool)] < 42.).mean()) if m.any() else 0.
            if f > 0.10:
                return f'NO se tomó el fondo: hay algo oscuro en la CW ({100 * f:.0f} %, ¿una caja?). Sácalo y vuelve a intentar.'
        ruta = self.base / NOMBRE_FONDO_CW
        if ruta.is_file():
            shutil.copy2(ruta, ruta.with_name(f"fondo_cw_{time.strftime('%Y%m%d_%H%M%S')}.png.bak"))
        cv2.imwrite(str(ruta), crudo)
        blanco = luz_aruco.blanco_papel(crudo, aruco_cw.detectar(crudo)) if self.autocalib is not None else None
        det = DetectorCW(self.params, crudo, confiado=True, blanco_papel=blanco)   # 16/12: el operador dijo que la CW está vacía
        with self.cond:
            self.blanco, self.fondo_aprox = blanco, False
            self.fondo_bgr, self.fondo_confiado, self.detector, self.voto = crudo, True, det, VotoCW(self.params)
            self.fondo_origen = None if self.calib is None else (crudo, self.calib, blanco)
        return (f'AVISO: {det.aviso_fondo}' if det.aviso_fondo else f'Fondo de la CW vacía guardado en {ruta}')

    def pedir_grabacion(self, etiqueta, segundos=10., fps=10.):
        etiqueta = ''.join(c if c.isalnum() or c in '-_' else '_' for c in etiqueta)[:40] or 'toma'
        d = self.base / 'rafagas' / f"{time.strftime('%Y%m%d_%H%M%S')}_{etiqueta}"
        d.mkdir(parents=True, exist_ok=False)
        cada = max(1, round((self.fps or 50.) / fps))
        with self.cond:
            self.grabacion = {'dir': d, 'n': 0, 'total': max(1, round(segundos * fps)), 'cada': cada}
        return f'Grabando {segundos:g} s en {d}'

    def manejar(self, ruta, q):
        if ruta == '/recuadro':
            v = [float(x) for x in q['p'][0].split(',')]
            pts = [[v[i], v[i + 1]] for i in range(0, len(v), 2)]
            try:
                if self.dim is not None and any(not (0 <= x < self.dim[0] and 0 <= y < self.dim[1]) for x, y in pts):
                    raise ValueError('hay puntos fuera de la imagen')
                params = self.params.con(poligono_px=[[round(x), round(y)] for x, y in pts])
                cambios = {'poligono_px': params.poligono_px}
                try:              # 16/12: la zona dibujada también en mm, para que siga a la cámara aunque esta se mueva
                    from irb120_vision.cinta_base import CalibracionCinta
                    cal = CalibracionCinta.cargar(self.base / 'cinta_base.yaml')
                    cambios['zona_base_mm'] = [[round(float(c), 1) for c in cal.pixel_a_base(np.array(uv, float), cal.z_cinta_mm)[:2]]
                                               for uv in params.poligono_px]
                except Exception:
                    pass
                guardar_recuadro(self.base, cambios)
            except (ValueError, OSError) as exc:
                return self._msg(f'No se guardó el recuadro: {exc}')
            self._aplicar(params)
            return self._msg(f'Recuadro guardado en {self.base / NOMBRE_RECUADRO}')
        if ruta == '/punto':
            try:
                u, v, x, y = (float(q[k][0]) for k in 'uvxy')
                uso = q['uso'][0]
                if self.dim is not None and not (0 <= u < self.dim[0] and 0 <= v < self.dim[1]):
                    raise ValueError('el punto está fuera de la imagen')
                agregar_punto(self.base / NOMBRE_PUNTOS, u, v, x, y, uso)
            except (KeyError, ValueError, OSError) as exc:
                return self._msg(f'No se añadió el punto: {exc}')
            return self._msg(f'Punto {uso} ({u:.0f}, {v:.0f}) px = ({x:g}, {y:g}) mm añadido ({len(leer_puntos(self.base / NOMBRE_PUNTOS))} en total)')
        if ruta == '/enviar':
            if self.enviador is None:
                return self._msg('Sin RViz: lanza con --rviz para poder enviar al buzón del panel')
            return self._msg(self.enviador())
        if ruta == '/confirmar_retiro':
            if q.get('t', [''])[0] != self.token_confirmar:
                return self._msg('NO confirmado: falta el permiso de la página (recárgala)')
            if self.confirmador is None:
                return self._msg('Sin RViz: lanza con --rviz para poder confirmar el retiro')
            return self._msg(self.confirmador())
        if ruta == '/recalibrar_aruco':
            if self.autocalib is None:
                return self._msg('Autocalibración con ArUco desactivada (faltan marcadores_aruco.yaml/camara_robot.yaml o --sin-autocalib)')
            return self._msg(self.autocalib.pedir())
        if ruta == '/fondo_cw':
            return self._msg(self.capturar_fondo())
        if ruta == '/grabar':
            if self.grabacion is not None:
                return self._msg('Ya hay una ráfaga grabándose')
            try:
                return self._msg(self.pedir_grabacion(q.get('etiqueta', ['toma'])[0]))
            except OSError as exc:
                return self._msg(f'No se pudo grabar: {exc}')
        if ruta == '/area_ref':
            with self.cond:
                self.areas = [] if self.areas is None else None
                return self._msg('Midiendo el área de referencia...' if self.areas is not None else 'Medición cancelada')
        return None

    def _estado_robusto(self, pose):
        """Claves nuevas de /estado: `cara` (cara frontal: nombre, centro, esquinas en base) y `robusta` (consenso, planta)."""
        rb, out = self._robusto, {'cara': None, 'robusta': None}
        if pose is None or self.calib is None:
            return out
        d = self._datos_dibujo(pose) or {}
        try:
            nombre, c3, _ = cara_frontal(self.calib, pose, d.get('poligono_mm'))
            out['cara'] = {'nombre': nombre, 'centro': [round(float(v), 1) for v in c3.mean(0)],
                           'esquinas': [[round(float(v), 1) for v in q] for q in c3]}
        except ValueError:
            pass
        if rb is not None:
            medida, est = rb
            pl = medida.planta
            out['robusta'] = {'confirmada': est.confirmada, 'n': est.n, 'necesarias': est.n_necesarias, 'motivos': list(medida.motivos),
                              'dispersion': est.disp, 'ms': round(medida.ms, 1), 'origen': medida.origen, 'datos': medida.datos,
                              'entra': d.get('entra'), 'motivo_entra': d.get('motivo', ''),
                              'planta': None if pl is None else {'forma': pl.forma, 'largo': round(pl.largo_mm, 1), 'ancho': round(pl.ancho_mm, 1),
                                                                 'alto': round(pl.alto_mm, 1), 'incert': round(pl.incert_mm, 1),
                                                                 'iou': round(pl.iou, 3)}}
        return out

    def estado(self):
        snap = self.instantanea()
        pose, ag, calib = snap['pose'], snap['agarre'], self.calib
        try:
            n_puntos = len(leer_puntos(self.base / NOMBRE_PUNTOS))
        except ValueError:
            n_puntos = None
        extra = {'calibracion': snap['calibracion'], 'motivos': list(snap['motivos']), 'listo': snap['listo'], 'puntos': n_puntos,
                 'ik': None if calib is None else (self.error_ik or 'ok'),
                 'camara_movida': None if snap['movimiento'] is None else snap['movimiento'].movida,
                 'camara_xy_supuesta': None if calib is None else calib.camara_xy_supuesta, 'rviz': self.enviador is not None,
                 'acomodando': bool((snap['movimiento'] is not None and snap['movimiento'].movida)
                                   or (self.autocalib is not None and self.autocalib.movida)),
                 'fondo': 'sin fondo' if self.fondo_bgr is None else 'aproximado' if self.fondo_aprox else 'bueno',
                 'aruco': None if self.autocalib is None else dict(self.autocalib.estado),
                 'celda': None if self.celda is None else self.celda(), 'token': self.token_confirmar,
                 'pose': None if pose is None else {
                     'nombre': pose.nombre, 'x': round(pose.centro_base_mm[0], 1), 'y': round(pose.centro_base_mm[1], 1),
                     'z': round(pose.centro_base_mm[2], 1), 'z_tapa': round(pose.z_tapa_mm, 1), 'yaw': round(pose.yaw_deg, 1),
                     'modulo': pose.modulo_yaw, 'dims': [round(d, 1) for d in pose.dims_mm], 'iou': round(pose.iou, 3),
                     'estimado': pose.tamano_estimado, 'hipotesis': pose.hipotesis},
                 'agarre': None if ag is None else {
                     'alcanzable': ag.alcanzable, 'cabe': ag.cabe_en_pinza, 'ancho': round(ag.ancho_cierre_mm, 1),
                     'inclinacion': ag.inclinacion_deg, 'yaw_tcp': round(ag.yaw_tcp_deg, 1), 'z_limitada': ag.z_limitada,
                     'aprox': [round(v, 1) for v in ag.pose_aproximacion], 'agarre': [round(v, 1) for v in ag.pose_agarre],
                     'veredicto': ag.veredicto_aprox if not ag.alcanzable_aprox else ag.veredicto_agarre}}
        extra.update(self._estado_robusto(pose))
        with self.cond:
            r, i = self.res, self.info
            return {**extra, **{'clase': r.clase if r else None, 'motivo': r.motivo if r else None,
                    'area_px': r.area_px if r else None, 'relleno': round(r.relleno, 3) if r else None,
                    'L': None if not r or r.L_mediana is None else round(r.L_mediana, 1),
                    'croma': None if not r or r.croma_mediana is None else round(r.croma_mediana, 1),
                    'decision': i.get('decision'), 'id': i.get('id'), 'detenido': i.get('detenido'),
                    'posicion': i.get('posicion'), 'fps': round(self.fps, 1), 'ms': round(self.ms, 2),
                    'poligono': self.params.poligono_px, 'area_min': self.params.area_min_px,
                    'area_max': self.params.area_max_px, 'error': self.error_poligono,
                    'midiendo': None if self.areas is None else len(self.areas),
                    'mensaje': self.mensaje, 'activo': not self.parar.is_set()}}


PAGINA_CW = """<!doctype html><html lang="es"><meta charset="utf-8"><title>Detector CW</title>
<style>body{font:14px sans-serif;background:#222;color:#eee;margin:8px}#v{position:relative;display:inline-block}
#img{display:block;max-width:100%}#cv{position:absolute;left:0;top:0;pointer-events:none}
button{margin:2px;padding:6px 10px}pre{background:#111;padding:8px;min-height:12em;font-size:16px}
#p{min-height:7em}.mal{color:#f55;font-weight:bold}.bien{color:#6f6}</style>
<h3>Detector CW (negro / blanco)</h3>
<div id="v"><img id="img" src="/flujo" draggable="false"><canvas id="cv"></canvas></div><div>
<button onclick="dib()">Dibujar recuadro</button><button onclick="a('/area_ref')">Área de referencia</button>
<button id="bp" onclick="modoPunto()">Puntos de calibración</button>
<button id="ba" onclick="a('/recalibrar_aruco')" style="display:none" title="Recalibra la cámara con los ArUco registrados si se ven 3 quietos">Recalibrar con ArUco</button>
<button id="be" onclick="a('/enviar')" style="display:none" title="Publica UNA pose de aproximación en el buzón del panel; no mueve el robot">Enviar al buzón</button>
<button id="bc" onclick="if(confirm('¿Confirmas que el robot retire la caja negra? El brazo se moverá.'))a('/confirmar_retiro?t='+tok)" style="display:none" title="Autoriza UN retiro de caja negra que la celda esté esperando; el brazo se mueve">Confirmar retiro</button>
<button onclick="if(confirm('¿La CW está VACÍA (sin cubo, mano ni objetos)?'))a('/fondo_cw')" title="Guarda el cuadro actual como fondo de la CW vacía (fondo_cw.png)">Fondo: CW vacía</button>
<button onclick="{const e=prompt('Etiqueta de la ráfaga (p. ej. vacia, negro_centro, blanco, rojo, mano):','toma');if(e)a('/grabar?etiqueta='+encodeURIComponent(e));}" title="Guarda 10 s de cuadros crudos (10 por segundo) en sesion_cw/rafagas/">Grabar 10 s</button>
<button onclick="a('/salir')">Salir (q)</button></div><pre id="t"></pre><pre id="p"></pre><pre id="ar" style="min-height:2em;font-size:14px"></pre>
<script>
const im=document.getElementById('img'),cv=document.getElementById('cv'),t=document.getElementById('t');
let pts=null,mp=false,tok='';
function modoPunto(){mp=!mp;pts=null;im.style.cursor=mp?'crosshair':'';document.getElementById('bp').style.background=mp?'#3a6':'';
}
function a(u){return fetch(u,{method:'POST'}).then(r=>r.text());}
function dib(){pts=[];im.style.cursor='crosshair';pintar();}
function pintar(){cv.width=im.clientWidth;cv.height=im.clientHeight;const c=cv.getContext('2d'),k=im.clientWidth/im.naturalWidth;
 c.fillStyle='#3f6';(pts||[]).forEach(p=>{c.beginPath();c.arc(p[0]*k,p[1]*k,5,0,7);c.fill();});}
im.addEventListener('click',e=>{if(mp&&!pts){const r=im.getBoundingClientRect(),k=im.naturalWidth/r.width,
 u=((e.clientX-r.left)*k).toFixed(1),v=((e.clientY-r.top)*k).toFixed(1);
 const x=prompt('Punto ('+u+', '+v+') px: X en base_link (mm)'),y=x===null?null:prompt('Y en base_link (mm)');
 if(x===null||y===null||isNaN(parseFloat(x))||isNaN(parseFloat(y)))return;
 const uso=prompt('Uso del punto: ajuste o reserva','ajuste');if(uso!=='ajuste'&&uso!=='reserva')return;
 a('/punto?u='+u+'&v='+v+'&x='+parseFloat(x)+'&y='+parseFloat(y)+'&uso='+uso);return;}
 if(!pts)return;const r=im.getBoundingClientRect(),k=im.naturalWidth/r.width;
 pts.push([Math.round((e.clientX-r.left)*k),Math.round((e.clientY-r.top)*k)]);pintar();
 if(pts.length==4){const u='/recuadro?p='+pts.map(p=>p.join(',')).join(',');pts=null;im.style.cursor='';a(u).then(pintar);}});
document.addEventListener('keydown',e=>{if(e.key=='q'||e.key=='Escape')a('/salir');});
function esc(x){return String(x).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');}
function f(v,d){return v===null||v===undefined?'-':(typeof v=='number'?v.toFixed(d):v);}
setInterval(()=>fetch('/estado').then(r=>r.json()).then(s=>{
 t.textContent='clase '+f(s.clase)+'  decisión '+f(s.decision)+'  id '+f(s.id)+'\\nárea '+f(s.area_px)+' px  relleno '+f(s.relleno,2)+
 '  L* '+f(s.L,1)+'  croma '+f(s.croma,1)+'\\nmotivo '+f(s.motivo)+'  detenido '+f(s.detenido)+'  posición '+
 (s.posicion?s.posicion.map(v=>v.toFixed(1)).join(', '):'-')+'\\nfps '+s.fps+'  cómputo '+s.ms+' ms  área '+s.area_min+'..'+s.area_max+
 (s.midiendo!==null?'\\nmidiendo área: '+s.midiendo+'/25':'')+(s.error?'\\n'+s.error:'')+'\\n'+s.mensaje+(s.activo?'':'\\n[sesión terminada]')+(mp?'\\nMODO PUNTOS: clic en un punto de la cinta cuya X, Y de base conozcas':'');
 const ar=s.aruco,ba=document.getElementById('ba');ba.style.display=ar?'':'none';
 document.getElementById('ar').innerHTML=ar?('ArUco: <span class="'+(ar.estado=='ok'?'bien':'mal')+'">'+esc(ar.estado)+'</span>  vistos '+esc(ar.vistos.join(','))+
 ' de '+esc(ar.registrados.join(','))+'  origen '+esc(ar.origen)+'  rms '+f(ar.rms_px,2)+' px  última '+f(ar.ultima)+(ar.detalle?'\\n'+esc(ar.detalle):'')):'ArUco: autocalibración desactivada';
 tok=s.token;const be=document.getElementById('be');be.style.display=s.rviz?'':'none';be.disabled=!s.listo;
 const bc=document.getElementById('bc');bc.style.display=s.rviz?'':'none';bc.disabled=!(s.celda&&s.celda.espera_confirmacion);bc.style.background=bc.disabled?'':'#c60';
 const p=document.getElementById('p'),q=s.pose,g=s.agarre,c=s.calibracion;
 if(c===null){p.innerHTML='<span class="mal">Sin calibración de cinta (cinta_base.yaml): no hay pose en base.  puntos '+f(s.puntos)+'</span>';return;}
 const cl=c==='medida'?'bien':'mal';
 let h='calibración: <span class="'+cl+'">'+c.toUpperCase()+'</span>'+(s.camara_xy_supuesta?'  (XY de cámara supuesto)':'')+'  puntos '+f(s.puntos)+'  IK '+esc(s.ik)+'\\n';
 h+=q?('caja '+esc(q.nombre)+'  X '+f(q.x,1)+'  Y '+f(q.y,1)+'  Z '+f(q.z,1)+' mm  yaw '+f(q.yaw,1)+'° (mód '+q.modulo+')\\ndims '+q.dims.join('×')+' mm  IoU '+f(q.iou,2)+(q.estimado?'  <span class="mal">TAMAÑO ESTIMADO</span>':'')):'sin pose\\n';
 h+=g?('\\nalcanzable '+(g.alcanzable?'sí':'NO')+'  cabe en pinza '+(g.cabe?'sí':'NO')+' (lado '+g.ancho+' mm)  inclinación '+g.inclinacion+'°  yaw TCP '+g.yaw_tcp+'°'+(g.alcanzable?'':'\\n'+esc(g.veredicto))):'';
 h+='\\n'+(s.motivos.length?'<span class="mal">BLOQUEADO: '+s.motivos.map(esc).join('; ')+'</span>':'<span class="bien">sin bloqueos</span>');
 p.innerHTML=h;
 }).catch(()=>{}),400);
</script></html>"""


def _dominio_y_simulado(args):
    """Dominio ROS (121 simulado por defecto; 120 solo si se pide) y si la sesión es simulada."""
    dominio = getattr(args, 'dominio', None)
    dominio = 121 if dominio is None else dominio
    if not isinstance(dominio, int) or not 0 <= dominio <= 166:
        raise ValueError('--dominio fuera de rango')
    return dominio, bool(getattr(args, 'simulado', False)) and dominio != 120


def _crear_autocalib(args, base, calib):
    """AutoCalibAruco si hay calibración, marcadores registrados y camara_robot.yaml junto al perfil; si no, None (con el motivo impreso)."""
    from .autocalib_aruco import AutoCalibAruco
    if getattr(args, 'sin_autocalib', False):
        return None
    motivo = None
    if calib is None:
        motivo = 'no hay calibración de cinta'
    elif getattr(args, 'calibracion', None):
        motivo = 'se usa --calibracion (se guardaría en otro sitio)'
    else:
        try:
            ac = AutoCalibAruco.desde_carpeta(base, calib)
            if getattr(args, 'video', None) or getattr(args, 'rafaga', None):
                ac.escribir = False      # cuadros grabados o simulados: nunca sobrescribir la calibración real
            print(f'Autocalibración con ArUco activa: registrados {sorted(ac.marcadores)}; recalibra sola si la cámara se mueve '
                  f'(o con el botón «Recalibrar con ArUco»); --sin-autocalib la desactiva')
            return ac
        except (ValueError, OSError, KeyError, TypeError) as exc:
            motivo = str(exc)
    print(f'Autocalibración con ArUco desactivada: {motivo}')
    return None


def _zona(base, params, calib, autocalib):
    """Zona de la CW en mm: la de recuadro_cw.yaml o, si no está, la del recuadro en píxeles. None sin ArUco (la cámara no se puede seguir)."""
    if calib is None or autocalib is None or params.poligono_px is None:
        return None
    return leer_recuadro(base).get('zona_base_mm') or zona_cw.zona_de_poligono(calib, params.poligono_px)


def vista_cw(args):
    from .camara import CamaraV4L2
    from .perfil import cargar
    perfil, base = cargar(args.perfil)
    base = Path(getattr(args, 'carpeta_trabajo', None) or base)
    captura = dict(perfil['captura'])
    if args.video and args.rafaga:
        raise ValueError('usa --video o --rafaga, no ambos')
    if args.balance and not (args.video or args.rafaga):
        raise ValueError('--balance solo se usa con --video o --rafaga')
    dominio, simulado = _dominio_y_simulado(args)
    rviz = bool(getattr(args, 'rviz', False))
    if not rviz and getattr(args, 'dominio', None) is not None:
        print('Aviso: --dominio solo tiene efecto con --rviz')
    params = parametros_con_recuadro(perfil, base, args.balance)
    ruta_cal = args.calibracion if getattr(args, 'calibracion', None) else base / NOMBRE_CALIBRACION
    if getattr(args, 'calibracion', None) and not Path(ruta_cal).is_file():
        raise ValueError(f'no existe la calibración {ruta_cal}')
    calib = CalibracionCinta.cargar(ruta_cal) if Path(ruta_cal).is_file() else None
    if rviz and calib is None:
        raise ValueError('--rviz necesita una calibración de cinta (cinta_base.yaml o --calibracion)')
    referencia = fondo_bgr = None
    if calib is not None:
        ref = base / NOMBRE_REFERENCIA
        if ref.is_file():
            referencia = cv2.imread(str(ref), cv2.IMREAD_GRAYSCALE)
            fondo_cw = base / NOMBRE_FONDO_CW
            fondo_bgr = cv2.imread(str(fondo_cw if fondo_cw.is_file() else ref))
            if not fondo_cw.is_file():
                print(f'Sin {NOMBRE_FONDO_CW}: se usa {NOMBRE_REFERENCIA} como fondo; con la CW vacía pulsa «Fondo: CW vacía»')
            if referencia is None or list(referencia.shape[1::-1]) != calib.resolucion_px:
                raise ValueError(f'{ref} no se lee o no mide {calib.resolucion_px[0]}x{calib.resolucion_px[1]}')
        print(f'Calibración de cinta {calib.estado.upper()} ({ruta_cal})' + ('' if referencia is not None else '; sin referencia_camara.png: la cámara queda sin verificar'))
    if args.video or args.rafaga:
        fuente = FuenteArchivo(args.video or args.rafaga, captura['fps'], rafaga=bool(args.rafaga))
    elif captura['origen'] == 'v4l2':
        fuente = CamaraV4L2(captura)
    else:
        raise ValueError('el perfil no es v4l2: usa --video o --rafaga')
    res = captura.get('resolucion_px')
    if params.poligono_px and res and any(not (0 <= x < res[0] and 0 <= y < res[1]) for x, y in params.poligono_px):
        print(f'Aviso: el polígono sale de la imagen {res[0]}x{res[1]}; vuelve a dibujar el recuadro')
    autocalib = _crear_autocalib(args, base, calib)
    fondo_confiado = fondo_bgr is not None and (base / NOMBRE_FONDO_CW).is_file()   # 16/12: el de «Fondo: CW vacía»
    sesion = SesionCW(fuente, params, base, calib, cajas_desde_perfil(perfil), ConfigAgarre.desde_perfil(perfil), referencia, simulado,
                      autocalib, fondo_bgr, fondo_confiado=fondo_confiado, zona_mm=_zona(base, params, calib, autocalib))
    puente = None
    if rviz:
        from .puente_rviz import PuenteRviz   # rclpy solo aquí: sin --rviz no hace falta ROS
        puente = PuenteRviz(sesion, dominio, calib, perfil).iniciar()
        sesion.al_recalibrar.append(puente.actualizar_calibracion)
        print(f'RViz: marcadores en /irb120/vision/objeto, escena en /irb120/vision/escena, imagen en /irb120/vision/imagen_anotada '
              f'(dominio {dominio}{", SIMULADO" if simulado else ""})')
    # Cierre limpio con Ctrl+C, `timeout` o kill. SIGINT se instala a mano: una orden lanzada en segundo plano desde un
    # script (`cmd &`) hereda SIGINT ignorado y Python no levantaría KeyboardInterrupt (no se podría parar con kill -INT).
    for senal in (signal.SIGINT, signal.SIGTERM):
        signal.signal(senal, lambda *a: sesion.parar.set())
    if getattr(args, 'al_crear', None) is not None:      # 16/12: el nodo ROS 2 de visión publica lo que hace esta sesión
        args.al_crear(sesion)
    try:
        servir(sesion, args.puerto)
    finally:
        if puente is not None:
            puente.cerrar()
    return 0


def demo(args):
    """Reproduce una toma del dataset del 9/12 con el perfil y la calibración PROVISIONAL de demostración (simulado)."""
    import tempfile
    from types import SimpleNamespace
    config = Path(__file__).resolve().parents[1] / 'config'
    if not (config / 'demo_cw.yaml').is_file():
        from ament_index_python.packages import get_package_share_directory
        config = Path(get_package_share_directory('irb120_vision')) / 'config'
    dataset = Path(args.dataset) if getattr(args, 'dataset', None) else _carpeta_dataset()
    toma = dataset / args.toma
    if not toma.is_dir():
        raise ValueError(f'no existe la toma {toma}: pasa --toma NOMBRE (carpeta de {dataset}) o --dataset DIR')
    if getattr(args, 'dominio', None) == 120:
        raise ValueError('la demo es simulada: no se permite el dominio 120 (robot real)')
    with tempfile.TemporaryDirectory(prefix='demo_cw_') as trabajo:   # el recuadro/puntos que toques no ensucian config/
        return vista_cw(SimpleNamespace(
            perfil=config / 'demo_cw.yaml', puerto=args.puerto, video=None, rafaga=toma, balance=None,
            calibracion=config / 'cinta_base.provisional.yaml', rviz=args.rviz, dominio=args.dominio, simulado=True,
            carpeta_trabajo=trabajo))


def _carpeta_dataset():
    for base in Path(__file__).resolve().parents:
        if base.name == 'ros2_ws':
            return base.parent / 'salidas' / 'vision' / 'dataset_2026-12-09'
    return Path.cwd() / 'dataset_2026-12-09'
