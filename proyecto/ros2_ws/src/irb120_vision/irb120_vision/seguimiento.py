"""Seguimiento local de una caja observada por una cámara cenital fija."""
from collections import deque
from contextlib import ExitStack, closing
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np

from .banco_calibracion import reproyeccion
from .escena import cuaternion
from .fotometria import medir
from .objetivo import comprobar_estabilidad
from .perfil import cargar, leer_imagen
from .segmentacion import validar_parametros


class Seguimiento:
    def __init__(self, detector, perfil, salto_max_px, proyeccion=None):
        self.detector = detector
        self.foto = perfil['fotometria']
        self.lectura = perfil['lectura']
        validar_parametros('fotometria', self.foto)
        validar_parametros('lectura', self.lectura)
        if not np.isfinite(salto_max_px) or salto_max_px <= 0:
            raise ValueError('--salto-max-px debe ser positivo')
        self.salto_max_px = salto_max_px
        self.proyeccion = proyeccion
        self.ventana = deque(maxlen=int(self.lectura['cuadros']))
        self.ident = 0
        self.anterior = None
        self.ultimo_sello = None

    def actualizar(self, imagen, sello):
        if not np.isfinite(sello) or (self.ultimo_sello is not None and sello <= self.ultimo_sello):
            raise ValueError('El sello del cuadro debe ser finito y creciente')
        salto_tiempo = self.ultimo_sello is not None and sello - self.ultimo_sello > .5
        self.ultimo_sello = sello
        seg = self.detector.segmentar(imagen)
        fila = dict(sello_cuadro_s=sello, id=None, estado=seg.motivo, color='no_seguro',
                    confianza=0., centro_px=None, posicion_base=None, estable=False,
                    motivo_posicion='sin_deteccion')
        if seg.mascara is None:
            self.anterior = None
            self.ventana.clear()
            return fila, None

        mascara = seg.mascara != 0
        y, x = np.nonzero(mascara)
        centro = np.array([x.mean(), y.mean()])
        if salto_tiempo or not self._coincide(mascara, centro):
            self.ident += 1
            self.ventana.clear()
        self.anterior = mascara, centro
        foto = medir(imagen, seg.mascara, self.foto)
        fila.update(id=self.ident, estado='detectada', centro_px=centro.tolist(),
                    motivo_color='acumulando_cuadros', motivo_color_cuadro=foto.motivo,
                    motivo_posicion='sin_calibracion')
        if self.proyeccion is not None:
            try:
                fila.update(posicion_base=self.proyeccion.medir(seg.mascara), motivo_posicion='ok')
            except (ValueError, cv2.error) as exc:
                fila.update(motivo_posicion='geometria_rechazada', error_posicion=str(exc))
        self.ventana.append((mascara, centro, foto.resultado, foto.confianza, fila['posicion_base']))
        if len(self.ventana) == self.ventana.maxlen:
            self._validar_ventana(fila)
        return fila, seg.mascara

    @staticmethod
    def _iou(mascara, otra):
        return np.count_nonzero(mascara & otra) / np.count_nonzero(mascara | otra)

    def _coincide(self, mascara, centro):
        if self.anterior is None:
            return False
        otra, anterior = self.anterior
        return (mascara.shape == otra.shape and np.linalg.norm(centro - anterior) <= self.salto_max_px
                and self._iou(mascara, otra) >= .1)

    def _validar_ventana(self, fila):
        referencia, origen, _, _, _ = self.ventana[0]
        votos = [(color, confianza) for _, _, color, confianza, _ in self.ventana if color != 'no_seguro']
        colores = {color for color, _ in votos}
        if len(colores) == 1 and len(votos) >= self.lectura['votos_minimos']:
            fila.update(color=votos[0][0], confianza=round(float(np.mean([v[1] for v in votos])), 3),
                        motivo_color='ok')
        else:
            fila['motivo_color'] = 'votos_incompatibles' if len(colores) > 1 else 'votos_insuficientes'
        estable = all(np.linalg.norm(centro - origen) <= self.lectura['desplazamiento_max_px']
                      and self._iou(mascara, referencia) >= self.lectura['iou_estabilidad_min']
                      for mascara, centro, _, _, _ in self.ventana)
        if estable and self.proyeccion is not None:
            poses = [pose for _, _, _, _, pose in self.ventana]
            if any(pose is None for pose in poses):
                return
            try:
                comprobar_estabilidad(poses)
            except ValueError:
                return
        fila['estable'] = estable


class AlineacionTCP:
    def __init__(self, args, proyeccion):
        pose = (args.desfase_tcp_mm, args.rpy_tcp_grados)
        self.proyeccion = proyeccion
        self.medido = args.tcp_medido_mm
        self.rpy_medido = args.rpy_tcp_medido_grados
        self.yaw_relativo = args.yaw_relativo_caja_grados
        self.limite = args.limite_alineacion_mm
        if self.limite is not None and (not np.isfinite(self.limite) or self.limite <= 0 or self.medido is None):
            raise ValueError('--limite-alineacion-mm requiere un valor positivo y --tcp-medido-mm')
        if self.rpy_medido is not None and self.medido is None:
            raise ValueError('--rpy-tcp-medido-grados requiere --tcp-medido-mm')
        self.activa = any(v is not None for v in (*pose, self.medido, self.yaw_relativo))
        if self.activa and (proyeccion is None or any(v is None for v in pose)):
            raise ValueError('La alineación exige calibración, --desfase-tcp-mm y --rpy-tcp-grados')
        for valor in (*pose, self.medido, self.rpy_medido, self.yaw_relativo):
            if valor is not None and not np.isfinite(valor).all():
                raise ValueError('Las coordenadas y los ángulos del TCP deben ser finitos')
        self.desfase, self.rpy = pose

    def agregar(self, fila):
        if not self.activa:
            return
        fila.update(tcp_objetivo=None, motivo_tcp='esperando_caja_estable', alineacion_tcp=None)
        posicion = fila['posicion_base']
        if not fila['estable'] or fila['color'] == 'no_seguro' or posicion is None:
            return
        rpy = list(self.rpy)
        if self.yaw_relativo is not None:
            yaw = posicion['yaw_eje_largo_mod_180_deg']
            if yaw is None:
                fila['motivo_tcp'] = 'eje_largo_indeterminado'
                return
            yaw += self.yaw_relativo
            rpy[2] += (yaw - rpy[2] + 90) % 180 - 90
        xyz = np.asarray(posicion['centro_tapa_mm']) + self.desfase
        q = cuaternion(rpy)
        fila.update(tcp_objetivo=dict(marco='base_link', xyz_mm=xyz.tolist(), rpy_grados=rpy,
                                      cuaternion_xyzw=q, pixel=self._pixel(xyz)), motivo_tcp='ok')
        if self.medido is not None:
            delta = xyz - self.medido
            error = float(np.linalg.norm(delta))
            fila['alineacion_tcp'] = dict(tcp_medido_mm=self.medido, pixel_medido=self._pixel(self.medido),
                                         delta_objetivo_menos_medido_mm=delta.tolist(),
                                         error_mm=error)
            if self.limite is not None:
                fila['alineacion_tcp'].update(limite_mm=self.limite, dentro_limite=error <= self.limite)
            if self.rpy_medido is not None:
                producto = abs(np.dot(q, cuaternion(self.rpy_medido)))
                giro = 2 * np.degrees(np.arccos(np.clip(producto, 0., 1.)))
                fila['alineacion_tcp'].update(rpy_medido_grados=self.rpy_medido, error_angular_deg=float(giro))

    def _pixel(self, xyz_mm):
        p = self.proyeccion
        try:
            pixel = reproyeccion(p.T, p.K, p.dist, np.asarray([xyz_mm]) / 1000)[0]
        except (cv2.error, ValueError):
            return None
        if not np.isfinite(pixel).all() or np.any(pixel < 0) or np.any(pixel >= p.resolucion):
            return None
        return pixel.tolist()


def fotogramas(args, perfil):
    from .banco import cuadros_en
    from .camara import CamaraV4L2

    if args.rafaga is not None:
        for n, ruta in enumerate(cuadros_en(args.rafaga)):
            yield leer_imagen(ruta.parent, ruta.name), n / perfil['captura']['fps']
    elif args.video is not None:
        video = cv2.VideoCapture(str(args.video))
        try:
            if not video.isOpened():
                raise RuntimeError(f'No se pudo abrir el video {args.video}')
            fps = video.get(cv2.CAP_PROP_FPS)
            if not np.isfinite(fps) or fps <= 0:
                raise ValueError('El video debe tener una tasa de cuadros válida')
            n = 0
            while True:
                ok, imagen = video.read()
                if not ok:
                    break
                yield imagen, n / fps
                n += 1
        finally:
            video.release()
    else:
        if perfil['captura']['origen'] != 'v4l2':
            raise ValueError('--directo requiere un perfil v4l2')
        camara = CamaraV4L2(perfil['captura'])
        try:
            for _ in range(8):
                camara.siguiente()
            while True:
                imagen = camara.siguiente()
                yield imagen, time.monotonic()
        finally:
            camara.cerrar()


def anotar(imagen, mascara, fila, roi):
    vista = imagen.copy()
    h, w = vista.shape[:2]
    x0, y0, x1, y1 = (int(v * dim) for v, dim in zip(roi, (w, h, w, h)))
    cv2.rectangle(vista, (x0, y0), (min(x1 - 1, w - 1), min(y1 - 1, h - 1)), (185, 145, 40), 1)
    if mascara is not None:
        contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(vista, contornos, -1, (55, 215, 90), 1)
        cv2.circle(vista, tuple(round(v) for v in fila['centro_px']), 4, (55, 215, 90), -1)
    for pixel, color, marcador in (
        ((fila.get('tcp_objetivo') or {}).get('pixel'), (0, 215, 255), cv2.MARKER_CROSS),
        ((fila.get('alineacion_tcp') or {}).get('pixel_medido'), (255, 160, 65), cv2.MARKER_TILTED_CROSS),
    ):
        if pixel is not None:
            cv2.drawMarker(vista, tuple(round(v) for v in pixel), color, marcador, 17, 1)
    texto = fila['estado'] if fila['id'] is None else f"#{fila['id']} {fila['color']}"
    if fila['estable']:
        texto += ' estable'
    cv2.putText(vista, texto, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .5, (30, 220, 255), 1)
    return vista


def seguir(args):
    from .banco import detector, guardar_png, preparar_proyeccion

    perfil, base = cargar(args.perfil)
    proyeccion = preparar_proyeccion(args)
    alineacion = AlineacionTCP(args, proyeccion)
    sensor = Seguimiento(detector(perfil, base), perfil, args.salto_max_px, proyeccion)
    if args.max_cuadros is not None and args.max_cuadros < 1:
        raise ValueError('--max-cuadros debe ser positivo')
    if args.vista and not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        raise ValueError('--vista requiere una sesión gráfica')
    destino = args.evidencia
    vista = None
    titulo = 'Seguimiento CW'
    with ExitStack() as recursos:
        if destino is not None:
            destino.mkdir(parents=True, exist_ok=False)
            informe = recursos.enter_context((destino / 'seguimiento.jsonl').open('x', encoding='utf-8'))
        origen = recursos.enter_context(closing(fotogramas(args, perfil)))
        if args.vista:
            cv2.namedWindow(titulo, cv2.WINDOW_NORMAL)
            recursos.callback(cv2.destroyAllWindows)
        procesados = 0
        try:
            for n, (imagen, sello) in enumerate(origen, 1):
                fila, mascara = sensor.actualizar(imagen, sello)
                alineacion.agregar(fila)
                registro = json.dumps(fila, ensure_ascii=False)
                print(registro, flush=True)
                if destino is not None:
                    informe.write(registro + '\n')
                if destino is not None or args.vista:
                    vista = anotar(imagen, mascara, fila, perfil['segmentacion']['roi_xyxy_relativa'])
                procesados = n
                if args.vista:
                    cv2.imshow(titulo, vista)
                    pausa = 1 if args.directo else 30
                    if (cv2.waitKey(pausa) & 255 in (27, ord('q'))
                            or cv2.getWindowProperty(titulo, cv2.WND_PROP_VISIBLE) < 1):
                        break
                if n == args.max_cuadros:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            if destino is not None and vista is not None:
                guardar_png(destino / 'ultimo_cuadro.png', vista)
    if not procesados:
        raise ValueError('No se pudo procesar ningún cuadro')
    return 0
