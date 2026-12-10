"""Fuente de lectura para irb120_color. Solo un cuadro se procesa en segundo plano."""
from concurrent.futures import ThreadPoolExecutor
import math
import time

import cv2
import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import Image

from irb120_vision.imagen_ros import (
    QOS_IMAGEN, TOPICO_IMAGEN, codificar, decodificar, marco_reproduccion,
)
from irb120_vision.lectura import Lectura
from irb120_vision.objetivo import localizador_del_perfil
from irb120_vision.perfil import cargar, leer_imagen
from irb120_vision.segmentacion_onnx import crear_segmentador


def preparar(perfil, base):
    seg = perfil['segmentacion']
    referencia = leer_imagen(base, seg.get('referencia_cinta'))
    try:
        segmentador = crear_segmentador(referencia, seg, base)
    except KeyError as exc:
        raise ValueError(f'falta segmentacion.{exc.args[0]}') from exc
    Lectura(segmentador, perfil)  # valida el perfil antes de iniciar la celda
    lectura = perfil['lectura']
    for nombre in ('edad_cuadro_max_ms', 'plazo_local_s'):
        valor = lectura.get(nombre)
        if type(valor) not in (int, float) or not math.isfinite(valor) or valor <= 0:
            raise ValueError(f'lectura.{nombre} debe ser positivo')
    return segmentador


def _procesar(lectura, msg, sello, instante):
    bgr = decodificar(msg)
    lectura.agregar(bgr, sello, instante)
    resultado = lectura.consultar(instante)
    return bgr, resultado


class FuenteVision:
    nombre = 'camara'

    def __init__(self, nodo, ruta):
        self.nodo = nodo
        self.perfil, base = cargar(ruta)
        self.segmentador = preparar(self.perfil, base)
        self.localizador = localizador_del_perfil(self.perfil, base)
        self.reproduccion = self.perfil['captura']['origen'] == 'reproduccion'
        self.edad_maxima = self.perfil['lectura']['edad_cuadro_max_ms'] / 1000.
        self.plazo = self.perfil['lectura']['plazo_local_s']
        self.pub_diag = nodo.create_publisher(DiagnosticArray, '/irb120/vision/diagnostico', 10)
        self.pub_img = nodo.create_publisher(Image, '/irb120/vision/imagen_anotada', QOS_IMAGEN)
        self.sub = nodo.create_subscription(Image, TOPICO_IMAGEN, self._imagen, QOS_IMAGEN)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='cw')
        self.trabajo = None
        self.lectura = None
        self.pendiente = None
        self.clave = None
        self.resultado = None
        self.reenviar = False

    def _ros_ahora(self):
        return self.nodo.get_clock().now().nanoseconds * 1e-9

    def solicitar(self, ident, t, sesion=''):
        clave = (sesion, ident)
        if clave == self.clave:
            self.reenviar = self.resultado is not None
            return
        if self.clave is not None and sesion == self.clave[0] and ident < self.clave[1]:
            return
        self.cancelar()
        self.clave = clave
        self.pendiente = ident
        self.vence = t + self.plazo
        self.sello_min = self._ros_ahora()
        self.lectura = Lectura(self.segmentador, self.perfil, self.localizador)
        self.lectura.solicitar(ident, t, sello_min=self.sello_min)
        self.ultimo_motivo = self.lectura.motivo

    def cancelar(self, sesion=None):
        if sesion is not None and self.clave is not None and sesion != self.clave[0]:
            return
        # Se descarta el objeto de lectura. Si un cuadro ya estaba en curso,
        # sus resultados quedan aislados y se drenan antes de aceptar otro.
        self.lectura = None
        self.pendiente = None
        self.resultado = None
        self.reenviar = False

    def _imagen(self, msg):
        if self.lectura is None or self.trabajo is not None:
            return
        if self.reproduccion and msg.header.frame_id != marco_reproduccion(*self.clave):
            return
        sello = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        edad = self._ros_ahora() - sello
        instante = time.monotonic()
        if instante >= self.vence or sello <= self.sello_min or not 0 <= edad <= self.edad_maxima:
            return
        futuro = self.worker.submit(_procesar, self.lectura, msg, sello, instante)
        self.trabajo = (self.lectura, msg, futuro)

    def _publicar_evidencia(self, msg, bgr, lectura):
        if self.pub_img.get_subscription_count() == 0:
            return
        bgr = bgr.copy()
        alto, ancho = bgr.shape[:2]
        x0, y0, x1, y1 = self.perfil['segmentacion'].get('roi_xyxy_relativa', (0, 0, 1, 1))
        cv2.rectangle(bgr, (int(x0 * ancho), int(y0 * alto)),
                      (min(ancho - 1, int(x1 * ancho)), min(alto - 1, int(y1 * alto))),
                      (230, 170, 40), 1)
        if lectura.referencia is not None:
            mascara, _ = lectura.referencia
            contornos = cv2.findContours(mascara.astype('uint8'), cv2.RETR_EXTERNAL,
                                         cv2.CHAIN_APPROX_SIMPLE)[0]
            cv2.drawContours(bgr, contornos, -1, (200, 170, 255), 1)
        ult = lectura.mediciones[-1] if lectura.mediciones else None
        if ult is not None and ult.mascara_util is not None:
            utiles = ult.mascara_util != 0
            bgr[utiles] = (0.76 * bgr[utiles] + 0.24 * np.array([40, 230, 100])).astype('uint8')
            contornos = cv2.findContours(ult.mascara_util.astype('uint8'), cv2.RETR_EXTERNAL,
                                         cv2.CHAIN_APPROX_SIMPLE)[0]
            cv2.drawContours(bgr, contornos, -1, (40, 230, 100), 1)
        centroide = (lectura.resultado or {}).get('centroide_px')
        if centroide is not None:
            centro = tuple(round(v) for v in centroide)
            cv2.drawMarker(bgr, centro, (0, 150, 240), cv2.MARKER_CROSS, 16, 2)
        leyenda = str(lectura.motivo or 'midiendo')
        if ult is not None and ult.l_mediana is not None:
            leyenda += f' | L* {ult.l_mediana:.1f} | util {ult.fraccion_util:.0%}'
        cv2.putText(bgr, leyenda, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .48, (60, 235, 110), 1)
        self.pub_img.publish(codificar(bgr, msg.header.stamp, msg.header.frame_id))

    def _diagnostico(self, motivo, resultado, lectura=None):
        ult = lectura.mediciones[-1] if lectura is not None and lectura.mediciones else None
        datos = {
            'id': self.clave[1],
            'sesion': self.clave[0],
            'metodo': self.perfil['segmentacion']['metodo'],
            'version_perfil': self.perfil.get('version', 'sin versión'),
            'cuadros_evaluados': len(lectura.mediciones) if lectura is not None else 0,
            'L_mediana': ult.l_mediana if ult is not None else '',
            'fraccion_util': ult.fraccion_util if ult is not None else '',
            'resultado': resultado,
            'latencia_ms': round(1000 * (time.monotonic() - self.vence + self.plazo), 1),
        }
        reporte = DiagnosticStatus(
            level=DiagnosticStatus.WARN if resultado == 'no_seguro' else DiagnosticStatus.OK,
            name='irb120_vision: lectura CW',
            hardware_id='cw',
            message=str(motivo),
            values=[KeyValue(key=k, value=str(v)) for k, v in datos.items()],
        )
        diag = DiagnosticArray(status=[reporte])
        diag.header.stamp = self.nodo.get_clock().now().to_msg()
        self.pub_diag.publish(diag)

    def _contestar(self, resultado, motivo, lectura=None):
        self._diagnostico(motivo, resultado['resultado'], lectura)
        self.resultado = {**resultado, 'sesion': self.clave[0]}
        self.lectura = None
        self.pendiente = None
        return self.resultado

    def _fallar(self, motivo):
        return self._contestar({'id': self.pendiente, 'resultado': 'no_seguro',
                                'confianza': 0., 'fuente': self.nombre}, motivo)

    def consultar(self, t):
        if self.trabajo is not None:
            lectura, msg, futuro = self.trabajo
            if futuro.done():
                self.trabajo = None
                if lectura is self.lectura:
                    try:
                        bgr, resultado = futuro.result()
                        self.ultimo_motivo = lectura.motivo
                        self._publicar_evidencia(msg, bgr, lectura)
                    except (ValueError, RuntimeError, cv2.error) as exc:
                        return self._fallar(f'Error de procesamiento: {exc}')
                    if resultado is not None and t < self.vence:
                        return self._contestar(resultado, lectura.motivo, lectura)
        if self.lectura is not None and t >= self.vence:
            # El motivo se toma solo de cuadros cuyo procesamiento ya terminó.
            return self._fallar(f'plazo_vencido: {self.ultimo_motivo}')
        if self.reenviar:
            self.reenviar = False
            return self.resultado
        return None

    def cerrar(self):
        self.cancelar()
        self.nodo.destroy_subscription(self.sub)
        self.nodo.destroy_publisher(self.pub_diag)
        self.nodo.destroy_publisher(self.pub_img)
        self.worker.shutdown(wait=False, cancel_futures=True)
