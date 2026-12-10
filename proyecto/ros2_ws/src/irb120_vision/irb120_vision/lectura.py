"""Lectura por identificación, con reloj y cuadros inyectados; sin ROS."""
import math
import cv2
import numpy as np
from .fotometria import medir
from .segmentacion import validar_parametros


class Lectura:
    def __init__(self, segmentador, config, localizador=None, *, guardar_posicion=False):
        self.segmentador = segmentador
        self.localizador = localizador
        self.lp = config['lectura']
        self.fp = config['fotometria']
        self.guardar_posicion = guardar_posicion
        validar_parametros('lectura', self.lp)
        validar_parametros('fotometria', self.fp)
        n, votos = int(self.lp['cuadros']), int(self.lp['votos_minimos'])
        if n < 1 or votos <= n // 2 or votos > n or self.lp['plazo_local_s'] <= 0:
            raise ValueError('configuración de lectura inválida')
        self.cancelar()

    def cancelar(self):
        self.ident = None
        self.inicio = None
        self.ultimo_sello = None
        self.referencia = None
        self.mediciones = []
        self.muestras_tapa = []
        self.resultado = None
        self.motivo = 'cancelado'

    def solicitar(self, ident, t, sello_min=None):
        if not isinstance(ident, int) or isinstance(ident, bool) or not math.isfinite(t):
            raise ValueError('solicitud inválida')
        if ident == self.ident:
            return
        self.cancelar()
        self.ident, self.inicio, self.ultimo_sello = ident, t, sello_min
        self.motivo = 'esperando_cuadros'

    def _terminar(self, resultado, confianza, motivo):
        self.motivo = motivo
        self.resultado = {'id': self.ident, 'resultado': resultado, 'confianza': round(confianza, 3), 'fuente': 'camara'}
        return self.resultado

    def consultar(self, t):
        if self.ident is None:
            return None
        if self.resultado is None and t - self.inicio >= self.lp['plazo_local_s']:
            self._terminar('no_seguro', 0., 'plazo_vencido')
        return self.resultado

    def agregar(self, bgr, sello, t):
        if self.ident is None or self.consultar(t) is not None:
            return
        if not math.isfinite(sello) or (self.ultimo_sello is not None and sello <= self.ultimo_sello):
            self.motivo = 'cuadro_duplicado_o_antiguo'
            return
        self.ultimo_sello = sello
        seg = self.segmentador.segmentar(bgr)
        if seg.motivo != 'ok':
            self.mediciones.clear()
            self.muestras_tapa.clear()
            self.referencia = None
            self.motivo = seg.motivo
            return
        mask = seg.mascara != 0
        ys, xs = np.where(mask)
        centro = np.array([xs.mean(), ys.mean()])
        if self.referencia is not None:
            anterior, centro_anterior = self.referencia
            union = np.logical_or(mask, anterior).sum()
            iou = np.logical_and(mask, anterior).sum() / union if union else 0.
            desplazamiento = np.linalg.norm(centro-centro_anterior)
            if iou < self.lp['iou_estabilidad_min'] or desplazamiento > self.lp['desplazamiento_max_px']:
                self.mediciones.clear()
                self.muestras_tapa.clear()
                self.referencia = (mask, centro)
                self.motivo = 'movimiento'
                return
        if self.referencia is None:
            self.referencia = (mask, centro)
        medicion = medir(bgr, seg.mascara, self.fp)
        self.mediciones.append(medicion)
        if self.guardar_posicion and medicion.resultado in ('negro', 'blanco'):
            self.muestras_tapa.append((seg.mascara, centro, sello))
        self.motivo = medicion.motivo
        if len(self.mediciones) < self.lp['cuadros']:
            return
        negros = [m for m in self.mediciones if m.resultado == 'negro']
        blancos = [m for m in self.mediciones if m.resultado == 'blanco']
        # Resultados opuestos en una ventana invalidan la lectura.
        if negros and blancos:
            self._terminar('no_seguro', 0., 'votos_incompatibles')
        else:
            elegidos = negros or blancos
            if len(elegidos) >= self.lp['votos_minimos']:
                self._terminar(elegidos[0].resultado, float(np.mean([m.confianza for m in elegidos])), 'ok')
            else:
                self._terminar('no_seguro', 0., 'votos_insuficientes')
        self.resultado['centroide_px'] = centro.tolist()
        if self.localizador is not None:
            try:
                self.resultado['tapa'] = self.localizador.medir(seg.mascara)
            except (ValueError, cv2.error) as exc:
                self.resultado['motivo_geometria'] = str(exc)
