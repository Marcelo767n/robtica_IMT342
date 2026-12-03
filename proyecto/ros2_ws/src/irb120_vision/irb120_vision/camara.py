"""Captura física V4L2 con comprobación de controles al abrir."""
import math

import cv2

class CamaraV4L2:
    def __init__(self, perfil):
        self.dispositivo = perfil.get('dispositivo')
        if (type(self.dispositivo) is not str or not self.dispositivo.startswith('/dev/')):
            raise ValueError('captura.dispositivo requiere una ruta persistente en /dev')
        resolucion = perfil.get('resolucion_px')
        if (not isinstance(resolucion, list) or len(resolucion) != 2
                or any(type(x) is not int or x <= 0 for x in resolucion)):
            raise ValueError('captura.resolucion_px requiere ancho y alto enteros positivos')
        for nombre in ('exposicion_modo_manual', 'exposicion_manual', 'ganancia', 'balance_blancos_k'):
            valor = perfil.get(nombre)
            if type(valor) not in (int, float) or not math.isfinite(valor):
                raise ValueError(f'captura.{nombre} requiere un valor numérico del driver')
        self.resolucion = tuple(resolucion)
        self.controles = (
            (cv2.CAP_PROP_FRAME_WIDTH, 'ancho', resolucion[0], 0),
            (cv2.CAP_PROP_FRAME_HEIGHT, 'alto', resolucion[1], 0),
            (cv2.CAP_PROP_FPS, 'fps', perfil['fps'], 0.1),
            (cv2.CAP_PROP_AUTO_EXPOSURE, 'exposición manual V4L2', perfil['exposicion_modo_manual'], 0.001),
            (cv2.CAP_PROP_AUTO_WB, 'balance de blancos manual', 0, 0),
            (cv2.CAP_PROP_EXPOSURE, 'exposición', perfil['exposicion_manual'], 0.01),
            (cv2.CAP_PROP_GAIN, 'ganancia', perfil['ganancia'], 0.01),
            (cv2.CAP_PROP_WB_TEMPERATURE, 'balance de blancos', perfil['balance_blancos_k'], 1),
        )
        ganancia_fija = perfil.get('ganancia_fija', False)
        balance_fijo = perfil.get('balance_blancos_fijo', False)
        if type(ganancia_fija) is not bool or type(balance_fijo) is not bool:
            raise ValueError('ganancia_fija y balance_blancos_fijo deben ser booleanos')
        self.solo_lectura = set()
        if ganancia_fija:
            self.solo_lectura.add(cv2.CAP_PROP_GAIN)
        if balance_fijo:
            self.solo_lectura.update({cv2.CAP_PROP_AUTO_WB, cv2.CAP_PROP_WB_TEMPERATURE})
        self.captura = None
        self.efectivos = {}

    def siguiente(self):
        if self.captura is None:
            self.captura = cv2.VideoCapture(self.dispositivo, cv2.CAP_V4L2)
            self.captura.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            try:
                if not self.captura.isOpened():
                    raise RuntimeError(f'no se pudo abrir {self.dispositivo}')
                for prop, nombre, valor, _ in self.controles:
                    if prop not in self.solo_lectura and not self.captura.set(prop, valor):
                        raise RuntimeError(f'la cámara rechazó {nombre}={valor}')
                self.efectivos.clear()
                for prop, nombre, valor, tol in self.controles:
                    real = self.captura.get(prop)
                    if not math.isclose(real, valor, rel_tol=0, abs_tol=tol):
                        raise RuntimeError(f'control {nombre}: solicitado {valor}, leído {real}')
                    self.efectivos[nombre] = real
            except (RuntimeError, cv2.error):
                self.cerrar()
                raise
        ok, imagen = self.captura.read()
        if not ok or imagen is None or imagen.shape != (*self.resolucion[::-1], 3):
            self.cerrar()
            raise RuntimeError('falló la lectura con la resolución BGR esperada')
        return imagen

    def cerrar(self):
        if self.captura is not None:
            self.captura.release()
            self.captura = None
