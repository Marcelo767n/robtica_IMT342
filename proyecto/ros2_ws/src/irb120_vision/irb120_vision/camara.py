"""Captura física V4L2 con comprobación de controles al abrir."""
import fcntl
import math
import os
import struct

import cv2

# VIDIOC_G_CTRL y VIDIOC_S_CTRL operan sobre struct v4l2_control (id y valor).
OBTENER_CONTROL = 0xC008561B
FIJAR_CONTROL = 0xC008561C
CONTROLES_NATIVOS = {
    'exposicion_auto': 0x009A0901,
    'ganancia_auto': 0x00980912,
    'balance_auto': 0x0098090C,
    'exposicion': 0x00980911,
    'ganancia': 0x00980913,
}


def aplicar_controles_nativos(dispositivo, valores):
    try:
        fd = os.open(dispositivo, os.O_RDWR | os.O_NONBLOCK)
    except OSError as exc:
        raise RuntimeError(f'No se pudieron abrir los controles de {dispositivo}: {exc.strerror}') from exc
    try:
        for nombre, control in CONTROLES_NATIVOS.items():
            valor = valores[nombre]
            try:
                fcntl.ioctl(fd, FIJAR_CONTROL, struct.pack('Ii', control, valor))
                respuesta = fcntl.ioctl(fd, OBTENER_CONTROL, struct.pack('Ii', control, 0))
            except OSError as exc:
                raise RuntimeError(f'Falló el control V4L2 {nombre}: {exc.strerror}') from exc
            real = struct.unpack('Ii', respuesta)[1]
            if real != valor:
                raise RuntimeError(f'Control V4L2 {nombre}: solicitado {valor}, leído {real}')
    finally:
        os.close(fd)


class CamaraV4L2:
    def __init__(self, perfil):
        self.dispositivo = perfil.get('dispositivo')
        if (type(self.dispositivo) is not str or not self.dispositivo.startswith('/dev/')):
            raise ValueError('captura.dispositivo requiere una ruta persistente en /dev')
        resolucion = perfil.get('resolucion_px')
        if (not isinstance(resolucion, list) or len(resolucion) != 2
                or any(type(x) is not int or x <= 0 for x in resolucion)):
            raise ValueError('captura.resolucion_px requiere ancho y alto enteros positivos')
        self.resolucion = tuple(resolucion)
        self.nativos = perfil.get('controles_v4l2')
        if self.nativos is None:
            for nombre in ('exposicion_modo_manual', 'exposicion_manual', 'ganancia', 'balance_blancos_k'):
                valor = perfil.get(nombre)
                if type(valor) not in (int, float) or not math.isfinite(valor):
                    raise ValueError(f'captura.{nombre} requiere un valor numérico del driver')
        elif (not isinstance(self.nativos, dict) or set(self.nativos) != set(CONTROLES_NATIVOS)
              or any(type(v) is not int or not 0 <= v < 2**31 for v in self.nativos.values())
              or self.nativos['exposicion_auto'] != 1
              or any(self.nativos[k] != 0 for k in ('ganancia_auto', 'balance_auto'))):
            raise ValueError('controles_v4l2 exige exposición y ganancia nativas y desactivar los tres automatismos')
        self.controles = (
            (cv2.CAP_PROP_FRAME_WIDTH, 'ancho', resolucion[0], 0),
            (cv2.CAP_PROP_FRAME_HEIGHT, 'alto', resolucion[1], 0),
            (cv2.CAP_PROP_FPS, 'fps', perfil['fps'], 0.1),
        )
        if self.nativos is None:
            self.controles += (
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
                if self.nativos is not None:
                    # Verifica los controles con el sensor en marcha. Algunos drivers
                    # devuelven el valor en caché antes de iniciar el flujo.
                    if not self.captura.read()[0]:
                        raise RuntimeError('No se pudo iniciar el flujo de la cámara')
                    aplicar_controles_nativos(self.dispositivo, self.nativos)
                    self.efectivos.update(self.nativos)
            except (RuntimeError, OSError, cv2.error):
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
