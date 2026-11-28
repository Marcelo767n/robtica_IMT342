"""Fuentes de color: cada una recibe `solicitar(id, t)` y contesta con `consultar(t)` → dict o None. Sin ROS."""
import logging
import random

from irb120_control.celda_profinet.color.decision import NO_SEGURO, decidir

LOG = logging.getLogger('irb120_color')
VALIDOS = ('negro', 'blanco', 'no_seguro')


def respuesta(ident, resultado, confianza, fuente):
    return {'id': ident, 'resultado': resultado, 'confianza': round(float(confianza), 3), 'fuente': fuente}


class Base:
    nombre = ''

    def __init__(self):
        self.pendiente, self.t_solicitud = None, 0.

    def solicitar(self, ident, t):
        if ident != self.pendiente:
            self.pendiente, self.t_solicitud = ident, t       # la misma solicitud repetida no reinicia nada

    def consultar(self, t):
        return None

    def _contestar(self, resultado, confianza):
        ident, self.pendiente = self.pendiente, None
        return respuesta(ident, resultado, confianza, self.nombre)


class Manual(Base):
    """Contesta con el último color pulsado por el operador DESPUÉS de la solicitud. Sin pulsación: no contesta
    y la celda agota t_lectura_max (resultado no seguro)."""
    nombre = 'manual'

    def __init__(self):
        super().__init__()
        self.ultimo = None          # (resultado, instante)

    def recibir_manual(self, resultado, t):
        if resultado in VALIDOS:
            self.ultimo = (resultado, t)

    def consultar(self, t):
        if self.pendiente is not None and self.ultimo and self.ultimo[1] >= self.t_solicitud:
            return self._contestar(self.ultimo[0], 1.)
        return None


class Simulado(Base):
    nombre = 'simulado'

    def __init__(self, secuencia=(), semilla=1, retardo_s=1.):
        super().__init__()
        self.secuencia, self.retardo_s, self.i = [c for c in secuencia if c in VALIDOS], retardo_s, 0
        self.azar = random.Random(semilla)

    def consultar(self, t):
        if self.pendiente is None or t - self.t_solicitud < self.retardo_s:
            return None
        if self.secuencia:
            resultado, self.i = self.secuencia[self.i % len(self.secuencia)], self.i + 1
        else:
            resultado = self.azar.choice(VALIDOS)
        return self._contestar(resultado, 1. if resultado != NO_SEGURO else .3)


class Camara(Base):
    """Luminancia/HSV medias de una región de una cámara V4L2 (OpenCV opcional)."""
    nombre = 'camara'

    def __init__(self, p, cv2=None):
        super().__init__()
        self.p = p
        if cv2 is None:
            try:
                import cv2
            except ImportError:
                cv2 = None
                LOG.error('OpenCV (cv2) no está instalado: la fuente «camara» contestará siempre no_seguro.')
        self.cv2 = cv2

    def medir(self):
        """(luminancia, saturación) medias de la región, o (None, None) si no se pudo leer la cámara."""
        cv2, p = self.cv2, self.p
        captura = cv2.VideoCapture(p['dispositivo'])
        try:
            if not captura.isOpened():
                LOG.error('No se pudo abrir la cámara %s.', p['dispositivo'])
                return None, None
            cuadros = []
            for _ in range(int(p['fotogramas'])):
                ok, cuadro = captura.read()
                if ok:
                    cuadros.append(cuadro)
            if not cuadros:
                return None, None
        finally:
            captura.release()
        cuadro = cuadros[-1]
        alto, ancho = cuadro.shape[:2]
        x0, y0, x1, y1 = p['roi']
        zona = cuadro[int(y0 * alto):max(int(y1 * alto), int(y0 * alto) + 1),
                      int(x0 * ancho):max(int(x1 * ancho), int(x0 * ancho) + 1)]
        hsv = cv2.cvtColor(zona, cv2.COLOR_BGR2HSV)
        return float(hsv[:, :, 2].mean()), float(hsv[:, :, 1].mean())

    def consultar(self, t):
        if self.pendiente is None:
            return None
        if self.cv2 is None:
            return self._contestar(NO_SEGURO, 0.)
        try:
            luminancia, saturacion = self.medir()
            resultado, confianza = decidir(luminancia, saturacion, self.p)
        except Exception as exc:
            LOG.error('Fallo al leer la cámara: %s', exc)
            resultado, confianza = NO_SEGURO, 0.
        return self._contestar(resultado, confianza)


def crear(nombre, cfg_color):
    if nombre == 'manual':
        return Manual()
    if nombre == 'simulado':
        s = cfg_color['simulado']
        return Simulado(s.get('secuencia') or (), s.get('semilla', 1), s.get('retardo_s', 1.))
    if nombre == 'camara':
        return Camara(cfg_color['camara'])
    raise ValueError(f'fuente de color desconocida: {nombre}')
