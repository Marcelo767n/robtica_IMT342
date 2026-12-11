"""Fuente de color «camara» que lee la visión del detector CW (`brazo vision cw`) por /irb120/vision/lectura.

La cámara tiene un solo dueño: el proceso `brazo vision cw`. Esta fuente NO abre la cámara: solo recibe sus lecturas
(`recibir(dict, t)`) y contesta a la celda con la interfaz de las otras fuentes (solicitar/consultar/cancelar/cerrar).
Pura: sin ROS, sin OpenCV, el reloj lo pone quien la llama.

Reglas (la seguridad manda: ante la duda, no_seguro):
- Tras `solicitar(id)` solo cuentan las lecturas que LLEGAN después de la solicitud y con `edad_s` < `edad_max_s`.
- negro / blanco: `lecturas_minimas` consecutivas con la misma decisión y `detenido` verdadero (y la cámara sin mover).
- no_seguro: `lecturas_minimas` consecutivas con decisión no_seguro; o, a `plazo_s` sin consenso, no_seguro con
  motivo (sin_camara, camara_movida, votos_mezclados, en_movimiento, sin_objeto).
- Una sola respuesta por id; el mismo id no reinicia; si repiten la solicitud ya contestada, se reenvía la respuesta."""
import math

from irb120_control.celda_profinet.color.fuentes import respuesta

PLAZO_S, LECTURAS_MINIMAS, EDAD_MAX_S = 4., 5, .5


def _numero(v):
    return type(v) in (int, float) and math.isfinite(v)


class FuenteCW:
    nombre = 'camara'

    def __init__(self, plazo_s=PLAZO_S, lecturas_minimas=LECTURAS_MINIMAS, edad_max_s=EDAD_MAX_S):
        if not _numero(plazo_s) or plazo_s <= 0 or type(lecturas_minimas) is not int or lecturas_minimas < 1:
            raise ValueError('FuenteCW: plazo_s > 0 y lecturas_minimas entero >= 1')
        self.plazo_s, self.minimas, self.edad_max_s = float(plazo_s), lecturas_minimas, float(edad_max_s)
        self.clave = None            # (sesion, id) de la solicitud actual o ya contestada
        self.pendiente = None        # id pendiente de respuesta (None si ya se contestó o se canceló)
        self.t_solicitud = 0.
        self.resultado = None        # respuesta ya dada para `clave` (se reenvía si repiten la solicitud)
        self.reenviar = False
        self.ultimo_motivo = ''
        self._reiniciar_conteo()

    def _reiniciar_conteo(self):
        self.racha_decision, self.racha, self.rachas_conf = None, 0, []
        self.vistas = self.frescas = 0
        self.vio_movida = self.vio_negro = self.vio_blanco = self.vio_detenida = self.vio_objeto = False
        self.ultimo_cuadro = None

    # ---------- interfaz común ----------
    def solicitar(self, ident, t, sesion=''):
        clave = (sesion, ident)
        if clave == self.clave:                       # la misma solicitud repetida no reinicia nada
            self.reenviar = self.resultado is not None
            return
        if self.clave is not None and sesion == self.clave[0] and ident < self.clave[1]:
            return                                    # una solicitud vieja no pisa a la actual
        self.clave, self.pendiente, self.t_solicitud = clave, ident, t
        self.resultado, self.reenviar, self.ultimo_motivo = None, False, ''
        self._reiniciar_conteo()

    def cancelar(self, sesion=None):
        if sesion is not None and self.clave is not None and sesion != self.clave[0]:
            return
        self.pendiente, self.resultado, self.reenviar = None, None, False

    def cerrar(self):
        self.cancelar()

    # ---------- lecturas ----------
    def recibir(self, lectura, t):
        """Una lectura de /irb120/vision/lectura llegada en el instante `t`."""
        if self.pendiente is None or not isinstance(lectura, dict) or t < self.t_solicitud:
            return
        self.vistas += 1
        edad = lectura.get('edad_s')
        if not _numero(edad) or edad < 0 or edad >= self.edad_max_s:
            self._romper_racha()                      # cámara muerta o sin cuadros nuevos
            return
        cuadro = lectura.get('cuadro')
        if cuadro is not None and cuadro == self.ultimo_cuadro:
            return                                    # el mismo cuadro dos veces no es un voto nuevo
        self.ultimo_cuadro = cuadro
        self.frescas += 1
        decision, clase = lectura.get('decision'), lectura.get('clase')
        self.vio_negro |= decision == 'negro' or clase == 'negro'
        self.vio_blanco |= decision == 'blanco' or clase == 'blanco'
        self.vio_objeto |= decision is not None or clase in ('negro', 'blanco', 'no_seguro', 'parcial')
        self.vio_detenida |= lectura.get('detenido') is True
        if lectura.get('camara_movida') is True:
            self.vio_movida = True
            return self._romper_racha()
        if decision not in ('negro', 'blanco', 'no_seguro') or (decision != 'no_seguro' and lectura.get('detenido') is not True):
            return self._romper_racha()
        if decision == self.racha_decision:
            self.racha += 1
        else:
            self.racha_decision, self.racha, self.rachas_conf = decision, 1, []
        conf = lectura.get('confianza')
        self.rachas_conf.append(float(conf) if _numero(conf) else 0.)

    def _romper_racha(self):
        self.racha_decision, self.racha, self.rachas_conf = None, 0, []

    def _motivo_plazo(self):
        if self.frescas == 0:
            return 'sin_camara'
        if self.vio_movida:
            return 'camara_movida'
        if self.vio_negro and self.vio_blanco:
            return 'votos_mezclados'
        if self.vio_objeto and not self.vio_detenida:
            return 'en_movimiento'
        return 'sin_objeto'

    def consultar(self, t):
        if self.pendiente is None:
            if self.reenviar and self.resultado is not None:
                self.reenviar = False
                return dict(self.resultado)
            return None
        if self.racha >= self.minimas:
            conf = sum(self.rachas_conf) / len(self.rachas_conf)
            self.ultimo_motivo = 'consenso' if self.racha_decision != 'no_seguro' else 'decision_no_segura'
            return self._contestar(self.racha_decision, conf)
        if t - self.t_solicitud >= self.plazo_s:
            self.ultimo_motivo = self._motivo_plazo()
            return self._contestar('no_seguro', 0.)
        return None

    def _contestar(self, resultado, confianza):
        ident, self.pendiente = self.pendiente, None
        r = respuesta(ident, resultado, confianza, self.nombre)
        r['motivo'] = self.ultimo_motivo
        self.resultado = dict(r)
        return r
