"""Máquina de estados del lado robot de la celda (docs/CELDA_PROFINET.md §3 y §5). Sin ROS, por tics.

Cada `tick(Entrada)` devuelve una `Salida`: bits RB_*, Pinza, órdenes para el brazo (formato de
/irb120/panel/orden), solicitudes de color y el diccionario de estado. El reloj viene en `Entrada.t`."""
from collections import deque
from dataclasses import dataclass, field
import itertools

from irb120_control.celda_profinet import zona as modulo_zona
from irb120_control.celda_profinet.secuencias import Secuencia
from irb120_control.celda_profinet.senales import (BITS_RESULTADO, PLC_SENALES, RB_SENALES, RESULTADOS,
                                                   nivel, resultado_valido, vacias)

FASES = ('deshabilitada', 'espera_caja', 'lectura', 'resultado', 'borrado', 'retiro', 'emergencia', 'falla',
         'sin_enlace')
MODOS_AUTO = ('AUTO', 'SIMULADO')
REPETIR_S = 1.        # reenvío de la solicitud de color y de «cancelar» mientras el brazo siga ocupado
CANCELAR_VENTANA_S = 5.


@dataclass
class Entrada:
    t: float
    plc: dict = field(default_factory=dict)       # {"PLC_…": 0/1}
    enlace: bool = True                           # el transporte con el PLC está vivo
    robot: dict | None = None                     # /irb120/panel/estado
    robot_edad: float | None = None               # segundos desde que llegó
    q: list | None = None                         # postura medida [°]
    q_edad: float | None = None
    color: dict | None = None                     # {"id", "resultado", "confianza", "fuente"}


@dataclass
class Salida:
    rb: dict
    pinza: int | None
    ordenes: list
    color_solicitudes: list
    estado: dict


class Maquina:
    def __init__(self, cfg, archivo_de=lambda n: None, fk=modulo_zona.puntos_fk):
        t = cfg['tiempos']
        self.t_lectura, self.t_ack, self.retardo = t['t_lectura_max_s'], t['t_ack_max_s'], t['retiro_retardo_s']
        self.edad_medida, self.edad_estado, self.t_paso = t['edad_medida_max_s'], t['edad_estado_max_s'], t['t_paso_max_s']
        self.cajas, self.margen = cfg['zona']['cajas'], cfg['zona']['margen_m']
        self.zona_pendiente = cfg['zona'].get('pendiente_medir', False)
        self.posturas, self.pasos_lectura, self.pasos_retiro = cfg['posturas'], cfg['lectura'], cfg['retiro']
        self.archivo_de, self.fk = archivo_de, fk
        self._ids, self._ids_color = itertools.count(700000), itertools.count(1)
        self.habilitada = bool(cfg['habilitar_al_inicio'])
        self.fase = 'espera_caja' if self.habilitada else 'deshabilitada'
        self.detalle, self.falla, self._previa = '', '', None
        self.rb, self.pinza, self.plc = vacias(RB_SENALES), None, vacias(PLC_SENALES)
        self.ciclico, self.ultimo_resultado = False, None
        self.contadores = {'negras': 0, 'blancas': 0, 'no_seguras': 0, 'retiros': 0}
        self.seq, self.log = None, deque(maxlen=200)
        self._prev_caja, self._t_fase, self._t_cancel, self._cancelando_hasta = None, 0., -1e9, -1e9
        self._color_id, self._color_pedido, self._t_solicitud = None, False, -1e9
        self._ordenes, self._solicitudes, self._pendiente_log = [], [], []
        self._info, self._fuera_detalle = {}, []
        self._t, self._robot, self._enlace, self._respondido = 0., None, True, False

    # ---------- mandos del operador (RViz) ----------
    def habilitar(self):
        self.habilitada = True

    def deshabilitar(self):
        self.habilitada = False

    def acusar(self):
        """Borra la falla. Con emergencia aún activa pasa a «emergencia»; si no, vuelve a esperar caja."""
        if self.fase != 'falla':
            return
        self.falla = ''
        self._ir('emergencia' if self.plc['PLC_Emergencia'] else self._reposo(), 'Falla acusada por el operador.')

    def tomar_log(self):
        salida, self._pendiente_log = self._pendiente_log, []
        return salida

    # ---------- utilidades ----------
    def _decir(self, texto):
        self.log.append(texto)
        self._pendiente_log.append(texto)

    def _reposo(self):
        return 'espera_caja' if self.habilitada else 'deshabilitada'

    def _ir(self, fase, detalle=''):
        self.fase, self.detalle, self._t_fase = fase, detalle, self._t
        if detalle:
            self._decir(f'Fase «{fase}»: {detalle}')

    def _limpiar_bits(self, retiro=True):
        for n in BITS_RESULTADO:
            self.rb[n] = 0
        if retiro:
            self.rb['RB_RetiroCompleto'] = 0

    def _cancelar(self, arrancando=True):
        """Aborta la secuencia y pide «cancelar» al brazo si se está moviendo."""
        if self.seq is not None:
            self.seq.abortar()
        if arrancando:
            self._cancelando_hasta = self._t + CANCELAR_VENTANA_S
        self._repetir_cancelar()

    def _repetir_cancelar(self):
        ocupado = bool((self._robot or {}).get('ocupado'))
        activa = self.seq is not None and self.seq.activa
        if (ocupado or activa) and self._t < self._cancelando_hasta and self._t - self._t_cancel >= REPETIR_S:
            self._t_cancel = self._t
            self._ordenes.append({'id': next(self._ids), 'accion': 'cancelar'})

    def _fallar(self, texto):
        self.falla = texto
        self._limpiar_bits()
        self._cancelar()
        self._ir('falla', texto)

    # ---------- listo y zona ----------
    def _motivos(self):
        m, r, i = [], self._robot, self._info
        if not self.habilitada:
            m.append('celda deshabilitada desde RViz')
        if not self._enlace:
            m.append('sin enlace con el PLC')
        if not i['fresco']:
            m.append('sin estado reciente del brazo')
        elif not i['conectado']:
            m.append('el brazo no tiene lectura del robot')
        else:
            if i['modo'] is not None and i['modo'] not in MODOS_AUTO and not i['simulado']:
                m.append(f"controlador en modo {i['modo']}: se necesita AUTO")
            if i['motores'] is not None and i['motores'] != 'motoron':
                m.append(f"motores {i['motores']}: se necesita motoron")
            if i['rapid'] is not None and i['rapid'] != 'running':
                m.append(f"RAPID {i['rapid']}: se necesita running")
            if r.get('servidor_activo') is False:
                m.append('el servidor RAPID del brazo no está activo')
        if self.falla or self.fase == 'falla':
            m.append(f'falla pendiente: {self.falla}')
        if self.plc['PLC_Emergencia']:
            m.append('emergencia del PLC')
        return m

    def _fuera_de_zona(self, e):
        if not self.habilitada or self.fase == 'retiro':
            return 0
        if self.fase == 'lectura' and self.pasos_lectura:
            return 0
        if e.q is None or e.q_edad is None or e.q_edad > self.edad_medida:
            return 0
        try:
            fuera, self._fuera_detalle = modulo_zona.fuera_de_zona(e.q, self.cajas, self.margen, self.fk)
        except Exception as exc:   # un fallo del cálculo nunca declara «fuera»
            self._fuera_detalle = [f'error de cinemática: {exc}']
            return 0
        return int(fuera)

    # ---------- tic ----------
    def tick(self, e):
        self._t = e.t
        self._ordenes, self._solicitudes = [], []
        self._robot = e.robot if isinstance(e.robot, dict) else None
        self._enlace = bool(e.enlace)
        self._info = self._leer_robot(e)
        if self._enlace:
            self.plc = {n: nivel(e.plc.get(n, 0)) for n in PLC_SENALES}
        caja = self.plc['PLC_CajaEnLectura']
        if self._enlace and self._prev_caja == 0 and caja == 1:
            self.rb['RB_RetiroCompleto'] = 0              # flanco de subida de PLC_CajaEnLectura
        if self._enlace:
            self._prev_caja = caja

        if not self._enlace:
            self._perder_enlace()
        else:
            if self.fase == 'sin_enlace':
                self._recuperar_enlace()
            self._mando_habilitar()
            if self.plc['PLC_Emergencia']:
                self._emergencia()
            elif self.fase == 'emergencia':
                self._ir(self._reposo(), 'Emergencia liberada.')
            getattr(self, '_fase_' + self.fase)(e)
        self._repetir_cancelar()

        motivos = self._motivos()
        self.rb['RB_Listo'] = int(not motivos)
        self.rb['RB_FueraDeZona'] = self._fuera_de_zona(e)
        assert sum(self.rb[n] for n in BITS_RESULTADO) <= 1
        if self.seq is not None and self.seq.pinza is not None:
            self.pinza = self.seq.pinza
        return Salida(dict(self.rb), self.pinza, self._ordenes, self._solicitudes, self._estado(motivos))

    def _leer_robot(self, e):
        r = self._robot
        fresco = r is not None and e.robot_edad is not None and e.robot_edad <= self.edad_estado
        r = r or {}
        return {'fresco': fresco, 'conectado': fresco and r.get('medido') is not None,
                'modo': r.get('modo'), 'motores': r.get('motores'), 'rapid': r.get('rapid'),
                'ocupado': bool(r.get('ocupado')), 'simulado': bool(r.get('simulado')),
                'trayectoria': (r.get('trayectoria') or {}).get('fase')}

    def _mando_habilitar(self):
        if not self.habilitada and self.fase not in ('deshabilitada', 'falla', 'emergencia'):
            if self.fase == 'retiro':
                self._fallar('Celda deshabilitada durante el retiro: retirar la caja a mano y acusar.')
            else:
                self._cancelar()
                self._limpiar_bits()
                self._ir('deshabilitada', 'Celda deshabilitada desde RViz.')
        elif self.habilitada and self.fase == 'deshabilitada':
            self._ir('espera_caja', 'Celda habilitada.')

    # ---------- enlace y emergencia ----------
    def _perder_enlace(self):
        if self.fase == 'sin_enlace':
            return
        self._previa = self.fase
        self._cancelar()
        self._ir('sin_enlace', 'Enlace con el PLC perdido: el brazo se cancela y las salidas quedan como están.')

    def _recuperar_enlace(self):
        previa, self._previa = self._previa, None
        self._limpiar_bits(retiro=False)
        self.seq = None
        if previa == 'retiro':
            self._fallar('Enlace perdido durante el retiro: retirar la caja a mano y acusar.')
        elif self.falla or previa == 'falla':
            self._ir('falla', self.falla or 'Falla pendiente.')
        else:
            self._ir(self._reposo(), 'Enlace recuperado.')

    def _emergencia(self):
        if self.fase in ('emergencia', 'deshabilitada'):
            self._limpiar_bits()
            return
        self.ciclico = False
        if self.fase == 'retiro':
            self._fallar('Emergencia durante el retiro: retirar la caja a mano y acusar.')
        elif self.fase == 'falla':
            self._limpiar_bits()
        else:
            self._cancelar()
            self._limpiar_bits()
            self._ir('emergencia', 'PLC_Emergencia = 1: movimiento cancelado y resultados borrados.')

    # ---------- fases ----------
    def _fase_deshabilitada(self, e):
        self._limpiar_bits()

    def _fase_emergencia(self, e):
        pass

    def _fase_falla(self, e):
        pass

    def _fase_sin_enlace(self, e):
        pass

    def _fase_espera_caja(self, e):
        # Por nivel, pero nunca con un PLC_ResultadoRecibido viejo aún activo (sería un ciclo a medio cerrar)
        if self.plc['PLC_CajaEnLectura'] and not self.plc['PLC_ResultadoRecibido'] and not self._motivos():
            self._iniciar_lectura(e)

    def _iniciar_lectura(self, e):
        self.ciclico = bool(self.plc['PLC_ModoCiclico'])          # latched en el instante de la lectura
        self.rb['RB_RetiroCompleto'] = 0
        self._color_id, self._color_pedido, self._respondido = next(self._ids_color), False, False
        self._t_solicitud = -1e9
        self.seq = Secuencia(self.pasos_lectura, self.archivo_de, self.posturas, lambda: next(self._ids), self.t_paso)
        self.seq.iniciar(e.t)
        self._ir('lectura', f'Caja en lectura (modo cíclico: {"sí" if self.ciclico else "no"}).')

    def _fase_lectura(self, e):
        if not self.plc['PLC_CajaEnLectura']:
            self._cancelar()
            self._ir('espera_caja', 'La caja salió de la lectura antes de dar resultado.')
            return
        self._ordenes += self.seq.avanzar(e.t, self._robot)
        if self.seq.estado == 'error':
            return self._resultado('no_seguro', f'Falla en la secuencia de lectura: {self.seq.error}')
        if self.seq.estado == 'terminada' and not self._color_pedido:
            self._color_pedido = True
        if self._color_pedido and e.t - self._t_solicitud >= REPETIR_S:
            self._t_solicitud = e.t
            self._solicitudes.append({'id': self._color_id})
        c = e.color
        if self._color_pedido and isinstance(c, dict) and c.get('id') == self._color_id:
            r = c.get('resultado')
            return self._resultado(r if r in RESULTADOS else 'no_seguro',
                                   f'Color «{r}» de la fuente {c.get("fuente")} (confianza {c.get("confianza")}).')
        if e.t - self._t_fase >= self.t_lectura:
            self._resultado('no_seguro', f'La fuente de color no contestó en {self.t_lectura:g} s.')

    def _resultado(self, res, detalle):
        self._limpiar_bits(retiro=False)
        self.rb[RESULTADOS[res]] = 1
        assert resultado_valido(self.rb)
        self.ultimo_resultado = res
        self.contadores[{'negro': 'negras', 'blanco': 'blancas', 'no_seguro': 'no_seguras'}[res]] += 1
        self._ir('resultado', detalle)

    def _fase_resultado(self, e):
        if self.plc['PLC_ResultadoRecibido']:
            self._limpiar_bits(retiro=False)                      # paso 4: el robot borra el resultado
            self._ir('borrado', 'PLC_ResultadoRecibido = 1: resultado borrado.')
        elif e.t - self._t_fase > self.t_ack:
            self._fallar(f'PLC_ResultadoRecibido no llegó en {self.t_ack:g} s.')

    def _fase_borrado(self, e):
        if not self.plc['PLC_ResultadoRecibido']:
            if self.ultimo_resultado == 'negro' and not self.ciclico:
                self.seq = Secuencia(self.pasos_retiro, self.archivo_de, self.posturas, lambda: next(self._ids),
                                     self.t_paso)
                self._ir('retiro', 'Caja negra: retiro (RB_FueraDeZona = 0 antes de mover).')
            else:
                self._ir('espera_caja', 'Ciclo terminado' + (' (modo cíclico: sin retiro).' if self.ciclico else '.'))
        elif e.t - self._t_fase > self.t_ack:
            self._fallar(f'PLC_ResultadoRecibido no bajó en {self.t_ack:g} s.')

    def _fase_retiro(self, e):
        if e.t - self._t_fase < self.retardo:
            return                                                # deja tiempo a que RB_FueraDeZona = 0 llegue al PLC
        if self.seq.estado == 'inactiva':
            self.seq.iniciar(e.t)
        self._ordenes += self.seq.avanzar(e.t, self._robot)
        if self.seq.estado == 'terminada':
            self.rb['RB_RetiroCompleto'] = 1
            self.contadores['retiros'] += 1
            self._ir('espera_caja', 'Retiro completo: RB_RetiroCompleto se mantiene hasta la próxima caja.')
        elif self.seq.estado in ('error', 'abortada'):
            self._fallar(f'Falla en el retiro: {self.seq.error}')

    # ---------- estado ----------
    def _estado(self, motivos):
        i = self._info
        return {'fase': self.fase, 'detalle': self.detalle, 'habilitada': self.habilitada,
                'listo': not motivos, 'motivos_no_listo': motivos,
                'fuera_de_zona': bool(self.rb['RB_FueraDeZona']), 'zona_pendiente_medir': self.zona_pendiente,
                'puntos_en_zona': list(self._fuera_detalle),
                'plc': dict(self.plc), 'rb': dict(self.rb), 'pinza': self.pinza,
                'robot': {'conectado': i['conectado'], 'modo': i['modo'], 'motores': i['motores'],
                          'rapid': i['rapid'], 'ocupado': i['ocupado'], 'trayectoria': i['trayectoria']},
                'ultimo_resultado': self.ultimo_resultado, 'ciclico': self.ciclico,
                'contadores': dict(self.contadores), 'falla': self.falla, 'enlace': self._enlace}
