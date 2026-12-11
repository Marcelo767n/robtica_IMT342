"""Máquina de estados del lado robot de la celda (docs/CELDA_PROFINET.md §3 y §5). Sin ROS, por tics.

Cada `tick(Entrada)` devuelve una `Salida`: bits RB_*, Pinza, órdenes para el brazo (formato de
/irb120/panel/orden), solicitudes de color y el diccionario de estado. El reloj viene en `Entrada.t`."""
from collections import deque
from dataclasses import dataclass, field
import itertools

from irb120_control.celda_profinet import retiro_vision
from irb120_control.celda_profinet import zona as modulo_zona
from irb120_control.celda_profinet.retiro_vision import ErrorRetiro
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
    vision: dict | None = None                    # /irb120/vision/lectura (la última recibida)
    vision_edad: float | None = None              # segundos desde que llegó
    pinza: dict | None = None                     # /irb120/celda/pinza {"pedida","leida","ok","error",…}
    pinza_edad: float | None = None


@dataclass
class Salida:
    rb: dict
    pinza: int | None
    ordenes: list
    color_solicitudes: list
    estado: dict


class Maquina:
    def __init__(self, cfg, archivo_de=lambda n: None, fk=modulo_zona.puntos_fk, ik=retiro_vision.ik_panel):
        t = cfg['tiempos']
        self.t_pinza, self.edad_pinza, self.t_confirmar = t['t_pinza_s'], t['edad_pinza_max_s'], t['t_confirmar_max_s']
        self.confirmar, self.vr, self.ik = bool(cfg['retiro_confirmar']), cfg['vision_retiro'], ik
        self.pinza_configurada = bool(cfg['pinza'].get('senal'))
        self.objetivo, self.objetivo_motivo, self.plan = None, '', None
        self._vision, self._vision_edad, self._pinza_in = None, None, None
        self._espera_conf, self._confirmada = False, False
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

    def confirmar_retiro(self):
        """Confirmación del operador para UN retiro: solo vale si la máquina está esperándola ahora."""
        if self.fase == 'retiro' and self._espera_conf and not self._confirmada:
            self._confirmada = True
            self._decir('Retiro confirmado por el operador.')
            return True
        self._decir('«confirmar_retiro» ignorada: no hay un retiro esperando confirmación.')
        return False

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
        self._vision, self._vision_edad = e.vision, e.vision_edad
        self._pinza_in = None if not isinstance(e.pinza, dict) else dict(e.pinza, edad=e.pinza_edad)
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
        self.objetivo, self.objetivo_motivo, self.plan = None, '', None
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
        if res == 'negro':
            self._congelar_objetivo()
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
                self._iniciar_retiro(e)
            else:
                self._ir('espera_caja', 'Ciclo terminado' + (' (modo cíclico: sin retiro).' if self.ciclico else '.'))
        elif e.t - self._t_fase > self.t_ack:
            self._fallar(f'PLC_ResultadoRecibido no bajó en {self.t_ack:g} s.')

    # ---------- retiro ----------
    def _usa_vision(self):
        return any(isinstance(p, dict) and 'vision' in p for p in self.pasos_retiro)

    def _congelar_objetivo(self):
        """Objetivo de agarre FIJADO en el instante del resultado negro (solo si el retiro usa visión)."""
        self.objetivo, self.objetivo_motivo, self.plan = None, '', None
        if not self._usa_vision():
            return
        lec, edad = self._vision, None
        if isinstance(lec, dict) and isinstance(lec.get('edad_s'), (int, float)) and self._vision_edad is not None:
            edad = lec['edad_s'] + self._vision_edad
        self.objetivo, self.objetivo_motivo = retiro_vision.objetivo_desde_lectura(
            lec, edad, self._info['simulado'], self.vr['edad_max_s'])
        self._decir('Objetivo de retiro congelado.' if self.objetivo else f'Sin objetivo de retiro: {self.objetivo_motivo}.')

    def _validar_pasos(self):
        """Todo lo comprobable antes de mover; devuelve el texto del primer fallo o None."""
        simulado = self._info['simulado']
        for i, paso in enumerate(self.pasos_retiro, 1):
            if not isinstance(paso, dict) or len(paso) != 1:
                return f'paso {i} del retiro mal formado: {paso!r}'
            (tipo, valor), = paso.items()
            if tipo == 'posicion':
                q = self.posturas.get(valor)
                if not (isinstance(q, (list, tuple)) and len(q) == 6):
                    return (f'postura «{valor}» PENDIENTE (sin definir en posturas): hay que medirla/definirla antes de '
                            'retirar')
            elif tipo == 'trayectoria':
                if not (isinstance(valor, int) and self.archivo_de(valor)):
                    return f'trayectoria {valor!r} sin archivo NN_*.json (PENDIENTE grabarla en el panel)'
            elif tipo == 'pinza':
                if not (self.pinza_configurada or simulado):
                    return 'pinza sin configurar (pinza.senal es null): PENDIENTE; con robot real no se retira sin pinza'
            elif tipo == 'vision':
                if valor not in ('aproximar', 'bajar', 'subir'):
                    return f'paso vision «{valor}» desconocido'
            elif tipo not in ('espera',):
                return f'paso desconocido «{tipo}»'
        return None

    def _preparar_retiro(self, e):
        """(plan, None) o (None, motivo): comprobaciones y plan COMPLETO de IK, sin mover nada."""
        motivo = self._validar_pasos()
        if motivo:
            return None, motivo
        if not self._usa_vision():
            return {}, None
        if self.objetivo is None:
            return None, f'sin objetivo de visión válido: {self.objetivo_motivo}'
        if not self._info['simulado'] and self.objetivo.get('calibracion') != 'medida':
            return None, 'calibración de la cámara no medida con robot real'
        if e.q is None or e.q_edad is None or e.q_edad > self.edad_medida:
            return None, 'sin postura medida reciente del brazo para calcular el retiro'
        cambio = self._cambio_en_escena()
        if cambio:
            return None, cambio
        try:
            return retiro_vision.planificar(self.objetivo, e.q, self.ik, self.vr['paso_z_mm'], self.vr['salto_max_deg']), None
        except ErrorRetiro as exc:
            return None, str(exc)
        except Exception as exc:   # la IK nunca debe mover el robot por un fallo suyo
            return None, f'error al calcular el retiro: {exc}'

    def _cambio_en_escena(self):
        """Con una lectura fresca, la caja debe seguir siendo la misma (si el operador la movió, no se retira)."""
        lec, edad = self._vision, self._vision_edad
        if not isinstance(lec, dict) or edad is None or not isinstance(lec.get('edad_s'), (int, float)):
            return None
        if lec['edad_s'] + edad >= self.vr['edad_max_s']:
            return None
        ag = lec.get('agarre') or {}
        if lec.get('decision') != 'negro' or lec.get('id_pasada') != self.objetivo.get('id_pasada'):
            return 'la caja negra ya no está en la lectura (se movió o se retiró) desde el resultado'
        if isinstance(ag.get('aprox'), list) and len(ag['aprox']) == 6:
            d = max(abs(a - b) for a, b in zip(ag['aprox'][:2], self.objetivo['aprox'][:2]))
            if d > 15.:
                return f'la caja se movió {d:.0f} mm desde el resultado'
        return None

    def _iniciar_retiro(self, e):
        self.seq, self.plan, self._confirmada = None, None, False
        self._espera_conf = self.confirmar or not self._info['simulado']
        plan, motivo = self._preparar_retiro(e)
        if motivo:
            return self._fallar(f'Retiro imposible, sin mover el robot: {motivo}.')
        self._ir('retiro', 'espera confirmación del operador' if self._espera_conf
                 else 'Caja negra: retiro (RB_FueraDeZona = 0 antes de mover).')

    def _fase_retiro(self, e):
        if self._espera_conf and not self._confirmada:
            if e.t - self._t_fase > self.t_confirmar:
                self._fallar(f'Sin confirmación del operador en {self.t_confirmar:g} s: retiro cancelado sin mover.')
            return
        if e.t - self._t_fase < self.retardo:
            return                                                # deja tiempo a que RB_FueraDeZona = 0 llegue al PLC
        if self.seq is None:
            plan, motivo = self._preparar_retiro(e)               # el plan se calcula otra vez con la postura de ahora
            if motivo:
                return self._fallar(f'Retiro imposible, sin mover el robot: {motivo}.')
            self.plan = plan
            exigir = self.pinza_configurada or self._info['simulado']
            self.seq = Secuencia(self.pasos_retiro, self.archivo_de, self.posturas, lambda: next(self._ids),
                                 self.t_paso, plan=plan, t_pinza_s=self.t_pinza if exigir else None,
                                 edad_pinza_max_s=self.edad_pinza)
            self.seq.iniciar(e.t)
        self._ordenes += self.seq.avanzar(e.t, self._robot, self._pinza_in)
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
                'contadores': dict(self.contadores), 'falla': self.falla, 'enlace': self._enlace,
                'espera_confirmacion': bool(self.fase == 'retiro' and self._espera_conf and not self._confirmada),
                'objetivo_retiro': None if self.objetivo is None else {
                    'aprox': self.objetivo['aprox'], 'agarre': self.objetivo['agarre'],
                    'id_pasada': self.objetivo['id_pasada']},
                'objetivo_motivo': self.objetivo_motivo}
