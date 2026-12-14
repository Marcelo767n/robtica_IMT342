"""Diario del tablero: convierte las muestras de la celda en eventos legibles. Lógica pura, sin ROS ni red.

Entrada de `Diario.procesar(muestra)`: diccionario con (todas opcionales)
  celda   /irb120/celda/estado        plc  /irb120/celda/plc_entradas (salidas_leidas = lo REALMENTE enviado)
  salidas /irb120/celda/robot_salidas (lo que la celda QUIERE enviar)        vision  GET /estado de la visión
Salida: `eventos` (diario de telegramas y pasos), `escaneos` (una tarjeta por decisión de la visión) y `pasos`.
"""
import collections
import time

RB = ('RB_Listo', 'RB_ResNegro', 'RB_ResBlanco', 'RB_ResNoSeguro', 'RB_RetiroCompleto', 'RB_FueraDeZona')
PLC = ('PLC_CajaEnLectura', 'PLC_ModoCiclico', 'PLC_ResultadoRecibido', 'PLC_Emergencia')
RESULTADO_A_SENAL = {'negro': 'RB_ResNegro', 'blanco': 'RB_ResBlanco', 'no_seguro': 'RB_ResNoSeguro'}
FASES = {'deshabilitada': 'Celda deshabilitada', 'espera_caja': 'Espera de caja', 'lectura': 'Lectura',
         'resultado': 'Resultado enviado al PLC', 'borrado': 'Borrado del resultado', 'retiro': 'Retiro de la caja',
         'emergencia': 'Emergencia', 'falla': 'Falla', 'sin_enlace': 'Sin enlace con el PLC'}
UMBRAL_PENDIENTE_S = 1.0     # robot_salidas ≠ salidas_leidas por más de esto → «pendiente»
UMBRAL_NO_ENVIADO_S = 8.0    # un escaneo sin envío tras esto → «no enviado»


def _clave_decision(valor):
    if not isinstance(valor, str):
        return None
    v = valor.strip().lower().replace(' ', '_')
    return v if v in RESULTADO_A_SENAL else None


def _num(valor, defecto=0):
    try:
        return int(valor)
    except (TypeError, ValueError):
        return defecto


class Diario:
    def __init__(self, reloj=time.time, miniatura=None, max_eventos=200, max_escaneos=30,
                 pendiente_s=UMBRAL_PENDIENTE_S, no_enviado_s=UMBRAL_NO_ENVIADO_S):
        self.reloj, self.miniatura = reloj, miniatura      # miniatura() → bytes JPEG | None (último cuadro recortado)
        self.pendiente_s, self.no_enviado_s = pendiente_s, no_enviado_s
        self.eventos = collections.deque(maxlen=max_eventos)
        self.escaneos = collections.deque(maxlen=max_escaneos)
        self.miniaturas = {}                                # n de escaneo → JPEG (solo los últimos max_escaneos)
        self.pasos = collections.deque(maxlen=40)
        self._n_evento = self._n_escaneo = 0
        self._leidas = None                                 # última salidas_leidas observada
        self._pend = {}                                     # clave → [valor_querido, t_desde, avisado]
        self._enlace = None
        self._res_recibido = 0
        self._emergencia = 0
        self._fase = None
        self._falla = None
        self._id_visto = None
        self._t_uno = {}                                    # señal → instante en que pasó a 1 (envío visto)
        self._t_conf = None

    # ---------- utilidades ----------
    def _hora(self, t):
        return time.strftime('%H:%M:%S', time.localtime(t))

    def _evento(self, t, tipo, titulo, detalle=''):
        self._n_evento += 1
        e = {'n': self._n_evento, 't': t, 'hora': self._hora(t), 'tipo': tipo, 'titulo': titulo, 'detalle': detalle}
        self.eventos.append(e)
        return e

    def _escaneo_activo(self):
        return self.escaneos[-1] if self.escaneos else None

    # ---------- entrada ----------
    def procesar(self, muestra, t=None):
        t = self.reloj() if t is None else t
        plc, salidas = muestra.get('plc'), muestra.get('salidas')
        self._enlace_plc(plc, t)
        self._enviado(plc, t)
        self._pendiente(plc, salidas, t)
        self._senales_plc(plc, t)
        self._celda(muestra.get('celda'), t)
        self._escaneo(muestra.get('vision'), t)
        self._caducar(t)

    def _enlace_plc(self, plc, t):
        if not isinstance(plc, dict) or 'enlace' not in plc:
            return
        enlace = bool(plc['enlace'])
        if enlace != self._enlace:
            if not enlace:
                self._evento(t, 'error', 'Sin enlace con el PLC', str(plc.get('error') or 'sin telegrama válido'))
            elif self._enlace is not None:
                self._evento(t, 'info', 'Enlace con el PLC restablecido')
            self._enlace = enlace

    def _enviado(self, plc, t):
        if not isinstance(plc, dict) or not isinstance(plc.get('salidas_leidas'), dict):
            return
        nuevas = {k: v for k, v in plc['salidas_leidas'].items() if k in RB or k in ('Pinza', 'fase_codigo')}
        if self._leidas is not None:
            for k, v in nuevas.items():
                if self._leidas.get(k) != v:
                    self._evento(t, 'enviado', f'Enviado al PLC: {k} = {v}')['menor'] = k == 'fase_codigo'
                    if v == 1:
                        self._t_uno[k] = t
                        self._marcar_envio(k, t)
        self._leidas = nuevas

    def _marcar_envio(self, senal, t):
        e = self._escaneo_activo()
        if e and e['estado_envio'] == 'pendiente' and RESULTADO_A_SENAL.get(e['decision']) == senal:
            e['estado_envio'], e['t_envio'] = 'enviado', t

    def _pendiente(self, plc, salidas, t):
        if not isinstance(salidas, dict) or not isinstance(plc, dict) or not isinstance(plc.get('salidas_leidas'), dict):
            self._pend.clear()
            return
        leidas = plc['salidas_leidas']
        for k, quiere in salidas.items():
            if k not in leidas or (k not in RB and k not in ('Pinza', 'fase_codigo')):
                continue
            if leidas[k] == quiere:
                self._pend.pop(k, None)
                continue
            p = self._pend.get(k)
            if p is None or p[0] != quiere:
                p = self._pend[k] = [quiere, t, False]
            if not p[2] and t - p[1] > self.pendiente_s:
                p[2] = True
                self._evento(t, 'pendiente', f'Pendiente / no enviado: {k} = {quiere}',
                             f'la celda lo pide y el PLC aún recibe {k} = {leidas[k]}')
        for k in [k for k in self._pend if k not in salidas]:
            del self._pend[k]

    def pendientes(self, t=None):
        """Señales con diferencia sostenida (para mostrarlas en el panel del PLC)."""
        return sorted(k for k, p in self._pend.items() if p[2])

    def _senales_plc(self, plc, t):
        if not isinstance(plc, dict) or not isinstance(plc.get('senales'), dict):
            return
        s = plc['senales']
        rec = _num(s.get('PLC_ResultadoRecibido'))
        if rec == 1 and self._res_recibido == 0:
            self._evento(t, 'confirmado', 'PLC confirmó: PLC_ResultadoRecibido = 1')
            self._t_conf = t
            e = self._escaneo_activo()
            if e and e['estado_envio'] == 'enviado':
                e['estado_envio'], e['t_confirmacion'] = 'confirmado', t
        self._res_recibido = rec
        emer = _num(s.get('PLC_Emergencia'))
        if emer == 1 and self._emergencia == 0:
            self._evento(t, 'error', 'Emergencia del PLC: PLC_Emergencia = 1')
        elif emer == 0 and self._emergencia == 1:
            self._evento(t, 'info', 'Emergencia liberada')
        self._emergencia = emer

    def _celda(self, celda, t):
        if not isinstance(celda, dict):
            return
        fase = celda.get('fase')
        if fase and fase != self._fase:
            nombre = FASES.get(fase, str(fase))
            detalle = str(celda.get('detalle') or '')
            self._evento(t, 'fase', nombre, detalle)
            self.pasos.append({'t': t, 'hora': self._hora(t), 'fase': fase, 'nombre': nombre})
            self._fase = fase
        falla = celda.get('falla') or None
        if falla and falla != self._falla:
            self._evento(t, 'error', 'Falla de la celda', str(falla))
        self._falla = falla

    def _escaneo(self, vision, t):
        if not isinstance(vision, dict):
            return
        dec, ident = _clave_decision(vision.get('decision')), vision.get('id')
        if dec is None or ident is None or ident == self._id_visto:
            return
        self._id_visto = ident
        previo = self._escaneo_activo()
        if previo and previo['estado_envio'] == 'pendiente':
            previo['estado_envio'] = 'no_enviado'
        pose = vision.get('pose') or {}
        self._n_escaneo += 1
        n = self._n_escaneo
        jpg = None
        if self.miniatura is not None:
            try:
                jpg = self.miniatura()
            except Exception:                                  # una miniatura fallida no detiene el diario
                jpg = None
        if jpg:
            self.miniaturas[n] = jpg
        for viejo in [k for k in self.miniaturas if k <= n - self.escaneos.maxlen]:
            del self.miniaturas[viejo]
        e = {'n': n, 't': t, 'hora': self._hora(t), 'id': ident, 'decision': dec, 'motivo': vision.get('motivo') or '',
             'pose': {k: pose.get(k) for k in ('x', 'y', 'z_tapa', 'yaw')} if pose else None,
             'miniatura': bool(jpg), 'estado_envio': 'pendiente', 't_envio': None, 't_confirmacion': None}
        # La visión se consulta a ~5 Hz: si el bit ya subió hace pocos segundos, el envío se vio antes que la decisión.
        senal = RESULTADO_A_SENAL[dec]
        if (self._leidas or {}).get(senal) == 1 and t - self._t_uno.get(senal, -1e9) < 3.0:
            e['estado_envio'], e['t_envio'] = 'enviado', self._t_uno[senal]
            if self._t_conf is not None and self._t_conf >= self._t_uno[senal]:
                e['estado_envio'], e['t_confirmacion'] = 'confirmado', self._t_conf
        self.escaneos.append(e)
        self._evento(t, 'escaneo', f'Escaneo #{n}: {dec.replace("_", " ")}', e['motivo'])

    def _caducar(self, t):
        for e in self.escaneos:
            if e['estado_envio'] == 'pendiente' and t - e['t'] > self.no_enviado_s:
                e['estado_envio'] = 'no_enviado'

    # ---------- salida ----------
    def instantanea(self, max_eventos=60):
        return {'eventos': list(self.eventos)[-max_eventos:], 'escaneos': list(self.escaneos),
                'pasos': list(self.pasos)[-12:], 'pendientes': self.pendientes()}
