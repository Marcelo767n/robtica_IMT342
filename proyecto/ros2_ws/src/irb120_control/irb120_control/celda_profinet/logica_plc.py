"""Lógica simplificada del PLC de la mesa (sin ROS ni red) para probar el lado robot sin PLC.

Ciclo: pausa → caja en lectura → resultado → ResultadoRecibido → borrado → rama A (negra: espera el flanco de
RB_RetiroCompleto) o B/C (no segura o blanca: espera RB_FueraDeZona y un retardo de CW/cinta) → pausa."""
from irb120_control.celda_profinet.senales import RB_SENALES, RESULTADOS, bits_resultado, nivel, vacias, PLC_SENALES

POR_BIT = {v: k for k, v in RESULTADOS.items()}


class LogicaPlc:
    def __init__(self, ciclico=False, t_robot=15., t_retiro=60., t_cw=2., pausa_s=1., t_reinicio=3.,
                 max_cajas=0, inyectar=None):
        self.ciclico, self.t_robot, self.t_retiro, self.t_cw = ciclico, t_robot, t_retiro, t_cw
        self.pausa_s, self.t_reinicio, self.max_cajas = pausa_s, t_reinicio, max_cajas
        self.inyectar = inyectar          # {"caja": n, "fase": "caja"|"espera_retiro", "duracion_s": s}
        self.emergencia = False
        self.fase, self.t_fase, self.resultado = 'pausa', None, None
        self.caja, self.cajas_hechas = 0, 0
        self.plc, self.log, self.fallas = vacias(PLC_SENALES), [], 0
        self._prev_ret, self._t_emerg = 0, None
        self.historial = []               # resultados entregados por caja

    def _ir(self, fase, t, texto=''):
        self.fase, self.t_fase = fase, t
        if texto:
            self.log.append(f'PLC [{fase}] {texto}')

    def _fallar(self, t, texto):
        self.fallas += 1
        self.plc.update(PLC_CajaEnLectura=0, PLC_ResultadoRecibido=0)
        self._ir('falla', t, f'FALLA: {texto}')

    def tick(self, t, rb=None):
        """Un tic con los RB_* leídos (None = sin telegrama). Devuelve los PLC_* a enviar."""
        rb = {n: nivel((rb or {}).get(n, 0)) for n in RB_SENALES}
        if self.t_fase is None:
            self.t_fase = t
        self.plc['PLC_ModoCiclico'] = int(self.ciclico)
        self._emergencia(t)
        if self.plc['PLC_Emergencia']:
            self.plc.update(PLC_CajaEnLectura=0, PLC_ResultadoRecibido=0)
            if self.fase != 'emergencia':
                self._ir('emergencia', t, 'PLC_Emergencia = 1: se detiene la secuencia.')
            self._prev_ret = rb['RB_RetiroCompleto']
            return dict(self.plc)
        if self.fase == 'emergencia':
            self._ir('pausa', t, 'Emergencia liberada: se reinicia la mesa.')
        getattr(self, '_f_' + self.fase)(t, rb)
        self._prev_ret = rb['RB_RetiroCompleto']
        return dict(self.plc)

    def _emergencia(self, t):
        i = self.inyectar
        if i and self._t_emerg is None and self.caja == i['caja'] and self.fase == i['fase'] and t - self.t_fase > .8:
            self._t_emerg = t
            self.emergencia = True
        if i and self._t_emerg is not None and self.emergencia and t - self._t_emerg >= i['duracion_s']:
            self.emergencia = False
        self.plc['PLC_Emergencia'] = int(self.emergencia)

    def _f_pausa(self, t, rb):
        if t - self.t_fase >= self.pausa_s and rb['RB_Listo'] and (not self.max_cajas or self.cajas_hechas < self.max_cajas):
            self.caja += 1
            self.plc['PLC_CajaEnLectura'] = 1
            self._ir('caja', t, f'caja {self.caja} detenida en lectura (modo cíclico: {int(self.ciclico)}).')

    def _f_caja(self, t, rb):
        activos = bits_resultado(rb)
        if activos:
            self.resultado = 'no_seguro' if len(activos) > 1 else POR_BIT[activos[0]]
            if len(activos) > 1:
                self.log.append('PLC: dos bits de resultado a la vez → se trata como no seguro (5.4).')
            self.historial.append(self.resultado)
            self.plc.update(PLC_ResultadoRecibido=1, PLC_CajaEnLectura=0)
            self._ir('ack', t, f'resultado «{self.resultado}» guardado.')
        elif t - self.t_fase > self.t_robot:
            self._fallar(t, f'T_Robot ({self.t_robot:g} s) sin resultado del robot.')

    def _f_ack(self, t, rb):
        if not bits_resultado(rb):
            self.plc['PLC_ResultadoRecibido'] = 0
            if self.resultado == 'negro' and not self.ciclico:
                self._prev_ret = rb['RB_RetiroCompleto']
                self._ir('espera_retiro', t, 'rama A: espera el flanco de RB_RetiroCompleto.')
            else:
                self._ir('espera_zona', t, 'rama B/C: espera RB_FueraDeZona para accionar CW.')
        elif t - self.t_fase > self.t_robot:
            self._fallar(t, 'el robot no borró el resultado.')

    def _f_espera_retiro(self, t, rb):
        if self._prev_ret == 0 and rb['RB_RetiroCompleto'] == 1:
            self.cajas_hechas += 1
            self._ir('pausa', t, 'caja negra retirada.')
        elif t - self.t_fase > self.t_retiro:
            self._fallar(t, f'el robot no completó el retiro en {self.t_retiro:g} s.')

    def _f_espera_zona(self, t, rb):
        if rb['RB_FueraDeZona']:
            self._ir('cw', t, 'brazo fuera de zona: CW/cinta en marcha.')
        elif t - self.t_fase > self.t_retiro:
            self._fallar(t, 'el brazo no salió de la zona.')

    def _f_cw(self, t, rb):
        if t - self.t_fase >= self.t_cw:
            self.cajas_hechas += 1
            self._ir('pausa', t, 'caja recirculada o clasificada.')

    def _f_falla(self, t, rb):
        if t - self.t_fase >= self.t_reinicio:
            self._ir('pausa', t, 'reinicio tras la falla.')
