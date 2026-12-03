"""Modo EGM dentro del panel: órdenes `egm_iniciar` / `egm_detener` (ver docs/EGM_SEGUIMIENTO.md).

Mientras EGM está activo el panel usa egm.mover_egm.MoverEgm como `mover`: «Enviar» y las trayectorias
funcionan igual que con RWS, pero el movimiento sale por EGM (4 ms) a través del nodo irb120_egm.
Al detener, vuelve el mover RWS y el puntero de programa a LabJointRws/ServidorPC.
En el panel simulado no hay RWS: solo se cambia de mover. Sin ROS.
"""
from irb120_control.rws_j6 import Refused
from irb120_control.rws_mover import SERVER_MODULE, SERVER_ROUTINE

MOVIMIENTO = ('terminar',)   # «terminar» acaba ServidorPC, que con EGM activo no corre


class ModoEgm:
    def __init__(self, panel, rws=None):
        self.panel = panel
        self.rws = rws            # módulo egm.rws_egm (se importa tarde: inyectable en pruebas)
        self.activo = False
        self.rapid = 'espera'     # espera | activo | error_comunicacion | error
        self.detalle = ''
        self.ciclos = None        # rbEgmCiclos del módulo LabEgm (real)
        self.publicar_q = lambda q: None        # los pone el puente ROS
        self.publicar_orden = lambda cuerpo: None
        self.interno = None       # mover RWS (o simulado) mientras el panel usa el mover EGM

    def _cambiar_a_egm(self):
        from irb120_control.egm.mover_egm import MoverEgm
        p = self.panel
        if self.interno is None:
            self.interno = p.mover
            p.mover = MoverEgm(self.interno, lambda q: self.publicar_q(q), lambda c: self.publicar_orden(c),
                               cancel=p.cancel)
            if p.speed_pct:
                self.publicar_orden({'accion': 'velocidad', 'valor': max(1., min(100., float(p.speed_pct)))})

    def _volver_a_rws(self):
        p = self.panel
        if p.busy:
            p.cancel.set()                  # una orden EGM en curso se frena donde está
        if self.interno is not None:
            p.mover, self.interno = self.interno, None

    def medida(self, q_deg):
        """Postura medida por EGM (grados), desde /irb120/egm/medido/joint_states."""
        mover = self.panel.mover
        if self.activo and hasattr(mover, 'medida'):
            mover.medida(q_deg)
            self.panel._measured(list(q_deg))

    def _rws(self):
        if self.rws is None:
            from irb120_control.egm import rws_egm
            self.rws = rws_egm
        return self.rws

    def comprobar_movimiento(self, accion):
        if self.activo and accion in MOVIMIENTO:
            raise Refused(f'El modo EGM está activo: la orden «{accion}» por RWS no se acepta. '
                          'Detener EGM (pestaña «EGM» → Desactivar) y repetir.')

    def iniciar(self):
        p = self.panel
        if self.activo:
            return {'egm': self.estado()}
        with p.mutex:
            if p.busy or p.ejecutor.previsualizando:
                raise Refused('Hay un envío o una vista previa en curso: esperar a que termine antes de activar EGM.')
        if p.simulated:
            self.activo, self.rapid, self.detalle = True, 'activo', 'simulado'
            self._cambiar_a_egm()
            p.say('EGM activado (simulado): Mover y Trayectorias salen por EGM.')
            return {'egm': self.estado()}
        rws, mover = self._rws(), p.mover
        with mover.lock:
            estado = mover.status()
            modo = estado['opmode']
            if modo not in ('AUTO', 'MANR'):
                raise Refused(f'EGM se arranca en AUTO o en manual reducido (ahora {modo}).')
            if modo == 'MANR':
                mover.ensure_rmmp(estado)          # «Conceder» acceso remoto en el FlexPendant
            if estado['execution'] == 'running':   # ServidorPC en marcha: se termina antes (pcFin = 1)
                p.say('Terminando ServidorPC para arrancar ServidorEgm.')
                mover.finish()
                rws.esperar_parado(mover)
            if rws.estado_modulo(mover) != 'instalado':
                if modo != 'AUTO':
                    raise Refused('LabEgm no está instalado en el robot: instalarlo una vez con la llave en AUTO y '
                                  'motores OFF (./brazo.sh egm-configurar) y volver a activar.')
                rws.instalar_modulo(mover, mover.log.parent if mover.log else p_log_dir(), echo=p.say)
            rws.escribir_pedir(mover, True)
            try:
                if modo == 'AUTO':
                    mover.start_server(echo=p.say, modulo=rws.MODULO, rutina=rws.RUTINA)
                else:   # manual: la PC deja el PP; el operador arranca con el habilitador (como con ServidorPC)
                    rws.poner_pp(mover, rws.MODULO, rws.RUTINA, echo=p.say)
            except BaseException:
                rws.escribir_pedir(mover, False)
                raise
        self.activo, self.rapid, self.detalle = True, 'activo', ''
        self._cambiar_a_egm()
        if modo == 'AUTO':
            p.say('EGM activado: ServidorEgm en marcha en el IRC5; Mover y Trayectorias salen por EGM.')
        else:
            self.detalle = 'manual: falta Start en el FlexPendant'
            p.say('EGM preparado en MANUAL: PP en LabEgm/ServidorEgm. Mantener el habilitador a media posición y '
                  'pulsar Start en el FlexPendant; la pestaña «EGM» debe pasar a ≈250 Hz. Al soltar el habilitador '
                  'el robot para.')
        return {'egm': self.estado()}

    def detener(self):
        p = self.panel
        if not self.activo and p.simulated:
            return {'egm': self.estado()}
        self._volver_a_rws()
        if not p.simulated:
            rws, mover = self._rws(), p.mover
            errores = []
            with mover.lock:
                for paso in (lambda: rws.escribir_pedir(mover, False), lambda: rws.detener_rapid(mover),
                             lambda: rws.poner_pp(mover, SERVER_MODULE, SERVER_ROUTINE, echo=p.say)):
                    try:
                        paso()
                    except Exception as exc:   # se sigue con el resto: dejar el robot sin EGM manda
                        errores.append(str(exc))
            if errores:
                self.detalle = '; '.join(errores)
                p.say('EGM detenido con avisos: ' + self.detalle)
        self.activo, self.rapid = False, 'espera'
        p.say('EGM detenido: vuelve el modo RWS (PP en ServidorPC; pulsar «Iniciar» tras arrancarlo).')
        return {'egm': self.estado()}

    def actualizar(self):
        """Lee rbEgmEstado del robot (solo real y activo); lo llama el panel al refrescar el estado."""
        if self.activo and not self.panel.simulated and self.rws is not None:
            try:
                valor = self.rws.estado_rapid(self.panel.mover)
                self.rapid = {0: 'espera', 1: 'activo', 2: 'error_comunicacion'}.get(valor, 'error')
                if hasattr(self.rws, 'ciclos_rapid'):
                    self.ciclos = self.rws.ciclos_rapid(self.panel.mover)
            except Exception:
                pass

    def estado(self):
        return {'activo': self.activo, 'rapid': self.rapid, 'detalle': self.detalle, 'ciclos': self.ciclos,
                'modo': 'egm' if self.activo else 'rws'}


def p_log_dir():
    from irb120_conexion.rutas import PROJECT
    return PROJECT / 'salidas/control_articular/rws_mover'
