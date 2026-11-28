"""Modo EGM dentro del panel: órdenes `egm_iniciar` / `egm_detener` (ver docs/EGM_SEGUIMIENTO.md).

Mientras EGM está activo el panel rechaza toda orden de movimiento por RWS (enviar, trayectorias…): solo
manda el nodo irb120_egm por UDP. Al detener, el puntero de programa vuelve a LabJointRws/ServidorPC.
En el panel simulado las órdenes solo cambian el estado. Sin ROS.
"""
from irb120_control.rws_j6 import Refused
from irb120_control.rws_mover import SERVER_MODULE, SERVER_ROUTINE

MOVIMIENTO = ('enviar', 'trayectoria', 'trayectoria_ejecutar', 'terminar', 'velocidad')


class ModoEgm:
    def __init__(self, panel, rws=None):
        self.panel = panel
        self.rws = rws            # módulo egm.rws_egm (se importa tarde: inyectable en pruebas)
        self.activo = False
        self.rapid = 'espera'     # espera | activo | error_comunicacion | error
        self.detalle = ''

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
            p.say('EGM activado (simulado).')
            return {'egm': self.estado()}
        rws, mover = self._rws(), p.mover
        with mover.lock:
            estado = mover.status()
            if estado['opmode'] != 'AUTO':
                raise Refused(f"EGM se arranca solo en AUTO (ahora {estado['opmode']}).")
            if estado['execution'] == 'running':   # ServidorPC en marcha: se termina antes (pcFin = 1)
                p.say('Terminando ServidorPC para arrancar ServidorEgm.')
                mover.finish()
                rws.esperar_parado(mover)
            if rws.estado_modulo(mover) != 'instalado':
                rws.instalar_modulo(mover, mover.log.parent if mover.log else p_log_dir(), echo=p.say)
            rws.escribir_pedir(mover, True)
            try:
                mover.start_server(echo=p.say, modulo=rws.MODULO, rutina=rws.RUTINA)
            except BaseException:
                rws.escribir_pedir(mover, False)
                raise
        self.activo, self.rapid, self.detalle = True, 'activo', ''
        p.say('EGM activado: ServidorEgm en marcha en el IRC5.')
        return {'egm': self.estado()}

    def detener(self):
        p = self.panel
        if not self.activo and p.simulated:
            return {'egm': self.estado()}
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
            except Exception:
                pass

    def estado(self):
        return {'activo': self.activo, 'rapid': self.rapid, 'detalle': self.detalle}


def p_log_dir():
    from irb120_conexion.rutas import PROJECT
    return PROJECT / 'salidas/control_articular/rws_mover'
