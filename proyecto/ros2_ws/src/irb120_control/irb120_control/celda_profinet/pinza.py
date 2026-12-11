"""Pinza SMC MHZ2-20S (simple efecto) como DO del IRC5 por RWS. Sin ROS; el cliente y el reloj se inyectan.

Valores LÓGICOS: 1 = cerrar, 0 = abrir. El DO real vale `valor_cerrar` al cerrar y su contrario al abrir
(config `pinza.valor_cerrar`, PENDIENTE de comprobar en la mesa). Tras escribir se RELEE la señal: lo publicado en
/irb120/celda/pinza es {"pedida","leida","ok","error","simulada","configurada"} con valores lógicos.

Sin señal (cliente None) la pinza se EMULA: lo pedido se «lee» 0,2 s después, `simulada` verdadero y `configurada`
falso. La máquina de estados (maquina.py) no deja retirar con robot real si la pinza no está configurada.

Seguridad: la pinza solo cambia cuando la secuencia lo pide. Una emergencia, una pérdida de enlace o una falla NO la
tocan (no se suelta la caja sola): el último valor pedido se mantiene y se reafirma cada segundo."""
from irb120_control.celda_profinet.reafirmador import Reafirmador

RETARDO_SIM_S = .2


class PinzaIo:
    def __init__(self, senal=None, cliente=None, valor_cerrar=1, retardo_sim_s=RETARDO_SIM_S, periodo_s=1.):
        if valor_cerrar not in (0, 1):
            raise ValueError('valor_cerrar debe ser 0 o 1')
        self.senal, self.cliente, self.valor_cerrar = senal or None, cliente, valor_cerrar
        self.configurada = bool(self.senal and cliente is not None)
        self.retardo_sim_s = retardo_sim_s
        self.pedida, self.leida, self.error = None, None, ''
        self._reaf, self._t_pedida = Reafirmador(periodo_s), None

    def _a_do(self, logico):
        return logico if self.valor_cerrar == 1 else 1 - logico

    def fijar(self, logico, ahora=None):
        logico = 1 if logico else 0
        if logico != self.pedida:
            self._t_pedida = ahora
        self.pedida = logico
        self._reaf.fijar({'pinza': self._a_do(logico)})

    def paso(self, ahora):
        """Escribe lo pendiente y relee. En la emulación solo avanza el reloj. Nunca lanza."""
        if self.pedida is None:
            return
        if not self.configurada:
            if self._t_pedida is None:
                self._t_pedida = ahora
            if ahora - self._t_pedida >= self.retardo_sim_s:
                self.leida, self.error = self.pedida, ''
            return
        for nombre, valor in self._reaf.pendientes(ahora):
            try:
                self.cliente.escribir(self.senal, valor)
                self._reaf.confirmar(nombre, valor, ahora)
                relei = self.cliente.leer_senal(self.senal)
                self.leida = relei if self.valor_cerrar == 1 else 1 - relei
                self.error = ''
            except Exception as exc:
                self.leida, self.error = None, str(exc)

    def estado(self):
        ok = self.pedida is not None and self.leida == self.pedida and not self.error
        return {'pedida': self.pedida, 'leida': self.leida, 'ok': bool(ok), 'error': self.error,
                'simulada': not self.configurada, 'configurada': self.configurada}
