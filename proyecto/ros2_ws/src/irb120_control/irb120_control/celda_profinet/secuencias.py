"""Ejecutor de secuencias de pasos del brazo (lectura y retiro). Sin ROS: el reloj y el estado se inyectan.

Pasos: {"trayectoria": NN} · {"pinza": 0|1} · {"espera": s} · {"posicion": "nombre"} (postura articular de la config).
Órdenes al panel (/irb120/panel/orden):
  trayectoria → {"id","accion":"trayectoria_ejecutar","archivo":"NN_x.json","bucle":false}; espera
                estado["respuesta"] con el mismo id y luego estado["trayectoria"]["fase"] == "terminada".
  posicion    → {"id","accion":"enviar","q":[6 ángulos °]}; espera la respuesta y luego estado["ocupado"] == False."""

ESPERA_RESPUESTA_S = 5.
PAUSA_MIN_S = .3      # tras la respuesta, el estado pudo publicarse antes de marcar «ocupado»


class Secuencia:
    def __init__(self, pasos, archivo_de, posturas, siguiente_id, t_paso_max=120., velocidad_pct=None):
        self.pasos, self.archivo_de, self.posturas = list(pasos or []), archivo_de, posturas
        self.siguiente_id, self.t_paso_max, self.velocidad_pct = siguiente_id, t_paso_max, velocidad_pct
        self.estado, self.error, self.indice = 'inactiva', '', 0
        self.pinza = None          # último valor pedido por un paso «pinza»
        self._paso = None

    @property
    def activa(self):
        return self.estado == 'corriendo'

    def iniciar(self, ahora):
        self.estado, self.error, self.indice, self._paso = 'corriendo', '', 0, None
        if not self.pasos:
            self.estado = 'terminada'

    def abortar(self):
        if self.estado == 'corriendo':
            self.estado, self.error = 'abortada', 'secuencia abortada'
        self._paso = None

    def _fallar(self, texto):
        self.estado, self.error, self._paso = 'error', texto, None
        return []

    def _paso_actual(self, ahora):
        """Prepara el paso `indice`; devuelve las órdenes que lo inician."""
        paso = self.pasos[self.indice]
        self._paso = {'t0': ahora, 'fase': 'espera', 'id': None, 'tipo': None}
        if not isinstance(paso, dict) or len(paso) != 1:
            return self._fallar(f'paso {self.indice + 1} mal formado: {paso!r}')
        (tipo, valor), = paso.items()
        self._paso['tipo'] = tipo
        if tipo == 'pinza':
            if valor not in (0, 1, True, False):
                return self._fallar(f'paso pinza: valor {valor!r} (se espera 0 o 1)')
            self.pinza = int(valor)
            self._paso['fase'] = 'listo'
        elif tipo == 'espera':
            try:
                self._paso['dur'] = max(0., float(valor))
            except (TypeError, ValueError):
                return self._fallar(f'paso espera: {valor!r} no es un número')
        elif tipo == 'trayectoria':
            archivo = self.archivo_de(valor) if isinstance(valor, int) else None
            if not archivo:
                return self._fallar(f'trayectoria {valor!r} sin archivo NN_*.json (PENDIENTE grabarla en el panel)')
            self._paso.update(id=self.siguiente_id(), fase='respuesta')
            orden = {'id': self._paso['id'], 'accion': 'trayectoria_ejecutar', 'archivo': archivo, 'bucle': False}
            if self.velocidad_pct:
                orden['velocidad_pct'] = self.velocidad_pct
            return [orden]
        elif tipo == 'posicion':
            q = self.posturas.get(valor)
            if not (isinstance(q, (list, tuple)) and len(q) == 6):
                return self._fallar(f'postura «{valor}» no definida en la configuración')
            self._paso.update(id=self.siguiente_id(), fase='respuesta')
            return [{'id': self._paso['id'], 'accion': 'enviar', 'q': [float(v) for v in q]}]
        else:
            return self._fallar(f'paso desconocido «{tipo}»')
        return []

    def avanzar(self, ahora, robot):
        """Un tic. `robot` es el estado del panel (o None). Devuelve la lista de órdenes a publicar."""
        if self.estado != 'corriendo':
            return []
        ordenes = []
        while self.estado == 'corriendo':
            if self.indice >= len(self.pasos):
                self.estado = 'terminada'
                break
            if self._paso is None:
                ordenes += self._paso_actual(ahora)
                if self.estado != 'corriendo':
                    break
            if not self._revisar(ahora, robot or {}):
                break
            self.indice, self._paso = self.indice + 1, None
        return ordenes

    def _revisar(self, ahora, robot):
        """True si el paso actual terminó."""
        p = self._paso
        if ahora - p['t0'] > self.t_paso_max and p['tipo'] in ('trayectoria', 'posicion'):
            self._fallar(f'tiempo agotado en el paso {self.indice + 1} ({p["tipo"]})')
            return False
        if p['fase'] == 'listo':
            return True
        if p['tipo'] == 'espera':
            return ahora - p['t0'] >= p['dur']
        resp = robot.get('respuesta')
        if p['fase'] == 'respuesta':
            if isinstance(resp, dict) and resp.get('id') == p['id']:
                if not resp.get('ok'):
                    self._fallar(f'el brazo rechazó el paso {self.indice + 1}: {resp.get("error")}')
                    return False
                p['fase'], p['t_ok'] = 'movimiento', ahora
            elif ahora - p['t0'] > ESPERA_RESPUESTA_S:
                self._fallar(f'el brazo no respondió al paso {self.indice + 1}')
            return False
        # fase «movimiento»
        if p['tipo'] == 'trayectoria':
            fase = (robot.get('trayectoria') or {}).get('fase')
            if fase in ('error', 'cancelada'):
                self._fallar(f'trayectoria {fase}: {(robot.get("trayectoria") or {}).get("mensaje", "")}')
                return False
            return fase == 'terminada' and not robot.get('ocupado') and ahora - p['t_ok'] >= PAUSA_MIN_S
        return robot.get('ocupado') is False and ahora - p['t_ok'] >= PAUSA_MIN_S
