"""Ejecutor de secuencias de pasos del brazo (lectura y retiro). Sin ROS: el reloj y el estado se inyectan.

Pasos: {"trayectoria": NN} · {"pinza": 0|1} · {"espera": s} · {"posicion": "nombre"} (postura articular de la config)
       · {"vision": "aproximar"|"bajar"|"subir"} (lista de posturas q del plan de retiro con visión, ya calculada).
Pinza: con `t_pinza_s` el paso espera la confirmación (/irb120/celda/pinza: pedida = leida = valor y ok) y falla si no llega.
Órdenes al panel (/irb120/panel/orden):
  trayectoria → {"id","accion":"trayectoria_ejecutar","archivo":"NN_x.json","bucle":false}; espera
                estado["respuesta"] con el mismo id y luego estado["trayectoria"]["fase"] == "terminada".
  posicion    → {"id","accion":"enviar","q":[6 ángulos °]}; espera la respuesta y luego estado["ocupado"] == False."""

ESPERA_RESPUESTA_S = 5.
PAUSA_MIN_S = .3      # tras la respuesta, el estado pudo publicarse antes de marcar «ocupado»


class Secuencia:
    def __init__(self, pasos, archivo_de, posturas, siguiente_id, t_paso_max=120., velocidad_pct=None, plan=None,
                 t_pinza_s=None, edad_pinza_max_s=2.):
        self.pasos, self.archivo_de, self.posturas = list(pasos or []), archivo_de, posturas
        self.siguiente_id, self.t_paso_max, self.velocidad_pct = siguiente_id, t_paso_max, velocidad_pct
        self.plan, self.t_pinza_s, self.edad_pinza_max_s = plan or {}, t_pinza_s, edad_pinza_max_s
        self.estado, self.error, self.indice = 'inactiva', '', 0
        self.pinza = None          # último valor pedido por un paso «pinza»
        self._paso = None
        self._pinza_estado = None
        self._extra = []           # órdenes que genera un paso ya iniciado (los pasos de «vision»)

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
            self._paso.update(valor=int(valor), fase='listo' if self.t_pinza_s is None else 'pinza')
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
        elif tipo == 'vision':
            qs = self.plan.get(valor) if isinstance(valor, str) else None
            if not qs or not all(isinstance(q, (list, tuple)) and len(q) == 6 for q in qs):
                return self._fallar(f'paso vision «{valor}» sin plan calculado')
            self._paso.update(qs=[[float(v) for v in q] for q in qs], k=0)
            return [self._orden_q()]
        else:
            return self._fallar(f'paso desconocido «{tipo}»')
        return []

    def _orden_q(self):
        p = self._paso
        p.update(id=self.siguiente_id(), fase='respuesta')
        return {'id': p['id'], 'accion': 'enviar', 'q': list(p['qs'][p['k']])}

    def avanzar(self, ahora, robot, pinza=None):
        """Un tic. `robot` es el estado del panel (o None); `pinza` es /irb120/celda/pinza con «edad» (o None).
        Devuelve la lista de órdenes a publicar."""
        if self.estado != 'corriendo':
            return []
        self._pinza_estado = pinza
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
        ordenes += self._extra
        self._extra = []
        return ordenes

    def _revisar(self, ahora, robot):
        """True si el paso actual terminó."""
        p = self._paso
        if ahora - p['t0'] > self.t_paso_max and p['tipo'] in ('trayectoria', 'posicion', 'vision'):
            self._fallar(f'tiempo agotado en el paso {self.indice + 1} ({p["tipo"]})')
            return False
        if p['fase'] == 'listo':
            return True
        if p['fase'] == 'pinza':
            st = getattr(self, '_pinza_estado', None) or {}
            fresco = st.get('edad') is not None and st['edad'] <= self.edad_pinza_max_s
            if fresco and st.get('ok') and st.get('pedida') == p['valor'] and st.get('leida') == p['valor']:
                return True
            if ahora - p['t0'] > self.t_pinza_s:
                self._fallar(f'la pinza no confirmó {"cerrar" if p["valor"] else "abrir"} en {self.t_pinza_s:g} s'
                             + (f': {st["error"]}' if st.get('error') else ''))
            return False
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
        listo = robot.get('ocupado') is False and ahora - p['t_ok'] >= PAUSA_MIN_S
        if p['tipo'] == 'vision' and listo:
            p['k'] += 1
            if p['k'] < len(p['qs']):                 # siguiente pose del plan: una orden por paso, esperando cada una
                p['t0'] = ahora
                self._extra.append(self._orden_q())
                return False
        return listo
