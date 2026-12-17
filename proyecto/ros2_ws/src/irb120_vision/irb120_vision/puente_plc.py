"""Celda con PLC + cámara + robot (16/12): el PLC avisa «caja detenida» y recién entonces actúa el robot.

Habla el MISMO telegrama que `brazo celda` (probado con el PLC real el 8/12): TCP, el PLC es cliente y esta PC el servidor en
el puerto 2000, 4 bytes por sentido, bit 15 = vida. Reutiliza `plc.transporte.Transporte` y `celda_profinet.telegrama`.

Ciclo por caja (docs/CELDA_PROFINET.md):
  1. PLC_CajaEnLectura = 1                → la cámara decide (negro con pose confirmada y agarre posible / blanco / no seguro)
  2. RB_ResNegro | RB_ResBlanco | RB_ResNoSeguro = 1 (uno solo)
  3. PLC_ResultadoRecibido = 1            → se borra el resultado
  4. PLC_ResultadoRecibido = 0            → negra y no cíclico: RETIRO (RB_FueraDeZona = 0) con la cola y sus comprobaciones
                                            (verificación, agarre, recipiente con la muñeca quieta, reposo);
                                            al terminar RB_RetiroCompleto = 1 (hasta la próxima caja) y RB_FueraDeZona = 1.
                                            blanca / no segura: el brazo no se mueve (RB_FueraDeZona sigue en 1).
RB_Listo = 1 solo con enlace, cámara lista y sin falla. Un retiro fallido deja la celda en FALLA (RB_Listo = 0) hasta reiniciar.
PLC_Emergencia NO detiene el robot desde la PC (lo detiene su paro): la celda pasa a emergencia y no empieza nada nuevo.

Tiempos del PLC (DB_Receta, pantalla Ajustes del HMI, en ms): T_Robot 15 s (resultado: aquí < 10 s) y T_Retiro 60 s, que NO alcanza
para un retiro a velocidad 10 (~37 movimientos): subirlo a 99999 ms (máximo del HMI); RB_RetiroCompleto se envía al soltar la caja, antes de volver al reposo. El tiempo real de cada retiro queda en el registro.
"""
import json
import threading
import time
import urllib.request

from irb120_control.celda_profinet.senales import PLC_SENALES, RB_SENALES, RESULTADOS, vacias
from irb120_control.celda_profinet.telegrama import LARGO, EnlacePlc, TramaPlc, TramaRobot, codigo_fase

URL_VISION = 'http://127.0.0.1:8091/estado'
T_LECTURA_S = 10.      # el PLC espera el resultado T_Robot (15 s en la lógica de la mesa): contestar antes
T_ACK_S = 10.
T_POSE_S = 25.         # caja ya declarada negra: cuánto se espera la pose confirmada antes de dejar la celda en falla
PERIODO_S = 0.1
ESTABLE_LECTURA_S = 1.5   # 16/12: la decisión cuenta recién con la caja DETENIDA y si se repite igual este tiempo seguido
ROBOT_CADA_S = 2.         # cada cuánto se pregunta al robot si está listo (RWS)


def color_vision(url=URL_VISION, timeout=1.):
    """→ (resultado | None, pose | None, texto). None = todavía no hay decisión (se sigue esperando)."""
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            d = json.loads(r.read().decode())
    except Exception as exc:
        return None, None, f'sin vista CW ({exc})'
    return interpretar_color(d)


def interpretar_color(d):
    """Lo mismo a partir del estado de la visión ya leído (tópico /celda/vision/estado)."""
    if d.get('acomodando'):              # 17/12: con la cámara moviéndose no se contesta un color: se espera a que se ubique
        return None, None, 'la cámara se movió: ubicándola con los ArUco'
    dec = d.get('decision')
    if dec == 'blanco':
        return 'blanco', None, 'blanco'
    if dec == 'no_seguro':
        return 'no_seguro', None, f'no seguro ({d.get("motivo")})'
    if dec == 'negro':
        rob, p, ag = d.get('robusta') or {}, d.get('pose') or {}, d.get('agarre') or {}
        if rob.get('confirmada') and ag.get('cabe') is not False and p.get('nombre') != 'medida_propia':     # 16/12: el alcance lo decide el generador (todos los giros)
            return 'negro', (float(p['x']), float(p['y']), float(p['yaw'])), f'negro X {p["x"]:.1f} Y {p["y"]:.1f} yaw {p["yaw"]:.1f}'
        # 15/12 (mesa): el COLOR ya es seguro; se contesta «negro» y la pose se espera después. Antes se contestaba «no seguro» a los
        # 10 s y el PLC empujaba la caja negra.
        por = '; '.join(str(m) for m in (rob.get('motivos') or [])[:2])
        if p.get('nombre') == 'medida_propia' and p.get('dims'):
            por = f'la medida no cuadra con la caja de 50 x 50: {p["dims"][0]:.0f} x {p["dims"][1]:.0f} mm'
        if ag.get('cabe') is False:
            por = f'no cabe en la pinza: {ag.get("veredicto")}'
            dims = p.get('dims') or []
            if len(dims) == 3 and max(dims[:2]) < 48.:     # 15/12: un cubo de 50 visto como caja de 90 sale de ~44 x 40 (está más lejos)
                por = (f'se ve de {dims[0]:.0f} x {dims[1]:.0f} mm: parece una caja MÁS BAJA que las de {dims[2]:.0f} mm; con esta altura '
                       'la pinza cerraría en el aire')
        return 'negro', None, 'negro: midiendo la pose' + (f' ({por})' if por else '')
    return None, None, f'esperando decisión ({d.get("clase")}/{d.get("motivo")})'


class CeldaPlc:
    """Lado robot del contrato, por tics y sin red. `color()` → (res, pose, texto); `lanzar_retiro(pose)` arranca el retiro y
    `estado_retiro()` → None | 'corriendo' | ('ok'|'fallo'|..., detalle)."""

    def __init__(self, color, lanzar_retiro, estado_retiro, imprimir=print, t_lectura=T_LECTURA_S, t_ack=T_ACK_S,
                 robot_listo=lambda: (True, ''), estable_s=ESTABLE_LECTURA_S, t_pose=T_POSE_S):
        self.t_pose, self._vistos, self._dicho = t_pose, {}, None
        self.color, self.lanzar_retiro, self.estado_retiro = color, lanzar_retiro, estado_retiro
        self.robot_listo, self.estable_s = robot_listo, estable_s
        self._cand, self._motivo_no_listo, self._avisado_ciclico = None, None, False
        self.imprimir, self.t_lectura, self.t_ack = imprimir, t_lectura, t_ack
        self.rb = vacias(RB_SENALES)
        self.rb['RB_FueraDeZona'] = 1
        self.fase, self.t_fase, self.listo = 'espera_caja', 0., True
        self.resultado, self.pose, self.ciclico = None, None, False
        self.ultimo_texto, self.contadores = '', {'negras': 0, 'blancas': 0, 'no_seguras': 0, 'retiros': 0}

    def _ir(self, fase, t, texto=''):
        self.fase, self.t_fase = fase, t
        if texto:
            self.imprimir(f'[plc] {fase}: {texto}')

    def _resultado(self, res, t, texto):
        for b in RESULTADOS.values():
            self.rb[b] = 0
        self.rb[RESULTADOS[res]] = 1
        self.resultado = res
        self.contadores[{'negro': 'negras', 'blanco': 'blancas', 'no_seguro': 'no_seguras'}[res]] += 1
        self._ir('resultado', t, f'resultado «{res}» ({texto})')

    def tick(self, t, plc, enlace=True):
        plc = {n: int(bool(plc.get(n))) for n in PLC_SENALES}
        if self.fase == 'falla':
            self.rb['RB_Listo'] = 0
            return dict(self.rb)
        if plc['PLC_Emergencia'] and self.fase not in ('retiro', 'volviendo'):
            if self.fase != 'emergencia':
                self._ir('emergencia', t, 'PLC_Emergencia = 1: no se empieza nada (el robot se detiene con SU paro)')
            self.rb['RB_Listo'] = 0
            return dict(self.rb)
        if self.fase == 'emergencia':
            self._ir('espera_caja', t, 'emergencia liberada')
        ok_robot, motivo = self.robot_listo()
        if self.fase in ('retiro', 'volviendo', 'midiendo'):
            ok_robot = True                  # en pleno retiro la cola ya tiene el robot; RB_Listo no debe caer
        if not ok_robot and motivo != self._motivo_no_listo:
            self.imprimir(f'[plc] RB_Listo = 0: el robot no está listo ({motivo})')
        elif ok_robot and self._motivo_no_listo:
            self.imprimir('[plc] RB_Listo = 1: robot listo')
        self._motivo_no_listo = None if ok_robot else motivo
        self.rb['RB_Listo'] = int(bool(enlace and self.listo and ok_robot))
        if plc['PLC_ModoCiclico'] and not self._avisado_ciclico:
            self.imprimir('[plc] AVISO: el PLC está en MODO CÍCLICO: el robot NO retira (ni la negra) y CX/CW devuelven la caja. '
                          'Para que el robot la recoja: HMI en AUTO y modo NORMAL.')
        self._avisado_ciclico = bool(plc['PLC_ModoCiclico'])
        getattr(self, '_f_' + self.fase)(t, plc)
        return dict(self.rb)

    def _f_espera_caja(self, t, plc):
        self._vistos = {}
        if plc['PLC_CajaEnLectura'] and not plc['PLC_ResultadoRecibido'] and self.rb['RB_Listo']:
            self.ciclico = bool(plc['PLC_ModoCiclico'])
            self.rb['RB_RetiroCompleto'] = 0
            self.pose, self._cand = None, None
            self._ir('lectura', t, f'caja detenida en la CW: la cámara decide (misma respuesta {self.estable_s:g} s seguidos)')

    def _f_lectura(self, t, plc):
        if not plc['PLC_CajaEnLectura']:
            return self._ir('espera_caja', t, 'la caja salió de la lectura antes del resultado')
        res, pose, texto = self.color()
        self.ultimo_texto = texto
        self._vistos[res] = self._vistos.get(res, 0) + 1
        # 16/12: solo cuentan las lecturas tomadas DESPUÉS del aviso del PLC y repetidas iguales estable_s seguidos
        if res is None:
            self._cand = None
        elif self._cand is None or self._cand[0] != res:
            self._cand = (res, t, pose, texto)
        elif t - self._cand[1] >= self.estable_s:
            self.pose = pose
            return self._resultado(res, t, texto)
        if t - self.t_fase > self.t_lectura:
            if self._vistos.get('negro', 0) > sum(self._vistos.values()) / 2:      # parpadea pero es negra: que NO la empuje
                return self._resultado('negro', t, f'negra en la mayoría de las lecturas ({texto})')
            self._resultado('no_seguro', t, f'sin decisión estable en {self.t_lectura:g} s ({texto})')

    def _f_resultado(self, t, plc):
        if plc['PLC_ResultadoRecibido']:
            for b in RESULTADOS.values():
                self.rb[b] = 0
            self._ir('borrado', t, 'PLC_ResultadoRecibido = 1: resultado borrado')
        elif t - self.t_fase > self.t_ack:
            self._fallar(t, f'PLC_ResultadoRecibido no llegó en {self.t_ack:g} s')

    def _f_borrado(self, t, plc):
        if plc['PLC_ResultadoRecibido']:
            if t - self.t_fase > self.t_ack:
                self._fallar(t, f'PLC_ResultadoRecibido no bajó en {self.t_ack:g} s')
            return
        if self.resultado == 'negro' and not self.ciclico:
            self.rb['RB_FueraDeZona'] = 0
            self._ir('midiendo', t, 'caja negra: el PLC espera; la cámara confirma la posición para el robot')
            self._dicho = None
        else:
            self._ir('espera_caja', t, 'ciclo terminado sin mover el brazo' + (' (modo cíclico)' if self.ciclico else ''))

    def _f_midiendo(self, t, plc):
        """Negra aceptada: el PLC ya espera RB_RetiroCompleto (no mueve la caja). El robot sale cuando la pose está confirmada AHORA."""
        res, pose, texto = self.color()
        if res == 'negro' and pose is not None:
            self.pose = pose
            self.lanzar_retiro(pose)
            return self._ir('retiro', t, f'el robot la retira ({texto}; {t - self.t_fase:.0f} s midiendo)')
        if texto != self._dicho:
            self._dicho = texto
            self.imprimir(f'[plc] {texto}')
        if t - self.t_fase > self.t_pose:
            self._fallar(t, f'caja negra sin posición confirmada en {self.t_pose:g} s ({texto}): retírala a mano')

    def _f_retiro(self, t, plc):
        e = self.estado_retiro()
        if e is None or e == 'corriendo':
            return
        if e == 'soltada':                   # 16/12: la caja quedó en el recipiente y el brazo salió de la zona
            self.rb.update(RB_RetiroCompleto=1, RB_FueraDeZona=1)
            self.contadores['retiros'] += 1
            self.t_soltada = t
            return self._ir('volviendo', t, f'caja soltada en {t - self.t_fase:.0f} s: RB_RetiroCompleto = 1 (el PLC espera '
                            '«Falla: sin retiro», máx. 99999 ms); el brazo vuelve al reposo')
        r, detalle = e
        if r == 'ok':
            self.rb.update(RB_RetiroCompleto=1, RB_FueraDeZona=1)
            self.contadores['retiros'] += 1
            self._ir('espera_caja', t, f'retiro completo ✔ en {t - self.t_fase:.0f} s (RB_RetiroCompleto = 1, RB_FueraDeZona = 1;'
                     f' el PLC espera T_Retiro: debe ser mayor)')
        else:
            self._fallar(t, f'retiro {r}: {detalle}')

    def _f_volviendo(self, t, plc):
        """Brazo volviendo al reposo: RB_RetiroCompleto y RB_FueraDeZona ya en 1; la caja siguiente espera a que llegue."""
        e = self.estado_retiro()
        if e in (None, 'corriendo', 'soltada'):
            return
        r, detalle = e
        if r == 'ok':
            self._ir('espera_caja', t, f'brazo en el reposo ({t - self.t_soltada:.0f} s de vuelta): listo para la siguiente')
        else:
            self._fallar(t, f'vuelta al reposo {r}: {detalle}')

    def _f_emergencia(self, t, plc):
        pass

    def _fallar(self, t, texto):
        self.rb['RB_Listo'] = 0
        for b in RESULTADOS.values():
            self.rb[b] = 0
        self._ir('falla', t, f'FALLA: {texto}. Revisar y reiniciar.')


class Retiro:
    """Un retiro en un hilo (ciclo_demo.retirar)."""

    def __init__(self, carpeta, perfil, imprimir, parar, seguir=lambda: ''):
        self.seguir = seguir                 # '' o por qué no empezar otro intento (emergencia, PLC sin enlace)
        self.carpeta, self.perfil, self.imprimir, self.parar = carpeta, perfil, imprimir, parar
        self._estado, self._hilo = None, None

    def lanzar(self, pose):
        from irb120_vision import ciclo_demo
        self._estado = 'corriendo'

        def soltada():
            self._estado = 'soltada'

        def correr():
            try:
                self._estado = ciclo_demo.retirar(self.carpeta, self.perfil, pose, imprimir=self.imprimir, parar=self.parar,
                                                  al_salir=soltada, limite_s=ciclo_demo.REINTENTO_MAX_S, seguir=self.seguir)
            except Exception as exc:          # nunca dejar la celda colgada en «retiro»
                self._estado = ('fallo', f'{type(exc).__name__}: {exc}')
        self._hilo = threading.Thread(target=correr, daemon=True, name='retiro')
        self._hilo.start()

    def estado(self):
        return self._estado


def correr(carpeta, perfil, *, parar=lambda: False, imprimir=print, color=color_vision, puerto=2000, host='0.0.0.0',
           vigencia_s=1., reloj=time.monotonic, dormir=time.sleep):
    """Servidor TCP para el PLC + CeldaPlc + retiros con la cola. Termina con `parar()`."""
    from irb120_control.plc.transporte import Transporte
    enlace = EnlacePlc(vigencia_s, reloj)
    ultima = {'plc': vacias(PLC_SENALES)}

    def al_recibir(trama):
        enlace.registrar(trama)
        ultima['plc'] = trama.senales

    tr = Transporte(al_recibir, modo='servidor', host=host, puerto=puerto, guardian_s=vigencia_s, largo=LARGO,
                    decodificar=TramaPlc.unpack).iniciar()
    imprimir(f'[plc] esperando al PLC en {host}:{tr.puerto} (el PLC es el cliente; IP de esta PC en DB_ConfigCom)')
    retiro = Retiro(carpeta, perfil, imprimir, parar,
                    lambda: 'sin enlace con el PLC' if not enlace.vivo else 'emergencia' if ultima['plc'].get('PLC_Emergencia') else '')
    listo = {'v': (True, '')}

    def vigilar_robot():                    # RWS cada ROBOT_CADA_S, fuera del tic de 100 ms
        from irb120_vision import mover_cola as M
        while not parar():
            p = M.problemas_robot()
            listo['v'] = (not p, '; '.join(p))
            dormir(ROBOT_CADA_S)
    threading.Thread(target=vigilar_robot, daemon=True, name='robot-listo').start()
    celda = CeldaPlc(lambda: color(), retiro.lanzar, retiro.estado, imprimir, robot_listo=lambda: listo['v'])
    vida, vivo_antes = False, None
    try:
        while not parar():
            vivo = enlace.vivo
            if vivo != vivo_antes:
                imprimir('[plc] enlace con el PLC ' + ('ACTIVO ✔' if vivo else 'SIN ENLACE (¿cable, IP .69, programa del PLC?)'))
                vivo_antes = vivo
            rb = celda.tick(reloj(), ultima['plc'] if vivo else vacias(PLC_SENALES), vivo)
            vida = not vida
            tr.enviar(TramaRobot(rb, vida, codigo_fase('retiro' if celda.fase in ('volviendo', 'midiendo') else celda.fase)).pack())
            dormir(PERIODO_S)
    finally:
        tr.cerrar()
    return celda


def plc_simulado(puerto=2000, *, parar=lambda: False, imprimir=print, host='127.0.0.1'):
    """ENSAYO: el PLC de la mesa simulado (celda_profinet.logica_plc) conectándose como cliente TCP al puente."""
    import socket
    from irb120_control.celda_profinet.logica_plc import LogicaPlc
    logica = LogicaPlc(t_robot=15., t_retiro=300.)
    cli = None
    while cli is None and not parar():
        try:
            cli = socket.create_connection((host, puerto), timeout=1.)
        except OSError:
            time.sleep(0.5)
    if cli is None:
        return logica
    cli.setblocking(False)
    rb, vida, buf, t0, n_log = {}, False, b'', time.monotonic(), 0
    while not parar():
        plc = logica.tick(time.monotonic() - t0, rb)
        vida = not vida
        try:
            cli.sendall(TramaPlc(plc, vida, 0).pack())
            buf += cli.recv(4096)
        except BlockingIOError:
            pass
        except OSError:
            break
        while len(buf) >= LARGO:
            rb, buf = TramaRobot.unpack(buf[:LARGO]).senales, buf[LARGO:]
        for linea in logica.log[n_log:]:
            imprimir('[plc-sim] ' + linea)
        n_log = len(logica.log)
        time.sleep(PERIODO_S)
    cli.close()
    return logica
