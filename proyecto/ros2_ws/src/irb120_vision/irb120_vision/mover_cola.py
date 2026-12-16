#!/usr/bin/env python3
"""Movimientos propuestos por archivo y CONFIRMADOS por el operador, uno a uno (calibración de la cámara).

Quien planifica (Claude o una persona) añade líneas JSON a cola_movimientos.jsonl junto al perfil:
    {"id": "m1", "q": [J1..J6 grados], "nota": "texto", "registrar": "p1"}   mover (y opcionalmente guardar el toque)
    {"id": "l1", "leer": "p1"}                                               solo leer la punta y guardarla
    {"id": "s1", "z_min": 330, "nota": "...", "secuencia": [{"q": [...], "registrar": "p1", "pausa_s": 2}, ...]}
                                                                             UN «si» para toda la secuencia
    {"id": "g1", "pinza": {"senal": "DO7", "valor": 1}}                      escribir la DO de la pinza (con «si»)
    Cualquier propuesta puede llevar "partida": [J1..J6 grados]: si el brazo no está ahí (±1°) se rechaza sin preguntar.
    En una secuencia también vale un paso {"pinza": {...}, "pausa_s": 1}.
Esta terminal muestra cada propuesta (ejes actuales y destino, salto máximo, punta prevista) y SOLO mueve si el
operador escribe «si». Un «si» vale para una línea. Las respuestas van a cola_resultados.jsonl. La contraseña RWS se
pide una vez y no se guarda. Ctrl-C en la PC NO detiene el robot: Stop/paro en el FlexPendant.

    brazo vision-cola --perfil ../salidas/vision/sesion_cw/perfil.yaml [--modulo v4] [--simulado]
"""

import argparse
import getpass
import json
import math
import threading
import time
from datetime import datetime
from pathlib import Path

from irb120_vision.toque_robot import CAMPOS, NOMBRE_TOQUES, guardar, punta

COLA = 'cola_movimientos.jsonl'
RESULTADOS = 'cola_resultados.jsonl'
BLOQUEO = 'CICLO_BLOQUEADO.txt'      # si existe en la carpeta de la sesión, el ciclo con robot real no arranca (dentro va el motivo)
SALTO_MAX_DEG = 30.   # una propuesta con un eje que cambie más que esto se rechaza sin preguntar
TOL_PARTIDA_DEG = 1.0   # la postura real debe coincidir con "partida" (si la propuesta la trae) por eje
TOL_LLEGADA_DEG = 0.5   # tras mover, cada eje medido debe estar a menos de esto del destino (move_to ya corrige a 0,02°)
PINZA_ESPERA_S = 1.5    # tiempo máximo para que la salida de la pinza se vea también en el valor físico
LIMITES = [(-165, 165), (-110, 110), (-110, 70), (-160, 160), (-120, 120), (-400, 400)]


RUTINAS_SERVIDOR = ('ServidorPC',)
# 16/12 (módulo v6): curva con la que se pasa por un punto intermedio sin parar (mm alrededor del punto): por el aire, normal, junto a la caja
ZONA_LIBRE_MM, ZONA_NORMAL_MM, ZONA_LENTA_MM = 20, 8, 2


def velocidad_de(robot, paso):
    v = robot.velocidad
    return getattr(robot, 'velocidad_agarre', v) if paso.get('lento') is True else getattr(robot, 'velocidad_libre', v) if paso.get('libre') is True else v


def zona_de(paso):
    return int(paso.get('zona', ZONA_LENTA_MM if paso.get('lento') is True else ZONA_LIBRE_MM if paso.get('libre') is True else ZONA_NORMAL_MM))


def juntar(pasos, maximo):
    """Índices de los pasos agrupados: movimientos seguidos (sin pinza, registro ni pausa entre ellos) van en una ruta de hasta `maximo` puntos."""
    grupos = []
    for i, p in enumerate(pasos):
        previo = pasos[i - 1] if i else {}
        if grupos and 'q' in p and 'q' in previo and not previo.get('pausa_s') and not previo.get('registrar') and len(grupos[-1]) < maximo:
            grupos[-1].append(i)
        else:
            grupos.append([i])
    return grupos


def rutina_ajena(texto_pp):
    """15/12: con RAPID en marcha en OTRA rutina (p. ej. `ServeJointOrders` de otro programa) rbActivo puede seguir en 1 de antes y
    las órdenes se quedan sin respuesta. → [problema] si el puntero de programa no está en ServidorPC, [] si sí."""
    if any(r in str(texto_pp) for r in RUTINAS_SERVIDOR):
        return []
    rutina = next((w for w in str(texto_pp).split() if w[:1].isupper() and w.isalpha() and w not in ('T_ROB1',)), '?')
    return [f'RAPID corre otra rutina ({rutina}), no ServidorPC: Stop en el FlexPendant y vuelve a abrir la cola '
            '(ofrece arrancar ServidorPC; luego «Iniciar»)']


def fk_punta(q, punta_mm):
    """Punta prevista con la FK del proyecto (brida) → (xyz mm, inclinación °)."""
    import numpy as np
    from irb120_control.panel.verificacion import fk_matriz
    T = fk_matriz(list(q), 'brida')
    p = T[:3, 3] * 1000. + T[:3, 2] * punta_mm
    inc = math.degrees(math.acos(max(-1., min(1., -float(T[2, 2])))))
    return [float(v) for v in p], inc


def validar(q, actual):
    if not (isinstance(q, list) and len(q) == 6 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in q)):
        return 'q debe tener 6 números finitos'
    for i, (v, (lo, hi)) in enumerate(zip(q, LIMITES)):
        if not lo <= v <= hi:
            return f'J{i + 1}={v:g} fuera de [{lo}, {hi}]'
    salto = max(abs(a - b) for a, b in zip(q, actual))
    if salto > SALTO_MAX_DEG:
        return f'salto de {salto:.1f}° > {SALTO_MAX_DEG:g}°: partir el movimiento'
    return None


def seis_numeros(q):
    return (isinstance(q, list) and len(q) == 6
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in q))


def revisar_partida(d, actual):
    """Motivo de rechazo si la propuesta trae "partida" y el brazo real no está ahí (o está mal formada); None si todo bien."""
    if 'partida' not in d:
        return None
    previsto = d['partida']
    if not seis_numeros(previsto):
        return f'partida mal formada (deben ser 6 números finitos): {previsto!r}'
    dif, i = max((abs(p - a), i) for i, (p, a) in enumerate(zip(previsto, actual)))
    if dif > TOL_PARTIDA_DEG:
        return (f'el brazo no está en la partida prevista: J{i + 1} previsto {previsto[i]:.2f}° real {actual[i]:.2f}° '
                f'(diferencia {dif:.2f}° > {TOL_PARTIDA_DEG:g}°)')
    return None


def recomprobar_partida(robot, d):
    """Justo antes de mover: alguien pudo mover el brazo mientras la pregunta esperaba. Motivo de error o None."""
    if 'partida' not in d:
        return None
    try:
        motivo = revisar_partida(d, robot.joints()[0])
    except Exception as exc:
        return f'no se pudo leer la postura antes de mover: {exc}'
    return f'la postura cambió mientras se esperaba el «si»; no se movió: {motivo}' if motivo else None


def error_llegada(robot, destino):
    """(motivo, ejes) tras un movimiento: motivo «no llegó: …» si algún eje medido queda a más de TOL_LLEGADA_DEG del
    destino o si no se pueden leer los ejes; ejes reales (o None). move_to ya corrige hasta 0,02°: esto es una medida aparte."""
    try:
        ejes = robot.joints()[0]
    except Exception as exc:
        return f'no llegó: no se pudieron leer los ejes tras mover ({exc})', None
    dif, i = max((abs(a - b), i) for i, (a, b) in enumerate(zip(ejes, destino)))
    if dif > TOL_LLEGADA_DEG:
        return (f'no llegó: J{i + 1} medido {ejes[i]:.2f}° destino {destino[i]:.2f}° '
                f'(diferencia {dif:.2f}° > {TOL_LLEGADA_DEG:g}°)'), ejes
    return None, ejes


def _vale(campo, valor):
    try:
        return float(campo) == float(valor)
    except (TypeError, ValueError):
        return False


def estado_pinza(detalle, valor):
    """Decide con los campos de detalle_senal (texto '0'/'1') si la salida de la pinza quedó como se pidió →
    ('ok' | 'sin_fisico' | 'mal', texto). OJO: pvalue confirma la salida de la tarjeta d652, NO que los dedos se
    movieron ni que la caja esté sujeta: eso lo mira el operador."""
    campos = {k: detalle.get(k) for k in ('lvalue', 'pvalue', 'lstate', 'phstate')}
    texto = ' '.join(f'{k}={v}' for k, v in campos.items())
    if not _vale(campos['lvalue'], valor) or str(campos['lstate']).strip().lower() == 'simulated':
        return 'mal', texto
    if campos['pvalue'] is None or campos['phstate'] is None:
        return 'sin_fisico', 'valor físico NO leído: mira la pinza (' + texto + ')'
    if str(campos['phstate']).strip().lower() != 'valid' or not _vale(campos['pvalue'], valor):
        return 'mal', texto
    return 'ok', texto


class Simulado:
    """Robot ficticio para probar el flujo sin red (FK del proyecto)."""
    module_version = 'simulado'

    def __init__(self, q):
        self.q = list(q)

    def joints(self):
        return [list(self.q), [9e9] * 6]

    velocidad = 10
    velocidad_libre = 10
    velocidad_agarre = 10
    ruta_max = 1            # como la v4; 12 = como la v6
    do7 = 0

    def pinza(self, senal, valor):
        self.do7 = valor
        return valor

    def leer_pinza(self):
        return {'senal': 'DO7', 'valor': self.do7}

    def velocidad_actual(self):
        return self.velocidad

    def mover(self, q, libre=False, lento=False):
        self.q = list(q)
        return {'max_error_deg': 0.}

    def mover_ruta(self, puntos):
        for q, _, _ in puntos:
            r = self.mover(q)
        return r

    def leer_punta(self, punta_mm):
        p, inc = fk_punta(self.q, punta_mm)
        return p, inc, p, [1., 0., 0., 0.], list(self.q)


class Real:
    ruta_max = 1            # puntos por orden

    def __init__(self, sesion, base, modulo, velocidad=10, velocidad_libre=None, velocidad_agarre=None):
        from irb120_control.rws_mover import Mover
        import requests
        self.sesion, self.base, self.velocidad = sesion, base, velocidad
        self.velocidad_libre = max(velocidad, velocidad_libre or velocidad)    # tramos por el aire («libre» en la propuesta)
        self.velocidad_agarre = min(velocidad, velocidad_agarre or velocidad)  # 16/12: bajada a la caja y agarre («lento»)
        self.m = Mover(sesion, base, session_factory=requests.Session, modulo=modulo)
        ident = self.m.connect()
        self.module_version = self.m.module_version
        print(f"Controlador {ident['name']} | RobotWare {ident['rwversionname']} | módulo {self.m.module_version}")
        if self.m.is_v6():               # 16/12: la v6 hace lo de la v4 y además rutas sin paradas
            self.m.modulo = 'v6'
            self.ruta_max = 12
        print('Movimiento: ' + ('continuo, sin paradas en los puntos intermedios (v6)' if self.ruta_max > 1 else 'con una parada por punto (v4)'))
        self.m.sondeo_s = 0.08           # 16/12: preguntar más seguido si llegó (antes cada 0,25 s)
        self.parar_keeper = self.m.start_keeper()
        from irb120_control.celda_profinet.rws_io import RwsIo
        self.io = RwsIo(sesion, base, 'DeviceNet', 'd652', 4.)

    def pinza(self, senal, valor):
        """Escribe la DO y sondea hasta PINZA_ESPERA_S que lvalue y pvalue valgan `valor` (phstate valid, no simulada).
        Si RWS no da el valor físico no es error: queda `self.aviso` para el resultado."""
        self.aviso = None
        with self.m.lock:
            self.io.escribir(senal, valor)
            fin = time.monotonic() + PINZA_ESPERA_S
            while True:
                detalle = self.io.detalle_senal(senal)
                estado, texto = estado_pinza(detalle, valor)
                if estado == 'ok':
                    return int(float(detalle['lvalue']))
                if estado == 'sin_fisico':
                    self.aviso = texto
                    print(f'  AVISO: {texto}')
                    return int(float(detalle['lvalue']))
                if time.monotonic() >= fin:
                    raise RuntimeError(f'la pinza {senal} no confirmó {valor} en {PINZA_ESPERA_S:g} s: {texto}')
                time.sleep(0.1)

    def joints(self):
        with self.m.lock:
            return self.m.joints()

    def problemas(self):
        with self.m.lock:
            st = self.m.status()
            p = self.m.ready(st)
            if st.get('execution') == 'running' and hasattr(self.m, 'pointer'):
                p += rutina_ajena(self.m.pointer()[1])
            return p

    def velocidad_actual(self):
        with self.m.lock:
            return self.m.num('pcVelPct')

    def leer_pinza(self):
        """Estado REAL de la salida de la pinza (DO7), o None si no se puede leer: otra persona o el FlexPendant pudieron cambiarla."""
        try:
            with self.m.lock:
                v = self.io.detalle_senal('DO7').get('lvalue')
            return {'senal': 'DO7', 'valor': int(float(v))}
        except Exception:
            return None

    def selector_velocidad(self):
        """% del selector de velocidad del FlexPendant (solo lectura), o None. Multiplica a pcVelPct: el 15/12 estaba bajo y pedir
        30 % iba más lento que 10 % con el selector a 100 %."""
        try:
            from irb120_control.rws_mover import single
            ruta = '/rw/panel/speedratio'
            with self.m.lock:
                self.m.extra_reads = set(self.m.extra_reads) | {ruta}      # GET: solo lectura
                return int(float(single(self.m.read(ruta), 'speedratio')))
        except Exception:
            return None

    def mover(self, q, libre=False, lento=False):
        vel = self.velocidad_agarre if lento else self.velocidad_libre if libre else self.velocidad
        with self.m.lock:
            if int(round(self.m.num('pcVelPct'))) != vel:
                # 16/12: sin las ~12 lecturas de set_speed (move_to comprueba el estado igual antes de mover); la de vuelta se mantiene
                self.m.write('pcVelPct', str(int(vel)))
                if int(round(self.m.num('pcVelPct'))) != vel:
                    raise RuntimeError('no se pudo fijar la velocidad; no se mueve')
            goal = [list(q), [9e9] * 6]
            return self.m.move_to(goal, self.m.step_limit() if hasattr(self.m, 'step_limit') else 40., 120.)

    def mover_ruta(self, puntos):
        """[(q, velocidad %, zona mm)] en una sola orden, sin parar en los intermedios (v6)."""
        with self.m.lock:
            return self.m.send_ruta(puntos, 180.)

    def leer_punta(self, punta_mm):
        from irb120_vision.toque_robot import leer
        with self.m.lock:
            brida, q, ejes = leer(self.sesion, self.base)
        p, inc = punta(brida, q, punta_mm)
        return p, inc, brida, q, ejes

    def arrancar_si_hace_falta(self, entrada=None):
        """Como `brazo sesion` en AUTO: el FlexPendant no deja «PP a rutina» en AUTO, así que la PC pone el PP en
        LabJointRws/ServidorPC y arranca RAPID (con el «si» del operador); luego el operador pulsa «Iniciar»."""
        entrada = entrada or preguntar
        with self.m.lock:
            st = self.m.status()
            ajena = rutina_ajena(self.m.pointer()[1]) if st['execution'] == 'running' and hasattr(self.m, 'pointer') else []
        if ajena:      # 15/12: otro programa en marcha (rbActivo pudo quedar en 1): pedir Stop y seguir como con RAPID detenido
            print(ajena[0])
            print('Esperando el Stop en el FlexPendant (2 min)...')
            for _ in range(240):
                time.sleep(0.5)
                with self.m.lock:
                    st = self.m.status()
                if st['execution'] != 'running':
                    break
            else:
                return
        if st['opmode'] != 'AUTO' or st['execution'] == 'running':
            return
        r = entrada('RAPID detenido. ¿Arrancar ServidorPC desde la PC (PP a LabJointRws/ServidorPC + Start)? '
                    'Escribe «si»: ').strip().lower()
        if r not in ('si', 'sí'):
            print('No se arrancó. Sin servidor no se puede mover.')
            return
        if st.get('ctrlstate') != 'motoron':      # 15/12: antes la cola se cerraba con un error si faltaba Motors On
            print('MOTORES APAGADOS: pulsa el botón Motors On del controlador (espero 2 min)...')
            for _ in range(240):
                time.sleep(0.5)
                with self.m.lock:
                    st = self.m.status()
                if st.get('ctrlstate') == 'motoron':
                    print('Motores encendidos ✔')
                    break
            else:
                print('Los motores siguen apagados: no se arrancó RAPID. Pulsa Motors On y vuelve a abrir la cola.')
                return
        with self.m.lock:
            self.m.start_server(echo=print)
        print('RAPID arrancado: pulsa «Iniciar» en el FlexPendant (tienes 120 s).')
        for _ in range(240):
            time.sleep(0.5)
            if not self.problemas():
                print('ServidorPC ACTIVO: listo para recibir órdenes.')
                return
        print('ServidorPC sigue sin estar activo:', '; '.join(self.problemas()))

    def cerrar(self):
        self.parar_keeper.set()
        try:
            self.m.rmmp.close()
        except Exception:
            pass
        try:
            from irb120_control.rws_mover import logout
            logout(self.m)
        except Exception:
            pass


# 16/12: estado del robot para el puente con el PLC (RB_Listo). None = sin robot real (simulado): se da por listo.
ROBOT_ACTUAL = {'robot': None, 'simulado': False}      # simulado: lo pone bucle() si el robot es el ficticio


def problemas_robot():
    """[] si el robot real puede recibir órdenes (ServidorPC activo, AUTO, motores...), o la lista de lo que falta."""
    r = ROBOT_ACTUAL['robot']
    if r is None or not hasattr(r, 'problemas'):
        return []
    try:
        return r.problemas()
    except Exception as exc:
        return [f'sin lectura del robot: {exc}']


def selector_robot():
    """% del selector del FlexPendant del robot real, o None (simulado o sin lectura)."""
    r = ROBOT_ACTUAL['robot']
    return r.selector_velocidad() if hasattr(r, 'selector_velocidad') else None


def automatica(texto):
    """15/12 (presentación): responde «si» sola y lo deja escrito. Las comprobaciones de la cola (partida, llegada, DO7 física,
    saltos y pisos) siguen todas; solo falta el operador. Se activa con --automatico / --presentacion tras escribir AUTO."""
    print(texto + 'si  [AUTOMÁTICO]', flush=True)
    return 'si'


def preguntar(texto):
    """input() que antes DESCARTA lo tecleado mientras no había pregunta (13/12: un «si» escrito de más con la cola en
    espera confirmó solo la propuesta siguiente y el robot se movió)."""
    try:
        import sys
        import termios
        if sys.stdin.isatty():
            termios.tcflush(sys.stdin, termios.TCIFLUSH)
    except (ImportError, OSError, ValueError):
        pass
    return input(texto)


def responder(ruta, fila):
    fila = {'fecha': datetime.now().isoformat(timespec='seconds'), **fila}
    with ruta.open('a', encoding='utf-8') as f:
        f.write(json.dumps(fila, ensure_ascii=False) + '\n')


def registrar_toque(ruta, etiqueta, p, inc, brida, q, ejes, punta_mm):
    fila = {'fecha': datetime.now().isoformat(timespec='seconds'), 'etiqueta': etiqueta,
            'X': round(p[0], 2), 'Y': round(p[1], 2), 'Z': round(p[2], 2),
            'brida_x': round(brida[0], 2), 'brida_y': round(brida[1], 2), 'brida_z': round(brida[2], 2),
            'qw': q[0], 'qx': q[1], 'qy': q[2], 'qz': q[3], 'inclinacion_deg': round(inc, 2), 'punta_mm': punta_mm}
    fila.update({f'j{i + 1}': (None if ejes is None else round(ejes[i], 3)) for i in range(6)})
    guardar(ruta, fila)


def tramo_z_min(qa, qb, punta_mm, n=12):
    """Z mínima de la punta en la interpolación articular qa→qb (MoveAbsJ)."""
    return min(fk_punta([a + (b - a) * k / n for a, b in zip(qa, qb)], punta_mm)[0][2] for k in range(n + 1))


def ejecutar_secuencia(robot, d, toques, res, punta_mm, entrada, al_paso=lambda i, n, texto: None):
    """Valida la secuencia entera (saltos, límites y piso de Z en todo el recorrido), pide UN «si» y la ejecuta."""
    ident, pasos = d.get('id'), d.get('secuencia') or []
    z_piso = d.get('z_min')
    if not isinstance(z_piso, (int, float)):
        return {'id': ident, 'resultado': 'rechazada', 'motivo': 'la secuencia necesita z_min (piso de la punta, mm)'}
    actual = robot.joints()[0]
    motivo = revisar_partida(d, actual)
    if motivo:
        return {'id': ident, 'resultado': 'rechazada', 'motivo': motivo}
    previo, zmin, zmax, resumen = actual, 1e9, -1e9, []
    for i, paso in enumerate(pasos, 1):
        if 'pinza' in paso:
            pz = paso['pinza']
            if not (isinstance(pz, dict) and str(pz.get('senal', '')).startswith('DO') and pz.get('valor') in (0, 1)):
                return {'id': ident, 'resultado': 'rechazada', 'motivo': f'paso {i}: pinza inválida {pz!r}'}
            resumen.append(f'    {i:2d}. PINZA {pz["senal"]} = {pz["valor"]}' + (f'  [espera {paso["pausa_s"]} s]' if paso.get('pausa_s') else ''))
            continue
        q = paso.get('q')
        motivo = validar(q, previo)
        if motivo:
            return {'id': ident, 'resultado': 'rechazada', 'motivo': f'paso {i}: {motivo}'}
        zt = tramo_z_min(previo, q, punta_mm)
        p, inc = fk_punta(q, punta_mm)
        if zt < z_piso:
            return {'id': ident, 'resultado': 'rechazada', 'motivo': f'paso {i}: la punta bajaría a Z={zt:.0f} < piso {z_piso}'}
        zmin, zmax = min(zmin, zt), max(zmax, p[2])
        resumen.append(f'    {i:2d}. punta X={p[0]:.0f} Y={p[1]:.0f} Z={p[2]:.0f} incl {inc:.0f}°'
                       + (f'  [guarda «{paso["registrar"]}»]' if paso.get('registrar') else '')
                       + (f'  [espera {paso["pausa_s"]} s]' if paso.get('pausa_s') else ''))
        previo = q
    if not pasos:
        return {'id': ident, 'resultado': 'rechazada', 'motivo': 'secuencia vacía'}
    print(f'\n[{ident}] SECUENCIA: {d.get("nota", "")}')
    print('\n'.join(resumen))
    print(f'  {len(pasos)} órdenes; la punta va entre Z={zmin:.0f} y {zmax:.0f} mm (piso {z_piso}); '
          f'velocidad {robot.velocidad} % ({2.5 * robot.velocidad:.0f} mm/s)'
          + (f', por el aire {robot.velocidad_libre} %' if getattr(robot, 'velocidad_libre', robot.velocidad) != robot.velocidad
             and any(s.get('libre') for s in pasos) else '')
          + (f', bajada y agarre {robot.velocidad_agarre} %' if getattr(robot, 'velocidad_agarre', robot.velocidad) != robot.velocidad
             and any(s.get('lento') for s in pasos) else '') + '. Paro de emergencia a mano.')
    try:
        r = entrada('  ¿Ejecutar la secuencia completa? Escribe «si»: ').strip().lower()
    except EOFError:
        r = ''
    if r not in ('si', 'sí'):
        print('  No se movió.')
        return {'id': ident, 'resultado': 'no_confirmada', 'respuesta': r}
    motivo = recomprobar_partida(robot, d)
    if motivo:
        print(f'  {motivo}')
        return {'id': ident, 'resultado': 'error', 'paso': 0, 'motivo': motivo, 'hechos': []}
    hechos = []
    for grupo in juntar(pasos, getattr(robot, 'ruta_max', 1)):
        i, paso = grupo[-1] + 1, pasos[grupo[-1]]             # con ruta (v6) se comprueba la llegada al último punto del grupo
        # 16/12 02:40: `mover` ya comprueba el estado del controlador antes de cada orden; repetirlo aquí (~12 lecturas RWS) costaba ~0,4 s por paso
        problemas = robot.problemas() if hasattr(robot, 'problemas') and (grupo[0] == 0 or 'pinza' in paso) else []
        if problemas:
            print(f'  paso {i}: NO LISTO: ' + '; '.join(problemas))
            return {'id': ident, 'resultado': 'error', 'paso': i, 'motivo': problemas, 'hechos': hechos}
        al_paso(i, len(pasos), 'pinza' if 'pinza' in paso else 'mover')
        if 'pinza' in paso:
            try:
                antes = robot.leer_pinza() if hasattr(robot, 'leer_pinza') else None
                leido = robot.pinza(paso['pinza']['senal'], paso['pinza']['valor'])
            except Exception as exc:
                print(f'  paso {i}: PINZA DETENIDO: {exc}')
                return {'id': ident, 'resultado': 'error', 'paso': i, 'motivo': str(exc), 'hechos': hechos}
            print(f'  paso {i}/{len(pasos)} pinza {paso["pinza"]["senal"]} = {leido}')
            hechos.append({'paso': i, 'pinza': paso['pinza'], 'leido': leido})
            if getattr(robot, 'aviso', None):
                hechos[-1]['aviso'] = robot.aviso
            # 16/12: «abrir» una pinza que ya estaba abierta no necesita esperar a los dedos (~1 s, tres veces por caja)
            if paso.get('pausa_s') and not (antes and antes['valor'] == leido == 0):
                time.sleep(min(float(paso['pausa_s']), 30.))
            continue
        try:
            if len(grupo) > 1:
                robot.mover_ruta([(pasos[k]['q'], velocidad_de(robot, pasos[k]), zona_de(pasos[k])) for k in grupo])
            else:
                robot.mover(paso['q'], **({'lento': True} if paso.get('lento') is True else
                                          {'libre': True} if paso.get('libre') is True else {}))
            motivo, reales = error_llegada(robot, paso['q'])
            if motivo:
                print(f'  paso {i}: DETENIDO: {motivo}')
                return {'id': ident, 'resultado': 'error', 'paso': i, 'motivo': motivo, 'ejes': reales, 'hechos': hechos}
            p, inc, brida, qq, ejes = robot.leer_punta(punta_mm)
        except Exception as exc:
            print(f'  paso {i}: DETENIDO: {exc}')
            return {'id': ident, 'resultado': 'error', 'paso': i, 'motivo': str(exc), 'ejes': error_llegada(robot, paso['q'])[1],
                    'hechos': hechos}
        print(f'  paso {i}/{len(pasos)} LLEGADA: punta X={p[0]:.1f} Y={p[1]:.1f} Z={p[2]:.1f} incl {inc:.1f}°')
        hechos.append({'paso': i, 'punta': p, 'inclinacion': inc, 'ejes': ejes})
        if paso.get('registrar'):
            registrar_toque(toques, str(paso['registrar']), p, inc, brida, qq, ejes, punta_mm)
        if paso.get('pausa_s'):
            time.sleep(min(float(paso['pausa_s']), 30.))
    return {'id': ident, 'resultado': 'llegada', 'hechos': hechos}


def omitir_resto(lineas, hechos, res, motivo, procesadas=None):
    """Tras un error o una negativa, las propuestas que ya estaban en la cola se descartan (se replanifican)."""
    for i, linea in enumerate(lineas):
        try:
            d = json.loads(linea)
        except ValueError:
            continue
        if procesadas is not None and i in procesadas:
            continue
        if d.get('id') not in hechos or procesadas is not None:
            hechos.add(d.get('id'))
            if procesadas is not None:
                procesadas.add(i)
            responder(res, {'id': d.get('id'), 'resultado': 'omitida', 'motivo': motivo})
            print(f'[{d.get("id")}] omitida: {motivo}')


def _es_json(linea):
    try:
        return isinstance(json.loads(linea), dict)
    except ValueError:
        return False


def ids_con_resultado(res):
    """Ids que ya tienen resultado. «interrumpida» también cuenta: pudo quedar a medias y hay que proponerla de nuevo."""
    ids = set()
    if res.exists():
        for linea in res.read_text(encoding='utf-8').splitlines():
            try:
                ids.add(json.loads(linea)['id'])
            except (ValueError, KeyError, TypeError):
                pass
    return ids


def bucle(robot, carpeta, punta_mm, entrada=None, periodo=0.5):
    """Ciclo de la cola. Ctrl-C con una propuesta en curso (esperando el «si» o ejecutando) escribe «interrumpida» para
    ella, omite el resto y relanza KeyboardInterrupt; esperando propuestas no escribe nada."""
    marca = {}
    ROBOT_ACTUAL['simulado'] = isinstance(robot, Simulado)
    try:
        _bucle(robot, carpeta, punta_mm, entrada or preguntar, periodo, marca)
    except KeyboardInterrupt:
        res = carpeta / RESULTADOS
        if marca.get('id') is not None and marca['id'] not in ids_con_resultado(res):
            print(f'\n[{marca["id"]}] INTERRUMPIDA con Ctrl-C: no se vuelve a ofrecer; propónla otra vez con un id nuevo. '
                  'Esto NO detiene el robot: el tramo en curso termina.')
            responder(res, {'id': marca['id'], 'resultado': 'interrumpida'})
            omitir_resto(marca['lineas'], marca['hechos'], res, procesadas=marca['procesadas'],
                         motivo='Ctrl-C en la anterior')
        raise


def _bucle(robot, carpeta, punta_mm, entrada, periodo, marca):
    cola, res, toques = carpeta / COLA, carpeta / RESULTADOS, carpeta / NOMBRE_TOQUES
    hechos = ids_con_resultado(res)
    # Se avanza por número de línea: una línea NUEVA con un id ya usado se rechaza a la vista (12/12: dos «g8» se
    # saltaron en silencio). Las líneas que ya estaban al arrancar y cuyo id figura en los resultados están hechas.
    hechas0 = set()
    for i, linea in enumerate(cola.read_text(encoding='utf-8').splitlines() if cola.exists() else []):
        try:
            if json.loads(linea).get('id') in hechos:
                hechas0.add(i)
        except ValueError:
            pass
    procesadas = set()
    sin = [json.loads(l).get('id') for i, l in enumerate(cola.read_text(encoding='utf-8').splitlines() if cola.exists() else [])
           if i not in hechas0 and l.strip() and _es_json(l)]
    if sin:
        print(f'AVISO: {len(sin)} propuesta(s) sin resultado en la cola (se ofrecerán, cada una con su «si»): '
              + ', '.join(str(x) for x in sin))
    print(f'Esperando propuestas en {cola} (Ctrl-C para salir).')
    while True:
        lineas = cola.read_text(encoding='utf-8').splitlines() if cola.exists() else []
        pendiente = None
        marca.clear()
        for i, linea in enumerate(lineas):
            if i in procesadas or not linea.strip():
                continue
            try:
                d = json.loads(linea)
            except ValueError:
                procesadas.add(i)
                continue
            if d.get('id') in hechos:
                procesadas.add(i)
                if i not in hechas0:
                    print(f'\n[{d.get("id")}] RECHAZADA: id repetido (ya se usó); cámbiale el id')
                    responder(res, {'id': d.get('id'), 'resultado': 'rechazada', 'motivo': 'id repetido', 'linea': i})
                continue
            pendiente = d
            procesadas.add(i)
            break
        if pendiente is None:
            time.sleep(periodo)
            continue
        ident = pendiente.get('id')
        hechos.add(ident)
        marca.update(id=ident, lineas=lineas, hechos=hechos, procesadas=procesadas)
        if 'leer' in pendiente:
            p, inc, brida, q, ejes = robot.leer_punta(punta_mm)
            registrar_toque(toques, str(pendiente['leer']), p, inc, brida, q, ejes, punta_mm)
            print(f'[{ident}] leído «{pendiente["leer"]}»: punta X={p[0]:.1f} Y={p[1]:.1f} Z={p[2]:.1f} inclinación {inc:.1f}°')
            pz = robot.leer_pinza() if hasattr(robot, 'leer_pinza') else None
            responder(res, {'id': ident, 'resultado': 'leido', 'punta': p, 'inclinacion': inc, 'ejes': ejes,
                            **({'pinza_leida': pz} if pz else {})})
            continue
        if 'pinza' in pendiente:
            pz = pendiente['pinza']
            if not (isinstance(pz, dict) and str(pz.get('senal', '')).startswith('DO') and pz.get('valor') in (0, 1)):
                responder(res, {'id': ident, 'resultado': 'rechazada', 'motivo': f'pinza inválida {pz!r}'})
                continue
            motivo = revisar_partida(pendiente, robot.joints()[0]) if 'partida' in pendiente else None
            if motivo:
                print(f'\n[{ident}] RECHAZADA sin preguntar: {motivo}')
                responder(res, {'id': ident, 'resultado': 'rechazada', 'motivo': motivo})
                omitir_resto(lineas, hechos, res, procesadas=procesadas, motivo='propuesta anterior rechazada')
                continue
            print(f'\n[{ident}] PINZA: escribir {pz["senal"]} = {pz["valor"]}. {pendiente.get("nota", "")}')
            print('  Mueve aire y dedos: manos lejos de la pinza.')
            try:
                r = entrada('  ¿Escribir la señal? Escribe «si»: ').strip().lower()
            except EOFError:
                r = ''
            if r not in ('si', 'sí'):
                print('  No se escribió.')
                responder(res, {'id': ident, 'resultado': 'no_confirmada', 'respuesta': r})
                omitir_resto(lineas, hechos, res, procesadas=procesadas, motivo='el operador no confirmó la anterior')
                continue
            try:
                motivo = recomprobar_partida(robot, pendiente)
                if motivo:
                    raise RuntimeError(motivo)
                leido = robot.pinza(pz['senal'], pz['valor'])
                print(f'  {pz["senal"]} leído = {leido}')
                fila = {'id': ident, 'resultado': 'escrita', 'leido': leido,
                        'hechos': [{'paso': 1, 'pinza': dict(pz), 'leido': leido}]}   # 16/12: el estado de la pinza se lee de aquí
                if getattr(robot, 'aviso', None):
                    fila['aviso'] = robot.aviso
                responder(res, fila)
            except Exception as exc:
                print(f'  DETENIDO: {exc}')
                responder(res, {'id': ident, 'resultado': 'error', 'motivo': str(exc)})
                omitir_resto(lineas, hechos, res, procesadas=procesadas, motivo='error en la anterior')
            continue
        if 'secuencia' in pendiente:
            fila = ejecutar_secuencia(robot, pendiente, toques, res, punta_mm, entrada)
            if fila['resultado'] == 'rechazada':
                print(f'\n[{ident}] RECHAZADA sin preguntar: {fila["motivo"]}')
            responder(res, fila)
            if fila['resultado'] != 'llegada':
                omitir_resto(lineas, hechos, res, procesadas=procesadas, motivo='la secuencia anterior no terminó')
            continue
        problemas = robot.problemas() if hasattr(robot, 'problemas') else []
        if problemas:
            print(f'\n[{ident}] NO LISTO, no se pregunta: ' + '; '.join(problemas))
            responder(res, {'id': ident, 'resultado': 'no_listo', 'motivo': problemas})
            omitir_resto(lineas, hechos, res, procesadas=procesadas, motivo='el robot no estaba listo')
            continue
        actual = robot.joints()[0]
        q = pendiente.get('q')
        motivo = revisar_partida(pendiente, actual) or validar(q, actual)
        if motivo:
            print(f'\n[{ident}] RECHAZADA sin preguntar: {motivo}')
            responder(res, {'id': ident, 'resultado': 'rechazada', 'motivo': motivo})
            omitir_resto(lineas, hechos, res, procesadas=procesadas, motivo='propuesta anterior rechazada')
            continue
        prev, inc = fk_punta(q, punta_mm)
        ahora, inc0 = fk_punta(actual, punta_mm)
        salto = max(abs(a - b) for a, b in zip(q, actual))
        print(f'\n[{ident}] {pendiente.get("nota", "")}')
        print('  ejes ahora  : ' + ' '.join(f'{v:7.2f}' for v in actual))
        print('  ejes destino: ' + ' '.join(f'{v:7.2f}' for v in q) + f'   (salto máx {salto:.1f}°)')
        print(f'  punta ahora X={ahora[0]:.0f} Y={ahora[1]:.0f} Z={ahora[2]:.0f} → destino X={prev[0]:.0f} '
              f'Y={prev[1]:.0f} Z={prev[2]:.0f} mm (inclinación {inc:.0f}°)')
        print(f'  velocidad: se fija {robot.velocidad} % de vMax ({2.5 * robot.velocidad:.0f} mm/s, '
              f'{0.6 * robot.velocidad:.0f}°/s); ahora pcVelPct={robot.velocidad_actual():g}')
        try:
            r = entrada('  ¿Mover? Escribe «si» para mover, cualquier otra cosa para saltar: ').strip().lower()
        except EOFError:
            r = ''
        if r not in ('si', 'sí'):
            print('  No se movió.')
            responder(res, {'id': ident, 'resultado': 'no_confirmada', 'respuesta': r})
            omitir_resto(lineas, hechos, res, procesadas=procesadas, motivo='el operador no confirmó la anterior')
            continue
        motivo, llegada = recomprobar_partida(robot, pendiente), None
        try:
            if motivo:
                raise RuntimeError(motivo)
            out = robot.mover(q)
            motivo, llegada = error_llegada(robot, q)
            if motivo:
                raise RuntimeError(motivo)
        except Exception as exc:
            print(f'  DETENIDO: {exc}')
            responder(res, {'id': ident, 'resultado': 'error', 'motivo': str(exc), **({'ejes': llegada} if llegada else {})})
            omitir_resto(lineas, hechos, res, procesadas=procesadas, motivo='error en la anterior')
            continue
        fila = {'id': ident, 'resultado': 'llegada', 'ejes': llegada,
                'error_max_deg': out.get('max_error_deg') if isinstance(out, dict) else None}
        try:
            p, inc, brida, qq, ejes = robot.leer_punta(punta_mm)
            fila.update(punta=p, inclinacion=inc)
            print(f'  LLEGADA: punta X={p[0]:.1f} Y={p[1]:.1f} Z={p[2]:.1f} mm, inclinación {inc:.1f}°')
            if pendiente.get('registrar'):
                registrar_toque(toques, str(pendiente['registrar']), p, inc, brida, qq, ejes, punta_mm)
                print(f'  guardado «{pendiente["registrar"]}» en {toques.name}')
        except Exception as exc:
            print(f'  llegó, pero no se pudo leer la punta: {exc}')
        responder(res, fila)


def anular_pendientes(carpeta):
    """Modo automático: las propuestas que quedaron sin resultado de otra sesión se marcan «omitida» (nadie las confirmaría y el brazo
    puede estar en otro sitio). → cuántas."""
    cola, res = Path(carpeta) / COLA, Path(carpeta) / RESULTADOS
    if not cola.exists():
        return 0
    hechos, n = ids_con_resultado(res), 0
    for linea in cola.read_text(encoding='utf-8').splitlines():
        try:
            ident = json.loads(linea).get('id')
        except (ValueError, AttributeError):
            continue
        if ident is not None and ident not in hechos:
            responder(res, {'id': ident, 'resultado': 'omitida', 'motivo': 'anulada al abrir el modo automático'})
            hechos.add(ident)
            n += 1
    return n


def otras_colas(raiz='/proc'):
    """PID de otras colas con robot real abiertas en esta PC. Dos a la vez leen el MISMO archivo de órdenes: el robot haría todo dos veces."""
    import os
    pids = []
    for d in Path(raiz).iterdir():
        if not d.name.isdigit() or int(d.name) == os.getpid():
            continue
        try:
            args = (d / 'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if (b'irb120_vision.mover_cola' in args or b'irb120_vision.celda_ros.nodo_robot' in args) and b'--simulado' not in args and b'python' in args[0]:
            pids.append(int(d.name))
    return sorted(pids)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--host', default='192.168.125.1')
    ap.add_argument('--user', default='Default User')
    ap.add_argument('--modulo', choices=('v4', 'v5'), default='v4')
    ap.add_argument('--punta-mm', type=float, default=168.)
    ap.add_argument('--velocidad', type=int, default=10, choices=range(1, 31), metavar='1-30',
                    help='%% de vMax (250 mm/s) que se fija antes de cada orden; por defecto 10')
    ap.add_argument('--velocidad-viaje', type=int, default=None, choices=range(1, 101), metavar='1-100',
                    help='%% de vMax en los tramos por el aire (lejos de la caja y del recipiente); por defecto, la misma')
    ap.add_argument('--velocidad-agarre', type=int, default=None, choices=range(1, 31), metavar='1-30',
                    help='16/12: %% de vMax al bajar a la caja y agarrarla (nunca más que --velocidad); por defecto, la misma')
    ap.add_argument('--ciclo', action='store_true', help='15/12: el ciclo automático (ciclo_demo) propone las etapas de cada caja')
    ap.add_argument('--simulado', action='store_true', help='robot ficticio (ensayo sin red ni contraseña)')
    ap.add_argument('--pose-fija', type=float, nargs=3, metavar=('X', 'Y', 'YAW'), help='con --ciclo: caja fija en vez de la vista CW (ensayo)')
    ap.add_argument('--automatico', action='store_true', help='responde «si» sola (presentación); las comprobaciones siguen')
    ap.add_argument('--clave-stdin', action='store_true', help='lee la contraseña RWS de la entrada estándar (tablero web)')
    ap.add_argument('--plc', action='store_true', help='con --presentacion: el PLC avisa la caja detenida (puerto 2000) y el robot actúa')
    ap.add_argument('--ajuste-agarre', action='store_true', help='con --presentacion: calibración de la herramienta con flechas (panel) antes de las cajas')
    ap.add_argument('--calibrar-robot', action='store_true', help='con --presentacion: calibración completa de la cámara con el brazo (sin ArUco)')
    ap.add_argument('--pinza-vacia', action='store_true', help='con --presentacion: si la pinza está cerrada, está VACÍA: abrirla al empezar')
    ap.add_argument('--presentacion', action='store_true', help='automático + cámara (ArUco o calibración rápida) + vista CW + ciclo')
    args = ap.parse_args(argv)
    carpeta = args.perfil.resolve().parent
    parar = threading.Event()
    entrada = automatica if (args.automatico or args.presentacion) else None
    if args.presentacion and not args.simulado:
        n = anular_pendientes(carpeta)
        if n:
            print(f'Anuladas {n} orden(es) que habían quedado pendientes: el modo automático no ejecuta órdenes viejas.')

    def lanzar_hilo():
        """15/12: se llama DESPUÉS de la contraseña y de conectar: antes el hilo escribía encima de la pregunta (parecía saltársela)
        y podía tener ya una caja confirmada, con lo que el robot se movía en cuanto se escribía la clave."""
        if args.presentacion:
            from irb120_vision import presentacion
            threading.Thread(target=presentacion.orquestar, args=(carpeta, args.perfil.resolve()),
                             kwargs={'parar': parar.is_set, 'simulado': args.simulado, 'pose_fija': args.pose_fija, 'plc': args.plc,
                                     'pinza_vacia': args.pinza_vacia, 'calibrar_robot': args.calibrar_robot,
                                     'ajuste_agarre': args.ajuste_agarre},
                             daemon=True).start()
        elif args.ciclo:
            from irb120_vision import ciclo_demo
            leer = (lambda: (tuple(args.pose_fija), 'pose fija (ensayo)')) if args.pose_fija else ciclo_demo.pose_vision
            threading.Thread(target=ciclo_demo.ciclo, args=(carpeta, args.perfil.resolve()),
                             kwargs={'leer': leer, 'parar': parar.is_set}, daemon=True).start()

    if args.simulado:
        print('ROBOT SIMULADO: no se conecta a nada.')
        lanzar_hilo()
        try:
            bucle(Simulado([0.] * 6), carpeta, args.punta_mm, entrada=entrada)
        except KeyboardInterrupt:
            print('\nSalida.')
        finally:
            parar.set()
        return 0
    bloqueo = carpeta / BLOQUEO
    if bloqueo.is_file() and (args.presentacion or args.ciclo or args.automatico):
        print(f'NO EMPIEZA: ciclo BLOQUEADO.\n{bloqueo.read_text(encoding="utf-8").strip()}\n(Para desbloquear, cuando esté resuelto: borrar {bloqueo})')
        parar.set()
        return 1
    otras = otras_colas()
    if otras:
        print(f'NO EMPIEZA: ya hay otra cola del robot abierta (proceso {", ".join(map(str, otras))}). Ciérrala con Ctrl-C en su terminal y '
              'vuelve a lanzar: con dos a la vez el robot repetiría las órdenes.')
        parar.set()
        return 1
    import requests
    from requests.auth import HTTPDigestAuth
    if args.clave_stdin:
        import sys
        clave = sys.stdin.readline().rstrip('\n')
    else:
        clave = getpass.getpass(f'Contraseña RWS de "{args.user}" (no se guarda; NO se ve al escribir, Enter al final): ')
    robot = None
    try:
        with requests.Session() as s:
            s.trust_env = False
            s.auth = HTTPDigestAuth(args.user, clave)
            del clave
            robot = Real(s, f'http://{args.host}', args.modulo, args.velocidad, args.velocidad_viaje, args.velocidad_agarre)
            ROBOT_ACTUAL['robot'] = robot
            robot.arrancar_si_hace_falta(entrada)
            for p in robot.problemas():
                print('FALTA:', p)
            sel = robot.selector_velocidad() if hasattr(robot, 'selector_velocidad') else None
            print('Selector de velocidad del FlexPendant: ' + ('no se pudo leer' if sel is None else f'{sel} %'
                  + ('' if sel >= 100 else f' → el robot irá al {args.velocidad * sel / 100:.0f} % real. Para el tiempo previsto, 100 %.')))
            lanzar_hilo()
            bucle(robot, carpeta, args.punta_mm, entrada=entrada)
    except KeyboardInterrupt:
        print('\nSalida en la PC. Esto NO detiene el robot: Stop en el FlexPendant.')
    finally:
        parar.set()
        if robot is not None:
            robot.cerrar()
    return 0


if __name__ == '__main__':
    # 15/12: con `python -m` este archivo se llama __main__ y los hilos importan OTRA copia (irb120_vision.mover_cola) con su propio
    # ROBOT_ACTUAL vacío: el puente creía al robot siempre listo y no veía el selector de velocidad. Usar siempre la copia importada.
    from irb120_vision.mover_cola import main as _main
    raise SystemExit(_main())
