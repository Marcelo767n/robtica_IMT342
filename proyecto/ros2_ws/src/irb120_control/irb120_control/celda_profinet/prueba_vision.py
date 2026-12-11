"""Prueba de simulación del lazo visión → color → PLC → retiro (`brazo celda-prueba [--rapida]`). Sin ROS, sin cámara,
sin robot ni PLC reales; reloj VIRTUAL y determinista (sin dormir).

Encadena, a 10 Hz de reloj virtual:
  cuadros REALES del dataset del 9/12 (en streaming, con sus tiempos reales; 1 de cada 2 en ráfagas largas)
  → DetectorCW + VotoCW (+ pose y agarre con la calibración PROVISIONAL, como `brazo vision cw`) → lectura
  (`puente_rviz.lectura_dict`) → FuenteCW → Maquina (lado robot) ↔ LogicaPlc pasando por los bytes reales del telegrama
  (TramaRobot/TramaPlc pack/unpack) y un brazo simulado simple que ejecuta las órdenes `enviar`/`cancelar`.
Simula PLC_CajaEnLectura cuando la caja se detiene (o al final de la ráfaga si no hay caja) y, desde ese instante, la
caja queda parada: el último cuadro se repite (la escena es estática).

No maquilla nada: si una toma real falla (color equivocado, retiro imposible…) se informa tal cual y el código de
salida es distinto de 0. Informe: proyecto/salidas/celda_prueba/<fecha>.md (carpeta ignorada por git).

Valores de PRUEBA, no medidos: la postura `dejar`, las cajas de zona, la calibración (provisional) y el brazo simulado."""
import argparse
import csv
from dataclasses import dataclass, field
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from irb120_control.celda_profinet import config
from irb120_control.celda_profinet.color.fuente_cw import FuenteCW
from irb120_control.celda_profinet.logica_plc import LogicaPlc
from irb120_control.celda_profinet.maquina import Entrada, Maquina
from irb120_control.celda_profinet.pinza import PinzaIo
from irb120_control.celda_profinet.senales import BITS_RESULTADO, RESULTADOS
from irb120_control.celda_profinet.telegrama import TramaPlc, TramaRobot, codigo_fase

DT = .1                                # tic del lado robot, el PLC y la visión (10 Hz)
T_ROBOT_S = 15.                        # T_Robot del PLC
BALANCE = [1.603, 1., 1.136]
POLIGONO = [[230, 303], [528, 318], [528, 426], [230, 400]]
INCLINACIONES = (0., 15., 30., 45.)    # como la demo: pinza vertical y, si no llega, inclinada
DEJAR_PRUEBA = [-60., 25., 0., 0., 40., 0.]   # NO medido: stand-in de «dónde dejar la caja»
Q_REPOSO = [0., 0., 0., 0., 30., 0.]
LIMITES = [(-165, 165), (-110, 110), (-110, 70), (-160, 160), (-120, 120), (-400, 400)]
CAJAS = [('cubo_50', 50, 50, 50), ('prisma_150x25x90', 150, 25, 90)]
ESTATICAS_NEGRO = ['est_negro_01', 'est_negro_02', 'est_negro_07', 'est_negro_08']
ESTATICAS_BLANCO = ['est_blanco_01', 'est_blanco_02', 'est_blanco_07', 'est_blanco_08']


def _raiz():
    for base in Path(__file__).resolve().parents:
        if base.name == 'ros2_ws':
            return base.parent
    return Path.cwd()


DATASET = _raiz() / 'salidas' / 'vision' / 'dataset_2026-12-09'
CALIBRACION = _raiz() / 'ros2_ws' / 'src' / 'irb120_vision' / 'config' / 'cinta_base.provisional.yaml'


# ======================================================================================= cuadros reales

class Toma:
    """Una toma del dataset: PNG leídos al vuelo y sus tiempos reales (tiempos.csv); `cada` = 1 de cada N cuadros."""

    def __init__(self, nombre, cada=None):
        self.nombre, self.carpeta = nombre, DATASET / nombre
        self.archivos = sorted(self.carpeta.glob('*.png'))
        if not self.archivos:
            raise FileNotFoundError(f'no hay cuadros en {self.carpeta}')
        with open(self.carpeta / 'tiempos.csv', newline='', encoding='utf-8') as f:
            tiempos = [float(r['t_monotonic_s']) for r in csv.DictReader(f)]
        if len(tiempos) != len(self.archivos):
            raise ValueError(f'{nombre}: {len(tiempos)} tiempos para {len(self.archivos)} cuadros')
        self.cada = cada or (2 if len(self.archivos) > 100 else 1)
        self.indices = list(range(0, len(self.archivos), self.cada))
        self.t = [tiempos[i] - tiempos[0] for i in self.indices]
        d = np.diff(self.t)
        self.periodo = float(np.median(d)) if len(d) else .02
        self.etiqueta = (self.carpeta / 'etiqueta.txt').read_text(encoding='utf-8').strip()

    def __len__(self):
        return len(self.indices)

    def cuadro(self, k):
        img = cv2.imread(str(self.archivos[self.indices[k]]), cv2.IMREAD_COLOR)
        if img is None:
            raise RuntimeError(f'no se pudo leer {self.archivos[self.indices[k]]}')
        return img

    def dt(self, k):
        return self.t[k] - self.t[k - 1] if 0 < k < len(self.t) else self.periodo


class Camara:
    """Cámara virtual: entrega los cuadros de una (o dos intercaladas) tomas con sus tiempos reales. Al terminar la
    ráfaga repite el último cuadro (la escena sigue estática). `congelar()` = la caja está parada: se repite el cuadro
    actual; `liberar()` reanuda la ráfaga; `matar()` = la cámara muere (no hay cuadros nuevos)."""

    def __init__(self, tomas, intercalar=False, desplazar=None):
        self.tomas, self.intercalar, self.desplazar = tomas, intercalar, desplazar
        self.k, self.t_prox, self.ultimo = 0, tomas[0].t[0], None
        self.congelada = self.muerta = False
        self._i = 0

    @property
    def agotada(self):
        return not self.intercalar and self.k >= len(self.tomas[0])

    @property
    def avance(self):
        return min(1., self.k / max(1, len(self.tomas[0])))

    def congelar(self):
        self.congelada = True

    def liberar(self):
        self.congelada = False

    def matar(self):
        self.muerta = True

    def _imagen(self):
        if (self.congelada and not self.intercalar) or self.agotada:
            img = self.ultimo
        else:
            if self.intercalar:      # alterna cuadros de las dos tomas sin parar (la escena nunca se queda quieta)
                toma = self.tomas[self._i % len(self.tomas)]
                img = toma.cuadro((self._i // len(self.tomas)) % len(toma))
            else:
                toma = self.tomas[0]
                img = toma.cuadro(min(self.k, len(toma) - 1))
            if self.desplazar:
                m = np.float32([[1, 0, self.desplazar[0]], [0, 1, self.desplazar[1]]])
                img = cv2.warpAffine(img, m, (img.shape[1], img.shape[0]), borderMode=cv2.BORDER_REPLICATE)
            self.ultimo = img
            self.k += 1
            self._i += 1
        return img

    def avanzar(self, t):
        """[(t_cuadro, imagen)] de los cuadros que ya tocan a las `t` (reloj virtual)."""
        salida = []
        while not self.muerta and self.t_prox <= t + 1e-9:
            t_cuadro = self.t_prox
            img = self._imagen()
            salida.append((t_cuadro, img))
            k = self.k
            quieta = (self.congelada and not self.intercalar) or self.agotada
            self.t_prox += self.tomas[0].periodo if quieta or self.intercalar else self.tomas[0].dt(k)
        return salida


# ======================================================================================= visión (como SesionCW)

class SesionVirtual:
    """Lo mismo que hace `SesionCW` por cuadro (detector, voto, pose a ≤ 5 Hz, agarre, verificación de cámara a 1 Hz)
    pero con reloj virtual. `instantanea(ahora)` devuelve el mismo diccionario que SesionCW.instantanea()."""

    def __init__(self, calib, referencia_gris, simulado=True):
        from irb120_vision.cinta_base import DetectorMovimiento, mascara_exclusion
        from irb120_vision.detector_cw import DetectorCW, ParametrosCW, VotoCW
        from irb120_vision.pose_caja import Caja, ConfigAgarre, SuavizadorPose, crear_resolver_ik
        self.params = ParametrosCW(poligono_px=POLIGONO, balance_bgr=BALANCE)
        self.det, self.voto = DetectorCW(self.params), VotoCW(self.params)
        self.calib, self.simulado = calib, simulado
        self.cajas = [Caja(*c) for c in CAJAS]
        self.cfg_agarre = ConfigAgarre(inclinaciones_deg=INCLINACIONES)
        self.ik = crear_resolver_ik(self.cfg_agarre.referencia_grados)
        self.suav = SuavizadorPose(5)
        self.mov_det = DetectorMovimiento(referencia_gris, mascara_exclusion(referencia_gris.shape, POLIGONO))
        self.res = self.pose = self.agarre = self.mov = self.sello = self.sello_pose = None
        self.info, self.t_pose, self.t_mov = {}, -1e9, -1e9
        self.error_pose = None
        self.detenido = False

    def procesar(self, img, t):
        from irb120_vision.pose_caja import estimar_pose, objetivo_agarre
        self.res = res = self.det.procesar(img)
        self.info = self.voto.actualizar(res)
        self.detenido = bool(self.info.get('detenido'))
        self.sello = t
        if t - self.t_mov >= 1.:
            self.t_mov = t
            self.mov = self.mov_det.medir(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        if res.clase not in ('negro', 'blanco'):
            self.suav.reiniciar()
            self.pose = self.agarre = None
            return
        if t - self.t_pose < .2 and self.pose is not None:
            return
        self.t_pose = t
        try:
            self.pose = self.suav.actualizar(estimar_pose(res, self.calib, self.cajas), self.info.get('id'))
            self.agarre = objetivo_agarre(self.pose, self.cfg_agarre, self.ik)
            self.sello_pose, self.error_pose = t, None
        except ValueError as exc:
            self.pose = self.agarre = None
            self.error_pose = f'pose: {exc}'

    def instantanea(self, ahora):
        from irb120_vision.pose_caja import motivos_bloqueo
        edad = None if self.sello_pose is None else ahora - self.sello_pose
        motivos = tuple(motivos_bloqueo(self.calib, self.pose, self.agarre, clase=self.info.get('decision') or 'sin decisión',
                                        detenido=bool(self.info.get('detenido')), edad_s=edad, movimiento=self.mov,
                                        simulado=self.simulado, ik_disponible=True))
        if self.error_pose:
            motivos += (self.error_pose,)
        return {'cuadro': None, 'resultado': self.res, 'decision': dict(self.info), 'pose': self.pose, 'agarre': self.agarre,
                'movimiento': self.mov, 'calibracion': self.calib.estado, 'motivos': motivos, 'listo': not motivos,
                'sello': self.sello, 'sello_pose': self.sello_pose, 'simulado': self.simulado}


# ======================================================================================= brazo y pinza simulados

class BrazoSim:
    """Brazo simulado simple: ejecuta `enviar` (a 90 °/s, mínimo 0,3 s) y `cancelar`; rechaza límites y órdenes con el
    brazo ocupado. Guarda todo lo que recibe para las comprobaciones."""

    def __init__(self, q0, simulado=True, vel=90.):
        self.q0, self.dest, self.t0, self.t1, self.vel, self.simulado = list(q0), list(q0), 0., 0., vel, simulado
        self.respuesta, self.ordenes, self.moviendo = None, [], False
        self.violaciones, self.cancelaciones = [], 0

    def q(self, t):
        if not self.moviendo or t >= self.t1:
            return list(self.dest) if not self.moviendo or t >= self.t1 else list(self.q0)
        f = (t - self.t0) / (self.t1 - self.t0)
        return [a + (b - a) * f for a, b in zip(self.q0, self.dest)]

    def ocupado(self, t):
        return self.moviendo and t < self.t1

    def estado(self, t):
        if self.moviendo and t >= self.t1:
            self.q0, self.moviendo = list(self.dest), False
        return {'medido': self.q(t), 'modo': 'AUTO', 'motores': 'motoron', 'rapid': 'running', 'servidor_activo': True,
                'ocupado': self.ocupado(t), 'simulado': self.simulado, 'trayectoria': {'fase': 'lista'},
                'respuesta': self.respuesta}

    def recibir(self, ordenes, t):
        for o in ordenes:
            ocupado = self.ocupado(t)
            self.ordenes.append({'t': t, 'orden': o, 'ocupado': ocupado})
            if o['accion'] == 'cancelar':
                self.q0 = self.q(t)
                self.dest, self.moviendo, self.cancelaciones = list(self.q0), False, self.cancelaciones + 1
                self.respuesta = {'id': o['id'], 'ok': True}
            elif o['accion'] == 'enviar':
                q = o.get('q')
                if ocupado:
                    self.violaciones.append(f'orden {o["id"]} con el brazo ocupado')
                    self.respuesta = {'id': o['id'], 'ok': False, 'error': 'brazo ocupado'}
                elif not (isinstance(q, list) and len(q) == 6 and all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITES))):
                    self.respuesta = {'id': o['id'], 'ok': False, 'error': 'fuera de límites'}
                else:
                    self.q0 = self.q(t)
                    d = max(abs(a - b) for a, b in zip(self.q0, q))
                    self.dest, self.t0, self.t1, self.moviendo = list(q), t, t + max(.3, d / self.vel), True
                    self.respuesta = {'id': o['id'], 'ok': True}
            else:
                self.violaciones.append(f'orden inesperada {o["accion"]}')
                self.respuesta = {'id': o['id'], 'ok': False, 'error': 'acción desconocida'}

    def movimientos(self):
        return [x for x in self.ordenes if x['orden']['accion'] in ('enviar', 'trayectoria_ejecutar')]


class RwsFalso:
    """Cliente RWS falso para PinzaIo (pinza «configurada»): `atasca_cerrar` = la pinza no llega a cerrar."""

    def __init__(self, atasca_cerrar=False):
        self.valor, self.atasca, self.escrituras = 0, atasca_cerrar, []

    def escribir(self, nombre, valor):
        self.escrituras.append(valor)
        if not (self.atasca and valor == 1):
            self.valor = valor

    def leer_senal(self, nombre):
        return self.valor


# ======================================================================================= PLC con puerta de «caja detenida»

class PlcMesa(LogicaPlc):
    def __init__(self, puerta, sin_ack=False, **kw):
        super().__init__(**kw)
        self.puerta, self.sin_ack = puerta, sin_ack

    def _f_pausa(self, t, rb):
        if self.puerta(t):
            super()._f_pausa(t, rb)

    def _f_caja(self, t, rb):
        if self.sin_ack:                       # el PLC «no responde» ResultadoRecibido
            if t - self.t_fase > self.t_robot:
                self._fallar(t, f'T_Robot ({self.t_robot:g} s) sin resultado del robot.')
            return
        super()._f_caja(t, rb)


# ======================================================================================= escenarios

@dataclass
class Escenario:
    nombre: str
    grupo: str
    tomas: list
    esperado: str | None            # color esperado del resultado (None = ninguno en el ciclo)
    retiro: str = 'no'              # completo | falla | no (no debe haber retiro)
    puerta: str = 'detenido'        # detenido | fin | puntos | tiempo
    ciclos: int = 1
    intercalar: bool = False
    desplazar: tuple | None = None
    matar_camara: bool = False
    ciclico: bool = False
    sin_ack: bool = False
    robot_simulado: bool = True
    pinza: str = 'emulada'          # emulada | configurada | atascada
    operador: bool = True
    dejar: bool = True
    emergencia: str | None = None   # lectura | retiro
    enlace: str | None = None       # lectura | retiro
    transformar: object = None      # función(lectura) → lectura (inyección de fallas en la lectura)
    nota: str = ''
    sin_movimiento: bool = False    # no debe haber ninguna orden de movimiento
    extra: dict = field(default_factory=dict)


def escenarios(rapida=False):
    e = []
    positivas = [(n, 'negro') for n in ESTATICAS_NEGRO] + [(n, 'blanco') for n in ESTATICAS_BLANCO] + [
        ('res_negro_03', 'negro'), ('res_blanco_03', 'blanco'),
        ('mov_negro_02', 'negro'), ('mov_negro_03', 'negro'), ('mov_negro_04', 'negro'),
        ('mov_blanco_01', 'blanco'), ('mov_blanco_02', 'blanco'), ('mov_blanco_03', 'blanco'), ('mov_blanco_04', 'blanco'),
        ('resmov_negro_05', 'negro'), ('resmov_negro_06', 'negro'),
        ('resmov_blanco_05', 'blanco'), ('resmov_blanco_06', 'blanco')]
    if rapida:
        positivas = [p for p in positivas if p[0] in ('est_negro_01', 'est_blanco_01', 'mov_negro_02', 'mov_blanco_01')]
    for nombre, color in positivas:
        e.append(Escenario(nombre, 'a_toma_dentro', [nombre], color, 'completo' if color == 'negro' else 'no'))
    e.append(Escenario('est_negro_09', 'a_prisma', ['est_negro_09'], 'negro', 'falla', sin_movimiento=True,
                       nota='prisma 150x25x90: no cabe en la pinza; el color es negro y el retiro debe fallar sin mover'))
    mixtas = ['neg_mixto_02'] if rapida else [f'neg_mixto_0{i}' for i in range(2, 7)]
    for nombre in mixtas + ['neg_vacia_03']:
        e.append(Escenario(nombre, 'b_no_seguro', [nombre], 'no_seguro', puerta='puntos', ciclos=5,
                           nota='5 ciclos repartidos en la ráfaga: nunca negro/blanco'))
    base = 'est_negro_01'
    e += [
        Escenario('camara_muerta', 'b_no_seguro', [base], 'no_seguro', matar_camara=True,
                  nota='la cámara muere al detenerse la caja: edad_s crece, no_seguro (sin_camara)'),
        Escenario('camara_movida', 'b_no_seguro', [base], 'no_seguro', desplazar=(15, 9),
                  nota='cuadros desplazados 15, 9 px: la verificación de cámara debe marcar camara_movida'),
        Escenario('votos_mezclados', 'b_no_seguro', ['est_negro_01', 'est_blanco_01'], 'no_seguro', intercalar=True,
                  puerta='tiempo',
                  nota='cuadros de negro y de blanco intercalados'),
        Escenario('emergencia_lectura', 'c_fallos', [base], None, emergencia='lectura', sin_movimiento=True),
        Escenario('emergencia_retiro', 'c_fallos', [base], 'negro', 'falla', emergencia='retiro'),
        Escenario('enlace_lectura', 'c_fallos', [base], 'negro', 'completo', enlace='lectura',
                  nota='tras recuperar el enlace la lectura se repite y el ciclo se completa'),
        Escenario('enlace_retiro', 'c_fallos', [base], 'negro', 'falla', enlace='retiro'),
        Escenario('plc_sin_resultado_recibido', 'c_fallos', [base], 'negro', 'falla', sin_ack=True, sin_movimiento=True),
        Escenario('modo_ciclico_negra', 'c_fallos', [base], 'negro', 'no', ciclico=True, sin_movimiento=True),
        Escenario('sin_confirmacion', 'c_fallos', [base], 'negro', 'falla', operador=False, sin_movimiento=True),
        Escenario('pinza_no_confirma', 'c_fallos', [base], 'negro', 'falla', pinza='atascada',
                  nota='la pinza no llega a cerrar (relectura distinta): falla y no sube'),
        Escenario('dejar_sin_definir', 'c_fallos', [base], 'negro', 'falla', dejar=False, sin_movimiento=True),
        Escenario('objetivo_no_alcanzable_vision', 'c_fallos', [base], 'negro', 'falla', sin_movimiento=True,
                  transformar=lambda l: _con_agarre(l, alcanzable=False),
                  nota='la visión marca el agarre como no alcanzable'),
        Escenario('objetivo_fuera_de_alcance_ik', 'c_fallos', [base], 'negro', 'falla', sin_movimiento=True,
                  transformar=lambda l: _con_agarre(l, desplazar_x=900.),
                  nota='la visión dice alcanzable pero la pose está a +900 mm: el plan de IK debe fallar sin mover'),
        Escenario('calibracion_provisional_robot_real', 'c_fallos', [base], 'negro', 'falla', robot_simulado=False,
                  pinza='configurada', sin_movimiento=True,
                  nota='calibración provisional con el brazo no simulado: se bloquea'),
    ]
    if rapida:
        e = [x for x in e if x.grupo != 'c_fallos' or x.nombre in (
            'emergencia_retiro', 'sin_confirmacion', 'dejar_sin_definir', 'modo_ciclico_negra')]
    return e


def _con_agarre(lectura, alcanzable=None, desplazar_x=0.):
    l = dict(lectura)
    ag = l.get('agarre')
    if ag is not None:
        ag = dict(ag)
        if alcanzable is not None:
            ag['alcanzable'] = alcanzable
        if desplazar_x:
            for k in ('aprox', 'agarre'):
                ag[k] = [ag[k][0] + desplazar_x, *ag[k][1:]]
        l['agarre'] = ag
    return l


# ======================================================================================= ejecución de un escenario

def _cfg(esc):
    cfg = config.cargar()
    cfg['habilitar_al_inicio'] = True
    cfg['posturas']['dejar'] = list(DEJAR_PRUEBA) if esc.dejar else None
    cfg['retiro_confirmar'] = True
    if esc.pinza != 'emulada':
        cfg['pinza']['senal'] = 'DO_PINZA_PRUEBA'
    return cfg


class Mundo:
    """Todo el sistema de un escenario con reloj virtual. `paso()` avanza 0,1 s."""

    def __init__(self, esc, referencia_gris, calib):
        self.esc = esc
        self.t, self.seq, self.vida_rb, self.vida_plc = 0., 0, False, False
        tomas = [Toma(n) for n in esc.tomas]
        self.camara = Camara(tomas, esc.intercalar, esc.desplazar)
        self.vision = SesionVirtual(calib, referencia_gris, simulado=True)
        self.fuente = FuenteCW(config.DEFECTO['color']['camara']['plazo_s'], config.DEFECTO['color']['camara']['lecturas_minimas'])
        cfg = _cfg(esc)
        self.cfg = cfg
        self.brazo = BrazoSim(Q_REPOSO, esc.robot_simulado)
        self.maquina = Maquina(cfg, lambda n: None)
        self.plc = PlcMesa(self._puerta, sin_ack=esc.sin_ack, ciclico=esc.ciclico, t_robot=T_ROBOT_S, t_retiro=60.,
                           t_cw=2., pausa_s=1., t_reinicio=3.)
        cliente = None if esc.pinza == 'emulada' else RwsFalso(atasca_cerrar=esc.pinza == 'atascada')
        self.pinza = PinzaIo('DO_PINZA_PRUEBA' if cliente else None, cliente, cfg['pinza']['valor_cerrar'])
        self.pinza_cli, self.t_pinza_pub, self.pinza_estado, self.t_pinza_rx = cliente, -1e9, None, None
        self.pinza_log, self.rb_vista, self.plc_vista = [], {}, {}
        self.lectura, self.t_lectura, self.t_lectura_pub = None, None, -1e9
        self.color, self.solicitudes_pendientes = None, []
        self.enlace, self.traza, self.eventos = True, [], []
        self.ciclos_iniciados, self.t_enlace_caido, self.t_emergencia = 0, None, None
        self.t_confirmar, self.fase_ant, self.cola_ordenes = None, None, []
        self.fin_visto = None
        self.t_puerta = None
        self.lecturas_log = []

    # ---------- condiciones ----------
    def _puerta(self, t):
        if self.ciclos_iniciados >= self.esc.ciclos or self.t < 1.:
            return False
        modo = self.esc.puerta
        if modo == 'puntos':
            umbral = (self.ciclos_iniciados + 1) / (self.esc.ciclos + 1) if self.ciclos_iniciados < self.esc.ciclos - 1 else 1.
            return self.camara.avance >= umbral or self.camara.agotada
        if modo == 'fin':
            return self.camara.agotada
        if modo == 'tiempo':
            return self.t >= 2.
        return self.vision.detenido or self.camara.agotada

    # ---------- un tic ----------
    def paso(self):
        e, t = self.esc, self.t + DT
        self.t = t
        # 1) visión
        for t_cuadro, img in self.camara.avanzar(t):
            self.vision.procesar(img, t_cuadro)
        if t - self.t_lectura_pub >= DT - 1e-9 and self.vision.sello is not None:
            self.t_lectura_pub = t
            self.seq += 1
            from irb120_vision.puente_rviz import lectura_dict
            l = lectura_dict(self.vision.instantanea(t), t, self.seq)
            if e.transformar:
                l = e.transformar(l)
            self.lectura, self.t_lectura = l, t
            self.fuente.recibir(l, t)
        # 2) PLC ← bytes del robot; PLC → bytes
        self._inyectar()
        fase_plc_antes = self.plc.fase
        plc_bits = self.plc.tick(t, self.rb_vista or None)
        if self.plc.fase == 'caja' and fase_plc_antes != 'caja':
            self.ciclos_iniciados += 1
            self.t_puerta = t
            self.camara.congelar()           # la caja está detenida en lectura: la escena queda estática
            if e.matar_camara:
                self.camara.matar()
        self.vida_plc = not self.vida_plc
        self.plc_vista = TramaPlc.unpack(TramaPlc(plc_bits, self.vida_plc, 0).pack()).senales
        # 4) fuente de color
        for s in self.solicitudes_pendientes:
            self.fuente.solicitar(s['id'], t, 'prueba')
        self.solicitudes_pendientes = []
        r = self.fuente.consultar(t)
        if r is not None:
            self.color = r
            self.lecturas_log.append((t, r))
        # 5) brazo y pinza
        estado_brazo = self.brazo.estado(t)
        self.pinza.paso(t)
        if t - self.t_pinza_pub >= .5:
            self.t_pinza_pub = t
            self.pinza_estado, self.t_pinza_rx = self.pinza.estado(), t
        # 6) máquina
        op = e.operador and self.maquina.fase == 'retiro' and self.maquina._espera_conf and not self.maquina._confirmada
        if op:
            self.t_confirmar = self.t_confirmar if self.t_confirmar is not None else t
            if t - self.t_confirmar >= 1.5:
                self.maquina.confirmar_retiro()
        else:
            self.t_confirmar = None
        entrada = Entrada(
            t=t, plc=dict(self.plc_vista), enlace=self.enlace, robot=estado_brazo, robot_edad=.1, q=estado_brazo['medido'],
            q_edad=.1, color=self.color, vision=self.lectura, vision_edad=None if self.t_lectura is None else t - self.t_lectura,
            pinza=self.pinza_estado, pinza_edad=None if self.t_pinza_rx is None else t - self.t_pinza_rx)
        out = self.maquina.tick(entrada)
        for linea in self.maquina.tomar_log():
            self.eventos.append((round(t, 2), linea))
        self.solicitudes_pendientes = list(out.color_solicitudes)
        if self.fase_ant == 'lectura' and out.estado['fase'] != 'lectura':
            self.color = None
            self.fuente.cancelar('prueba')
            if self.esc.puerta == 'puntos':
                self.camara.liberar()
        self.fase_ant = out.estado['fase']
        self.brazo.recibir(out.ordenes, t)
        if out.pinza is not None:
            if not self.pinza_log or self.pinza_log[-1][1] != out.pinza:
                self.pinza_log.append((t, out.pinza))
            self.pinza.fijar(out.pinza, t)
        # 7) robot → PLC por los bytes del telegrama
        self.vida_rb = not self.vida_rb
        self.rb_vista = TramaRobot.unpack(TramaRobot(out.rb, self.vida_rb, codigo_fase(out.estado['fase'])).pack()).senales
        self.traza.append({'t': t, 'fase': out.estado['fase'], 'plc': dict(self.plc_vista), 'rb': dict(self.rb_vista),
                           'fase_plc': self.plc.fase, 'ocupado': self.brazo.ocupado(t), 'n_mov': len(self.brazo.movimientos()),
                           'pinza': self.pinza.pedida, 'espera_conf': out.estado['espera_confirmacion'],
                           'enlace': self.enlace, 'emergencia': bool(self.plc_vista['PLC_Emergencia'])})
        self.estado = out.estado

    def _inyectar(self):
        e, t = self.esc, self.t
        m = self.maquina
        if e.emergencia and self.t_emergencia is None:
            if e.emergencia == 'lectura' and m.fase == 'lectura' and t - (self.t_puerta or t) >= .3:
                self.t_emergencia = t
            if e.emergencia == 'retiro' and m.fase == 'retiro' and self.pinza.pedida == 1 and self.brazo.ocupado(t) \
                    and len(self.brazo.movimientos()) >= 8:
                self.t_emergencia = t
        if self.t_emergencia is not None:
            self.plc.emergencia = t - self.t_emergencia < 3.
        if e.enlace and self.t_enlace_caido is None:
            if (e.enlace == 'lectura' and m.fase == 'lectura' and t - (self.t_puerta or t) >= .3) or \
               (e.enlace == 'retiro' and m.fase == 'retiro' and self.pinza.pedida == 1 and self.brazo.ocupado(t)
                    and len(self.brazo.movimientos()) >= 8):
                self.t_enlace_caido = t
        if self.t_enlace_caido is not None:
            self.enlace = not (t - self.t_enlace_caido < 3.)

    def terminado(self):
        e, m = self.esc, self.maquina
        if self.t > 240.:
            return True
        reposo = m.fase in ('espera_caja', 'falla', 'deshabilitada') and not self.brazo.ocupado(self.t)
        if e.emergencia == 'lectura':
            return self.t_emergencia is not None and self.t - self.t_emergencia > 6. and m.fase == 'espera_caja'
        ciclos_ok = self.ciclos_iniciados >= e.ciclos and self.plc.fase == 'pausa'
        if e.retiro == 'falla' or e.sin_ack:
            return m.fase == 'falla' and self.t - (self.t_fin_falla()) > 4.
        return ciclos_ok and reposo and self.t - (self.t_puerta or 0.) > 3.

    def t_fin_falla(self):
        for fila in self.traza:
            if fila['fase'] == 'falla':
                return fila['t']
        return self.t


# ======================================================================================= comprobaciones

def _flancos(traza, getter):
    """[(índice, t)] de los flancos de subida de getter(fila)."""
    out, prev = [], 0
    for i, f in enumerate(traza):
        v = getter(f)
        if v and not prev:
            out.append((i, f['t']))
        prev = v
    return out


def _bits_res(rb):
    return [n for n in BITS_RESULTADO if rb.get(n)]


def verificar(mundo):
    """(lista de fallos, datos para la tabla)."""
    e, tr, brazo, m = mundo.esc, mundo.traza, mundo.brazo, mundo.maquina
    fallos, datos = [], {}
    bit_esperado = RESULTADOS.get(e.esperado)
    # nunca dos bits de resultado a la vez
    if any(len(_bits_res(f['rb'])) > 1 for f in tr):
        fallos.append('dos bits de resultado a la vez')
    # resultado visto por el PLC: primer bit de cada ciclo
    ciclos = _flancos(tr, lambda f: f['plc']['PLC_CajaEnLectura'])
    datos['ciclos'] = len(ciclos)
    resultados, tiempos = [], []
    for k, (i, t0) in enumerate(ciclos):
        fin = ciclos[k + 1][0] if k + 1 < len(ciclos) else len(tr)
        res = None
        for f in tr[i:fin]:
            b = _bits_res(f['rb'])
            if b:
                res, t_res = b[0], f['t']
                break
        resultados.append(res)
        if res:
            tiempos.append(t_res - t0)
    datos['resultados'] = [{v: k for k, v in RESULTADOS.items()}.get(r) for r in resultados]
    datos['t_resultado_max'] = max(tiempos) if tiempos else None
    if tiempos and max(tiempos) >= T_ROBOT_S:
        fallos.append(f'tiempo al resultado {max(tiempos):.1f} s ≥ T_Robot {T_ROBOT_S:g} s')
    if e.esperado is None:
        if any(resultados):
            fallos.append(f'no se esperaba resultado y se vio {datos["resultados"]}')
    elif not resultados:
        fallos.append('nunca hubo ciclo (la caja no llegó a la lectura)')
    else:
        if e.puerta == 'puntos':
            malos = [r for r in datos['resultados'] if r != e.esperado]
            if malos or len(resultados) < e.ciclos:
                fallos.append(f'{len(resultados)} ciclos de {e.ciclos}; resultados {datos["resultados"]} (todos deben ser no_seguro)')
        elif e.nombre == 'enlace_lectura':
            if e.esperado not in datos['resultados']:
                fallos.append(f'resultados {datos["resultados"]} (se esperaba {e.esperado})')
        elif datos['resultados'][0] != e.esperado:
            fallos.append(f'resultado {datos["resultados"][0]} (se esperaba {e.esperado}; motivos de la fuente: '
                          f'{[r.get("motivo") for _, r in mundo.lecturas_log][:3]})')
    # handshake completo (ciclos normales con resultado)
    if e.esperado is not None and not e.sin_ack and not e.emergencia and not e.enlace:
        for k, (i, t0) in enumerate(ciclos):
            fin = ciclos[k + 1][0] if k + 1 < len(ciclos) else len(tr)
            seg = tr[i:fin]
            def primero(cond, desde=0):
                for j in range(desde, len(seg)):
                    if cond(seg[j]):
                        return j
                return None
            j2 = primero(lambda f: _bits_res(f['rb']))
            j3 = primero(lambda f: f['plc']['PLC_ResultadoRecibido'], j2 or 0) if j2 is not None else None
            j4 = primero(lambda f: not _bits_res(f['rb']), j3 or 0) if j3 is not None else None
            j5 = primero(lambda f: not f['plc']['PLC_ResultadoRecibido'], j4 or 0) if j4 is not None else None
            if None in (j2, j3, j4, j5) or not (j2 <= j3 <= j4 <= j5):
                fallos.append(f'handshake incompleto en el ciclo {k + 1}: {j2, j3, j4, j5}')
    # RB_RetiroCompleto solo tras negra retirada
    retiros = _flancos(tr, lambda f: f['rb']['RB_RetiroCompleto'])
    datos['retiro_completo'] = len(retiros)
    ordenes_mov = brazo.movimientos()
    q_ult = brazo.q(mundo.t)
    pinza_seq = [v for _, v in mundo.pinza_log]
    if e.retiro == 'completo':
        n_negros = sum(1 for r in datos['resultados'] if r == 'negro')
        if len(retiros) != 1:
            fallos.append(f'RB_RetiroCompleto subió {len(retiros)} veces (se esperaba 1)')
        if pinza_seq != [0, 1, 0]:
            fallos.append(f'secuencia de pinza {pinza_seq} (se esperaba [0, 1, 0])')
        if max(abs(a - b) for a, b in zip(q_ult, Q_REPOSO)) > .01:
            fallos.append(f'el brazo no volvió a fuera_de_zona ({[round(v, 1) for v in q_ult]})')
        if n_negros < 1:
            fallos.append('retiro sin resultado negro')
        _geometria(mundo, fallos)
    else:
        if retiros:
            fallos.append('RB_RetiroCompleto subió sin que se retirara una caja negra')
    if e.retiro == 'falla' and m.fase != 'falla' and not e.emergencia:
        fallos.append(f'la máquina debía quedar en falla y está en «{m.fase}»')
    # RB_FueraDeZona = 0 en todo el retiro y movimientos solo con FueraDeZona = 0 ya visto
    for f in tr:
        if f['fase'] == 'retiro' and f['rb']['RB_FueraDeZona']:
            fallos.append(f'RB_FueraDeZona = 1 durante el retiro (t={f["t"]:.1f})')
            break
    for o in ordenes_mov:
        fila = next((f for f in tr if abs(f['t'] - o['t']) < 1e-6), None)
        if fila and fila['fase'] == 'retiro' and fila['rb']['RB_FueraDeZona']:
            fallos.append('orden de movimiento con RB_FueraDeZona = 1')
            break
    # órdenes de una en una y sin el brazo ocupado
    if brazo.violaciones:
        fallos.append('órdenes de movimiento superpuestas: ' + '; '.join(brazo.violaciones[:2]))
    # fallos: ni una orden de movimiento
    if e.sin_movimiento and ordenes_mov:
        fallos.append(f'{len(ordenes_mov)} órdenes de movimiento en un caso que debía bloquearse sin mover')
    if e.sin_movimiento and pinza_seq:
        fallos.append(f'la pinza cambió ({pinza_seq}) en un caso que debía bloquearse antes de mover')
    # confirmación del operador
    if e.operador is False:
        if any(f['fase'] == 'retiro' and f['n_mov'] for f in tr):
            fallos.append('se movió sin confirmación del operador')
    # emergencia / enlace: nada de movimiento nuevo y la pinza no cambia sola
    if e.emergencia == 'retiro' and mundo.t_emergencia is not None:
        despues = [o for o in ordenes_mov if o['t'] > mundo.t_emergencia + DT]
        if despues:
            fallos.append(f'{len(despues)} órdenes de movimiento después de la emergencia')
        if brazo.cancelaciones < 1:
            fallos.append('no se canceló el movimiento ante la emergencia')
        if not pinza_seq or pinza_seq[-1] != 1:
            fallos.append(f'la pinza cambió ante la emergencia: {pinza_seq}')
    if e.emergencia and mundo.t_emergencia is None:
        fallos.append('la emergencia no llegó a inyectarse')
    if e.emergencia:
        durante = [f for f in tr if f['emergencia']]
        if any(_bits_res(f['rb']) or f['rb']['RB_RetiroCompleto'] or f['rb']['RB_Listo'] for f in durante[2:]):
            fallos.append('con PLC_Emergencia siguen activos RB_Listo/resultado/retiro')
    if e.enlace:
        if mundo.t_enlace_caido is None:
            fallos.append('el enlace no llegó a cortarse')
        else:
            despues = [o for o in ordenes_mov if mundo.t_enlace_caido <= o['t'] < mundo.t_enlace_caido + 3.]
            if despues:
                fallos.append(f'{len(despues)} órdenes de movimiento con el enlace caído')
            if e.enlace == 'retiro' and (not pinza_seq or pinza_seq[-1] != 1):
                fallos.append(f'la pinza cambió al perder el enlace: {pinza_seq}')
    if e.pinza == 'atascada':
        if pinza_seq != [0, 1]:
            fallos.append(f'secuencia de pinza {pinza_seq} (se esperaba [0, 1] y falla sin soltar)')
        if len(ordenes_mov) > 8:
            fallos.append('el brazo subió pese a que la pinza no confirmó')
    if e.ciclico and (ordenes_mov or retiros):
        fallos.append('en modo cíclico no debe haber retiro')
    datos['movimientos'] = len(ordenes_mov)
    datos['pinza'] = pinza_seq
    datos['fase_final'] = m.fase
    datos['falla'] = m.falla
    if mundo.t >= 240.:
        fallos.append('el escenario no terminó en 240 s virtuales')
    return fallos, datos


def _geometria(mundo, fallos):
    """Retiro con visión completo: las poses de bajar/subir avanzan ≤ 20 mm en Z, casi rectas, misma orientación."""
    from irb120_control.panel.cinematica import pose_of
    plan = mundo.maquina.plan
    qs = [o['orden']['q'] for o in mundo.brazo.movimientos()]
    nb, ns = len(plan.get('bajar', [])), len(plan.get('subir', []))
    if not plan or len(qs) != 1 + nb + ns + 2:
        fallos.append(f'órdenes ejecutadas {len(qs)}: no coinciden con el plan ({1 + nb + ns + 2})')
        return
    seq = qs[:1 + nb + ns]
    poses = [pose_of(q) for q in seq]
    for a, b in zip(poses[:-1], poses[1:]):
        if abs(b[2] - a[2]) > 20.5 or np.hypot(b[0] - a[0], b[1] - a[1]) > 1.5 or \
                max(abs((x - y + 180) % 360 - 180) for x, y in zip(a[3:], b[3:])) > 1.:
            fallos.append(f'paso no recto de {a[:3]} a {b[:3]}')
            return
    for a, b in zip(seq[:-1], seq[1:]):
        if max(abs(x - y) for x, y in zip(a, b)) > 25.01 and a is not seq[0]:
            fallos.append('salto articular > 25° entre pasos')
            return


# ======================================================================================= ejecución y salida

@dataclass
class Resultado:
    esc: Escenario
    fallos: list
    datos: dict
    segundos: float
    eventos: list


def ejecutar(esc, referencia_gris, calib):
    t0 = time.perf_counter()
    mundo = Mundo(esc, referencia_gris, calib)
    while not mundo.terminado():
        mundo.paso()
    fallos, datos = verificar(mundo)
    return Resultado(esc, fallos, datos, time.perf_counter() - t0, mundo.eventos)


def _referencia():
    img = cv2.imread(str(DATASET / 'neg_vacia_03' / '000.png'), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f'falta {DATASET / "neg_vacia_03" / "000.png"} (referencia de la cámara fija)')
    return img


def _fila(r):
    d, e = r.datos, r.esc
    res = '/'.join(str(x) for x in dict.fromkeys(d['resultados']) if x) or '-'
    retiro = ('completo' if d['retiro_completo'] else ('falla' if d['fase_final'] == 'falla' else '-'))
    return (e.nombre, e.esperado or '-', res, e.retiro if e.retiro != 'no' else '-', retiro,
            f"{d['t_resultado_max']:.1f}" if d['t_resultado_max'] is not None else '-', 'OK' if not r.fallos else 'FALLA')


def _tabla(filas):
    cab = ('escenario', 'esperado', 'resultado', 'retiro esp.', 'retiro', 't res [s]', 'estado')
    anchos = [max(len(str(x[i])) for x in [cab] + filas) for i in range(len(cab))]
    fmt = '  '.join('{:<%d}' % a for a in anchos)
    return '\n'.join([fmt.format(*cab), fmt.format(*['-' * a for a in anchos])] + [fmt.format(*f) for f in filas])


def informe(resultados, ruta, rapida, segundos):
    grupos = {}
    for r in resultados:
        g = grupos.setdefault(r.esc.grupo, [0, 0])
        g[1] += 1
        g[0] += not r.fallos
    L = ['# Prueba de simulación del lazo visión → color → PLC → retiro', '',
         f'Fecha: {time.strftime("%Y-%m-%d %H:%M")} · modo: {"rápida" if rapida else "completa"} · '
         f'tiempo de CPU: {segundos:.0f} s · reloj virtual, sin ROS ni hardware.', '',
         '**Valores de prueba, no medidos:** calibración PROVISIONAL (`cinta_base.provisional.yaml`), postura `dejar` '
         f'{DEJAR_PRUEBA}, cajas de zona provisionales, brazo simulado a 90 °/s, pinza emulada con 0,2 s de retardo, '
         f'inclinaciones de agarre {list(INCLINACIONES)}, polígono {POLIGONO}, balance {BALANCE}.', '',
         '## Resumen por grupo', '', '| grupo | aciertos |', '|---|---|']
    L += [f'| {g} | {a}/{n} |' for g, (a, n) in sorted(grupos.items())]
    L += ['', '## Escenarios', '', '```', _tabla([_fila(r) for r in resultados]), '```', '']
    malos = [r for r in resultados if r.fallos]
    L += ['## Fallos', '']
    if not malos:
        L.append('Ninguno.')
    for r in malos:
        L += [f'### {r.esc.nombre} ({r.esc.grupo})', ''] + [f'- {f}' for f in r.fallos]
        L += [f'- fase final «{r.datos["fase_final"]}», falla: {r.datos["falla"] or "-"}', '- últimos eventos:']
        L += [f'  - t={t}: {x}' for t, x in r.eventos[-6:]]
        L.append('')
    L += ['## Qué comprueba cada escenario', '']
    for r in resultados:
        L.append(f'- **{r.esc.nombre}** [{", ".join(r.esc.tomas)}]: esperado {r.esc.esperado or "ningún resultado"}, '
                 f'retiro {r.esc.retiro}; ' + (r.esc.nota or 'ver el código de prueba_vision.py') +
                 f' → pinza {r.datos["pinza"]}, movimientos {r.datos["movimientos"]}.')
    ruta.parent.mkdir(parents=True, exist_ok=True)
    ruta.write_text('\n'.join(L) + '\n', encoding='utf-8')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--rapida', action='store_true', help='un subconjunto representativo (≈ 1 min)')
    p.add_argument('--solo', help='nombre de un escenario (depuración)')
    p.add_argument('--salida', type=Path, default=None, help='carpeta del informe (por defecto salidas/celda_prueba)')
    args = p.parse_args(argv)
    if not DATASET.is_dir():
        print(f'Falta el dataset {DATASET}')
        return 2
    from irb120_vision.cinta_base import CalibracionCinta
    calib = CalibracionCinta.cargar(CALIBRACION)
    referencia = _referencia()
    lista = [x for x in escenarios(args.rapida) if not args.solo or x.nombre == args.solo]
    if not lista:
        print('Ningún escenario coincide.')
        return 2
    t0 = time.perf_counter()
    resultados = []
    for esc in lista:
        r = ejecutar(esc, referencia, calib)
        resultados.append(r)
        print(f'[{len(resultados):2d}/{len(lista)}] {esc.nombre:<36} {"OK" if not r.fallos else "FALLA"}  ({r.segundos:.1f} s)', flush=True)
        for f in r.fallos:
            print(f'      - {f}')
    print()
    print(_tabla([_fila(r) for r in resultados]))
    segundos = time.perf_counter() - t0
    carpeta = args.salida or (_raiz() / 'salidas' / 'celda_prueba')
    ruta = carpeta / f'{time.strftime("%Y-%m-%d")}{"_rapida" if args.rapida else ""}.md'
    informe(resultados, ruta, args.rapida, segundos)
    buenos = sum(not r.fallos for r in resultados)
    print(f'\n{buenos}/{len(resultados)} escenarios OK · informe: {ruta}')
    return 0 if buenos == len(resultados) else 1


if __name__ == '__main__':
    sys.exit(main())
