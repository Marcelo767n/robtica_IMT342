#!/usr/bin/env python3
"""PLC virtual de la celda: ejecuta los bloques LADDER exportados de TIA (XML) y abre TCP de verdad.

Para que sirve: S7-PLCSIM V20 no puede sacar TSEND_C / TRCV a la red con un S7-1200 (solo Softbus
interno). Este programa hace de PLC en su lugar: lee los XML del Version Control Interface, ejecuta
Main red por red, simula la mesa (caja, cintas, cilindros, sensores) y se conecta como cliente TCP
al PC del robot (pc_robot_simulado.py o el nodo real de ROS) con el mismo telegrama de 4 bytes.

    1) python pc_robot_simulado.py
    2) python plc_virtual.py                       # corre todos los casos de prueba
       python plc_virtual.py --caso blanca         # solo uno
       python plc_virtual.py --ip 192.168.125.69   # contra la PC Ubuntu

No es una CPU Siemens: prueba la logica y el telegrama, no los tiempos ni el firmware del equipo real.
"""
import argparse
import operator
import re
import select
import socket
import struct
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

AQUI = Path(__file__).resolve().parent
XML = AQUI.parent / 'bloques_tia_2026-12-08/PLC_1'
tag = lambda n: n.tag.split('}')[-1]


def tiempo(v):
    """'T#1500ms' -> segundos."""
    return sum(float(n) * {'ms': .001, 's': 1, 'm': 60, 'h': 3600}[u]
               for n, u in re.findall(r'([\d.]+)(ms|s|m|h)', v[2:].lower()))


def literal(v):
    v = (v or '0').strip()
    if v.upper() in ('TRUE', 'FALSE'):
        return v.upper() == 'TRUE'
    if v.upper().startswith('T#'):
        return tiempo(v)
    if v.endswith("'"):                              # texto: STRING#'...' o WSTRING#'...'
        return v[v.index("'") + 1:-1]
    return int(v[3:].replace('_', ''), 16) if v.startswith('16#') else int(v)


class Tcp:
    """Lo que hacen TSEND_C (abre y envia) y TRCV (recibe 4 bytes) sobre una sola conexion."""

    def __init__(self, ip, puerto):
        self.destino, self.s, self.buf, self.prox, self.listo = (ip, puerto), None, b'', 0., False
        self.cortado = False                         # para simular que se desconecta el cable

    def cerrar(self):
        if self.s:
            self.s.close()
        self.s, self.buf, self.listo = None, b'', False

    def abrir(self, t):
        if self.cortado:
            return False
        if self.s is None and t >= self.prox:
            self.prox = t + 1.
            try:
                self.s = socket.create_connection(self.destino, .5)
                self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.listo = True
            except OSError:
                self.s = None
        return self.s is not None

    def enviar(self, datos):
        try:
            self.s.sendall(datos)
            return True
        except OSError:
            self.cerrar()
            return False

    def recibir(self):
        if self.s and select.select([self.s], [], [], 0)[0]:
            try:
                d = self.s.recv(4096)
            except OSError:
                d = b''
            if not d:
                self.cerrar()
                return None
            self.buf += d
        if len(self.buf) >= 4:
            d, self.buf = self.buf[:4], self.buf[4:]
            return d
        return None


class PLC:
    def __init__(self, carpeta, tcp):
        self.tcp, self.mem, self.bloques, self.t = tcp, {}, {}, 0.
        self.temps, self.basura = {}, True           # las Temp NO conservan su valor: entran con basura
        self.etapas = {}                              # m_Etapas (MD30) solapa las marcas m_E*
        for f in sorted((carpeta / 'Program blocks').rglob('*.xml')):
            raiz = ET.parse(f).getroot()
            nombre = next(n.text for n in raiz.iter() if tag(n) == 'Name')
            if any(tag(n) == 'SW.Blocks.GlobalDB' for n in raiz.iter()):
                self.cargar_db(nombre, raiz)
            self.temps[nombre] = [m.get('Name') for sec in raiz.iter() if tag(sec) == 'Section' and sec.get('Name') == 'Temp'
                                  for m in sec if tag(m) == 'Member' and m.get('Datatype') == 'Bool']
            self.bloques[nombre] = [r for r in map(self.red, raiz.iter('SW.Blocks.CompileUnit')) if r]
        for n in ET.parse(carpeta / 'PLC tags/Tabla_Celda.xml').getroot().iter('SW.Tags.PlcTag'):
            d = {tag(x): x.text for x in n.iter()}
            m = re.fullmatch(r'%M(3[0-3])\.(\d)', d.get('LogicalAddress') or '')
            if m:
                self.etapas[d['Name']] = 0

    def cargar_db(self, nombre, raiz):
        for sec in (n for n in raiz.iter() if tag(n) == 'Section'):
            for m in (x for x in sec if tag(x) == 'Member'):
                v = next((x.text for x in m if tag(x) == 'StartValue'), None)
                if v is not None and "'" not in v:
                    self.mem[f'{nombre}.{m.get("Name")}'] = literal(v)

    # ---------------------------------------------------------------- lectura del XML
    def red(self, cu):
        net = next((n for n in cu.iter() if tag(n) == 'FlgNet'), None)
        if net is None:
            return None
        ops, partes, orden, entra, sale = {}, {}, [], {}, {}
        for p in net[0]:
            u = p.get('UId')
            if tag(p) == 'Access':
                sim = next((x for x in p if tag(x) == 'Symbol'), None)
                if sim is None:
                    ops[u] = ('lit', literal(next(x.text for x in p.iter() if tag(x) == 'ConstantValue')))
                else:
                    comp = [c for c in sim if tag(c) == 'Component']
                    bit = comp[-1].get('SliceAccessModifier')
                    n = '.'.join(c.get('Name') for c in comp)
                    ops[u] = ('var', ('#' if p.get('Scope') == 'LocalVariable' else '') + n,
                              int(bit[1:]) if bit and bit.lower() != 'undef' else None)
            else:
                d = {'tipo': p.get('Name'), 'neg': {x.get('Name') for x in p if tag(x) == 'Negated'}}
                for x in p.iter():
                    if tag(x) == 'CallInfo':
                        d['llama'] = x.get('Name')
                        d['sec'] = {y.get('Name'): y.get('Section') for y in x.iter() if tag(y) == 'Parameter'}
                    elif tag(x) == 'Instance':
                        d['inst'] = ('#' if x.get('Scope') == 'LocalVariable' else '') + \
                            '.'.join(c.get('Name') for c in x if tag(c) == 'Component')
                partes[u] = d
                orden.append(u)
        for w in net[1]:
            c = [(tag(x), x.get('UId'), x.get('Name')) for x in w]
            for d in c[1:]:
                if d[0] == 'IdentCon':
                    sale[(c[0][1], c[0][2])] = ops[d[1]]
                elif d[0] == 'NameCon':
                    entra[(d[1], d[2])] = c[0]
        for (u, pin), o in list(entra.items()):       # en el XML propio la salida va como entrada
            if o[0] == 'IdentCon':
                sale.setdefault((u, pin), ops[o[1]])
        return ops, partes, orden, entra, sale

    # ---------------------------------------------------------------- memoria
    def clave(self, n, amb):
        if not n.startswith('#'):
            return n
        cab, _, resto = n[1:].partition('.')
        base = amb['alias'].get(cab) or f"{amb['pre']}.{cab}"
        return base + ('.' + resto if resto else '')

    def leer(self, o, amb):
        if o[0] == 'lit':
            return o[1]
        k = self.clave(o[1], amb)
        if k.endswith('.Q') and self.mem.get(k[:-2] + '.ini') is not None:
            # como se vio en PLCSIM, el TON se actualiza tambien cuando el programa lee su .Q
            self.mem[k] = time.monotonic() - self.mem[k[:-2] + '.ini'] >= self.mem[k[:-2] + '.pt']
        v = self.mem.get(k, 0)
        return bool(v >> o[2] & 1) if o[2] is not None else v

    def escribir(self, o, v, amb):
        k = self.clave(o[1], amb)
        if o[2] is not None:
            w = self.mem.get(k, 0)
            v = (w | 1 << o[2]) if v else (w & ~(1 << o[2]))
        if k == 'm_Etapas':
            for e in self.etapas:
                self.mem[e] = False
        self.mem[k] = v

    # ---------------------------------------------------------------- ejecucion
    COMP = {'Eq': operator.eq, 'Ne': operator.ne, 'Gt': operator.gt, 'Lt': operator.lt,
            'Ge': operator.ge, 'Le': operator.le}

    def ejecutar(self, bloque, amb):
        for n in self.temps.get(bloque, ()):
            self.mem[f"{amb['pre']}.{n}"] = self.basura
        for red in self.bloques[bloque]:
            ops, partes, orden, entra, sale = red
            memo = {}

            def val(o):
                if o is None or o[0] == 'Powerrail':
                    return True
                if o[0] == 'IdentCon':
                    return self.leer(ops[o[1]], amb)
                if o[0] == 'OpenCon':
                    return False
                u, p = o[1], partes[o[1]]
                if u in memo:
                    return memo[u]
                t = p['tipo']
                if t == 'Contact':
                    r = bool(val(entra.get((u, 'in'))))
                    x = bool(self.leer(ops[entra[(u, 'operand')][1]], amb))
                    r = r and (x != ('operand' in p['neg']))
                elif t == 'O':
                    r = any([val(c) for (q, pin), c in entra.items() if q == u])
                elif t in self.COMP:
                    r = bool(val(entra.get((u, 'pre')))) and \
                        self.COMP[t](val(entra[(u, 'in1')]), val(entra[(u, 'in2')]))
                elif t in ('TON', 'CTU'):             # salida Q de la caja, ya ejecutada
                    return bool(self.mem.get(self.clave(p['inst'], amb) + '.Q'))
                else:                                 # ENO de una caja = su EN
                    r = bool(val(entra.get((u, 'en'))))
                memo[u] = r
                return r

            # las condiciones de una rama comun se evaluan antes de escribir (flujo de corriente)
            for u in orden:
                p = partes[u]
                t = p['tipo']
                if t in ('Contact', 'O') or t in self.COMP:
                    continue
                pin = lambda n: val(entra.get((u, n)))
                if t in ('Coil', 'SCoil', 'RCoil'):
                    r, dest = bool(pin('in')), ops[entra[(u, 'operand')][1]]
                    if t == 'Coil' or r:
                        self.escribir(dest, r if t == 'Coil' else t == 'SCoil', amb)
                elif t == 'S_Move':
                    if pin('en'):
                        self.escribir(sale[(u, 'out')], pin('in'), amb)
                elif t == 'Move':
                    if pin('en'):
                        self.escribir(sale[(u, 'out1')], pin('in'), amb)
                elif t in ('Add', 'Sub'):
                    if pin('en'):
                        s = 1 if t == 'Add' else -1
                        self.escribir(sale[(u, 'out')], pin('in1') + s * pin('in2'), amb)
                elif t == 'TON':
                    self.ton(self.clave(p['inst'], amb), bool(pin('IN')), pin('PT'))
                elif t == 'CTU':
                    k = self.clave(p['inst'], amb)
                    cu, cv = bool(pin('CU')), self.mem.get(k + '.CV', 0)
                    if cu and not self.mem.get(k + '.prev') and cv < 32767:
                        cv += 1
                    cv = 0 if pin('R') else cv
                    self.mem.update({k + '.prev': cu, k + '.CV': cv, k + '.Q': cv >= pin('PV')})
                    self.escribir(sale[(u, 'CV')], cv, amb)
                elif t == 'TSEND_C':
                    self.tsend_c(self.clave(p['inst'], amb), pin)
                elif t == 'TRCV':
                    d = self.tcp.recibir() if pin('EN_R') else None
                    if d:
                        a, b = struct.unpack('>HH', d)
                        self.mem.update({'DB_Celda.rx.Palabra0': a, 'DB_Celda.rx.Palabra1': b})
                    self.mem[self.clave(p['inst'], amb) + '.NDR'] = d is not None
                elif 'llama' in p:
                    self.llamar(u, p, entra, sale, ops, amb, val)
                else:
                    raise NotImplementedError(f'{bloque}: {t}')

    def ton(self, k, entrada, pt):
        self.mem[k + '.pt'] = pt
        self.t = time.monotonic()
        if not entrada:
            self.mem[k + '.ini'], self.mem[k + '.Q'] = None, False
        else:
            if self.mem.get(k + '.ini') is None:
                self.mem[k + '.ini'] = self.t
            self.mem[k + '.Q'] = self.t - self.mem[k + '.ini'] >= pt

    def tsend_c(self, k, pin):
        hecho = error = False
        if pin('COM_RST') or not pin('CONT'):
            self.tcp.cerrar()
        elif self.tcp.abrir(self.t):
            if self.tcp.listo:                        # DONE al establecer la conexion
                hecho, self.tcp.listo = True, False
            if pin('REQ'):
                w = struct.pack('>HH', self.mem.get('DB_Celda.tx.Palabra0', 0), self.mem.get('DB_Celda.tx.Palabra1', 0))
                hecho = self.tcp.enviar(w)
                error = not hecho
        self.mem.update({k + '.DONE': hecho, k + '.ERROR': error, k + '.BUSY': False, k + '.STATUS': 0x80C4 if error else 0})

    def llamar(self, u, p, entra, sale, ops, amb, val):
        if not val(entra.get((u, 'en'))):
            return
        nuevo = {'alias': {}, 'pre': p.get('inst') or f"tmp.{p['llama']}"}
        for n, s in p['sec'].items():
            if s == 'InOut':
                nuevo['alias'][n] = self.clave(ops[entra[(u, n)][1]][1], amb)
            elif s == 'Input':
                o = entra.get((u, n))
                self.mem[f"{nuevo['pre']}.{n}"] = val(o)
        self.ejecutar(p['llama'], nuevo)
        for n, s in p['sec'].items():
            if s == 'Output':
                self.escribir(sale[(u, n)], self.mem.get(f"{nuevo['pre']}.{n}", False), amb)

    def ciclo(self):
        self.t = time.monotonic()
        self.ejecutar('Main', {'alias': {}, 'pre': 'tmp.Main'})


class Mesa:
    """Mesa con una caja. Posicion 0..100 en cada cinta; los sensores ven la caja en una franja.

    Supuesto: cada cilindro alcanza la caja mientras la ve su sensor (CW-P6, CZ-P3, CX-P1). Las posiciones
    y velocidades NO estan medidas en la mesa real: esto prueba la logica, no los tiempos.
    """
    SENS = {'P4': (2, 20), 'P5': (2, 60), 'P6': (2, 88), 'P3': (3, 70), 'P2': (1, 25), 'P1': (1, 88)}

    def __init__(self, plc):
        self.plc, self.caja, self.t = plc, None, time.monotonic()

    def poner(self):
        self.caja = [2, 5.]

    def paso(self):
        m, t = self.plc.mem, time.monotonic()
        dt, self.t = t - self.t, t
        cintas = {1: m.get('MA'), 2: m.get('MB'), 3: m.get('MC')}
        cil = [c for c in ('CW', 'CZ', 'CX') if m.get(c)]
        assert not (cil and any(cintas.values())), f'ENCLAVAMIENTO ROTO: {cil} con cinta en marcha'
        assert len(cil) < 2, f'ENCLAVAMIENTO ROTO: dos cilindros {cil}'
        if self.caja:
            c, x = self.caja
            if cintas[c]:
                x += 18 * dt                          # 18 % de cinta por segundo
                if c == 3 and x > 100:
                    c, x = 1, 0.
                elif c != 3:
                    x = min(x, 97.)                   # tope al final de las cintas 1 y 2
            if 'CW' in cil and m.get('P6'):
                c, x = 3, 5.
            elif 'CZ' in cil and m.get('P3'):
                c, x = 2, 40.
            elif 'CX' in cil and m.get('P1'):
                c, x = 2, 5.
            self.caja = [c, x]
        for s, (c, x) in self.SENS.items():
            m[s] = bool(self.caja and self.caja[0] == c and abs(self.caja[1] - x) < 12)


class Banco:
    def __init__(self, a):
        self.tcp = Tcp(a.ip, a.puerto)
        self.plc = PLC(Path(a.xml), self.tcp)
        self.plc.basura = bool(getattr(a, 'temporales', 1))
        self.mesa = Mesa(self.plc)
        self.m = self.plc.mem
        self.m['Parada_Emergencia'] = True            # seta NC sin accionar
        self.ruta, self.ultimo = [], None

    def correr(self, hasta, limite, que):
        fin = time.monotonic() + limite
        while time.monotonic() < fin:
            self.mesa.paso()
            self.plc.ciclo()
            activas = [e for e in self.plc.etapas if self.m.get(e) and e != 'm_Etapas']
            assert len(activas) == 1, f'debe haber UNA etapa activa y hay {activas}'
            e = self.m['DB_HMI.Etapa']
            if e != self.ultimo:
                self.ultimo = e
                self.ruta.append(e)
                print(f'{time.strftime("%H:%M:%S")}  etapa {e}')
            if hasta():
                return
            time.sleep(.005)
        raise AssertionError(f'no se cumplio a tiempo: {que} (etapa {self.ultimo}, '
                             f'alarmas {self.m.get("DB_HMI.Alarmas", 0):04b})')

    def espera(self, s):
        fin = time.monotonic() + s
        self.correr(lambda: time.monotonic() >= fin, s + 10, 'espera')

    def pulsar(self, v):
        self.m[v] = True
        self.espera(.15)
        self.m[v] = False
        self.espera(.1)

    def etapa(self, n, limite=30):
        self.correr(lambda: self.m['DB_HMI.Etapa'] == n, limite, f'llegar a la etapa {n}')

    def alarma(self, b):
        return bool(self.m.get('DB_HMI.Alarmas', 0) >> b & 1)

    def preparar(self, robot=True):
        self.m['DB_HMI.Forzar_Sin_Robot'] = not robot
        if robot:
            self.correr(lambda: self.m.get('DB_SenalesCelda.Enlace_Robot') and
                        self.m.get('DB_SenalesCelda.RB_Listo'), 12, 'enlace TCP con el robot')
        self.espera(.3)
        self.pulsar('DB_HMI.Btn_Acuse')
        self.etapa(0, 3)
        self.mesa.poner()
        self.ruta.clear()
        self.espera(.2)

    def ciclo_robot(self):
        """Una caja con el robot: el color lo decide el PC. Devuelve el resultado leido."""
        self.preparar()
        self.pulsar('DB_HMI.Btn_Marcha')
        res = None
        while True:
            self.correr(lambda: self.m['DB_HMI.Etapa'] in (10, 30, 45, 90), 60, 'fin de la lectura')
            e = self.m['DB_HMI.Etapa']
            assert e != 90, f'falla inesperada {self.m["DB_HMI.Alarmas"]:04b}'
            res = self.m['DB_HMI.Ultimo_Resultado']
            if e == 10:
                self.mesa.caja = None                 # la retira el brazo
                self.etapa(0)
                return res
            if e == 45:
                self.mesa.caja = None                 # la retira el operador
                self.etapa(0)
                return res
            self.etapa(1)                             # recirculo: vuelve a leerse


# -------------------------------------------------------------------- casos de prueba
def caso_tres_colores(b):
    """Con robot: negra, no segura (recircula) y blanca, con contadores."""
    vistos = set()
    for _ in range(3):
        antes = b.m.get('DB_HMI.Cnt_Recirc', 0)
        vistos.add(b.ciclo_robot())
        if b.m.get('DB_HMI.Cnt_Recirc', 0) > antes:
            vistos.add(3)
        if {1, 2, 3} <= vistos:
            break
    assert {1, 2, 3} <= vistos, f'resultados vistos {vistos}; correr el PC con los tres colores'


def caso_sin_robot(b):
    """Modo sin robot: blanca, recirculacion y negra con resultado manual."""
    for res, fin in ((2, 45), (3, 30), (1, 10)):
        b.preparar(robot=False)
        b.m['DB_HMI.Res_Manual'] = res
        b.pulsar('DB_HMI.Btn_Marcha')
        b.etapa(fin)
        if fin == 30:
            b.m['DB_HMI.Res_Manual'] = 2              # al volver a leer ya es blanca
            b.etapa(45)
        b.mesa.caja = None
        if fin == 10:
            b.pulsar('DB_HMI.Btn_Marcha')
        b.etapa(0)


def caso_ciclico(b):
    """Modo ciclico sin robot: da la vuelta por CX y, al desactivarlo, termina en el retiro."""
    b.preparar(robot=False)
    b.m.update({'DB_HMI.Res_Manual': 2, 'DB_HMI.Modo_Ciclico': True})
    b.pulsar('DB_HMI.Btn_Marcha')
    b.etapa(43)
    b.etapa(21)                                   # segunda vuelta (sin robot, 3 y 4 duran un solo ciclo)
    b.m['DB_HMI.Modo_Ciclico'] = False
    b.etapa(45)
    b.mesa.caja = None
    b.etapa(0)


def caso_emergencia(b):
    """La seta para todo, vuelve a reposo y no rearranca sola."""
    b.preparar(robot=False)
    b.pulsar('DB_HMI.Btn_Marcha')
    b.etapa(1)
    b.espera(.5)
    b.m['Parada_Emergencia'] = False
    b.espera(.2)
    assert b.m['DB_HMI.Etapa'] == 0 and b.alarma(0)
    assert not any(b.m.get(s) for s in ('MA', 'MB', 'MC', 'CW', 'CZ', 'CX'))
    b.m['Parada_Emergencia'] = True
    b.espera(.5)
    b.pulsar('DB_HMI.Btn_Marcha')
    assert b.m['DB_HMI.Etapa'] == 0, 'arranco sin acusar la alarma'
    b.pulsar('DB_HMI.Btn_Acuse')
    assert not b.alarma(0) and b.m['DB_HMI.Etapa'] == 0


def caso_vigilancia(b):
    """Sin caja en la cinta salta T_Vigilancia y la celda queda en falla (90)."""
    b.preparar(robot=False)
    b.mesa.caja = None
    b.pulsar('DB_HMI.Btn_Marcha')
    b.etapa(90, 13)
    assert b.alarma(2)
    b.pulsar('DB_HMI.Btn_Acuse')
    b.etapa(0, 2)


def caso_perdida_enlace(b):
    """Se corta el TCP en pleno ciclo: alarma de comunicacion, etapa 90 y recuperacion."""
    b.preparar()
    b.pulsar('DB_HMI.Btn_Marcha')
    b.etapa(1)
    b.tcp.cortado = True
    b.tcp.cerrar()
    b.etapa(90, 4)
    assert b.alarma(1)
    b.tcp.cortado = False
    b.correr(lambda: b.m.get('DB_SenalesCelda.RB_Listo'), 15, 'reconexion')
    b.pulsar('DB_HMI.Btn_Acuse')
    b.etapa(0, 2)



def _cambio_en_lectura(b, al_leer):
    """Caja NEGRA: el operador cambia el modo ciclico mientras el robot ya esta leyendo."""
    b.preparar()
    b.m['DB_HMI.Modo_Ciclico'] = not al_leer
    b.espera(.3)                                      # el robot ya recibio el modo inicial
    b.pulsar('DB_HMI.Btn_Marcha')
    b.etapa(3)
    b.espera(.4)
    b.m['DB_HMI.Modo_Ciclico'] = al_leer
    b.etapa(4)
    assert b.m.get('m_Res_Negro'), 'correr el PC con --colores negro'


def caso_activar_ciclico_leyendo(b):
    """Negra: se ACTIVA el ciclico durante la lectura. El robot ya decidio retirarla; CW no debe empujar."""
    _cambio_en_lectura(b, True)
    cw = []
    b.correr(lambda: cw.append(bool(b.m.get('CW'))) or b.m['DB_HMI.Etapa'] in (0, 22, 40, 90), 20, 'fin de la etapa')
    assert not any(cw), 'el PLC acciono CW con una caja que el robot va a retirar'


def caso_desactivar_ciclico_leyendo(b):
    """Negra: se DESACTIVA el ciclico durante la lectura. PLC y robot deben decidir lo mismo."""
    _cambio_en_lectura(b, False)
    b.correr(lambda: b.m['DB_HMI.Etapa'] in (0, 21, 90), 70, 'fin de la etapa 10')
    assert b.m['DB_HMI.Etapa'] != 90, 'el PLC espero un retiro que el robot nunca hizo (T_Retiro)'


CASOS = {'tres_colores': caso_tres_colores, 'sin_robot': caso_sin_robot, 'ciclico': caso_ciclico,
         'emergencia': caso_emergencia, 'vigilancia': caso_vigilancia, 'perdida_enlace': caso_perdida_enlace}
# Cambios de modo a mitad de lectura: necesitan el PC con --colores negro, por eso van con --caso
EXTRA = {'activar_ciclico_leyendo': caso_activar_ciclico_leyendo,
         'desactivar_ciclico_leyendo': caso_desactivar_ciclico_leyendo}


def main():
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')  # consola o archivo de Windows
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--ip', default='127.0.0.1')
    a.add_argument('--puerto', type=int, default=2000)
    a.add_argument('--caso', choices={**CASOS, **EXTRA})
    a.add_argument('--temporales', type=int, choices=(0, 1), default=1, help='valor basura con que entran las Temp')
    a.add_argument('--xml', default=str(XML), help='carpeta PLC_1 exportada de TIA')
    a = a.parse_args()
    fallos = 0
    for n in [a.caso] if a.caso else CASOS:
        caso = {**CASOS, **EXTRA}[n]
        print(f'\n=== {n}: {caso.__doc__}')
        b = Banco(a)
        try:
            caso(b)
            print(f'OK    {n}   recorrido {b.ruta}')
        except AssertionError as e:
            fallos += 1
            print(f'FALLA {n}: {e}   recorrido {b.ruta}')
        b.tcp.cerrar()
    print(f'\n{"TODO OK" if not fallos else str(fallos) + " caso(s) con falla"}')
    sys.exit(bool(fallos))


if __name__ == '__main__':
    main()
