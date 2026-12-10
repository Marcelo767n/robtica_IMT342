#!/usr/bin/env python3
"""Emulador del LADO ROBOT (PC Ubuntu + ROS 2) para probar el PLC S7-1200 SIN el robot ni ROS.

Corre en Windows o Linux con Python 3 (solo biblioteca estándar). Hace lo mismo que el nodo
irb120_profinet_io + irb120_celda_robot del repositorio, con el MISMO telegrama «celda»
(docs/CELDA_PROFINET.md §2):

  · servidor TCP en el puerto 2000 (el PLC es el CLIENTE: TCON/TSEND_C/TRCV_C activo);
  · tramas de 4 bytes big-endian: palabra 0 = bits de señal + bit 15 «vida», palabra 1 = etapa/fase;
  · envía cada 100 ms alternando su bit de vida; vigila la vida del PLC (1 s);
  · responde el handshake 5.3: con PLC_CajaEnLectura pone UN bit de resultado tras --lectura s,
    lo borra con PLC_ResultadoRecibido; si es negra (y no cíclico) simula el retiro: RB_FueraDeZona=0
    durante --retiro s y luego RB_RetiroCompleto=1 hasta la siguiente caja.

    python pc_robot_simulado.py                       # colores en secuencia negro, blanco, no_seguro…
    python pc_robot_simulado.py --colores blanco       # siempre blanco
    python pc_robot_simulado.py --manual               # TÚ eliges con el teclado qué señales recibe el PLC
    python pc_robot_simulado.py --puerto 2000 --lectura 1 --retiro 4

Imprime cada cambio de lo que manda el PLC y de lo que responde. Ctrl-C para salir y ver el resumen de los
dos sentidos. NO mueve el robot, pero le dice al PLC que está listo y fuera de zona: usar con el robot real
parado y lejos de la mesa, y cerrar antes `brazo celda` (mismo puerto).
En el laboratorio, con el PC Ubuntu, se usa el nodo real: `brazo celda-io` (solo escucha) y `brazo celda`.
"""
import argparse
import itertools
import select
import socket
import struct
import sys
import threading
import time

PLC = ('PLC_CajaEnLectura', 'PLC_ModoCiclico', 'PLC_ResultadoRecibido', 'PLC_Emergencia')        # bits 0..3
RB = ('RB_Listo', 'RB_ResNegro', 'RB_ResBlanco', 'RB_ResNoSeguro', 'RB_RetiroCompleto', 'RB_FueraDeZona')  # 0..5
VIDA = 1 << 15
FASES = {'espera_caja': 1, 'lectura': 2, 'resultado': 3, 'borrado': 4, 'retiro': 5, 'emergencia': 10, 'sin_enlace': 12}
RES = {'negro': 'RB_ResNegro', 'blanco': 'RB_ResBlanco', 'no_seguro': 'RB_ResNoSeguro'}


def palabra(bits, nombres, vida):
    return sum(1 << i for i, n in enumerate(nombres) if bits.get(n)) | (VIDA if vida else 0)


class Robot:
    """Máquina de estados mínima del lado robot (la real está en irb120_control/celda_profinet/maquina.py)."""

    def __init__(self, colores, t_lectura, t_retiro):
        self.colores, self.t_lectura, self.t_retiro = colores, t_lectura, t_retiro
        self.rb = {n: 0 for n in RB}
        self.rb['RB_Listo'] = self.rb['RB_FueraDeZona'] = 1
        self.fase, self.t, self.prev_caja, self.color, self.ciclico = 'espera_caja', 0., 0, None, False

    def ir(self, fase, ahora):
        self.fase, self.t = fase, ahora
        print(f'{time.strftime("%H:%M:%S")}  robot → fase {fase}' + (f' ({self.color})' if fase == 'resultado' else ''))

    def paso(self, plc, ahora):
        caja = plc['PLC_CajaEnLectura']
        if caja and not self.prev_caja:
            self.rb['RB_RetiroCompleto'] = 0                     # se mantiene hasta la siguiente caja
        self.prev_caja = caja
        if plc['PLC_Emergencia']:
            for n in (*RES.values(), 'RB_RetiroCompleto'):
                self.rb[n] = 0
            self.rb['RB_Listo'] = 0
            if self.fase != 'emergencia':
                self.ir('emergencia', ahora)
            return
        self.rb['RB_Listo'] = 1
        if self.fase == 'emergencia':
            self.ir('espera_caja', ahora)
        if self.fase == 'espera_caja' and caja and not plc['PLC_ResultadoRecibido']:
            self.ciclico, self.color = bool(plc['PLC_ModoCiclico']), next(self.colores)
            self.ir('lectura', ahora)
        elif self.fase == 'lectura' and ahora - self.t >= self.t_lectura:
            self.rb[RES[self.color]] = 1                         # UN solo bit de resultado
            self.ir('resultado', ahora)
        elif self.fase == 'resultado' and plc['PLC_ResultadoRecibido']:
            for n in RES.values():
                self.rb[n] = 0
            self.ir('borrado', ahora)
        elif self.fase == 'borrado' and not plc['PLC_ResultadoRecibido']:
            if self.color == 'negro' and not self.ciclico:
                self.rb['RB_FueraDeZona'] = 0                    # antes de mover
                self.ir('retiro', ahora)
            else:
                self.ir('espera_caja', ahora)
        elif self.fase == 'retiro' and ahora - self.t >= self.t_retiro:
            self.rb['RB_RetiroCompleto'], self.rb['RB_FueraDeZona'] = 1, 1
            self.ir('espera_caja', ahora)


AYUDA = '''Teclado (escribe y pulsa Enter):
  1 RB_Listo   2 ResNegro   3 ResBlanco   4 ResNoSeguro   5 RetiroCompleto   6 FueraDeZona   (cada una se invierte)
  f 7  manda la fase 7      0  todo a cero      q  salir y ver el resumen'''


class Manual:
    """Las señales hacia el PLC las pone el operador con el teclado. Empieza todo en 0."""

    def __init__(self):
        self.rb, self.fase, self.salir = {n: 0 for n in RB}, 0, False
        threading.Thread(target=self.teclado, daemon=True).start()

    def teclado(self):
        for linea in sys.stdin:
            c = linea.split()
            if not c:
                continue
            if c[0] == 'q':
                self.salir = True
                return
            if c[0] in '123456' and len(c[0]) == 1:
                n = RB[int(c[0]) - 1]
                self.rb = {**self.rb, n: 1 - self.rb[n]}
            elif c[0] == '0':
                self.rb, self.fase = {n: 0 for n in RB}, 0
            elif c[0] == 'f' and len(c) == 2 and c[1].isdecimal() and int(c[1]) <= 32767:
                self.fase = int(c[1])
            else:
                print(AYUDA)


def resumen(recibidas, cambios_vida, enviadas, confirmados):
    print('\n--- Resumen ---')
    print(f'PLC → PC: {recibidas} telegramas, {cambios_vida} cambios del bit de vida. '
          + ('FUNCIONA' if cambios_vida >= 3 else 'NO comprobado'))
    print(f'PC → PLC: {enviadas} telegramas enviados, {confirmados} resultado(s) confirmados por el PLC. '
          + ('FUNCIONA' if confirmados else 'Sin confirmar por el PLC: mira la columna ROBOT → PLC del HMI'))


def main():
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')  # consola o archivo de Windows
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--host', default='0.0.0.0', help='IP donde escucha (127.0.0.1 = solo esta PC)')
    a.add_argument('--puerto', type=int, default=2000)
    a.add_argument('--colores', default='negro,blanco,no_seguro', help='secuencia que se repite')
    a.add_argument('--lectura', type=float, default=1., help='s que tarda en «leer» el color (< T_Robot 15 s)')
    a.add_argument('--retiro', type=float, default=4., help='s que dura el retiro de la caja negra')
    a.add_argument('--manual', action='store_true', help='elegir con el teclado las señales hacia el PLC')
    a.add_argument('--duracion', type=float, default=0., help='s y sale (0 = hasta Ctrl-C)')
    args = a.parse_args()
    colores = [c.strip() for c in args.colores.split(',') if c.strip() in RES]
    robot = Manual() if args.manual else Robot(itertools.cycle(colores or ['blanco']), args.lectura, args.retiro)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.puerto))
    srv.listen(1)
    print(f'Esperando al PLC en el puerto {args.puerto} (el PLC conecta a la IP de este PC)…')
    if args.manual:
        print(AYUDA)
    con, buf, vida, t_envio = None, b'', False, 0.
    plc = {n: 0 for n in PLC}
    vida_plc, t_vida, t_trama, previo_plc, previo_rb = None, 0., 0., None, None
    recibidas = cambios_vida = enviadas = confirmados = 0
    inicio = time.monotonic()
    try:
        while not args.duracion or time.monotonic() - inicio < args.duracion:
            if args.manual and robot.salir:
                break
            lect = [srv] + ([con] if con else [])
            for s in select.select(lect, [], [], .02)[0]:
                if s is srv:
                    if con:
                        con.close()
                    con, dir_ = srv.accept()
                    con.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    buf = b''
                    print(f'PLC conectado desde {dir_[0]}:{dir_[1]}')
                else:
                    try:
                        datos = con.recv(4096)
                    except OSError:                  # el PLC corto la conexion de golpe
                        datos = b""
                    if not datos:
                        print('PLC desconectado')
                        con.close()
                        con = None
                        continue
                    buf += datos
                    while len(buf) >= 4:
                        p0, etapa = struct.unpack('>HH', buf[:4])
                        buf = buf[4:]
                        recibido_antes = plc['PLC_ResultadoRecibido']
                        plc = {n: (p0 >> i) & 1 for i, n in enumerate(PLC)}
                        recibidas += 1
                        if plc['PLC_ResultadoRecibido'] and not recibido_antes and any(robot.rb[n] for n in RES.values()):
                            confirmados += 1
                        v = bool(p0 & VIDA)
                        ahora = time.monotonic()
                        t_trama = ahora
                        if v != vida_plc:
                            cambios_vida += vida_plc is not None
                            vida_plc, t_vida = v, ahora
                        foto = (tuple(plc.values()), etapa)
                        if foto != previo_plc:
                            previo_plc = foto
                            activos = [n for n, b in plc.items() if b] or ['(ninguna)']
                            print(f'{time.strftime("%H:%M:%S")}  PLC → {", ".join(activos)} · etapa {etapa}'
                                  f'   [bytes {p0 >> 8:08b} {p0 & 255:08b}]')
            ahora = time.monotonic()
            enlace = con is not None and ahora - t_trama < 1. and ahora - t_vida < 1.
            if enlace and not args.manual:
                robot.paso(plc, ahora)
            if con and ahora - t_envio >= .1:                      # cada 100 ms, como el nodo real
                t_envio, vida = ahora, not vida
                fase = robot.fase if args.manual else FASES[robot.fase]
                if not enlace:
                    fase = FASES['sin_enlace']
                rb = robot.rb if enlace else {**robot.rb, 'RB_Listo': 0}
                try:
                    con.sendall(struct.pack('>HH', palabra(rb, RB, vida), fase))
                    enviadas += 1
                except OSError:
                    con = None
                foto = (tuple(rb.values()), fase)
                if foto != previo_rb:
                    previo_rb = foto
                    activos = [n for n, b in rb.items() if b] or ['(ninguna)']
                    print(f'{time.strftime("%H:%M:%S")}  PC  → {", ".join(activos)} · fase {fase}'
                          + ('' if enlace else '   (SIN ENLACE: falta trama o vida del PLC)'))
    except KeyboardInterrupt:
        pass
    finally:
        if con:
            con.close()
        srv.close()
        resumen(recibidas, cambios_vida, enviadas, confirmados)


if __name__ == '__main__':
    main()
