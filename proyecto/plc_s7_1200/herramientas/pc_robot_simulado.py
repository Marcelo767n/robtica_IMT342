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
    python pc_robot_simulado.py --puerto 2000 --lectura 1 --retiro 4

Imprime cada cambio de lo que manda el PLC y de lo que responde. Ctrl-C para salir.
En el laboratorio, con el PC Ubuntu, se usa el nodo real: `brazo celda-io` (solo escucha) y `brazo celda`.
"""
import argparse
import itertools
import select
import socket
import struct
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


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--puerto', type=int, default=2000)
    a.add_argument('--colores', default='negro,blanco,no_seguro', help='secuencia que se repite')
    a.add_argument('--lectura', type=float, default=1., help='s que tarda en «leer» el color (< T_Robot 15 s)')
    a.add_argument('--retiro', type=float, default=4., help='s que dura el retiro de la caja negra')
    a.add_argument('--duracion', type=float, default=0., help='s y sale (0 = hasta Ctrl-C)')
    args = a.parse_args()
    colores = [c.strip() for c in args.colores.split(',') if c.strip() in RES]
    robot = Robot(itertools.cycle(colores or ['blanco']), args.lectura, args.retiro)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', args.puerto))
    srv.listen(1)
    print(f'Esperando al PLC en el puerto {args.puerto} (el PLC conecta a la IP de este PC)…')
    con, buf, vida, t_envio = None, b'', False, 0.
    plc = {n: 0 for n in PLC}
    vida_plc, t_vida, t_trama, previo_plc, previo_rb = None, 0., 0., None, None
    inicio = time.monotonic()
    try:
        while not args.duracion or time.monotonic() - inicio < args.duracion:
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
                    datos = con.recv(4096)
                    if not datos:
                        print('PLC desconectado')
                        con.close()
                        con = None
                        continue
                    buf += datos
                    while len(buf) >= 4:
                        p0, etapa = struct.unpack('>HH', buf[:4])
                        buf = buf[4:]
                        plc = {n: (p0 >> i) & 1 for i, n in enumerate(PLC)}
                        v = bool(p0 & VIDA)
                        ahora = time.monotonic()
                        t_trama = ahora
                        if v != vida_plc:
                            vida_plc, t_vida = v, ahora
                        foto = (tuple(plc.values()), etapa)
                        if foto != previo_plc:
                            previo_plc = foto
                            activos = [n for n, b in plc.items() if b] or ['(ninguna)']
                            print(f'{time.strftime("%H:%M:%S")}  PLC → {", ".join(activos)} · etapa {etapa}'
                                  f'   [bytes {p0 >> 8:08b} {p0 & 255:08b}]')
            ahora = time.monotonic()
            enlace = con is not None and ahora - t_trama < 1. and ahora - t_vida < 1.
            if enlace:
                robot.paso(plc, ahora)
            if con and ahora - t_envio >= .1:                      # cada 100 ms, como el nodo real
                t_envio, vida = ahora, not vida
                fase = FASES[robot.fase] if enlace else FASES['sin_enlace']
                rb = robot.rb if enlace else {**robot.rb, 'RB_Listo': 0}
                try:
                    con.sendall(struct.pack('>HH', palabra(rb, RB, vida), fase))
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


if __name__ == '__main__':
    main()
