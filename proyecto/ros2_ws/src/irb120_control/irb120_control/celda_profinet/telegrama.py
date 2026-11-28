"""Telegrama «celda» PLC ↔ PC (TCP, 4 B por sentido, big-endian, dos palabras UInt16). Sin ROS ni red.

PLC→PC  palabra 0: bits 0..3 PLC_CajaEnLectura, PLC_ModoCiclico, PLC_ResultadoRecibido, PLC_Emergencia;
                   bit 15 = vida (el PLC lo alterna en cada envío). Palabra 1: etapa GRAFCET del PLC (diagnóstico).
PC→PLC  palabra 0: bits 0..5 RB_Listo, RB_ResNegro, RB_ResBlanco, RB_ResNoSeguro, RB_RetiroCompleto,
                   RB_FueraDeZona; bit 15 = vida (la PC lo alterna). Palabra 1: código de fase del lado robot."""
import struct
import time

from irb120_control.celda_profinet.senales import PLC_SENALES, RB_SENALES, desempaquetar, empaquetar

LARGO = 4
BIT_VIDA = 1 << 15
VIGENCIA_S = 1.          # trama válida y vida cambiada en menos de este tiempo → enlace

# Código de fase del lado robot (palabra 1 PC→PLC).
FASES = {'deshabilitada': 0, 'espera_caja': 1, 'lectura': 2, 'resultado': 3, 'borrado': 4, 'retiro': 5,
         'emergencia': 10, 'falla': 11, 'sin_enlace': 12}


def codigo_fase(fase):
    return FASES.get(fase, 0)


def _desarmar(datos):
    if not isinstance(datos, (bytes, bytearray)) or len(datos) != LARGO:
        raise ValueError(f'el telegrama celda mide {LARGO} bytes, llegaron {len(datos) if datos is not None else 0}')
    return struct.unpack('>HH', bytes(datos))


class TramaPlc:
    """PLC → PC."""

    def __init__(self, senales=None, vida=False, etapa=0):
        self.senales = {n: int(bool((senales or {}).get(n))) for n in PLC_SENALES}
        self.vida, self.etapa = bool(vida), int(etapa) & 0xFFFF

    def pack(self):
        palabra = empaquetar(self.senales, PLC_SENALES) | (BIT_VIDA if self.vida else 0)
        return struct.pack('>HH', palabra, self.etapa)

    @classmethod
    def unpack(cls, datos):
        palabra, etapa = _desarmar(datos)
        return cls(desempaquetar(palabra, PLC_SENALES), bool(palabra & BIT_VIDA), etapa)


class TramaRobot:
    """PC → PLC."""

    def __init__(self, senales=None, vida=False, fase=0):
        self.senales = {n: int(bool((senales or {}).get(n))) for n in RB_SENALES}
        self.vida, self.fase = bool(vida), int(fase) & 0xFFFF

    def pack(self):
        palabra = empaquetar(self.senales, RB_SENALES) | (BIT_VIDA if self.vida else 0)
        return struct.pack('>HH', palabra, self.fase)

    @classmethod
    def unpack(cls, datos):
        palabra, fase = _desarmar(datos)
        return cls(desempaquetar(palabra, RB_SENALES), bool(palabra & BIT_VIDA), fase)


class EnlacePlc:
    """enlace = trama válida en < vigencia_s Y el bit de vida del PLC cambió en < vigencia_s."""

    def __init__(self, vigencia_s=VIGENCIA_S, reloj=time.monotonic):
        self.vigencia_s, self.reloj = vigencia_s, reloj
        self.t_trama = self.t_vida = None
        self.vida = None
        self.ultima = None

    def registrar(self, trama):
        ahora = self.reloj()
        self.t_trama = ahora
        if self.vida is None or trama.vida != self.vida:
            self.t_vida = ahora
        self.vida, self.ultima = trama.vida, trama

    @property
    def vivo(self):
        ahora = self.reloj()
        return (self.t_trama is not None and ahora - self.t_trama < self.vigencia_s
                and ahora - self.t_vida < self.vigencia_s)
