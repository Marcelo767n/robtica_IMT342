"""Tabla de señales PLC ↔ robot (docs/CELDA_PROFINET.md §2) y empaquetado de bytes. Sin ROS ni red."""

# Nombre de la señal = nombre en el IRC5 = variable en TIA Portal. El bit es la posición en el byte 0.
PLC_SENALES = {'PLC_CajaEnLectura': 0, 'PLC_ModoCiclico': 1, 'PLC_ResultadoRecibido': 2, 'PLC_Emergencia': 3}
RB_SENALES = {'RB_Listo': 0, 'RB_ResNegro': 1, 'RB_ResBlanco': 2, 'RB_ResNoSeguro': 3, 'RB_RetiroCompleto': 4,
              'RB_FueraDeZona': 5}
DIRECCION = {**{n: 'PLC→Robot' for n in PLC_SENALES}, **{n: 'Robot→PLC' for n in RB_SENALES}}

RESULTADOS = {'negro': 'RB_ResNegro', 'blanco': 'RB_ResBlanco', 'no_seguro': 'RB_ResNoSeguro'}
BITS_RESULTADO = tuple(RESULTADOS.values())
PINZA = 'Pinza'   # no es del contrato: salida opcional hacia la pinza, nombre real en config


def empaquetar(valores, tabla):
    """{nombre: 0/1} → byte. Los nombres que no están en la tabla se ignoran."""
    return sum(1 << bit for nombre, bit in tabla.items() if valores.get(nombre))


def desempaquetar(byte, tabla):
    """Byte → {nombre: 0/1} en el orden de la tabla."""
    return {nombre: (int(byte) >> bit) & 1 for nombre, bit in tabla.items()}


def nivel(valor):
    """Normaliza 0/1, bool, '0'/'1' → 0 o 1."""
    if isinstance(valor, str):
        return 1 if valor.strip() not in ('', '0') else 0
    return 1 if valor else 0


def bits_resultado(rb):
    """Los bits de resultado activos en un diccionario RB_*."""
    return [n for n in BITS_RESULTADO if nivel(rb.get(n, 0))]


def resultado_valido(rb):
    """Exactamente un bit de resultado a 1 (regla 5.3: nunca dos a la vez, ni ninguno si hay resultado)."""
    return len(bits_resultado(rb)) == 1


def resultado_de(rb):
    """'negro' | 'blanco' | 'no_seguro' si hay exactamente un bit; None en otro caso."""
    activos = bits_resultado(rb)
    if len(activos) != 1:
        return None
    return {v: k for k, v in RESULTADOS.items()}[activos[0]]


def vacias(tabla):
    return {n: 0 for n in tabla}
