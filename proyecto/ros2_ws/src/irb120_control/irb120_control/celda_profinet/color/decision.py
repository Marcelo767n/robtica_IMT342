"""Decisión de color por luminancia/saturación medias de una región (sin OpenCV ni ROS)."""

NEGRO, BLANCO, NO_SEGURO = 'negro', 'blanco', 'no_seguro'


def decidir(luminancia, saturacion, p):
    """(resultado, confianza 0..1) con la luminancia y saturación medias (0..255) y los parámetros `p`
    (umbral_negro, umbral_blanco, saturacion_max, confianza_min). Banda intermedia o baja confianza → no_seguro."""
    negro, blanco = float(p['umbral_negro']), float(p['umbral_blanco'])
    if blanco <= negro:
        raise ValueError('umbral_blanco debe ser mayor que umbral_negro')
    if luminancia is None or saturacion is None or luminancia != luminancia or saturacion != saturacion:
        return NO_SEGURO, 0.
    if saturacion > float(p['saturacion_max']):
        return NO_SEGURO, 0.
    if luminancia <= negro:
        resultado, confianza = NEGRO, min(1., .5 + (negro - luminancia) / max(negro, 1.) / 2.)
    elif luminancia >= blanco:
        resultado, confianza = BLANCO, min(1., .5 + (luminancia - blanco) / max(255. - blanco, 1.) / 2.)
    else:
        return NO_SEGURO, 0.
    if confianza < float(p['confianza_min']):
        return NO_SEGURO, confianza
    return resultado, confianza
