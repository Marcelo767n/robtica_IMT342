"""¿La pinza tiene la caja? Se mira en cuanto la levanta, no al llegar al recipiente (17/12).

Foto de las 19:40 del 16/12 con la pinza a 75°: del dedo abierto al cerrado SIN caja los bordes se acercan 10,5 mm (-6,1 → -16,6 mm respecto del
nominal). Con una caja de 50 entre los dedos no pueden acercarse más que la holgura (~2–3 mm). En medio hay sitio de sobra para decidir.
Medido el 17/12 en la mesa (ver VACIA_DESDE_MM). Ante la duda se sigue como antes: el recipiente se comprueba igual."""
import numpy as np

ABIERTA_MM = -6.1           # `abre` de dedos_imagen con la pinza abierta
# 17/12 en la mesa, ya levantada: sin caja 8,5–8,7 mm (cuatro veces); con caja 4,6 mm. El límite va en medio
VACIA_DESDE_MM = 6.5        # cerrarse más que esto = no hay nada entre los dedos
FOTOS = 3


def cierre_mm(fotos, cam, q, desfase_y=0., abierta=ABIERTA_MM):
    """Cuánto se acercaron los dedos desde que estaban abiertos (mediana, mm), o None si no se ven en al menos 2 fotos."""
    from irb120_vision import dedos_imagen as D
    v = [r['abre'] for f in fotos if f is not None for r in [D.medir(f, cam, q, desfase_y)[0]] if r is not None]
    return float(abierta - np.median(v)) if len(v) >= 2 else None


def vacia(cierre):
    """True = cerró en el aire; False = hay algo entre los dedos; None = no se sabe."""
    return None if cierre is None else cierre > VACIA_DESDE_MM
