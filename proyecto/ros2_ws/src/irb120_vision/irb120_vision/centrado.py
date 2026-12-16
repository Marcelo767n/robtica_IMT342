"""Autocentrado de la pinza en alto, antes de bajar (16/12 02:40). Reemplaza el «ojo» del operador con las flechas.

Con la pinza 60 mm sobre la caja la cámara ve las dos puntas. Se comparan con donde deberían verse según la postura del robot: la diferencia
(mm, base_link) es lo que la pinza está corrida respecto de lo que mide la cámara, y se descuenta de la posición pedida. Como la caja se mide
con la MISMA cámara, los errores comunes se cancelan. Solo cálculo e imágenes: no mueve nada."""
import numpy as np

from irb120_vision import puntas_pinza as PP

ACEPTABLE_MM = 0.8       # menos que esto no se corrige (la pinza abierta deja ~1,2 mm por lado)
TOLERABLE_MM = 1.6       # tras la última corrección, más que esto = no se baja
GIRO_ACEPTABLE_DEG = 3.  # los dedos tienen que quedar paralelos a las caras de la caja
GIRO_MAXIMO_DEG = 6.
MAXIMO_MM = 15.          # más que esto no es un corrimiento: es una mala detección
DISCREPANCIA_MM = 4.     # las dos puntas tienen que contar lo mismo


def desvio(foto, antes, cam, q, desfase_y=0.):
    """((dx, dy, giro) que la pinza está corrida (mm) y girada (°), texto) o (None, motivo). `antes`: la misma vista justo antes de que llegara el brazo."""
    from irb120_control.panel.verificacion import fk_matriz
    from irb120_vision.calib_robot import pixel_a_plano
    from irb120_vision import dedos_imagen as D
    r, motivo = D.medir(foto, cam, q, desfase_y)          # 16/12 03:30: el borde de cada dedo donde debería estar
    if r is not None:
        if abs(r['corrido']) > MAXIMO_MM or abs(r['giro']) > GIRO_MAXIMO_DEG:
            return None, f'corrimiento de {r["corrido"]:.0f} mm o giro de {r["giro"]:.0f}°: no es creíble'
        y = fk_matriz(list(q), 'brida')[:2, 1] * r['corrido']
        return (float(y[0]), float(y[1]), r['giro']), f'X {y[0]:+.1f} Y {y[1]:+.1f} mm, giro {r["giro"]:+.1f}°'
    uv, _ = PP.detectar(foto, antes)
    if uv is None:
        return None, motivo
    T = fk_matriz(list(q), 'brida')
    P = PP.puntas_3d(T[:3, 3] * 1000., T[:3, :3], desfase_y=desfase_y)
    visto = np.array([pixel_a_plano(cam, u[None], float(p[2]))[0] for u, p in zip(uv, P)])
    e = visto - P[:, :2]
    if not np.isfinite(e).all() or np.linalg.norm(e[0] - e[1]) > DISCREPANCIA_MM:
        return None, f'las dos puntas no concuerdan ({np.linalg.norm(e[0] - e[1]):.1f} mm)'
    d = e.mean(0)
    if np.linalg.norm(d) > MAXIMO_MM:
        return None, f'corrimiento de {np.linalg.norm(d):.0f} mm: no es creíble'
    a, b = visto[1] - visto[0], P[1, :2] - P[0, :2]
    giro = float(np.degrees(np.arctan2(b[0] * a[1] - b[1] * a[0], a @ b)))
    if abs(giro) > GIRO_MAXIMO_DEG:
        return None, f'giro de {giro:.0f}°: no es creíble'
    return (float(d[0]), float(d[1]), giro), f'X {d[0]:+.1f} Y {d[1]:+.1f} mm, giro {giro:+.1f}°'
