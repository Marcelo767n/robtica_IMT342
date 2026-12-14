"""Puntos 3D de los eslabones del IRB 120 a partir de los 6 ángulos, con el DH del Hito 2 (sin parámetros nuevos).

Encadena `dh.dh_transform` con `dh.DH_PARAMETERS` (los mismos de `dh.forward_kinematics`) y se queda con el
origen de cada marco. Unidades: metros, marco de la base (z arriba). La punta de la pinza está a 168 mm de la brida.
"""
PUNTA_PINZA_M = 0.168
CUERPO_PINZA_M = 0.060      # el cuerpo de la pinza SMC MHZ2-20S ocupa de la brida a ~60 mm; de ahí salen los dedos
NOMBRES = ('base', 'hombro', 'codo', 'codo_b', 'muneca', 'brida', 'punta')


def _dh():
    from irb120_control.panel.cinematica import kinematics
    np, dh, _, _ = kinematics()
    return np, dh


def limites_deg():
    """[[min, max] × 6] de los ejes (datos del fabricante, los del Hito 2)."""
    _, dh = _dh()
    return [[float(a), float(b)] for a, b in dh.JOINT_LIMITS_DEG]


def dh_parametros():
    """[[d, a, alpha, offset_theta] × 6] (m, rad) del Hito 2; el gemelo los usa para encadenar los eslabones en el navegador."""
    _, dh = _dh()
    return [[float(p.d_m), float(p.a_m), float(p.alpha_rad), float(p.theta_offset_rad)] for p in dh.DH_PARAMETERS]


def marcos(q_rad):
    """Las 6 transformadas homogéneas base→eje i (i = 1..6), numpy 4×4; la última es la brida."""
    np, dh = _dh()
    T = np.eye(4)
    salida = []
    for angulo, parametro in zip((float(v) for v in q_rad), dh.DH_PARAMETERS, strict=True):
        T = T @ dh.dh_transform(angulo, parametro)
        salida.append(T.copy())
    return salida


def puntos_pinza(q_rad, abre_m=0.0):
    """Origen del cuerpo de la pinza, de la punta y de cada dedo (m, base_link); `abre_m` = desplazamiento lateral de
    cada dedo respecto del eje (en el eje x de la herramienta). Mismo modelo que dibuja el gemelo (web/robot3d.js)."""
    np, _ = _dh()
    T = marcos(q_rad)[5]
    ex, ez, o = T[:3, 0], T[:3, 2], T[:3, 3]
    punta = o + ez * PUNTA_PINZA_M
    return {'cuerpo': o + ez * CUERPO_PINZA_M, 'punta': punta,
            'dedo_a': punta + ex * abre_m, 'dedo_b': punta - ex * abre_m}


def puntos(q_rad):
    """Devuelve {'puntos': [[x, y, z] × 7 en NOMBRES], 'eje_z', 'eje_x': ejes de la herramienta}."""
    np, dh = _dh()
    q = [float(v) for v in q_rad]
    T = np.eye(4)
    marcos = []
    for angulo, parametro in zip(q, dh.DH_PARAMETERS, strict=True):
        T = T @ dh.dh_transform(angulo, parametro)
        marcos.append(T)
    punta = marcos[5] @ np.array([0., 0., PUNTA_PINZA_M, 1.])
    pts = [np.zeros(3), marcos[0][:3, 3], marcos[1][:3, 3], marcos[2][:3, 3], marcos[3][:3, 3], marcos[5][:3, 3], punta[:3]]
    return {'puntos': [[round(float(v), 5) for v in p] for p in pts],
            'eje_z': [round(float(v), 5) for v in marcos[5][:3, 2]],
            'eje_x': [round(float(v), 5) for v in marcos[5][:3, 0]]}
