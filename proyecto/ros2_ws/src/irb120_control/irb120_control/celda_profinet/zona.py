"""Zona prohibida del brazo: puntos de la cinemática directa fuera de cajas alineadas con los ejes. Sin ROS.

Las cajas están en base_link, en metros: {'nombre', 'min': [x, y, z], 'max': [x, y, z]}."""
import math


def puntos_fk(q_deg):
    """Codo, centro de muñeca, brida y TCP (0,15 m) en base_link [m], con el modelo DH del Hito 2."""
    from irb120_control.panel.cinematica import kinematics
    np, dh, _, _ = kinematics()
    q = np.deg2rad([float(v) for v in q_deg])
    T, marcos = np.eye(4), []
    for angulo, parametro in zip(q, dh.DH_PARAMETERS):
        T = T @ dh.dh_transform(float(angulo), parametro)
        marcos.append(T)
    tcp = marcos[5] @ dh.tcp_transform()
    # En el DH clásico del IRB 120 el origen del marco 2 es el codo y el del marco 4 el centro de la muñeca.
    return {'codo': [float(v) for v in marcos[1][:3, 3]], 'muneca': [float(v) for v in marcos[3][:3, 3]],
            'brida': [float(v) for v in marcos[5][:3, 3]], 'tcp': [float(v) for v in tcp[:3, 3]]}


def dentro(punto, caja, margen=0.):
    return all(caja['min'][i] - margen <= punto[i] <= caja['max'][i] + margen for i in range(3))


def cajas_validas(cajas):
    """Lista normalizada de cajas; ValueError si alguna es ilegible."""
    salida = []
    for i, c in enumerate(cajas or []):
        try:
            lo, hi = [[float(v) for v in c[k]] for k in ('min', 'max')]
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f'caja prohibida {i + 1} mal definida (se espera min y max con 3 números)') from exc
        if len(lo) != 3 or len(hi) != 3 or any(not math.isfinite(v) for v in lo + hi) or any(a > b for a, b in zip(lo, hi)):
            raise ValueError(f'caja prohibida {i + 1} inválida (min ≤ max, tres números finitos)')
        salida.append({'nombre': str(c.get('nombre', f'caja{i + 1}')), 'min': lo, 'max': hi})
    return salida


def fuera_de_zona(q_deg, cajas, margen=0., fk=puntos_fk):
    """(fuera, choques): fuera = ningún punto del brazo dentro de ninguna caja ensanchada por `margen` [m].
    `choques` lista «punto en caja» para el diagnóstico. Si no hay cajas, siempre fuera."""
    puntos, choques = fk(q_deg), []
    for caja in cajas:
        for nombre, p in puntos.items():
            if dentro(p, caja, margen):
                choques.append(f'{nombre} en {caja["nombre"]}')
    return not choques, choques
