"""Ajuste conjunto de la lente y de los ArUco con MUCHAS vistas (17/12, tras la presentación del 16/12).

Por qué: los marcadores se registraban desde UNA sola posición de la cámara. Su inclinación y su altura salían del tamaño aparente (±5–10 mm) y la
focal, de las puntas de la pinza. Desde esa vista todo cuadra (0,1 px), pero al mover la cámara el error pasaba a 0,6–1,1 px y 2–4 mm.
Además el papel del marcador 3 está doblado: sus esquinas caían hasta 1 px corridas, siempre igual, y torcían la pose de la cámara.
Aquí se buscan a la vez: focal y distorsión radial (una lente para todas), la pose de cada marcador, cuánto se aparta cada esquina del cuadrado
perfecto (papel doblado) y la pose de la cámara en cada foto. Las puntas de la pinza (toques del robot) atan el conjunto a base_link. Solo cálculo: no abre la cámara ni mueve nada."""
import math

import cv2
import numpy as np

SIGMA_ARUCO_PX = .25        # ruido de una esquina de ArUco
SIGMA_PUNTA_PX = 1.6        # ruido de una punta de la pinza (medido el 16/12)
SIGMA_PAPEL_MM = 1.         # cuánto puede apartarse una esquina del cuadrado plano
ROBUSTO = 2.                # a partir de cuántas sigmas un residuo pesa menos (Huber)
VUELTAS = 60


def cuadrado(lado):
    """Esquinas del marcador en su propio plano, en el orden de ArUco."""
    h = lado / 2.
    return np.array([[-h, h, 0.], [h, h, 0.], [h, -h, 0.], [-h, -h, 0.]])


def pose_cuadrado(E, lado):
    """(rvec, t) del cuadrado rígido que mejor cae sobre las esquinas E (4, 3) (Kabsch)."""
    A, c = cuadrado(lado), E.mean(0)
    U, _, Vt = np.linalg.svd(A.T @ (E - c))
    D = np.diag([1., 1., np.sign(np.linalg.det(Vt.T @ U.T))])
    return cv2.Rodrigues(Vt.T @ D @ U.T)[0].ravel(), c


def esquinas(p, lado):
    """p = rvec (3), t (3), deformación de cada esquina (12, mm, en el plano del marcador)."""
    return (cuadrado(lado) + np.reshape(p[6:18], (4, 3))) @ cv2.Rodrigues(np.asarray(p[:3], float))[0].T + p[3:6]


def matriz(lente, centro):
    return np.array([[lente[0], 0., centro[0]], [0., lente[0], centro[1]], [0., 0., 1.]])


def _proyectar(X, cam, lente, centro):
    return cv2.projectPoints(X.reshape(-1, 1, 3), cam[:3], cam[3:6], matriz(lente, centro), np.array([lente[1], 0., 0., 0., 0.]))[0].reshape(-1, 2)


def ajustar(vistas, marcadores, K, lado=50., puntas=None, k1_libre=True):
    """`vistas`: [{id: esquinas (4, 2) px}], cada una con >= 3 marcadores conocidos. `marcadores`: {id: (4, 3) mm} de partida.
    `puntas`: (índice de la vista, X (n, 3) mm, uv (n, 2) px) de la calibración con el robot: fijan el conjunto a base_link.
    → dict(marcadores, K, dist, camaras [(rvec, tvec)], rms_px, rms_vistas, rms_puntas_px)."""
    if len(vistas) < 2:
        raise ValueError('hacen falta al menos 2 vistas con la cámara en sitios distintos')
    K = np.asarray(K, float)
    centro, ids = (K[0, 2], K[1, 2]), sorted({i for v in vistas for i in v if i in marcadores})
    n_l, n_m, n_v = 2, len(ids), len(vistas)
    p = [K[0, 0], 0.]
    for i in ids:
        p += [*np.concatenate(pose_cuadrado(np.asarray(marcadores[i], float), lado)), *[0.] * 12]
    for v in vistas:
        com = [i for i in ids if i in v]
        if len(com) < 3:
            raise ValueError(f'una vista solo tiene los marcadores {com}: hacen falta 3')
        ok, rv, tv = cv2.solvePnP(np.vstack([marcadores[i] for i in com]).astype(float), np.vstack([v[i] for i in com]).astype(float), K, None,
                                  flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            raise ValueError('una vista no tiene solución')
        p += [*np.ravel(rv), *np.ravel(tv)]
    p = np.array(p, float)
    sm, sv = (lambda k: n_l + 18 * k), (lambda k: n_l + 18 * n_m + 6 * k)
    esc = np.r_[[10., .02], np.tile([.01] * 3 + [1.] * 15, n_m), np.tile([.01] * 3 + [1.] * 3, n_v)]
    bloques = [(j, ids.index(i), v[i]) for j, v in enumerate(vistas) for i in sorted(v) if i in ids]

    def res_bloque(q, b):
        j, m, uv = b
        return ((_proyectar(esquinas(q[sm(m):sm(m) + 18], lado), q[sv(j):sv(j) + 6], q[:2], centro) - uv) / SIGMA_ARUCO_PX).ravel()

    def res_puntas(q):
        j, X, uv = puntas
        return ((_proyectar(np.asarray(X, float), q[sv(j):sv(j) + 6], q[:2], centro) - uv) / SIGMA_PUNTA_PX).ravel()

    def ancla(q):
        """Sin puntas nada ata el conjunto a base_link: se queda donde ya estaba (los marcadores de partida pesan apenas)."""
        return np.concatenate([(esquinas(q[sm(m):sm(m) + 18], lado) - marcadores[i]).ravel() / 20. for m, i in enumerate(ids)])

    partes = [(lambda q, b=b: res_bloque(q, b), [0, 1, *range(sm(b[1]), sm(b[1]) + 18), *range(sv(b[0]), sv(b[0]) + 6)]) for b in bloques]
    partes += [(lambda q, m=m: q[sm(m) + 6:sm(m) + 18] / SIGMA_PAPEL_MM, list(range(sm(m) + 6, sm(m) + 18))) for m in range(n_m)]
    if puntas is not None:
        partes.append((res_puntas, [0, 1, *range(sv(puntas[0]), sv(puntas[0]) + 6)]))
    else:
        partes.append((ancla, list(range(sm(0), sm(n_m)))))
    if not k1_libre:
        partes = [(f, [c for c in cs if c != 1]) for f, cs in partes]

    def coste(rs):
        a = np.abs(np.concatenate(rs))
        return float(np.where(a <= ROBUSTO, .5 * a * a, ROBUSTO * (a - .5 * ROBUSTO)).sum())
    rs, lam = [f(p) for f, _ in partes], 1e-3
    for _ in range(VUELTAS):
        A, g = np.zeros((len(p), len(p))), np.zeros(len(p))
        for (f, cs), r in zip(partes, rs):
            J = np.empty((len(r), len(cs)))
            for c, k in enumerate(cs):
                q = p.copy()
                q[k] += esc[k] * 1e-3
                J[:, c] = (f(q) - r) / 1e-3
            w = np.minimum(1., ROBUSTO / np.maximum(np.abs(r), 1e-9))
            ix = np.ix_(cs, cs)
            A[ix] += J.T @ (J * w[:, None])
            g[cs] += J.T @ (r * w)
        antes, mejora = coste(rs), 0.
        for _ in range(10):
            q = p - esc * np.linalg.solve(A + np.diag(lam * np.diag(A) + 1e-9), g)
            rq = [f(q) for f, _ in partes]
            mejora = antes - coste(rq)
            if mejora > 0:
                p, rs, lam = q, rq, max(lam / 5, 1e-9)
                break
            lam *= 5
        if mejora <= 1e-7 * antes:
            break
    porvista = [[] for _ in vistas]
    for b in bloques:
        porvista[b[0]].append(res_bloque(p, b) * SIGMA_ARUCO_PX)
    rms = lambda r: float(np.sqrt(2. * np.mean(np.square(r))))          # por punto (u y v juntas), como el resto del paquete
    out = {'marcadores': {i: esquinas(p[sm(m):sm(m) + 18], lado) for m, i in enumerate(ids)}, 'K': matriz(p[:2], centro),
           'dist': np.array([p[1], 0., 0., 0., 0.]), 'camaras': [(p[sv(j):sv(j) + 3].copy(), p[sv(j) + 3:sv(j) + 6].copy()) for j in range(n_v)],
           'rms_vistas': [rms(np.concatenate(v)) for v in porvista], 'rms_px': rms(np.concatenate([x for v in porvista for x in v]))}
    if puntas is not None:
        r = np.linalg.norm(res_puntas(p).reshape(-1, 2), axis=1) * SIGMA_PUNTA_PX
        out['puntas_px'], out['rms_puntas_px'] = r, float(np.sqrt(np.mean(np.minimum(r, 4.) ** 2)))
    return out


def inclinacion(E):
    n = np.cross(E[1] - E[0], E[3] - E[0])
    return math.degrees(math.acos(min(1., abs(float(n[2])) / float(np.linalg.norm(n)))))


def distintas(vistas, separacion_px=6., maximo=24):
    """Índices de las vistas que aportan: descarta las que repiten otra ya elegida (marcadores a menos de `separacion_px`)."""
    elegidas = []
    for j, v in enumerate(vistas):
        def igual(o):
            com = [i for i in v if i in vistas[o]]
            return len(com) >= 3 and set(v) <= set(vistas[o]) and max(np.linalg.norm(v[i] - vistas[o][i], axis=1).mean() for i in com) < separacion_px
        if not any(igual(o) for o in elegidas):
            elegidas.append(j)
    return elegidas[:maximo]
