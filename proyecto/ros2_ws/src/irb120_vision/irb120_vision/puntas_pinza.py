"""Puntas de los dos dedos de la pinza en la imagen y cámara ajustada con ellas (16/12 02:00).

Reemplaza al criterio «píxel más a la izquierda de cada dedo» de `calib_robot.detectar_puntas_pinza`, que solo valía con la cámara de antes:
con la cámara movida los dedos se ven en diagonal y el punto quedaba ~28 px (3–5 cm) corrido. Aquí cada punta es el EXTREMO a lo largo del
eje de su dedo, mirando desde la pinza hacia afuera, sea cual sea el giro de la imagen.

El punto de la imagen es el centro del canto superior de la punta (la tira negra), así que el punto 3D es ese y no el eje del dedo:
herramienta (±GROSOR, ±ABERTURA, 168) con el signo que mira hacia arriba. Las dos puntas se usan por separado (dan la escala).
Validado con las 27 fotos del 16/12 00:34: 44 de 50 puntas a ~1,6 px; los ArUco pegados a la mesa salen planos (1–2°) y la caja de 50 mide 48–50."""
import math

import cv2
import numpy as np

ABERTURA_MM = 31.3       # del medio de la pinza al medio de cada dedo ABIERTO (26 a 37 medido el 15/12; 31 ± 1 sale del ajuste)
GROSOR_MM = 10.          # del eje del dedo a su canto superior
LARGO_MM = 168.
HSV_AZUL = ((88, 110, 50), (112, 255, 255))
RANSAC_PX = 4.
FOCALES = (300, 1000, 10)


def _lab(img):
    return cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.float32)


def _mascaras(bgr, fondo, dE):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    dif = np.linalg.norm(_lab(bgr) - _lab(fondo), axis=2) > dE
    azul = cv2.inRange(hsv, *HSV_AZUL).astype(bool) & dif
    blanco = ((hsv[..., 2] > 150) & (hsv[..., 1] < 70) & dif).astype(np.uint8)
    dedo = (azul | ((hsv[..., 2] < 75) & dif)).astype(np.uint8)
    return azul, cv2.morphologyEx(blanco, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8)), \
        cv2.morphologyEx(dedo, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)).astype(bool)


def _eje(m, xs, ys, th0):
    """(ángulo, desplazamiento lateral, fin) de la recta que sale del bloque del dedo y recorre más dedo sin cortarse."""
    H, W = m.shape
    mejor = None
    for th in th0 + np.radians(np.arange(-40, 41, 2)):
        d = np.array([math.cos(th), math.sin(th)])
        n = np.array([-d[1], d[0]])
        s0, t0 = xs * n[0] + ys * n[1], xs * d[0] + ys * d[1]
        t = np.arange(np.percentile(t0, 60), t0.max() + 170)
        for s in np.linspace(s0.min() + 3, s0.max() - 3, 7):
            toca = np.zeros(len(t))
            for o in (-2, 0, 2):
                q = (d[None] * t[:, None] + n[None] * (s + o)).round().astype(int)
                ok = (q[:, 0] >= 0) & (q[:, 0] < W) & (q[:, 1] >= 0) & (q[:, 1] < H)
                toca[ok] += m[q[ok, 1], q[ok, 0]]
            fin = hueco = 0
            for j, b in enumerate(toca >= 2):
                if b:
                    fin, hueco = j, 0
                else:
                    hueco += 1
                    if hueco > 6:
                        break
            largo = t[fin] - np.median(t0)
            if mejor is None or largo > mejor[0]:
                mejor = (largo, th, s, t[fin])
    return mejor[1:]


def detectar(bgr, fondo, dE=22., ancho=13., borde=3.):
    """((2, 2) px: punta del dedo de arriba y del de abajo en la imagen, '') o (None, motivo). `fondo`: la misma vista sin el brazo."""
    if fondo is None or fondo.shape != bgr.shape:
        return None, 'falta la foto del fondo (CW vacía, sin el brazo) con esta misma cámara'
    azul, blanco, m = _mascaras(bgr, fondo, dE)
    bloques = cv2.morphologyEx(azul.astype(np.uint8), cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))    # la manguera es fina y desaparece
    n, et, st, ce = cv2.connectedComponentsWithStats(bloques)
    ks = sorted((k for k in range(1, n) if st[k, 4] >= 150), key=lambda k: -st[k, 4])[:2]
    if len(ks) < 2:
        return None, f'se ven {len(ks)} dedos azules (se necesitan 2)'
    medio = (ce[ks[0]] + ce[ks[1]]) / 2.
    ys, xs = np.where(blanco > 0)
    cuerpo = np.array([xs, ys], float).T
    cuerpo = cuerpo[np.linalg.norm(cuerpo - medio, axis=1) < 140.] if len(cuerpo) else cuerpo
    if len(cuerpo) < 200:
        return None, 'no se ve el cuerpo de la pinza'
    u = medio - cuerpo.mean(0)
    th0 = math.atan2(u[1], u[0])
    H, W = m.shape
    Y, X = np.mgrid[0:H, 0:W]
    puntas = []
    for k in ks:
        yk, xk = np.where(et == k)
        th, s, fin = _eje(m, xk, yk, th0)
        d = np.array([math.cos(th), math.sin(th)])
        T, R = X * d[0] + Y * d[1], -X * d[1] + Y * d[0]
        reg = m & (np.abs(R - s) < ancho) & (T > fin - 25) & (T < fin + 6)
        nr, er, sr, _ = cv2.connectedComponentsWithStats(reg.astype(np.uint8))
        if nr < 2:
            return None, 'no se ve la punta de un dedo'
        reg = er == 1 + int(np.argmax(sr[1:, 4]))
        sel = reg & (T > T[reg].max() - 2.5)
        p = np.array([X[sel].mean(), Y[sel].mean()])
        if min(p[0], p[1], W - 1 - p[0], H - 1 - p[1]) < borde:
            return None, 'una punta está en el borde de la imagen (el dedo sale del cuadro)'
        puntas.append(p)
    return np.array(sorted(puntas, key=lambda p: p[1])), ''


def puntas_3d(origen_mm, R, abertura=ABERTURA_MM, desfase_y=0., largo=LARGO_MM):
    """(2, 3) mm en base: el centro del canto superior de cada punta, ordenadas por Y (la imagen baja con +Y, igual que `detectar`)."""
    x = -GROSOR_MM if R[2, 0] < 0 else GROSOR_MM
    P = [np.asarray(origen_mm, float) + R @ np.array([x, desfase_y + s * abertura, largo]) for s in (-1, 1)]
    return np.array(sorted(P, key=lambda p: p[1]))


def matriz_q(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def puntas_de_toque(fila):
    """Puntas 3D de una fila de toques_robot.csv."""
    return puntas_3d([float(fila[k]) for k in ('brida_x', 'brida_y', 'brida_z')], matriz_q([float(fila[k]) for k in ('qw', 'qx', 'qy', 'qz')]))


def _refinar(X, U, f, rv, tv, centro, vueltas=40):
    """Levenberg–Marquardt robusto sobre (rvec, tvec, focal), sin distorsión (con estos puntos k1 no se distingue de 0)."""
    esc = np.array([.01] * 3 + [10.] * 3 + [10.])
    p = np.r_[np.ravel(rv), np.ravel(tv), f].astype(float)

    def res(v):
        K = np.array([[v[6], 0, centro[0]], [0, v[6], centro[1]], [0, 0, 1.]])
        return (cv2.projectPoints(X, v[:3], v[3:6], K, None)[0].reshape(-1, 2) - U).ravel()
    coste = lambda r: float((np.sqrt(1 + r ** 2) - 1).sum())
    r, lam = res(p), 1e-3
    for _ in range(vueltas):
        w = (1 + r ** 2) ** -.25
        J = np.array([(res(p + esc * 1e-4 * np.eye(7)[i]) - r) / 1e-4 for i in range(7)]).T * w[:, None]
        A, g, mejora = J.T @ J, J.T @ (r * w), 0.
        for _ in range(12):
            q = p - esc * np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), g)
            rq = res(q)
            mejora = coste(r) - coste(rq)
            if mejora > 0:
                p, r, lam = q, rq, lam / 5
                break
            lam *= 5
        if mejora <= 1e-9 * coste(r):
            break
    return p[6], p[:3].reshape(3, 1), p[3:6].reshape(3, 1)


def ajustar(X, U, resolucion=(640, 480)):
    """→ (CamaraRobot, máscara de puntos usados). Focal buscada + solvePnP RANSAC + refinado con la focal libre."""
    from .calib_robot import CamaraRobot
    X, U = np.asarray(X, float).reshape(-1, 3), np.asarray(U, float).reshape(-1, 2)
    if len(X) < 12:
        raise ValueError(f'se necesitan al menos 12 puntas bien vistas y hay {len(X)}')
    c, mejor = (resolucion[0] / 2., resolucion[1] / 2.), None
    matriz = lambda f: np.array([[f, 0, c[0]], [0, f, c[1]], [0, 0, 1.]])
    error = lambda f, rv, tv: np.linalg.norm(cv2.projectPoints(X, rv, tv, matriz(f), None)[0].reshape(-1, 2) - U, axis=1)
    for f in np.arange(*FOCALES, dtype=float):
        ok, rv, tv, d = cv2.solvePnPRansac(X, U, matriz(f), None, reprojectionError=RANSAC_PX, iterationsCount=300, flags=cv2.SOLVEPNP_SQPNP)
        if not ok or d is None or len(d) < 10:
            continue
        rv, tv = cv2.solvePnPRefineLM(X[d.ravel()], U[d.ravel()], matriz(f), None, rv, tv)
        e = error(f, rv, tv)
        dentro = e < RANSAC_PX
        if dentro.sum() >= 10:
            clave = (-int(dentro.sum()), float(np.sqrt((e[dentro] ** 2).mean())))
            if mejor is None or clave < mejor[0]:
                mejor = (clave, f, rv, tv, dentro)
    if mejor is None:
        raise ValueError('ninguna cámara explica las puntas detectadas')
    _, f, rv, tv, dentro = mejor
    for _ in range(3):
        f, rv, tv = _refinar(X[dentro], U[dentro], f, rv, tv, c)
        dentro = error(f, rv, tv) < RANSAC_PX
    e = error(f, rv, tv)
    return CamaraRobot(matriz(f), np.zeros(5), rv, tv, tuple(resolucion), float(np.sqrt((e[dentro] ** 2).mean())), int(dentro.sum())), dentro
