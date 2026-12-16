"""Frenos antes de bajar a la caja (15/12, tras el choque de las 20:52 que rompió la herramienta). Solo cálculo e imágenes: no mueve nada.

1. ZONAS PROHIBIDAS (`revisar_zonas`): los dedos abiertos, en todo el recorrido, contra las cajas de `celda_profinet.yaml → retiro_negro
   … obstaculos` (pistón verde, varilla). Si un dedo entra en una zona (con su margen) NO se mueve. Solo modela los DEDOS: el cuerpo de la
   pinza, la muñeca y la caja agarrada no se comprueban aquí.
2. APERTURA REAL (`comparar_apertura`): DO7 = 0 solo confirma la señal, no que los dedos abran (falta de aire, dedo flojo). En alto, sobre la
   caja: cerrar → foto → abrir → foto; los dos dedos tienen que separarse. Si no, no se baja.
"""
import numpy as np

DEDO_Y_MM = (26., 37.)        # cara interior y exterior de cada dedo ABIERTO desde el medio (medido en fotos el 15/12)
DEDO_X_MM = 10.               # medio grosor
DEDO_L_MM = (100., 173.)      # a lo largo, desde la brida (173: el dedo de abajo sobresalía 5 mm)
PISTON_VERDE_A = 35.          # -a* (Lab, imagen cruda) de la cabeza verde del pistón
PISTON_MIN = 0.6              # fracción de la cabeza verde del fondo que tiene que seguir en su sitio
APERTURA_MIN_MM = 3.          # separación total mínima entre la foto cerrada y la abierta (teórico: 60 - 49 = 11)


def _marco(q):
    from irb120_control.panel.verificacion import fk_matriz
    T = fk_matriz(list(q), 'brida')
    return T[:3, 3] * 1000., T[:3, :3]


def puntos_dedos(q, desfase_mm):
    """Puntos (n, 3) en base_link que cubren los dos dedos abiertos. `desfase_mm`: medio de los dedos en (x, y) de la herramienta."""
    o, R = _marco(q)
    dx, dy = desfase_mm
    P = [[dx + x, dy + s * y, l] for s in (-1, 1) for y in np.linspace(*DEDO_Y_MM, 4) for x in np.linspace(-DEDO_X_MM, DEDO_X_MM, 5)
         for l in np.linspace(*DEDO_L_MM, 25)]
    return o + np.array(P) @ R.T


def revisar_zonas(q0, posturas, obstaculos, desfase_mm, pasos=10):
    """'' si los dedos no entran en ninguna zona al ir de q0 por `posturas`, o el motivo del primer choque."""
    a = list(q0)
    for b in posturas:
        for k in range(1, pasos + 1):
            P = puntos_dedos([x + (y - x) * k / pasos for x, y in zip(a, b)], desfase_mm)
            for o in obstaculos or []:
                m = float(o.get('margen_mm', 5.))
                arriba = float(o.get('margen_arriba_mm', m))     # 16/12: por encima la altura es más segura que el costado
                dentro = np.ones(len(P), bool)
                for i, eje in enumerate('xyz'):
                    lo, hi = o[eje]
                    dentro &= (P[:, i] > lo - m) & (P[:, i] < hi + (arriba if eje == 'z' else m))
                if dentro.any():
                    p = P[dentro][0]
                    return (f'un dedo pasaría a menos de {m:g} mm de «{o["nombre"]}» (X {p[0]:.0f} Y {p[1]:.0f} Z {p[2]:.0f}): no se mueve. '
                            'La caja tiene que quedar más lejos de ahí')
        a = list(b)
    return ''


def piston_recogido(img, fondo, minimo=PISTON_MIN):
    """(ok, texto): la cabeza verde del pistón está donde estaba en la foto de la CW vacía. 15/12 21:10: se lo vio EXTENDIDO sobre la cinta."""
    import cv2

    def verde(i, a=PISTON_VERDE_A):                        # imagen cruda: con a* < -35 queda UNA sola mancha, el pistón (mide -48..-51)
        return cv2.cvtColor(cv2.GaussianBlur(i, (5, 5), 0), cv2.COLOR_BGR2LAB)[..., 1].astype(float) - 128 < -a
    k, et, st, _ = cv2.connectedComponentsWithStats(verde(fondo).astype(np.uint8))
    j = 1 + int(np.argmax(st[1:, 4])) if k > 1 else 0
    n = int(st[j, 4]) if j else 0
    if n < 300:
        return False, 'en la foto del fondo no se ve el pistón recogido: tomar «Fondo: CW vacía» con el pistón atrás'
    casa = et == j
    f = int((verde(img, PISTON_VERDE_A - 10.) & casa).sum()) / n      # ahora, más tolerante: la luz parpadea (a* -45 a -35)
    return f >= minimo, (f'pistón recogido ({100 * f:.0f} %)' if f >= minimo else
                             f'el pistón NO está recogido (se ve el {100 * f:.0f} % de su cabeza en su sitio): está sobre la cinta')


PISTON_ZONA_X, PISTON_ZONA_Y = (470., 620.), (130., 250.)      # dónde puede estar el centro de la cabeza (mm, base_link)
PISTON_ARRIBA_MM = 1.5         # 16/12 (usuario, mesa: «la primera bajada, medio centímetro más»): a 37 mm bajo la tapa el dedo pasa 2 mm por encima
PISTON_Z_MM = (300., 345.)     # la cabeza va de 1 a 5 cm sobre la cinta (regla, 15/12)


def piston_visto(fondo, cam, margen_mm=5.):
    """16/12 03:15: zona prohibida del pistón tal como está HOY, medida en la foto de la CW vacía (lo encontraron girado y 10 mm más metido en la
    cinta que una hora antes). Toda la cabeza se lleva a las dos alturas (arriba y abajo) y se toma la caja que las contiene. → dict como los
    de `obstaculos`, o None si no se ve."""
    import cv2
    from irb120_vision.calib_robot import pixel_a_plano
    lab = cv2.cvtColor(cv2.GaussianBlur(fondo, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(float) - 128
    n, et, st, ce = cv2.connectedComponentsWithStats((lab[..., 1] < -25.).astype(np.uint8))
    # solo lo verde que está en el borde de la cinta donde trabaja el pistón: el marco azul del robot también da verde
    cen = pixel_a_plano(cam, ce, PISTON_Z_MM[1])
    ks = [k for k in range(1, n) if 300 <= st[k, 4] <= 4000 and PISTON_ZONA_X[0] < cen[k][0] < PISTON_ZONA_X[1]
          and PISTON_ZONA_Y[0] < cen[k][1] < PISTON_ZONA_Y[1]]
    if not ks:
        return None
    c = max(cv2.findContours((et == max(ks, key=lambda k: st[k, 4])).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
    P = pixel_a_plano(cam, c.reshape(-1, 2).astype(float), PISTON_Z_MM[1])
    (x0, y0), (x1, _) = P.min(0), P.max(0)
    return {'nombre': 'pistón verde', 'x': [float(x0), float(x1)], 'y': [float(y0), float(y0) + 115.], 'z': list(PISTON_Z_MM), 'margen_mm': margen_mm,
            'margen_arriba_mm': PISTON_ARRIBA_MM}


def obstaculos_hoy(carpeta, obstaculos):
    """Los de celda_profinet.yaml, con el pistón donde lo ve la cámara (fondo_cw.png). Si no se ve, vale el del YAML."""
    import cv2
    from pathlib import Path
    from irb120_vision.calib_robot import cargar_camara
    fondo, cam = cv2.imread(str(Path(carpeta) / 'fondo_cw.png')), Path(carpeta) / 'camara_robot.yaml'
    visto = piston_visto(fondo, cargar_camara(cam)) if fondo is not None and cam.is_file() else None
    if visto is None:
        return obstaculos
    return [visto] + [o for o in obstaculos or [] if 'pistón' not in o['nombre']]


def _rectificar(img, cam, q, l0=112., l1=158., esc=5.):
    """Vista de los dedos en el plano (y, largo) de la herramienta, a la altura de su arista superior; `esc` px/mm."""
    import cv2
    o, R = _marco(q)
    x = -DEDO_X_MM if R[2, 0] < 0 else DEDO_X_MM
    S = [(-60., l0), (60., l0), (60., l1), (-60., l1)]
    px = cv2.projectPoints(np.array([o + R @ np.array([x, y, l]) for y, l in S]), cam.rvec, cam.tvec, cam.K, cam.dist)[0]
    D = np.float32([((y + 60.) * esc, (l - l0) * esc) for y, l in S])
    return cv2.warpPerspective(img, cv2.getPerspectiveTransform(px.reshape(-1, 2).astype(np.float32), D), (int(120 * esc), int((l1 - l0) * esc)))


def _bordes_dedos(img, cam, q, esc=5.):
    """(y del dedo de -y, y del de +y): centro de la parte azul de cada dedo, en mm de la herramienta. None si no se ven los dos."""
    import cv2
    hsv = cv2.cvtColor(_rectificar(img, cam, q, esc=esc), cv2.COLOR_BGR2HSV)
    azul = ((hsv[..., 0] > 90) & (hsv[..., 0] < 125) & (hsv[..., 1] > 110)).mean(0)
    n = len(azul)
    y = np.arange(n) / esc - 60.
    salida = []
    for lado in (y < 0, y >= 0):
        m = (azul > 0.5) & lado & (np.abs(y) > 12)
        if m.sum() < 1.5 * esc:
            return None
        salida.append(float(np.average(y[m], weights=azul[m])))
    return tuple(salida)


def comparar_apertura(cerrada, abierta, cam, q):
    """(ok, texto) con las dos fotos (BGR) en la misma postura."""
    from irb120_vision import dedos_imagen as D          # 16/12 03:30: en la mesa el método anterior no veía los dedos a 75°
    c, o = D.medir(cerrada, cam, q)[0], D.medir(abierta, cam, q)[0]
    if c is not None and o is not None:
        abre = o['abre'] - c['abre']
        return abre >= APERTURA_MIN_MM, f'los dedos se separan {abre:.1f} mm al abrir' + ('' if abre >= APERTURA_MIN_MM else
                                                                                          f' (mínimo {APERTURA_MIN_MM:g}): la pinza NO abre (¿aire, dedo trabado?)')
    a, b = _bordes_dedos(cerrada, cam, q), _bordes_dedos(abierta, cam, q)
    if a is None or b is None:
        return False, 'la cámara no ve los dos dedos: no se puede confirmar que la pinza abre'
    abre = (b[1] - b[0]) - (a[1] - a[0])
    texto = f'los dedos se separan {abre:.1f} mm al abrir'
    return abre >= APERTURA_MIN_MM, texto + ('' if abre >= APERTURA_MIN_MM else f' (mínimo {APERTURA_MIN_MM:g}): la pinza NO abre (¿aire, dedo trabado?)')
