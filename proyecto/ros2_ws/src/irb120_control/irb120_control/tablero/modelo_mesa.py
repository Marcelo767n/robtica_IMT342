"""Modelo 3D de la parte de la mesa que ve la cámara, MEDIDO sobre la foto de la CW vacía (`fondo_cw.png`), en base_link (mm).

Método: cada elemento visible se ancla a píxeles de la foto (640×480) anotados en `PUNTOS` con su significado y la altura Z
asumida; `CalibracionCinta.pixel_a_base(uv, z)` (calibración del robot, cinta a Z = 295 mm, rms 0,86 px) los lleva a base_link.
Fuentes de la altura:
  * «medido»   : 295 mm de la cinta (calibración con el robot) y las esquinas 3D de los ArUco 1, 3 y 5 (`marcadores_aruco.yaml`).
  * «estimado» : lo demás (guías, rodillos, perfiles, sensor, cilindro, mesa, pedestal azul, suelo) según lo que se ve en la foto
                 o en las fotos del equipo; siempre con `estimado: True` en el sólido. Nada de esto se ha medido con cinta métrica.
La salida (`construir`) es JSON puro: sólidos `caja`, `prisma`, `cilindro`, `tubo`, placas ArUco con su patrón real
DICT_4X4_50, la tabla de puntos y la foto (JPEG base64) para texturizar las bandas. No toca el robot ni la cámara.
"""
import base64
import math
import pathlib

import numpy as np

Z_CINTA = 295.0
Z_ALTURA_SUELO_MESA = 750.0     # estimado: altura típica de una mesa de laboratorio desde el suelo hasta la cubierta
ESPESOR_BANDA = 12.0            # estimado: espesor de la banda (la foto solo muestra su cara superior y el borde)
CHASIS_H = 40.0                 # estimado: la banda va sobre un chasis; su cara superior queda 12 mm bajo la banda

# id: ((u, v), Z_mm, fuente, significado). La Z es la del plano en el que se asume que está ese punto de la foto.
PUNTOS = {
    # --- banda de la CW (cinta inferior de la foto): borde de la banda sobre la cinta, Z = 295 (medido)
    'c1_a': ((0, 230), 295, 'medido', 'CW: borde lejano de la banda, extremo izquierdo de la foto'),
    'c1_b': ((567, 272), 295, 'medido', 'CW: borde lejano, donde la banda se enrolla en el tambor derecho'),
    'c1_c': ((562, 385), 295, 'medido', 'CW: borde cercano, donde la banda se enrolla en el tambor derecho'),
    'c1_d': ((0, 322), 295, 'medido', 'CW: borde cercano de la banda, extremo izquierdo de la foto'),
    # --- banda superior (cinta 2)
    'c2_a': ((0, 22), 295, 'medido', 'Cinta 2: borde lejano, extremo izquierdo'),
    'c2_b': ((568, 46), 295, 'medido', 'Cinta 2: borde lejano, tambor derecho'),
    'c2_c': ((572, 128), 295, 'medido', 'Cinta 2: borde cercano, tambor derecho'),
    'c2_d': ((0, 90), 295, 'medido', 'Cinta 2: borde cercano, extremo izquierdo'),
    # --- perfil de aluminio redondo entre las cintas
    'tubo_a': ((0, 105), 290, 'estimado', 'Tubo/perfil de aluminio junto al borde cercano de la cinta 2 (Z estimada: casi al nivel de la banda)'),
    'tubo_b': ((380, 118), 290, 'estimado', 'Mismo tubo, hasta donde lo tapa el cartón'),
    # --- guías de varilla (Z estimada: unos 20-30 mm sobre la banda, no se ven sus sombras para medirla)
    'g1_a': ((0, 76), 318, 'estimado', 'Guía U de la cinta 2: varilla superior, extremo izquierdo'),
    'g1_b': ((397, 87), 318, 'estimado', 'Guía U: esquina superior (la varilla gira hacia la CW)'),
    'g1_c': ((386, 231), 318, 'estimado', 'Guía U: esquina inferior'),
    'g1_d': ((0, 201), 318, 'estimado', 'Guía U: varilla inferior, extremo izquierdo (cruza sobre el borde de la CW)'),
    'g2_a': ((275, 3), 328, 'estimado', 'Guarda del extremo: varilla superior, borde de la foto'),
    'g2_b': ((530, 15), 328, 'estimado', 'Guarda del extremo: esquina superior derecha'),
    'g2_c': ((526, 358), 328, 'estimado', 'Guarda del extremo: esquina inferior derecha'),
    'g2_d': ((484, 365), 328, 'estimado', 'Guarda del extremo: final de la varilla junto al cilindro'),
    'g3_a': ((0, 321), 318, 'estimado', 'Guía frontal de la CW: extremo izquierdo'),
    'g3_b': ((357, 342), 318, 'estimado', 'Guía frontal de la CW: extremo libre'),
    # --- abrazaderas de las guías
    'abraz_1': ((196, 346), 305, 'estimado', 'Abrazadera negra de la guía frontal'),
    'abraz_2': ((478, 377), 305, 'estimado', 'Abrazadera negra del extremo de la guarda'),
    # --- sensor, cilindro neumático y manguera
    'bloque': ((425, 333), 307, 'estimado', 'Bloque blanco (vástago del cilindro / sensor de la CW), sobre el borde cercano'),
    'sensor_izq': ((14, 190), 300, 'estimado', 'Caja beige con dos puntos rojos, a la izquierda (parcial)'),
    'cil_fondo': ((378, 482), 300, 'estimado', 'Cilindro neumático: extremo trasero (sale de la foto)'),
    'cil_frente': ((409, 398), 300, 'estimado', 'Cilindro neumático: unión cuerpo-vástago'),
    'vastago': ((425, 349), 300, 'estimado', 'Punta del vástago cromado bajo el bloque blanco'),
    'manguera_0': ((440, 381), 300, 'estimado', 'Manguera azul: salida del racor del cilindro'),
    'manguera_1': ((480, 388), 290, 'estimado', 'Manguera azul: tramo recto'),
    'manguera_2': ((510, 414), 270, 'estimado', 'Manguera azul: curva'),
    'manguera_3': ((522, 450), 250, 'estimado', 'Manguera azul: baja hacia el suelo de la mesa'),
    'manguera_4': ((517, 482), 235, 'estimado', 'Manguera azul: sale de la foto'),
    # --- placa/tope de cartón detrás de la CW (Z medida con el ArUco 3: 260,6 mm)
    'carton_a': ((388, 112), 258, 'medido', 'Cartón: esquina superior izquierda (Z del ArUco 3 menos 2,6 mm de espesor)'),
    'carton_b': ((500, 130), 258, 'medido', 'Cartón: esquina superior derecha'),
    'carton_c': ((498, 252), 258, 'medido', 'Cartón: esquina inferior derecha (redondeada en la foto)'),
    'carton_d': ((380, 252), 258, 'medido', 'Cartón: esquina inferior izquierda'),
}

MATERIALES = {          # color base y brillo; el navegador los usa para sombrear
    'banda': {'color': '#D8C9A0', 'spec': 0.04, 'metal': 0.0},
    'caucho': {'color': '#34332F', 'spec': 0.05, 'metal': 0.0},
    'aluminio': {'color': '#C6C9CD', 'spec': 0.55, 'metal': 0.6},
    'acero': {'color': '#A3A7AC', 'spec': 0.45, 'metal': 0.7},
    'cromo': {'color': '#DDE0E4', 'spec': 0.95, 'metal': 1.0},
    'plastico_blanco': {'color': '#F0EEE8', 'spec': 0.35, 'metal': 0.0},
    'carton': {'color': '#B38A5B', 'spec': 0.02, 'metal': 0.0},
    'negro': {'color': '#1E1F22', 'spec': 0.25, 'metal': 0.1},
    'manguera': {'color': '#3E9BD6', 'spec': 0.3, 'metal': 0.0},
    'mesa': {'color': '#E9E5D9', 'spec': 0.06, 'metal': 0.0},
    'bastidor': {'color': '#555A61', 'spec': 0.2, 'metal': 0.3},
    'beige': {'color': '#D9CDB0', 'spec': 0.05, 'metal': 0.0},
    'azul': {'color': '#1F5FA8', 'spec': 0.3, 'metal': 0.15},
    'placa': {'color': '#8E9297', 'spec': 0.4, 'metal': 0.5},
    'papel': {'color': '#F4F2EA', 'spec': 0.02, 'metal': 0.0},
}


class _Modelo:
    def __init__(self, calib):
        self.c = calib
        self.sol = []
        self.puntos = {}

    # --- puntos
    def P(self, nombre):
        (u, v), z, fuente, _ = PUNTOS[nombre]
        xy = self.c.pixel_a_base(np.array([u, v], float), z)
        return np.array([xy[0], xy[1], float(z)])

    def xy(self, uv, z):
        r = self.c.pixel_a_base(np.array(uv, float), z)
        return np.array([r[0], r[1], float(z)])

    def tabla(self):
        out = []
        for k, ((u, v), z, fuente, texto) in PUNTOS.items():
            p = self.P(k)
            out.append({'id': k, 'px': [u, v], 'z_mm': z, 'xyz_mm': [round(float(a), 2) for a in p], 'fuente': fuente, 'significado': texto})
        return out

    # --- sólidos
    def _add(self, tipo, nombre, grupo, material, estimado, **kw):
        d = {'tipo': tipo, 'id': f'{nombre}', 'nombre': nombre, 'grupo': grupo, 'material': material, 'estimado': bool(estimado)}
        d.update(kw)
        self.sol.append(d)

    def caja(self, nombre, grupo, material, centro, ejes, semi, estimado=True, chaflan=0.0):
        self._add('caja', nombre, grupo, material, estimado, centro_mm=[round(float(a), 2) for a in centro],
                  ejes=[[round(float(a), 5) for a in e] for e in ejes], semi_mm=[round(float(a), 2) for a in semi], chaflan_mm=float(chaflan))

    def caja_eje(self, nombre, grupo, material, p0, p1, ancho, alto, estimado=True, chaflan=1.5):
        """Barra rectangular entre p0 y p1 (el eje largo sigue el segmento en XY; alto = tamaño vertical, centrado en la Z media)."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        d = p1 - p0
        L = math.hypot(d[0], d[1])
        u = np.array([d[0] / L, d[1] / L, 0.])
        n = np.array([-u[1], u[0], 0.])
        self.caja(nombre, grupo, material, (p0 + p1) / 2, [u, n, [0, 0, 1]], [L / 2, ancho / 2, alto / 2], estimado, chaflan)

    def prisma(self, nombre, grupo, material, poligono, z0, z1, estimado=True, top=None):
        self._add('prisma', nombre, grupo, material, estimado, poligono_mm=[[round(float(a), 2) for a in p[:2]] for p in poligono],
                  z0_mm=round(float(z0), 2), z1_mm=round(float(z1), 2), **({'top': top} if top else {}))

    def cilindro(self, nombre, grupo, material, p0, p1, r, estimado=True, tapas=True):
        self._add('cilindro', nombre, grupo, material, estimado, p0_mm=[round(float(a), 2) for a in p0],
                  p1_mm=[round(float(a), 2) for a in p1], r_mm=float(r), tapas=tapas)

    def tubo(self, nombre, grupo, material, puntos, r, estimado=True, cerrado=False):
        self._add('tubo', nombre, grupo, material, estimado, puntos_mm=[[round(float(a), 2) for a in p] for p in puntos], r_mm=float(r), cerrado=cerrado)

    def rejilla_foto(self, esquinas_px, z, cols=14, filas=4):
        """Vértices [x, y, z, u, v] de una banda cuadrilátera (píxeles a, b, c, d en orden) proyectada a la altura z."""
        a, b, c, d = (np.array(e, float) for e in esquinas_px)
        uv = []
        for j in range(filas + 1):
            t = j / filas
            for i in range(cols + 1):
                s = i / cols
                uv.append((a * (1 - s) + b * s) * (1 - t) + (d * (1 - s) + c * s) * t)
        uv = np.array(uv)
        xy = self.c.pixel_a_base(uv, z)
        return {'cols': cols, 'filas': filas, 'vertices': [[round(float(x), 2), round(float(y), 2), float(z), round(float(u), 2), round(float(v), 2)]
                                                              for (x, y), (u, v) in zip(xy, uv)]}


def _curva(pts, n=6):
    """Catmull-Rom por los puntos (para la manguera)."""
    P = [np.asarray(p, float) for p in pts]
    P = [P[0]] + P + [P[-1]]
    out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1], P[i], P[i + 1], P[i + 2]
        for k in range(n):
            t = k / n
            out.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    out.append(P[-2])
    return out


def patron_aruco(id_, dic='DICT_4X4_50'):
    """Matriz 6×6 (1 = blanco, 0 = negro) del marcador, borde negro incluido; cv2.aruco si está, si no None."""
    try:
        import cv2
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dic))
        im = cv2.aruco.generateImageMarker(d, int(id_), 6)
        return [[1 if int(v) > 127 else 0 for v in fila] for fila in im]
    except Exception:
        return None


def foto_base64(sesion):
    """fondo_cw.png de la CW vacía como JPEG base64 (para texturizar las bandas), o None."""
    try:
        import cv2
        im = cv2.imread(str(pathlib.Path(sesion) / 'fondo_cw.png'))
        if im is None:
            return None
        ok, buf = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 88])
        return 'data:image/jpeg;base64,' + base64.b64encode(buf.tobytes()).decode() if ok else None
    except Exception:
        return None


def construir(calib, aruco, camara_mm, camara_ejes=None, sesion=None):
    """Modelo completo como diccionario JSON. `aruco`: dict del YAML de marcadores (id → esquinas_mm medidas)."""
    M = _Modelo(calib)
    w, h = calib.resolucion_px
    P, xy = M.P, M.xy
    marc = {int(i): np.array(d['esquinas_mm'], float) for i, d in (aruco.get('marcadores') or {}).items()}
    # --- altura de la cubierta de la mesa: bajo el ArUco más bajo (id 5: 122-130 mm) para que ninguna placa quede enterrada
    z_aruco_min = min((float(m[:, 2].min()) for m in marc.values()), default=125.0)
    z_mesa = round(z_aruco_min - 4.0, 1) if marc else 118.0
    z_suelo = z_mesa - Z_ALTURA_SUELO_MESA

    # --- huella de la cámara sobre la cubierta → rectángulo de la mesa visible
    huella = np.array([calib.pixel_a_base(np.array(q, float), z_mesa) for q in ((0, 0), (w, 0), (w, h), (0, h))])
    x0, x1 = float(huella[:, 0].min()) - 10, float(huella[:, 0].max()) + 10
    y0, y1 = float(huella[:, 1].min()) - 10, float(huella[:, 1].max()) + 10
    M.prisma('mesa_cubierta', 'mesa', 'mesa', [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], z_mesa - 38, z_mesa, estimado=True)
    # bastidor y patas hasta el suelo (gris oscuro discreto)
    for i, (sx, sy) in enumerate(((x0 + 28, y0 + 28), (x1 - 28, y0 + 28), (x1 - 28, y1 - 28), (x0 + 28, y1 - 28))):
        M.caja(f'pata_mesa_{i}', 'mesa', 'bastidor', [sx, sy, (z_mesa - 38 + z_suelo) / 2], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [22, 22, (z_mesa - 38 - z_suelo) / 2], True, 2)
    for z in (z_mesa - 60, z_suelo + 150):
        for (a, b) in (((x0 + 28, y0 + 28), (x1 - 28, y0 + 28)), ((x0 + 28, y1 - 28), (x1 - 28, y1 - 28)),
                       ((x0 + 28, y0 + 28), (x0 + 28, y1 - 28)), ((x1 - 28, y0 + 28), (x1 - 28, y1 - 28))):
            M.caja_eje(f'travesano_mesa_{int(z)}', 'mesa', 'bastidor', [*a, z], [*b, z], 30, 30, True, 2)

    # --- las dos cintas: chasis oscuro, banda con la foto en la cara superior, perfiles laterales de acero
    cintas = {}
    for nombre, (ka, kb, kc, kd) in (('cw', ('c1_a', 'c1_b', 'c1_c', 'c1_d')), ('2', ('c2_a', 'c2_b', 'c2_c', 'c2_d'))):
        a, b, c, d = (P(k) for k in (ka, kb, kc, kd))
        px = [PUNTOS[k][0] for k in (ka, kb, kc, kd)]
        poli = [a, b, c, d]
        M.prisma(f'chasis_cinta_{nombre}', 'mesa', 'bastidor', poli, z_mesa, Z_CINTA - ESPESOR_BANDA - 2, estimado=True)
        top = M.rejilla_foto(px, Z_CINTA)
        M.prisma(f'banda_{nombre}', 'mesa', 'banda', poli, Z_CINTA - ESPESOR_BANDA, Z_CINTA, estimado=False, top=top)
        # perfiles laterales: placas de acero galvanizado pegadas a los dos bordes largos de la banda (Z estimada)
        for (p, q, lado, tag) in ((a, b, -1, 'lejano'), (d, c, +1, 'cercano')):
            dxy = (q - p)[:2]
            dxy = dxy / np.linalg.norm(dxy)
            nxy = np.array([-dxy[1], dxy[0]])
            nxy = nxy if (nxy[1] * lado) > 0 else -nxy
            o = np.array([nxy[0], nxy[1], 0]) * 3.0
            M.caja_eje(f'perfil_lateral_{nombre}_{tag}', 'mesa', 'acero', p + o, q + o, 5, Z_CINTA - 8 - (z_mesa + 14), True, 0.8)
            # el centro vertical correcto: la barra va de z_mesa+14 a Z_CINTA-8
            s = M.sol[-1]
            s['centro_mm'][2] = round((z_mesa + 14 + Z_CINTA - 8) / 2, 2)
        # rodillo (tambor) del extremo derecho: eje a lo largo del borde b-c, cima a Z = 295
        r = 21.0
        pb, pc = b.copy(), c.copy()
        pb[2] = pc[2] = Z_CINTA - r
        M.cilindro(f'rodillo_{nombre}', 'mesa', 'banda', pb, pc, r, True)
        ax = (pc - pb) / np.linalg.norm(pc - pb)
        M.cilindro(f'tapa_rodillo_{nombre}', 'mesa', 'aluminio', pc, pc + ax * 14, r - 3, True)
        M.cilindro(f'perno_rodillo_{nombre}', 'mesa', 'negro', pc + ax * 14, pc + ax * 19, 5, True)
        cintas[nombre] = {'esquinas_mm': [[round(float(q), 2) for q in p] for p in poli], 'z_mm': Z_CINTA}

    # --- tubo de aluminio entre las cintas
    M.cilindro('tubo_aluminio', 'mesa', 'aluminio', P('tubo_a'), P('tubo_b'), 9.0, True)
    # --- guías de varilla (tubos metálicos finos)
    M.tubo('guia_U_cinta_2', 'mesa', 'acero', [P(k) for k in ('g1_a', 'g1_b', 'g1_c', 'g1_d')], 2.6, True)
    M.tubo('guarda_extremo', 'mesa', 'acero', [P(k) for k in ('g2_a', 'g2_b', 'g2_c', 'g2_d')], 2.6, True)
    M.tubo('guia_frontal_cw', 'mesa', 'acero', [P(k) for k in ('g3_a', 'g3_b')], 2.6, True)
    for k in ('abraz_1', 'abraz_2'):
        p = P(k)
        M.caja(k, 'mesa', 'negro', [p[0], p[1], p[2] - 6], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [9, 9, 17], True, 2)
        M.cilindro(k + '_pasador', 'mesa', 'acero', [p[0], p[1], p[2] - 24], [p[0], p[1], p[2] - 60], 2.5, True)

    # --- bloque blanco, caja beige de la izquierda
    p = P('bloque')
    ex = np.array(cintas['cw']['esquinas_mm'][1]) - np.array(cintas['cw']['esquinas_mm'][0])   # sentido de la banda
    ux = ex[:2] / np.linalg.norm(ex[:2])
    ejes = [[ux[0], ux[1], 0], [-ux[1], ux[0], 0], [0, 0, 1]]
    M.caja('bloque_blanco', 'mesa', 'plastico_blanco', p, ejes, [14, 12, 12], True, 1.5)
    p = P('sensor_izq')
    M.caja('sensor_izquierdo', 'mesa', 'beige', p, ejes, [18, 18, 16], True, 1.5)

    # --- cilindro neumático con vástago cromado y manguera azul
    f0, f1, v1 = P('cil_fondo'), P('cil_frente'), P('vastago')
    M.cilindro('cilindro_cuerpo', 'mesa', 'aluminio', f0, f1, 17.0, True)
    M.cilindro('cilindro_tapa', 'mesa', 'negro', f1, f1 + (f1 - f0) / np.linalg.norm(f1 - f0) * 6, 15.0, True)
    M.cilindro('vastago', 'mesa', 'cromo', f1, v1, 5.0, True)
    M.tubo('manguera_azul', 'mesa', 'manguera', _curva([P(f'manguera_{i}') for i in range(5)], 6), 3.6, True)

    # --- cartón detrás de la CW + cinta negra + soportes de las hojas ArUco
    cq = [P(k) for k in ('carton_a', 'carton_b', 'carton_c', 'carton_d')]
    M.prisma('carton_tope', 'mesa', 'carton', cq, 255.4, 258.0, estimado=False)
    t0 = xy((384, 100), 262)
    t1 = xy((492, 120), 262)
    M.caja_eje('cinta_negra', 'mesa', 'negro', t0, t1, 20, 1.2, True, 0.0)
    for i, m in marc.items():
        zb = float(m[:, 2].min())
        if zb - z_mesa > 3 and i != 3:                 # hoja con su tablero bajo el marcador si flota sobre la mesa (ArUco 1)
            c = m.mean(0)
            u = (m[1] - m[0])[:2] / np.linalg.norm((m[1] - m[0])[:2])
            n = np.array([-u[1], u[0]])
            M.caja(f'soporte_aruco_{i}', 'mesa', 'beige', [c[0], c[1], (z_mesa + zb - 1.0) / 2], [[u[0], u[1], 0], [n[0], n[1], 0], [0, 0, 1]],
                   [38, 38, (zb - 1.0 - z_mesa) / 2], True, 1.0)

    # --- ArUco: placas finas con el patrón real; esquinas = medidas por la calibración
    placas = []
    for i, m in sorted(marc.items()):
        placas.append({'id': i, 'esquinas_mm': [[round(float(q), 2) for q in p] for p in m], 'patron': patron_aruco(i), 'lado_mm': float(aruco.get('lado_mm', 50.0)),
                       'fuente': 'medido'})

    # --- soporte AZUL del robot (estimado a partir de las fotos del equipo): marco de tubo cuadrado con la placa de la base a Z = 0
    ancho_t = 60.0
    zt = z_mesa - 2.0                                   # rieles superiores al ras de la cubierta (fotos del equipo)
    fx1 = x0 - 30.0                                     # el marco termina 30 mm antes de la mesa blanca
    fx0 = fx1 - 540.0
    fy0, fy1 = -300.0, 300.0
    for i, (sx, sy) in enumerate(((fx0, fy0), (fx1, fy0), (fx1, fy1), (fx0, fy1))):
        px_ = sx + (ancho_t / 2 if sx == fx0 else -ancho_t / 2)
        py_ = sy + (ancho_t / 2 if sy == fy0 else -ancho_t / 2)
        M.caja(f'pedestal_pata_{i}', 'soporte', 'azul', [px_, py_, (zt + z_suelo) / 2], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [ancho_t / 2, ancho_t / 2, (zt - z_suelo) / 2], True, 3)
    for z in (zt - ancho_t / 2, z_suelo + 170):
        for nombre, a, b in (('x_sur', (fx0 + ancho_t, fy0 + ancho_t / 2), (fx1 - ancho_t, fy0 + ancho_t / 2)), ('x_norte', (fx0 + ancho_t, fy1 - ancho_t / 2), (fx1 - ancho_t, fy1 - ancho_t / 2)),
                             ('y_oeste', (fx0 + ancho_t / 2, fy0 + ancho_t), (fx0 + ancho_t / 2, fy1 - ancho_t)), ('y_este', (fx1 - ancho_t / 2, fy0 + ancho_t), (fx1 - ancho_t / 2, fy1 - ancho_t))):
            M.caja_eje(f'pedestal_riel_{nombre}_{int(z)}', 'soporte', 'azul', [*a, z], [*b, z], ancho_t, ancho_t, True, 3)
    for sy in (-75.0, 75.0):                            # dos travesaños bajo la placa de la base (los que se ven detrás del robot en las fotos)
        M.caja_eje(f'pedestal_travesano_{int(sy)}', 'soporte', 'azul', [fx0 + ancho_t, sy, -14 - 25], [fx1 - ancho_t, sy, -14 - 25], 50, 50, True, 3)
    M.caja('pedestal_placa', 'soporte', 'placa', [0, 0, -7], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [165, 165, 7], True, 2)       # superficie superior Z = 0 EXACTA
    for sx in (-1, 1):
        for sy in (-1, 1):
            M.cilindro(f'tornillo_base_{sx}_{sy}', 'soporte', 'acero', [sx * 70, sy * 70, 0], [sx * 70, sy * 70, 4], 6.5, True)
    suelo = {'z_mm': round(z_suelo, 1), 'estimado': True, 'justificacion': f'cubierta de la mesa Z = {z_mesa} (bajo el ArUco 5) menos {Z_ALTURA_SUELO_MESA:.0f} mm típicos de mesa de laboratorio'}

    # --- soporte de la cámara (estimado): trípode con aro de luz como en la foto del equipo; la cámara está en camara_mm (calibrada)
    cam = np.asarray(camara_mm, float)
    base = np.array([cam[0] + 40.0, cam[1] + 520.0, z_suelo])
    M.cilindro('poste_camara', 'camara', 'negro', base + [0, 0, 330], [base[0], base[1], cam[2] + 30], 13.0, True)
    for k in range(3):
        a = math.radians(90 + 120 * k)
        M.cilindro(f'pata_tripode_{k}', 'camara', 'negro', base + [0, 0, 330], base + [260 * math.cos(a), 260 * math.sin(a), 0], 8.0, True)
    M.cilindro('brazo_camara', 'camara', 'negro', [base[0], base[1], cam[2] + 30], [cam[0], cam[1], cam[2] + 30], 9.0, True)
    M.cilindro('cuello_camara', 'camara', 'negro', [cam[0], cam[1], cam[2] + 30], [cam[0], cam[1], cam[2] + 6], 8.0, True)
    aro = []
    ez = np.array((camara_ejes or {}).get('eje', [0, 0, -1]), float)
    ez /= np.linalg.norm(ez)
    ref = np.array([1., 0., 0.]) if abs(ez[0]) < 0.9 else np.array([0., 1., 0.])
    e1 = np.cross(ez, ref); e1 /= np.linalg.norm(e1)
    e2 = np.cross(ez, e1)
    ctr = cam + ez * 12
    for k in range(40):
        t = 2 * math.pi * k / 40
        aro.append(ctr + (e1 * math.cos(t) + e2 * math.sin(t)) * 105)
    M.tubo('aro_de_luz', 'camara', 'plastico_blanco', aro, 9.0, True, cerrado=True)

    return {'version': 2, 'unidades': 'mm', 'z_cinta_mm': Z_CINTA, 'z_mesa_mm': z_mesa, 'suelo': suelo, 'resolucion_px': [w, h],
            'materiales': MATERIALES, 'solidos': M.sol, 'aruco': placas, 'puntos': M.tabla(), 'cintas': cintas, 'foto': foto_base64(sesion) if sesion else None,
            'medido': ['superficie de las dos cintas (Z = 295)', 'ArUco 1, 3 y 5 (esquinas 3D de la calibración)', 'cartón (Z del ArUco 3)', 'posición XY de todo lo anclado a píxeles'],
            'estimado': ['alturas de guías, rodillos, perfiles, sensor y cilindro', 'cubierta de la mesa, patas y suelo', 'soporte azul', 'soporte de la cámara y aro de luz']}
