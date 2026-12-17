"""Posición de la caja encajando un cuadrado de medida CONOCIDA en los bordes de la cara de arriba (16/12 03:35).

Usuario: «las cajas siempre serán de 5 × 5» y «solo la cara que mira a la cámara». Los métodos por silueta medían además el tamaño y la forma, y
una marca negra junto al borde bastaba para rechazar la caja (mesa, 03:29: 58 de 100 cuadros). Aquí el tamaño es un dato: solo se buscan X, Y y
giro. Cada lado aporta los puntos donde el gris salta de oscuro a claro cerca de donde debería estar; los puntos raros (marcas, pistón, sombras)
se descartan. Un lado sin contraste (tapa negra contra costado negro) no cuenta: hacen falta 3 de los 4."""
import math

import cv2
import numpy as np

SALTO_GRIS = 25.
NITIDEZ_MIN = 0.4                 # parte del salto total que ocurre en 1,5 mm: un borde movido o desenfocado lo reparte en más
BUSCA_MM = (12., 6., 4., 3.)      # ventana alrededor de cada borde, cada vez más corta
MUESTRAS = 31
APOYO_MIN = 0.5                   # fracción de muestras buenas para que un lado cuente
LADOS_MIN = 3
RESIDUO_MAX_MM = 0.8
TAMANO_MAX_MM = 2.0               # cuánto puede diferir el medio lado visto del conocido (otra caja u otra altura)


def _bordes(gris, cal, medio, x, y, yaw, z, busca, salto_min=SALTO_GRIS):
    """[(normal (2,), tangente, puntos (n, 2) mm, distancia al centro (n,))] de los lados con apoyo suficiente."""
    c, s = math.cos(yaw), math.sin(yaw)
    salida, d = [], np.arange(medio - busca, medio + busca + .01, .25)
    for n, t in (((c, s), (-s, c)), ((-c, -s), (s, -c)), ((-s, c), (-c, -s)), ((s, -c), (c, s))):
        n, t = np.array(n), np.array(t)
        b = np.linspace(-.84, .84, MUESTRAS) * medio
        P = np.array([x, y]) + d[:, None, None] * n + b[None, :, None] * t
        uv = np.asarray(cal.base_a_pixel(np.c_[P.reshape(-1, 2), np.full(P[..., 0].size, z)]), np.float32)[:, :2]
        g = cv2.remap(gris, uv[:, 0].reshape(len(d), -1), uv[:, 1].reshape(len(d), -1), cv2.INTER_LINEAR)
        k = 6                                                     # salto en 1,5 mm
        salto = g[k:] - g[:-k]
        j = salto.argmax(0)
        bien = (salto[j, np.arange(MUESTRAS)] > salto_min) & (j > 0) & (j < len(salto) - 1)
        i = np.arange(MUESTRAS)
        total = g[np.minimum(j + 14, len(g) - 1), i] - g[np.maximum(j - 8, 0), i]
        bien &= salto[j, i] > NITIDEZ_MIN * total
        e = d[j] + k * .25 / 2.
        if bien.mean() < APOYO_MIN:
            continue
        # recta robusta del lado: fuera lo que se aparta (marcas, otra caja)
        for _ in range(3):
            q = np.polyfit(b[bien], e[bien], 1)
            r = np.abs(e - np.polyval(q, b))
            bien &= r < max(.6, 2.5 * np.median(r[bien]))
            if bien.mean() < APOYO_MIN:
                break
        if bien.mean() >= APOYO_MIN:
            salida.append((n, q, float(np.median(r[bien]))))
    return salida


def ajustar(crudo, cal, lado_mm, x, y, yaw_deg, z_tapa, buscas=BUSCA_MM, lados_min=LADOS_MIN, salto_min=SALTO_GRIS):
    """→ dict(x, y, yaw (°, módulo 90 alrededor del inicial), lados, residuo, tamano) o (None) si no encaja."""
    gris = cv2.GaussianBlur(cv2.cvtColor(crudo, cv2.COLOR_BGR2GRAY), (0, 0), .8).astype(np.float32)
    medio, yaw = lado_mm / 2., math.radians(yaw_deg)
    for busca in buscas:
        L = _bordes(gris, cal, medio, x, y, yaw, z_tapa, busca, salto_min)
        if len(L) < lados_min:
            return None
        giro = float(np.median([l[1][0] for l in L]))          # pendiente del borde respecto del lado previsto
        d = {}
        for n, q, *_ in L:
            k = 0 if abs(n @ np.array([math.cos(yaw), math.sin(yaw)])) > .7 else 1
            d.setdefault(k, []).append((n, q[1] - medio))
        if len(d) < 2:
            return None                                           # dos lados opuestos: falta una dirección
        tam = [np.mean([v for _, v in lado]) for lado in d.values() if len(lado) == 2]
        sesgo = float(np.mean(tam)) if tam else 0.                # lo que la tapa se ve más grande o más chica, igual en todos los lados
        mov = np.zeros(2)
        for lado in d.values():
            mov += np.mean([n * (v - sesgo) for n, v in lado], axis=0)
        x, y, yaw = x + mov[0], y + mov[1], yaw - math.atan(giro)
    if abs(sesgo) > TAMANO_MAX_MM or max(l[2] for l in L) > RESIDUO_MAX_MM or np.linalg.norm(mov) > .5 or abs(math.degrees(giro)) > 1.:
        return None
    return dict(x=float(x), y=float(y), yaw=math.degrees(yaw), lados=len(L), residuo=round(max(l[2] for l in L), 2), tamano=round(2 * sesgo, 2))


AFINAR_MM = (6., 4., 3.)
AFINAR_TAMANO_MM = 1.5            # más diferencia que esto con la medida conocida: un «borde» es otra cosa (la base de la caja)
AFINAR_MAX = (4., 3.)             # (mm, °) lo que puede corregir: más que eso no es afinar


def afinar(crudo, cal, lado_mm, x, y, yaw_deg, z_tapa):
    """17/12: la misma búsqueda partiendo de una posición ya medida por otro método y con 2 lados perpendiculares. Con la cámara más baja se ven
    dos costados negros pegados a la tapa negra: esos bordes no se distinguen, y los otros dos, contra la cinta, son los más nítidos."""
    intentos = (ajustar(crudo, cal, lado_mm, x, y, yaw_deg, z_tapa, AFINAR_MM, 2, k * SALTO_GRIS) for k in (2., 1.))
    r = next((r for r in intentos if r is not None and abs(r['tamano']) <= AFINAR_TAMANO_MM), None)
    if r is None or math.hypot(r['x'] - x, r['y'] - y) > AFINAR_MAX[0] or abs((r['yaw'] - yaw_deg + 45.) % 90. - 45.) > AFINAR_MAX[1]:
        return None
    return r
