"""Detector CW de cubos negro/blanco en un recuadro fijo (puro: sin ROS, cámara ni red).

Detector CW robusto (13/12). Todo ocurre dentro del recuadro (polígono) más un margen de `margen_px` píxeles.

1. PRESENCIA por sustracción de fondo. `fondo_bgr` es una foto de la CW VACÍA (referencia_camara.png, que se reescribe
   al recalibrar con ArUco). Se pasa a Lab (tras el balance de blancos y un desenfoque 5x5) y por píxel se mide
   ΔE = sqrt((peso_L·ΔL)² + Δa² + Δb²). Un píxel es «primer plano» si ΔE > dE_umbral. Para tolerar la luz:
   (a) peso_L < 1 (la luminosidad pesa la mitad), (b) se resta la mediana de ΔL de toda la zona (cambio global de
   exposición, acotado a ±comp_luz_max), (c) se descarta como SOMBRA lo que solo oscurece algo (0,55 <= L/L_fondo <= 0,97)
   sin cambiar el matiz (|Δ(a,b)| < sombra_croma_max). Lo que ya está en el fondo (sensor, etiqueta, guarda,
   estructura oscura) no cuenta nunca. Luego apertura 5x5 (quita líneas finas por pequeños corrimientos), cierre 7x7 y componentes conexas. Cuentan las componentes
   con >= area_ruido_px y al menos el 25 % dentro del polígono. Sin `fondo_bgr` se degrada al modo antiguo (solo ve
   componentes negras L<L_negro_max y blancas L>L_blanco_min con croma baja, con lo blanco pequeño y fijo del fondo
   ignorado; un color queda invisible). Si el fondo ya trae una caja dentro del polígono se descarta con un aviso
   (`aviso_fondo`) y se usa ese mismo modo.
2. Fondo ADAPTABLE: tras `fondo_vacio_cuadros` cuadros seguidos «nada» y con casi nada de primer plano, el fondo se
   mezcla con el cuadro (media móvil, fondo_alfa) solo en los píxeles que coinciden con él (ΔE < dE_umbral/2). Nunca
   con un objeto presente; no cambia el fondo del evaluador salvo en vacío.
3. CLASIFICACIÓN del objeto mayor por fracciones de píxeles de su interior erosionado (5x5): fracción negra
   (L < L_negro_max y croma < croma_negro_max), fracción blanca (L > L_blanco_min y croma < croma_blanco_max, 25).
   negro: fracción negra >= frac_negra_min Y croma mediana <= croma_negro_max; blanco: análogo con frac_blanca_min (0,55: las caras laterales sombreadas de un cubo blanco son amarillentas) y L mediana > L_blanco_min.
   Muy oscuro pero con color: no_seguro/color_oscuro; todo lo demás (rojo, azul, mano, madera, gris...):
   no_seguro/color_desconocido. Decisiones por prioridad (motivo):
     varios_objetos|mezcla  otro componente >= area_contraria_px (mezcla si una es negra y otra blanca) -> no_seguro
     toca_borde             el objeto toca el borde del área de análisis (polígono + margen) -> parcial (no decide)
     centro_fuera           su centroide no está dentro del polígono -> parcial
     area_grande            area > area_max_px -> no_seguro
     area_pequena           area_ruido <= area < area_min_px -> no_seguro (algo hay, no es una caja)
     relleno                área envolvente/rect.mínimo < relleno_min -> no_seguro
     (por debajo de area_ruido_px no hay objeto: nada)
4. ESTABILIDAD (VotoCW): VACIO -> LLEGANDO -> DETENIDO -> DECIDIDO. «Detenido» = rango de las últimas
   `parada_cuadros` posiciones (sin el extremo más lejano de cada lado) <= parada_px; con histéresis: sigue detenido
   mientras el rango <= parada_salida_px. Con el objeto detenido y la ventana llena se decide por mayoría: >=
   acuerdo_min de los cuadros con la misma clase -> esa clase; sin acuerdo -> no_seguro; si la ventana tiene
   demasiados «parcial» no se decide. La decisión queda ENGANCHADA (latch) para ese id hasta que el objeto falte
   `cuadros_ausente` cuadros seguidos (o salte > salto_px sostenidamente: otro objeto). Un cuadro suelto no la altera.

Parámetros nuevos (todos con valor por defecto; el perfil no necesita claves nuevas): margen_px 30, dE_umbral 14,
peso_L 0,5, sombra_croma_max 20, comp_luz_max 12, area_ruido_px 600, frac_negra_min 0,75, frac_blanca_min 0,55,
fondo_alfa 0,02, fondo_vacio_cuadros 30, acuerdo_min 0,8, parada_px 3 (antes 1,5), parada_salida_px 6, salto_px 40.
Las cifras medidas están en MEDICIONES_CELDA.md, sección «13/12: detector CW robusto».
"""
from collections import Counter, deque
from dataclasses import dataclass, fields, replace
import math

import cv2
import numpy as np

from . import luz_aruco

K3, K7, K5 = (np.ones((n, n), np.uint8) for n in (3, 7, 5))
ENTEROS = ('votos', 'cuadros_ausente', 'parada_cuadros', 'fondo_vacio_cuadros')


def _num(v):
    return type(v) in (int, float) and math.isfinite(v)


@dataclass
class ParametrosCW:
    poligono_px: object = None
    L_negro_max: float = 25
    L_blanco_min: float = 60
    croma_blanco_max: float = 25
    croma_negro_max: float = 25
    area_min_px: float = 1800
    area_max_px: float = 14000
    area_contraria_px: float = 300
    relleno_min: float = 0.6
    votos: int = 5
    cuadros_ausente: int = 5
    parada_cuadros: int = 10
    parada_px: float = 3.0
    balance_bgr: object = None
    # 13/12: sustracción de fondo, clasificación por fracciones y estabilidad
    margen_px: float = 30
    dE_umbral: float = 14
    peso_L: float = 0.5
    sombra_croma_max: float = 20
    comp_luz_max: float = 12
    area_ruido_px: float = 600
    frac_negra_min: float = 0.75
    frac_blanca_min: float = 0.55
    fondo_alfa: float = 0.02
    fondo_vacio_cuadros: int = 30
    acuerdo_min: float = 0.8
    parada_salida_px: float = 6.0
    salto_px: float = 40
    # 13/12 (tarde): cubo negro mate girado, caras laterales iluminadas a L 25–40 → fracción negra ~0,57; basta un
    # núcleo negro macizo de al menos este tamaño sin partes de color vivo pegadas (piel, etiquetas). 0 = desactivado
    nucleo_negro_min_px: float = 2500
    vivo_croma_min: float = 30
    # 15/12: cajas negras con MARCO blanco en la tapa: el marco parte la mancha negra en trozos. Se unen con un cierre de
    # este diámetro (px, > ancho del marco en la imagen) y se suma el marco claro y sin color pegado a ellos. 0 = desactivado
    marco_cierre_px: float = 15
    cinta_croma_min: float = 0         # croma mínimo de la cinta de madera: lo que tiene color de cinta donde había cinta no cuenta (0 = no usar)
    piston_verde_a: float = 0          # cuánto verde (-a* de Lab) desde el que algo es el pistón verde de la CW y no cuenta (0 = no hay)
    # 16/12 02:20: sentido (en la imagen) en que salen las cajas de la CW; con varias cajas se trabaja con la primera de la fila
    # (fila_cajas.py). None = como antes: más de una caja es «varios objetos»
    avance_px: object = None

    def __post_init__(self):
        for f in fields(self):
            v = getattr(self, f.name)
            if f.name in ('poligono_px', 'balance_bgr', 'avance_px'):
                continue
            if not _num(v) or v < 0 or (f.name in ENTEROS and (type(v) is not int or v < 1)):
                raise ValueError(f'cw.{f.name} debe ser un número {"entero >= 1" if f.name in ENTEROS else ">= 0"}')
        if not 0 < self.relleno_min <= 1:
            raise ValueError('cw.relleno_min debe estar en (0, 1]')
        for n in ('frac_negra_min', 'frac_blanca_min'):
            if not 0 < getattr(self, n) <= 1:
                raise ValueError(f'cw.{n} debe estar en (0, 1]')
        if not 0.5 < self.acuerdo_min <= 1:
            raise ValueError('cw.acuerdo_min debe estar en (0,5, 1]')
        if self.fondo_alfa > 0.5:
            raise ValueError('cw.fondo_alfa debe estar en [0, 0,5]')
        if self.dE_umbral <= 0 or self.peso_L <= 0:
            raise ValueError('cw.dE_umbral y cw.peso_L deben ser > 0')
        if self.parada_salida_px < self.parada_px:
            raise ValueError('cw.parada_salida_px debe ser >= cw.parada_px')
        if self.L_negro_max >= self.L_blanco_min or self.area_min_px >= self.area_max_px:
            raise ValueError('cw: L_negro_max < L_blanco_min y area_min_px < area_max_px')
        p = self.poligono_px
        if p is not None:
            if (not isinstance(p, (list, tuple)) or len(p) != 4
                    or any(not isinstance(q, (list, tuple)) or len(q) != 2 or not all(_num(c) for c in q) for q in p)):
                raise ValueError('cw.poligono_px debe tener 4 puntos [x, y]')
            if cv2.contourArea(np.array(p, np.float32)) <= 0:
                raise ValueError('cw.poligono_px tiene área nula')
        v = self.avance_px
        if v is not None and (not isinstance(v, (list, tuple)) or len(v) != 2 or not all(_num(c) for c in v) or not any(v)):
            raise ValueError('cw.avance_px debe ser [dx, dy] distinto de cero')
        b = self.balance_bgr
        if b is not None and (not isinstance(b, (list, tuple)) or len(b) != 3 or not all(_num(g) and g > 0 for g in b)):
            raise ValueError('fotometria.balance_bgr debe ser [b, g, r] positivos')

    @classmethod
    def desde_perfil(cls, perfil, recuadro=None):
        """Sección opcional cw: del perfil; `recuadro` (poligono_px) tiene prioridad."""
        cw = perfil.get('cw', {})
        cw = {} if cw is None else cw
        if not isinstance(cw, dict):
            raise ValueError('la sección cw del perfil debe ser un mapa')
        validas = {f.name for f in fields(cls)} - {'balance_bgr'}
        if set(cw) - validas:
            raise ValueError(f'claves desconocidas en cw: {sorted(set(cw) - validas)}')
        datos = dict(cw, balance_bgr=perfil['fotometria'].get('balance_bgr'))
        if recuadro is not None:
            datos['poligono_px'] = recuadro
        return cls(**datos)

    def con(self, **cambios):
        return replace(self, **cambios)


@dataclass
class ResultadoCW:
    clase: str = 'nada'          # negro | blanco | no_seguro | parcial | nada
    motivo: str = 'sin_objeto'
    area_px: int = 0
    centro: object = None
    rect: object = None
    relleno: float = 0.
    L_mediana: object = None
    croma_mediana: object = None
    contorno: object = None
    frac_negra: float = 0.
    frac_blanca: float = 0.
    primer_plano_px: int = 0     # píxeles de primer plano en el área de análisis (diagnóstico)


class _DetectorAntiguo:
    """Modo SIN fondo (comportamiento anterior al 13/12): solo ve componentes negras y blancas; lo demás es invisible."""

    def __init__(self, params, fondo_bgr=None):
        """`fondo_bgr`: foto cruda de la cámara fija (referencia_camara.png). Lo blanco PEQUEÑO que ya está en ella (sensor
        de CW, guarda, tornillos: < la mitad del área mínima de caja) se ignora en la máscara de blanco; sin eso una caja
        blanca junto al sensor se une con él y sale «toca_borde» (12/12). Una caja entera en el fondo no se excluye."""
        self.p = params
        self.blanco_fijo = None
        self.lut = None if params.balance_bgr is None else np.stack(
            [np.clip(np.arange(256) * b, 0, 255).round().astype(np.uint8) for b in params.balance_bgr], 1).reshape(1, 256, 3)
        self.pol = None
        if params.poligono_px is not None:
            self.pol = np.rint(np.array(params.poligono_px)).astype(np.int32)
            self.x0, self.y0, self.w, self.h = cv2.boundingRect(self.pol)
            self.mascara = np.zeros((self.h, self.w), np.uint8)
            cv2.fillPoly(self.mascara, [self.pol - [self.x0, self.y0]], 255)
            self.borde = np.zeros((self.h, self.w), bool)
            self.borde[:, :3] = self.borde[:, -3:] = True
            if fondo_bgr is not None and fondo_bgr.shape[0] >= self.y0 + self.h and fondo_bgr.shape[1] >= self.x0 + self.w:
                self.blanco_fijo = self._blanco_fijo(fondo_bgr)

    def _lab(self, bgr):
        rec = bgr[self.y0:self.y0 + self.h, self.x0:self.x0 + self.w]
        rec = cv2.LUT(rec, self.lut) if self.lut is not None else rec
        lab = cv2.cvtColor(cv2.GaussianBlur(rec, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.int16)
        return lab[..., 0] * 100 / 255, np.hypot(lab[..., 1] - 128, lab[..., 2] - 128)

    def _blanco_fijo(self, fondo_bgr):
        L, C = self._lab(fondo_bgr)
        m = cv2.bitwise_and(((L > self.p.L_blanco_min) & (C < self.p.croma_blanco_max)).astype(np.uint8) * 255, self.mascara)
        n, et, st, _ = cv2.connectedComponentsWithStats(m)
        chicos = np.isin(et, [i for i in range(1, n) if st[i, 4] < 0.5 * self.p.area_min_px])
        return cv2.dilate(chicos.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)

    def _componente(self, m, L, C):
        m = cv2.bitwise_and(m.astype(np.uint8) * 255, self.mascara)
        m = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, K3), cv2.MORPH_CLOSE, K7)
        n, et, st, _ = cv2.connectedComponentsWithStats(m)
        if n < 2:
            return None
        i = 1 + int(np.argmax(st[1:, 4]))
        obj = et == i
        cnt = max(cv2.findContours(obj.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
        mo = cv2.moments(cnt)
        centro = (mo['m10'] / mo['m00'] + self.x0, mo['m01'] / mo['m00'] + self.y0) if mo['m00'] else None
        (cx, cy), lados, ang = cv2.minAreaRect(cnt)
        er = cv2.erode(obj.astype(np.uint8), K5).astype(bool)
        er = er if er.any() else obj
        return dict(area=int(st[i, 4]), centro=centro, rect=((cx + self.x0, cy + self.y0), lados, ang),
                    borde=bool((obj & self.borde).sum() > 6), L=float(np.median(L[er])), C=float(np.median(C[er])),
                    contorno=cnt + [self.x0, self.y0])

    def procesar(self, bgr):
        if self.pol is None:
            raise ValueError('falta cw.poligono_px (dibuja el recuadro)')
        if bgr.shape[0] < self.y0 + self.h or bgr.shape[1] < self.x0 + self.w or self.x0 < 0 or self.y0 < 0:
            raise ValueError(f'el polígono no cabe en la imagen {bgr.shape[1]}x{bgr.shape[0]}')
        p = self.p
        L, C = self._lab(bgr)
        blanco = (L > p.L_blanco_min) & (C < p.croma_blanco_max)
        if self.blanco_fijo is not None:
            blanco &= ~self.blanco_fijo
        comp = {'negro': self._componente(L < p.L_negro_max, L, C), 'blanco': self._componente(blanco, L, C)}
        a = {k: v['area'] if v else 0 for k, v in comp.items()}

        def res(clase, motivo, k=None):
            c = comp.get(k)
            if c is None:
                return ResultadoCW(clase, motivo)
            rw, rh = c['rect'][1]
            return ResultadoCW(clase, motivo, c['area'], c['centro'], c['rect'], c['area'] / (rw * rh) if rw * rh else 0.,
                               c['L'], c['C'], c['contorno'])
        if a['negro'] > p.area_contraria_px and a['blanco'] > p.area_contraria_px:
            return res('no_seguro', 'mezcla', max(a, key=a.get))
        for k in ('negro', 'blanco'):
            if a[k] >= p.area_min_px:
                r = res(k, 'ok', k)
                if comp[k]['borde']:
                    return res('parcial', 'toca_borde', k)
                if a[k] > p.area_max_px:
                    return res('no_seguro', 'area_grande', k)
                if r.relleno < p.relleno_min:
                    return res('no_seguro', 'relleno', k)
                if k == 'negro' and r.croma_mediana > p.croma_negro_max:
                    return res('no_seguro', 'color_oscuro', k)
                return r
        return ResultadoCW()


class DetectorCW:
    def __init__(self, params, fondo_bgr=None, confiado=False, blanco_papel=None, aproximado=False):
        """16/12: `confiado` = el operador confirmó que la foto es de la CW VACÍA («Fondo: CW vacía»): no se revisa si «ya trae una
        caja» (con luz fuerte la cinta clara pasa por blanca y el fondo se descartaba).
        `fondo_bgr`: foto cruda de la cámara fija con la CW VACÍA (referencia_camara.png); activa la presencia por
        sustracción de fondo (ver el bloque al inicio del módulo). Sin ella (o si no cabe el polígono) el detector queda en
        modo antiguo: solo ve lo negro y lo blanco. El fondo se copia: el detector lo va adaptando solo con la CW vacía."""
        self.p = params
        # 17/12: color del papel de los ArUco en esta cámara (luz_aruco.py): distingue la cinta con brillo de una caja blanca
        self.blanco_papel = None if blanco_papel is None else np.asarray(blanco_papel, float)
        self.cinta_fondo = self.sobre_cinta = None
        self.aproximado = bool(aproximado)     # el fondo viene de otra posición de la cámara: solo es fiel en el plano de la cinta
        self.lut = None if params.balance_bgr is None else np.stack(
            [np.clip(np.arange(256) * b, 0, 255).round().astype(np.uint8) for b in params.balance_bgr], 1).reshape(1, 256, 3)
        self.pol = None
        self._geo = {}
        self._antiguo = None
        self.fondo = None            # (L, a, b) float32 del área de análisis, o None
        self.aviso_fondo = None      # texto si el fondo recibido ya trae una caja (se descarta: modo sin_fondo)
        self._vacios = 0
        if params.poligono_px is not None:
            self.pol = np.rint(np.array(params.poligono_px)).astype(np.int32)
            self.x0, self.y0, self.w, self.h = cv2.boundingRect(self.pol)
            if fondo_bgr is not None and fondo_bgr.ndim == 3 and fondo_bgr.shape[0] >= self.y0 + self.h \
                    and fondo_bgr.shape[1] >= self.x0 + self.w and self.x0 >= 0 and self.y0 >= 0:
                g = self._geometria(fondo_bgr.shape[1], fondo_bgr.shape[0])
                lab = self._lab(fondo_bgr, g)
                self.aviso_fondo = None if confiado else self._revisar_fondo(lab, g)
                if self.aviso_fondo is None:
                    self.fondo = tuple(c.copy() for c in lab)
                    self._forma_fondo = fondo_bgr.shape[:2]
                    if self.blanco_papel is not None:
                        self.cinta_fondo = self._cinta(fondo_bgr, lab[1], g)[0]
                        self.sobre_cinta = cv2.morphologyEx((self.cinta_fondo & g['an']).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8)) > 0
        if self.pol is not None and self.fondo is None:
            self._antiguo = _DetectorAntiguo(params, fondo_bgr)

    @property
    def modo(self):
        return 'fondo' if self.fondo is not None else 'sin_fondo'

    def _revisar_fondo(self, lab, g):
        """Si la «foto de CW vacía» ya contiene algo del tamaño de una caja negra o blanca dentro del polígono, no sirve de
        fondo (la caja quedaría invisible): devuelve el aviso y el detector cae al modo sin_fondo."""
        p = self.p
        L, a, b = lab
        C = np.hypot(a, b)
        m = (((L < p.L_negro_max) | ((L > p.L_blanco_min) & (C < p.croma_blanco_max))) & g['pol']).astype(np.uint8) * 255
        m = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, K5), cv2.MORPH_CLOSE, K7)
        n, _, st, cen = cv2.connectedComponentsWithStats(m)
        for i in range(1, n):
            if p.area_min_px <= st[i, 4] <= p.area_max_px and st[i, 4] >= 0.5 * st[i, 2] * st[i, 3]:
                return (f'el fondo ya contiene un objeto de {st[i, 4]} px en ({cen[i][0] + g["x0"]:.0f}, {cen[i][1] + g["y0"]:.0f}): '
                        'recalibra con la CW vacía; mientras tanto solo se ven cajas negras y blancas')
        return None

    def _geometria(self, W, H):
        """Área de análisis = polígono dilatado `margen_px`, recortada a la imagen; máscaras y anillo de borde."""
        if (W, H) in self._geo:
            return self._geo[(W, H)]
        m = int(round(self.p.margen_px))
        x0, y0 = max(0, self.x0 - m), max(0, self.y0 - m)
        x1, y1 = min(W, self.x0 + self.w + m), min(H, self.y0 + self.h + m)
        pol = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.fillPoly(pol, [self.pol - [x0, y0]], 255)
        an = cv2.dilate(pol, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * m + 1, 2 * m + 1))) if m else pol.copy()
        # píxeles del borde del área (3 px) y del borde de imagen: un objeto que los toca está cortado
        ring = (an > 0) & ~cv2.erode(an, K7, borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
        g = dict(x0=x0, y0=y0, x1=x1, y1=y1, pol=pol > 0, an=an > 0, ring=ring)
        self._geo[(W, H)] = g
        return g

    def _lab(self, bgr, g):
        rec = bgr[g['y0']:g['y1'], g['x0']:g['x1']]
        rec = cv2.LUT(rec, self.lut) if self.lut is not None else rec
        lab = cv2.cvtColor(cv2.GaussianBlur(rec, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
        return lab[..., 0] * (100 / 255), lab[..., 1] - 128, lab[..., 2] - 128

    def _cinta(self, bgr, a, g):
        """(píxeles con color de cinta de madera, con brillo o sin él; píxeles sin amarillo; de esos, los claros: papel o caja blanca)."""
        am_ok, claro = luz_aruco.rapido(bgr[g['y0']:g['y1'], g['x0']:g['x1']], self.blanco_papel)
        return am_ok & (claro > luz_aruco.CLARO_CINTA * luz_aruco.ESCALA) & (np.abs(a) < 14), ~am_ok, ~am_ok & (claro > .5 * luz_aruco.ESCALA)

    def _solo_cinta(self, fg, m):
        """Con el fondo aproximado: lo que está a otra altura que la cinta (guardas, marcadores, la mesa) se corre por la perspectiva y parece un
        objeto. Se queda lo que pisa la cinta, entero. → (manchas, píxeles de primer plano)."""
        n, et, st, _ = cv2.connectedComponentsWithStats(m)
        pisa = np.bincount(et[self.sobre_cinta], minlength=n)
        queda = [i for i in range(1, n) if pisa[i] >= .25 * st[i, 4]]
        m = np.where(np.isin(et, queda), m, 0).astype(np.uint8)
        return m, int((fg & ((m > 0) | self.sobre_cinta)).sum())
    def _primer_plano(self, L, a, b, g, cinta=None, claro=None):
        """Máscara de primer plano y diagnóstico. Con fondo: ΔE en Lab con compensación de luz y sin sombras."""
        p = self.p
        Lf, af, bf = self.fondo
        an = g['an']
        dL = L - Lf
        comp = float(np.clip(np.median(dL[an]), -p.comp_luz_max, p.comp_luz_max))
        dLc = dL - comp
        dab = np.hypot(a - af, b - bf)
        dE = np.sqrt((p.peso_L * dLc) ** 2 + dab ** 2)
        ratio = (L - comp) / np.maximum(Lf, 1.)
        sombra = (ratio >= 0.55) & (ratio <= 0.97) & (dab < p.sombra_croma_max)
        self._dE = dE
        fg = (dE > p.dE_umbral) & ~sombra & an
        if cinta is not None and self.cinta_fondo is not None:
            fg &= ~(cinta & self.cinta_fondo)          # el brillo de la lámpara se corre con la cámara: cinta sobre cinta no es un objeto
            fg |= claro & self.cinta_fondo & an        # y una caja blanca sobre la cinta quemada por la lámpara, sí, aunque brillen igual
        if p.cinta_croma_min > 0:
            # 15/12: con el PLC la cinta AVANZA y el tramo que queda en la CW tiene otro tono que el de la foto del fondo: salía como
            # objeto (4800 px) y «hay algo más que la caja» reiniciaba la pose de la negra. Madera sobre madera no es un objeto.
            def madera(L_, a_, b_):
                return (b_ > p.cinta_croma_min) & (np.abs(a_) < 12) & (L_ > 65)
            fg &= ~(madera(L, a, b) & madera(Lf, af, bf))
            fg &= ~self._brillo(L, a, b, fg, (np.abs(af) < 12) & (Lf > 65))
        if p.piston_verde_a > 0:
            # 15/12: el pistón verde que empuja las cajas no vuelve exacto a su sitio y salía como objeto con la CW vacía. No cuenta lo
            # que es verde ahora, ni lo que era verde y se destapó; una caja NEGRA que lo tapa sí cuenta (la silueta no se recorta).
            k = np.ones((7, 7), np.uint8)
            verde = cv2.dilate((a < -p.piston_verde_a).astype(np.uint8), k).astype(bool)
            era = cv2.dilate((af < -p.piston_verde_a).astype(np.uint8), k).astype(bool)
            fg &= ~((verde | era) & (L > p.L_negro_max + 5))
        return fg

    def _brillo(self, L, a, b, fg, cinta_fondo):
        """Con una caja NEGRA en la CW: brillo de la lámpara sobre la cinta (claro, casi sin color, donde el fondo era cinta) → máscara
        que no cuenta. Una mancha clara MACIZA y grande (otra caja, un papel) NO se quita: se sigue viendo como otro objeto."""
        p = self.p
        nada = np.zeros(fg.shape, bool)
        negro = ((L < p.L_negro_max) & (np.hypot(a, b) < p.croma_negro_max) & fg).astype(np.uint8)
        if int(cv2.morphologyEx(negro, cv2.MORPH_OPEN, K7).sum()) < 0.5 * p.area_min_px:
            return nada
        claro = (fg & cinta_fondo & (L > 75) & (np.abs(a) < 8)).astype(np.uint8)
        n, et, st, _ = cv2.connectedComponentsWithStats(cv2.morphologyEx(claro, cv2.MORPH_CLOSE, K7))
        quitar = claro.astype(bool)
        for i in range(1, n):
            if st[i, 4] >= 0.3 * p.area_min_px:
                cnt = max(cv2.findContours((et == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
                (_, _), lados, _ = cv2.minAreaRect(cnt)
                solido = int((claro.astype(bool) & (et == i)).sum()) / max(lados[0] * lados[1], 1.)
                if solido >= 0.75:
                    quitar &= et != i
        return quitar

    def _adaptar(self, L, a, b, fg_n, g):
        """Media móvil del fondo, solo con la CW vacía de forma estable y solo en píxeles que coinciden con el fondo."""
        p = self.p
        if self.fondo is None or p.fondo_alfa <= 0:
            return
        if fg_n > 0.003 * int(g['an'].sum()):
            self._vacios = 0
            return
        self._vacios += 1
        if self._vacios < p.fondo_vacio_cuadros:
            return
        ok = (self._dE < 0.5 * p.dE_umbral) & g['an']
        for f, c in zip(self.fondo, (L, a, b)):
            f[ok] += p.fondo_alfa * (c[ok] - f[ok])

    def _con_marco(self, negro, L, C, obj):
        """Caja negra con marco blanco (15/12): une los trozos negros que separa el marco (cierre) y suma el marco claro y
        sin color que los rodea, siempre dentro del objeto separado del fondo. Sin marco no cambia nada: el cierre de una
        mancha maciza es ella misma y no hay píxeles claros pegados."""
        p = self.p
        k = int(round(p.marco_cierre_px)) | 1
        ek = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        cerrado = cv2.morphologyEx(negro, cv2.MORPH_CLOSE, ek) > 0
        claro = (L > p.L_negro_max + 15) & (C < p.croma_blanco_max)
        borde = cv2.dilate(cerrado.astype(np.uint8), ek).astype(bool)
        unido = ((cerrado | (claro & borde)) & obj).astype(np.uint8) * 255
        return cv2.morphologyEx(cv2.morphologyEx(unido, cv2.MORPH_OPEN, K5), cv2.MORPH_CLOSE, K7)

    def _nucleo_negro(self, L, C, obj):
        """True si el objeto tiene un núcleo negro macizo (>= nucleo_negro_min_px, relleno >= relleno_min) y, fuera de su
        entorno, casi nada de color vivo (croma > vivo_croma_min y claro): un cubo negro con caras iluminadas, no una mano."""
        p = self.p
        m = ((L < p.L_negro_max) & (C < p.croma_negro_max) & obj).astype(np.uint8) * 255
        m = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, K5), cv2.MORPH_CLOSE, K7)
        n, et, st, _ = cv2.connectedComponentsWithStats(m)
        if n < 2:
            return False
        j = 1 + int(np.argmax(st[1:, 4]))
        if st[j, 4] < p.nucleo_negro_min_px:
            return False
        nuc = (et == j).astype(np.uint8)
        cnt = max(cv2.findContours(nuc, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
        hull = cv2.convexHull(cnt)
        (_, _), lh, _ = cv2.minAreaRect(hull)
        if not lh[0] * lh[1] or cv2.contourArea(hull) / (lh[0] * lh[1]) < p.relleno_min:
            return False
        cerca = cv2.dilate(nuc, np.ones((15, 15), np.uint8)).astype(bool)
        vivo = (C > p.vivo_croma_min) & (L > p.L_negro_max + 15) & obj & ~cerca
        return int(vivo.sum()) <= p.area_contraria_px

    def procesar(self, bgr):
        if self.pol is None:
            raise ValueError('falta cw.poligono_px (dibuja el recuadro)')
        if bgr.shape[0] < self.y0 + self.h or bgr.shape[1] < self.x0 + self.w or self.x0 < 0 or self.y0 < 0:
            raise ValueError(f'el polígono no cabe en la imagen {bgr.shape[1]}x{bgr.shape[0]}')
        p = self.p
        if self.fondo is not None and bgr.shape[:2] != self._forma_fondo:
            self.fondo, self._antiguo = None, _DetectorAntiguo(p, None)   # otro encuadre/resolución: el fondo ya no vale
        if self.fondo is None:
            return self._antiguo.procesar(bgr)
        g = self._geometria(bgr.shape[1], bgr.shape[0])
        L, a, b = self._lab(bgr, g)
        C = np.hypot(a, b)
        cinta = claro = None
        if self.blanco_papel is not None:
            cinta, papel, claro = self._cinta(bgr, a, g)
            C = np.where(papel | (L < p.L_negro_max + 15), C, np.maximum(C, p.croma_blanco_max + 1.))     # madera clara: nunca «blanco»
        fg0 = self._primer_plano(L, a, b, g, cinta, claro)
        fg_n = int(fg0.sum())
        m = cv2.morphologyEx(cv2.morphologyEx(fg0.astype(np.uint8) * 255, cv2.MORPH_OPEN, K5), cv2.MORPH_CLOSE, K7)
        if self.aproximado and self.sobre_cinta is not None:
            m, fg_n = self._solo_cinta(fg0, m)
        if p.avance_px is not None:
            from .fila_cajas import quitar_las_de_atras
            neutro = ((L < p.L_negro_max) & (C < p.croma_negro_max)) | ((L > p.L_blanco_min) & (C < p.croma_blanco_max))
            m, quitados = quitar_las_de_atras(m, neutro, g['pol'], p.avance_px, p.area_min_px / 0.6)
            fg_n = max(0, fg_n - quitados)
        n, et, st, _ = cv2.connectedComponentsWithStats(m)
        ruido = min(p.area_ruido_px, p.area_min_px)
        dentro = np.bincount(et[g['pol']], minlength=n) if n > 1 else np.zeros(n, int)
        cand = sorted((i for i in range(1, n) if st[i, 4] >= ruido and dentro[i] >= 0.25 * st[i, 4]), key=lambda i: -st[i, 4])
        if not cand:
            self._adaptar(L, a, b, fg_n, g)
            return ResultadoCW(primer_plano_px=fg_n)
        self._vacios = 0
        obj = et == cand[0]
        er = cv2.erode(obj.astype(np.uint8), K5).astype(bool)
        er = er if er.any() else obj
        cnt = max(cv2.findContours(obj.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
        mo = cv2.moments(cnt)
        ox, oy = g['x0'], g['y0']
        centro = (mo['m10'] / mo['m00'] + ox, mo['m01'] / mo['m00'] + oy) if mo['m00'] else None
        (cx, cy), lados, ang = cv2.minAreaRect(cnt)
        area = int(st[cand[0], 4])
        Le, Ce = L[er], C[er]
        fneg = float(((Le < p.L_negro_max) & (Ce < p.croma_negro_max)).mean())
        fblan = float(((Le > p.L_blanco_min) & (Ce < p.croma_blanco_max)).mean())
        foscura = float((Le < p.L_negro_max).mean())
        Lm, Cm = float(np.median(Le)), float(np.median(Ce))
        # relleno = área de la envolvente convexa / rectángulo mínimo de la envolvente: una cara sombreada que falta no cuenta
        hull = cv2.convexHull(cnt)
        (_, _), lh, _ = cv2.minAreaRect(hull)
        relleno = float(cv2.contourArea(hull)) / (lh[0] * lh[1]) if lh[0] * lh[1] else 0.

        def res(clase, motivo):
            return ResultadoCW(clase, motivo, area, centro, ((cx + ox, cy + oy), lados, ang), relleno, Lm, Cm, cnt + [ox, oy],
                               fneg, fblan, fg_n)

        def clase_de(i):          # clase «de color» de otro componente: negro, blanco u otra
            o = et == i
            Li, Ci = L[o], C[o]
            if ((Li < p.L_negro_max) & (Ci < p.croma_negro_max)).mean() >= p.frac_negra_min:
                return 'negro'
            return 'blanco' if ((Li > p.L_blanco_min) & (Ci < p.croma_blanco_max)).mean() >= p.frac_blanca_min else 'otra'
        # otros objetos = componentes grandes y SEPARADOS del principal (a > 25 px): lo pegado a él son sombras, reflejos y
        # partes del fondo tapadas por la propia caja
        cerca = cv2.dilate(obj.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (51, 51))).astype(bool)
        otros = [i for i in cand[1:] if st[i, 4] > p.area_contraria_px and dentro[i] >= 0.5 * st[i, 4] and not (cerca & (et == i)).any()]
        if otros:
            c0 = 'negro' if fneg >= p.frac_negra_min else ('blanco' if fblan >= p.frac_blanca_min else 'otra')
            return res('no_seguro', 'mezcla' if {c0, clase_de(otros[0])} == {'negro', 'blanco'} else 'varios_objetos')
        if fneg < p.frac_negra_min and fblan < p.frac_blanca_min and p.nucleo_negro_min_px > 0 and self._nucleo_negro(L, C, obj):
            fneg = p.frac_negra_min
            Cm = min(Cm, float(np.median(C[er & (L < p.L_negro_max + 20)]))) if (er & (L < p.L_negro_max + 20)).any() else Cm
        # 13/12: la geometría que va al robot (contorno, centro, rectángulo, área, relleno) sale SOLO de los píxeles del
        # color de la caja dentro del objeto; sombra, sensor tapado y cables quedan fuera (antes el rectángulo los incluía)
        if fneg >= p.frac_negra_min or fblan >= p.frac_blanca_min:
            color = ((L < p.L_negro_max) & (C < p.croma_negro_max)) if fneg >= p.frac_negra_min else \
                ((L > p.L_blanco_min) & (C < p.croma_blanco_max))
            mc = cv2.morphologyEx(cv2.morphologyEx((color & obj).astype(np.uint8) * 255, cv2.MORPH_OPEN, K5), cv2.MORPH_CLOSE, K7)
            if fneg >= p.frac_negra_min and p.marco_cierre_px > 0:
                mc = self._con_marco(mc, L, C, obj)
            nc, etc_, stc, _ = cv2.connectedComponentsWithStats(mc)
            if nc > 1:
                j = 1 + int(np.argmax(stc[1:, 4]))
                obj = etc_ == j
                cnt = max(cv2.findContours(obj.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
                mo = cv2.moments(cnt)
                centro = (mo['m10'] / mo['m00'] + ox, mo['m01'] / mo['m00'] + oy) if mo['m00'] else None
                (cx, cy), lados, ang = cv2.minAreaRect(cnt)
                area = int(stc[j, 4])
                hull = cv2.convexHull(cnt)
                (_, _), lh, _ = cv2.minAreaRect(hull)
                relleno = float(cv2.contourArea(hull)) / (lh[0] * lh[1]) if lh[0] * lh[1] else 0.
        if int((obj & g['ring']).sum()) > 6:
            return res('parcial', 'toca_borde')
        if centro is None or cv2.pointPolygonTest(self.pol.astype(np.float32), centro, False) < 0:
            return res('parcial', 'centro_fuera')
        if area > p.area_max_px:
            return res('no_seguro', 'area_grande')
        if area < p.area_min_px:
            return res('no_seguro', 'area_pequena')
        if relleno < p.relleno_min:
            return res('no_seguro', 'relleno')
        if fneg >= p.frac_negra_min and Cm <= p.croma_negro_max:
            return res('negro', 'ok')
        if fblan >= p.frac_blanca_min and Cm <= p.croma_blanco_max and Lm > p.L_blanco_min:
            return res('blanco', 'ok')
        if foscura >= p.frac_negra_min:
            return res('no_seguro', 'color_oscuro')
        return res('no_seguro', 'color_desconocido')


def _rango(q, recorte=True):
    """Rango máximo por eje de los puntos q (N,2), sin el extremo de cada lado si N >= 10: un cuadro con el centro
    errático no rompe el «detenido»."""
    q = np.sort(np.asarray(q, float), axis=0)
    if recorte and len(q) >= 10:
        q = q[1:-1]
    return float((q[-1] - q[0]).max())


class VotoCW:
    """Decisión estable por objeto. Estados: VACIO -> LLEGANDO -> DETENIDO -> DECIDIDO (ver el bloque del módulo).
    La decisión se publica una sola vez por id y queda enganchada hasta que el objeto se va."""

    def __init__(self, params):
        self.p = params
        self.ultimo_id = 0
        self._reiniciar()

    def _reiniciar(self):
        self.estado, self.decision, self.id, self.ausentes = 'VACIO', None, None, 0
        self.detenido, self.pos_decision, self.lejos = False, None, 0
        self.centros = deque(maxlen=self.p.parada_cuadros)
        self.clases = deque(maxlen=self.p.parada_cuadros)

    def _decidir(self):
        p, n = self.p, len(self.clases)
        cuenta = Counter(self.clases)
        if cuenta['parcial'] > (1 - p.acuerdo_min) * n:
            return None                          # el objeto sigue cortado por el borde: no se decide
        clase, k = cuenta.most_common(1)[0]
        return clase if k >= p.acuerdo_min * n and clase in ('negro', 'blanco', 'no_seguro') else 'no_seguro'

    def actualizar(self, res):
        p, c = self.p, res.clase
        if c == 'nada':
            self.ausentes += 1
            if self.ausentes >= p.cuadros_ausente:
                self._reiniciar()
        else:
            self.ausentes = 0
            if self.estado == 'DECIDIDO' and res.centro is not None and self.pos_decision is not None:
                # otro objeto puesto sin pasar por «vacío»: el centro queda lejos del decidido de forma sostenida
                self.lejos = self.lejos + 1 if math.dist(res.centro, self.pos_decision) > p.salto_px else 0
                if self.lejos >= p.cuadros_ausente:
                    self._reiniciar()
            if self.estado == 'VACIO':
                self.estado = 'LLEGANDO'
            if res.centro is not None:
                self.centros.append(res.centro)
            self.clases.append(c)
            n = len(self.centros)
            if n == p.parada_cuadros and n >= p.votos:
                r = _rango(self.centros)
                self.detenido = r <= (p.parada_salida_px if self.detenido else p.parada_px)
            else:
                self.detenido = False
            if self.estado == 'LLEGANDO' and self.detenido and len(self.clases) == p.parada_cuadros:
                self.estado = 'DETENIDO'
            if self.estado == 'DETENIDO':
                if not self.detenido:
                    self.estado = 'LLEGANDO'
                else:
                    d = self._decidir()
                    if d is not None:
                        self.ultimo_id += 1
                        self.decision, self.id, self.estado = d, self.ultimo_id, 'DECIDIDO'
                        self.pos_decision, self.lejos = tuple(float(v) for v in np.median(self.centros, 0)), 0
        pos = tuple(float(v) for v in np.median(self.centros, 0)) if self.detenido and self.centros else None
        return {'decision': self.decision, 'id': self.id, 'detenido': self.detenido, 'posicion': pos, 'estado': self.estado}
