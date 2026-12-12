"""Detector CW de cubos negro/blanco en un recuadro fijo (puro: sin ROS, cámara ni red)."""
from collections import deque
from dataclasses import dataclass, fields, replace
import math

import cv2
import numpy as np

K3, K7, K5 = (np.ones((n, n), np.uint8) for n in (3, 7, 5))
ENTEROS = ('votos', 'cuadros_ausente', 'parada_cuadros')


def _num(v):
    return type(v) in (int, float) and math.isfinite(v)


@dataclass
class ParametrosCW:
    poligono_px: object = None
    L_negro_max: float = 25
    L_blanco_min: float = 60
    croma_blanco_max: float = 15
    croma_negro_max: float = 25
    area_min_px: float = 1800
    area_max_px: float = 14000
    area_contraria_px: float = 300
    relleno_min: float = 0.6
    votos: int = 5
    cuadros_ausente: int = 5
    parada_cuadros: int = 10
    parada_px: float = 1.5
    balance_bgr: object = None

    def __post_init__(self):
        for f in fields(self):
            v = getattr(self, f.name)
            if f.name in ('poligono_px', 'balance_bgr'):
                continue
            if not _num(v) or v < 0 or (f.name in ENTEROS and (type(v) is not int or v < 1)):
                raise ValueError(f'cw.{f.name} debe ser un número {"entero >= 1" if f.name in ENTEROS else ">= 0"}')
        if not 0 < self.relleno_min <= 1:
            raise ValueError('cw.relleno_min debe estar en (0, 1]')
        if self.L_negro_max >= self.L_blanco_min or self.area_min_px >= self.area_max_px:
            raise ValueError('cw: L_negro_max < L_blanco_min y area_min_px < area_max_px')
        p = self.poligono_px
        if p is not None:
            if (not isinstance(p, (list, tuple)) or len(p) != 4
                    or any(not isinstance(q, (list, tuple)) or len(q) != 2 or not all(_num(c) for c in q) for q in p)):
                raise ValueError('cw.poligono_px debe tener 4 puntos [x, y]')
            if cv2.contourArea(np.array(p, np.float32)) <= 0:
                raise ValueError('cw.poligono_px tiene área nula')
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


class DetectorCW:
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


class VotoCW:
    """Decisión estable por votos consecutivos, con un id por pasada del objeto."""

    def __init__(self, params):
        self.p = params
        self.ultimo_id = 0
        self._reiniciar()

    def _reiniciar(self):
        self.decision, self.id, self.ausentes = None, None, 0
        self.racha_clase, self.racha = None, 0
        self.centros = deque(maxlen=self.p.parada_cuadros)

    def actualizar(self, res):
        p, c = self.p, res.clase
        self.racha = self.racha + 1 if c == self.racha_clase else 1
        self.racha_clase = c
        if c == 'nada':
            self.ausentes += 1
            if self.ausentes >= p.cuadros_ausente:
                self._reiniciar()
        else:
            self.ausentes = 0
            if c in ('negro', 'blanco') and res.centro is not None:
                self.centros.append(res.centro)
            informativo = c in ('negro', 'blanco', 'no_seguro')
            if informativo and self.racha >= p.votos:
                if self.decision is None:
                    self.ultimo_id += 1
                    self.decision, self.id = c, self.ultimo_id
                elif self.decision in ('negro', 'blanco') and c != self.decision:
                    self.decision = 'no_seguro'
        q = np.array(self.centros) if self.centros else None
        detenido = bool(q is not None and len(q) == p.parada_cuadros and (q.max(0) - q.min(0)).max() <= p.parada_px)
        pos = tuple(float(v) for v in np.median(q, 0)) if detenido else None
        return {'decision': self.decision, 'id': self.id, 'detenido': detenido, 'posicion': pos}
