"""Segmentación opcional ONNX, exportación end-to-end sin NMS adicional.

Contrato explícito: detecciones [1,N,6+K] con xyxy en píxeles de entrada,
confianza, clase cero y K coeficientes; prototipos [1,K,H,W]. Requiere verificar
paridad contra una exportación real antes del uso; no se descargan pesos.
"""
import hashlib
from pathlib import Path
import cv2
import numpy as np
from .segmentacion import Segmentacion, SegmentadorClasico, validar_parametros, forma_caja


class SegmentadorOnnx:
    def __init__(self, ruta, sha256, parametros, sesion=None):
        ruta = Path(ruta)
        if not ruta.is_file() or not isinstance(sha256, str) or len(sha256) != 64:
            raise ValueError('modelo local y SHA-256 obligatorios')
        if hashlib.sha256(ruta.read_bytes()).hexdigest().lower() != sha256.lower():
            raise ValueError('SHA-256 del modelo no coincide')
        self.p = dict(parametros)
        validar_parametros('segmentacion', self.p)
        if sesion is None:
            import onnxruntime as ort
            sesion = ort.InferenceSession(str(ruta), providers=['CPUExecutionProvider'])
        self.sesion = sesion
        entradas = sesion.get_inputs()
        if len(entradas) != 1:
            raise ValueError('se requiere una sola entrada ONNX')
        forma = entradas[0].shape
        if len(forma) != 4 or forma[0] != 1 or forma[1] != 3 or not all(isinstance(x, int) and x > 0 for x in forma[2:]):
            raise ValueError('entrada ONNX debe ser NCHW fija [1,3,H,W]')
        self.nombre = entradas[0].name
        self.alto, self.ancho = forma[2:]

    def segmentar(self, bgr):
        if bgr is None or not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3:
            return Segmentacion(None, 'imagen_invalida', 0)
        h, w = bgr.shape[:2]
        r = self.p['roi_xyxy_relativa']
        x0, y0, x1, y1 = int(r[0]*w), int(r[1]*h), int(r[2]*w), int(r[3]*h)
        if x1 <= x0 or y1 <= y0:
            return Segmentacion(None, 'roi_vacia', 0)
        imagen = bgr[y0:y1, x0:x1]
        ih, iw = imagen.shape[:2]
        escala = min(self.ancho/iw, self.alto/ih)
        nw, nh = max(1, round(iw*escala)), max(1, round(ih*escala))
        izq, arriba = (self.ancho-nw)//2, (self.alto-nh)//2
        lienzo = np.full((self.alto, self.ancho, 3), 114, np.uint8)
        lienzo[arriba:arriba+nh, izq:izq+nw] = cv2.resize(imagen, (nw, nh))
        tensor = np.ascontiguousarray(lienzo[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)/255.
        try:
            salidas = self.sesion.run(None, {self.nombre: tensor})
            return self._procesar(salidas, (h, w), (x0, y0, x1, y1), (izq, arriba, nw, nh))
        except Exception:
            return Segmentacion(None, 'fallo_inferencia_o_salida', 0)

    def _procesar(self, salidas, forma, roi, ajuste):
        if len(salidas) != 2:
            raise ValueError('se esperan detecciones y prototipos')
        proto = next((a for a in salidas if isinstance(a, np.ndarray) and a.ndim == 4), None)
        det = next((a for a in salidas if isinstance(a, np.ndarray) and a.ndim == 3), None)
        if proto is None or det is None or proto.shape[0] != 1 or det.shape[0] != 1:
            raise ValueError('salidas incompatibles')
        k = proto.shape[1]
        if k < 1 or min(proto.shape[2:]) < 1 or not np.isfinite(proto).all() or not np.isfinite(det).all():
            raise ValueError('prototipos inválidos')
        d = det[0]
        if d.shape[1] != 6+k:
            raise ValueError('se requiere salida end-to-end [1,N,6+K]')
        if np.any(d[:, 4] < 0) or np.any(d[:, 4] > 1):
            raise ValueError('confianza fuera de rango')
        candidatos = d[d[:, 4] >= float(self.p.get('confianza_min', .5))]
        if not len(candidatos):
            return Segmentacion(None, 'sin_caja', 0)
        if np.any(candidatos[:, 5] != 0):
            raise ValueError('el modelo debe tener una sola clase caja')
        if len(candidatos) != 1:
            return Segmentacion(None, 'multiples_cajas', len(candidatos))
        row = candidatos[0]
        bx, by, bx1, by1 = row[:4]
        bw, bh = bx1-bx, by1-by
        if bw <= 0 or bh <= 0 or bx < 0 or by < 0 or bx1 > self.ancho or by1 > self.alto:
            raise ValueError('caja inválida o coordenadas no admitidas')
        izq, arriba, nw, nh = ajuste
        if bx <= izq or by <= arriba or bx+bw >= izq+nw or by+bh >= arriba+nh:
            return Segmentacion(None, 'caja_parcial', 1)
        # Los prototipos se combinan en su propia resolución, se escalan al tensor
        # y se recorta la caja antes de retirar exactamente el padding aplicado.
        logits = row[6:] @ proto[0].reshape(k, -1)
        probs = 1. / (1. + np.exp(-np.clip(logits, -80, 80)))
        mapa = cv2.resize(probs.reshape(proto.shape[2:]), (self.ancho, self.alto), interpolation=cv2.INTER_LINEAR)
        xx, yy = np.meshgrid(np.arange(self.ancho), np.arange(self.alto))
        mapa[(xx < bx) | (xx >= bx+bw) | (yy < by) | (yy >= by+bh)] = 0
        recorte = mapa[arriba:arriba+nh, izq:izq+nw]
        x0, y0, x1, y1 = roi
        local = cv2.resize(recorte, (x1-x0, y1-y0), interpolation=cv2.INTER_LINEAR) > float(self.p.get('umbral_mascara', .5))
        if not np.any(local):
            return Segmentacion(None, 'mascara_vacia', 1)
        if np.any(local[0, :]) or np.any(local[-1, :]) or np.any(local[:, 0]) or np.any(local[:, -1]):
            return Segmentacion(None, 'caja_parcial', 1)
        salida = np.zeros(forma, np.uint8)
        salida[y0:y1, x0:x1] = local.astype(np.uint8)*255
        if not forma_caja(salida, self.p):
            return Segmentacion(None, 'forma_incompatible', 1)
        return Segmentacion(salida, 'ok', 1)


def crear_segmentador(referencia_bgr, parametros, base):
    metodo = parametros.get('metodo', 'clasico')
    if metodo == 'clasico':
        return SegmentadorClasico(referencia_bgr, parametros)
    if metodo == 'yolo26n_seg_onnx':
        ruta = Path(parametros['modelo_onnx'])
        if not ruta.is_absolute():
            ruta = Path(base).resolve() / ruta
        return SegmentadorOnnx(ruta, parametros.get('sha256_modelo'), parametros)
    raise ValueError('método de segmentación desconocido')
