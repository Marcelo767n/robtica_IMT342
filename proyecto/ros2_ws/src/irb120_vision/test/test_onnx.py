import hashlib
import tempfile
import unittest
from pathlib import Path
import numpy as np
from irb120_vision.segmentacion_onnx import SegmentadorOnnx, crear_segmentador


class Entrada:
    name = 'images'
    shape = [1, 3, 64, 64]


class Sesion:
    def __init__(self, filas): self.filas = filas
    def get_inputs(self): return [Entrada()]
    def run(self, _, entradas):
        assert entradas['images'].shape == (1, 3, 64, 64)
        return [np.array([self.filas], np.float32), np.ones((1, 2, 16, 16), np.float32)]


class ONNX(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.ruta = Path(self.tmp.name)/'modelo.onnx'
        self.ruta.write_bytes(b'modelo de prueba')
        self.hash = hashlib.sha256(self.ruta.read_bytes()).hexdigest()
        self.p = {'roi_xyxy_relativa': [0, 0, 1, 1], 'confianza_min': .5}
        self.imagen = np.zeros((40, 80, 3), np.uint8)
        self.caja = [16, 20, 48, 44, .9, 0, 3, 3]

    def tearDown(self): self.tmp.cleanup()

    def crear(self, filas):
        return SegmentadorOnnx(self.ruta, self.hash, self.p, Sesion(filas))

    def test_letterbox_mascara(self):
        seg = self.crear([self.caja]).segmentar(self.imagen)
        self.assertEqual(seg.motivo, 'ok')
        self.assertEqual(seg.mascara.shape, (40, 80))
        ys, xs = np.where(seg.mascara)
        self.assertTrue(18 <= xs.min() <= 21 and 59 <= xs.max() <= 61)
        self.assertTrue(3 <= ys.min() <= 6 and 33 <= ys.max() <= 36)

    def test_ausente_multiple_parcial(self):
        self.assertEqual(self.crear([[0, 0, 0, 0, .1, 0, 0, 0]]).segmentar(self.imagen).motivo, 'sin_caja')
        self.assertEqual(self.crear([self.caja, self.caja]).segmentar(self.imagen).motivo, 'multiples_cajas')
        self.assertEqual(self.crear([[0, 20, 30, 44, .9, 0, 3, 3]]).segmentar(self.imagen).motivo, 'caja_parcial')

    def test_logit_cero_no_genera_mascara(self):
        caja = [16, 20, 48, 44, .9, 0, 0, 0]
        self.assertEqual(self.crear([caja]).segmentar(self.imagen).motivo, 'mascara_vacia')

    def test_incompatible_y_hash(self):
        self.assertEqual(self.crear([[16, 20, 48, 44, .9, 1, 3, 3]]).segmentar(self.imagen).motivo, 'fallo_inferencia_o_salida')
        with self.assertRaises(ValueError): SegmentadorOnnx(self.ruta, '0'*64, self.p, Sesion([self.caja]))
        with self.assertRaises(ValueError): crear_segmentador(None, {'metodo':'desconocido'}, self.ruta)


if __name__ == '__main__': unittest.main()
