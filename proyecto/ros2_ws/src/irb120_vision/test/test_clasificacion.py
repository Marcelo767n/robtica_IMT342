import unittest
import numpy as np
from irb120_vision.segmentacion import SegmentadorClasico
from irb120_vision.fotometria import medir
from irb120_vision.lectura import Lectura

PSEG = {'roi_xyxy_relativa': [0, 0, 1, 1], 'diferencia_min': 15, 'area_min_relativa': .03, 'area_max_relativa': .8, 'morfologia_px': 1}
PFOTO = {'negro_L_max': 35, 'blanco_L_min': 70, 'erosion_relativa_lado_menor': .05, 'fraccion_util_min': .5}
CFG = {'fotometria': PFOTO, 'lectura': {'cuadros': 3, 'votos_minimos': 2, 'plazo_local_s': 3., 'iou_estabilidad_min': .8, 'desplazamiento_max_px': 3}}


class Clasificacion(unittest.TestCase):
    def setUp(self):
        self.fondo = np.full((80, 100, 3), 100, dtype=np.uint8)
        self.segmentador = SegmentadorClasico(self.fondo, PSEG)

    def imagen(self, nivel=220):
        a = self.fondo.copy()
        a[20:60, 30:70] = nivel
        return a

    def test_colores_y_ambiguo(self):
        for nivel, esperado in [(20, 'negro'), (220, 'blanco'), (135, 'no_seguro')]:
            a = self.imagen(nivel)
            s = self.segmentador.segmentar(a)
            self.assertEqual(s.motivo, 'ok')
            self.assertEqual(medir(a, s.mascara, PFOTO).resultado, esperado)

    def test_escenas_invalidas(self):
        self.assertEqual(self.segmentador.segmentar(self.fondo).motivo, 'sin_caja')
        a = self.imagen(); a[20:60, 0:10] = 220
        self.assertEqual(self.segmentador.segmentar(a).motivo, 'multiples_cajas')
        a = self.fondo.copy(); a[10:40, :40] = 220
        self.assertEqual(self.segmentador.segmentar(a).motivo, 'caja_parcial')
        a = self.imagen(255); s = self.segmentador.segmentar(a)
        self.assertEqual(medir(a, s.mascara, PFOTO).motivo, 'sensor_recortado')

    def test_color_saturado_y_exposicion(self):
        for color in [(255, 0, 0), (0, 0, 255), (0, 0, 0), (255, 255, 255)]:
            a = self.imagen(); a[20:60, 30:70] = color
            seg = self.segmentador.segmentar(a)
            self.assertEqual(seg.motivo, 'ok')
            self.assertEqual(medir(a, seg.mascara, PFOTO).resultado, 'no_seguro')

    def test_forma_y_parametros_invalidos(self):
        a = self.fondo.copy(); a[30:34, 10:90] = 220
        p = dict(PSEG, area_min_relativa=.01)
        self.assertEqual(SegmentadorClasico(self.fondo, p).segmentar(a).motivo, 'forma_incompatible')
        for cambios in [{'diferencia_min': float('nan')}, {'area_min_relativa': .9, 'area_max_relativa': .1}, {'relacion_lados_max': 0}]:
            with self.assertRaises(ValueError): SegmentadorClasico(self.fondo, dict(PSEG, **cambios))
        for cambios in [{'negro_L_max': float('nan')}, {'negro_L_max': 90}, {'fraccion_util_min': 2}]:
            with self.assertRaises(ValueError): medir(self.imagen(), np.ones((80,100), np.uint8), dict(PFOTO, **cambios))
        for cambios in [{'plazo_local_s': float('nan')}, {'votos_minimos': 1}, {'iou_estabilidad_min': 2}]:
            with self.assertRaises(ValueError): Lectura(self.segmentador, dict(CFG, lectura=dict(CFG['lectura'], **cambios)))

    def test_voto_duplicado_y_plazo(self):
        l = Lectura(self.segmentador, CFG); l.solicitar(7, 0., sello_min=0.)
        for sello in [1., 1., 2.]: l.agregar(self.imagen(), sello, .5)
        self.assertIsNone(l.consultar(1.))
        l.solicitar(7, 1.)
        l.agregar(self.imagen(), 3., 1.)
        self.assertEqual(l.consultar(1.)['resultado'], 'blanco')
        self.assertEqual(l.consultar(2.)['id'], 7)
        l.solicitar(8, 2.)
        self.assertEqual(l.consultar(5.)['resultado'], 'no_seguro')
        l.cancelar(); self.assertIsNone(l.consultar(6.))

    def test_centroide_de_caja_cromatica_y_solicitud_siguiente(self):
        lectura = Lectura(self.segmentador, CFG)
        lectura.solicitar(1, 0.)
        imagen = self.imagen((10, 10, 220))
        for sello in range(3):
            lectura.agregar(imagen, sello, .5)
        resultado = lectura.consultar(.5)
        self.assertEqual(resultado['resultado'], 'no_seguro')
        self.assertEqual(resultado['centroide_px'], [49.5, 39.5])
        lectura.solicitar(2, 2.)
        lectura.agregar(self.fondo, 3., 3.)
        self.assertNotIn('centroide_px', lectura.consultar(6.))

    def test_votos_opuestos(self):
        l = Lectura(self.segmentador, CFG); l.solicitar(1, 0.)
        for i, nivel in enumerate([20, 220, 220]): l.agregar(self.imagen(nivel), i, .5)
        self.assertEqual(l.consultar(1.)['resultado'], 'no_seguro')
        self.assertEqual(l.motivo, 'votos_incompatibles')


if __name__ == '__main__': unittest.main()
