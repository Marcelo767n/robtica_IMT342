import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np
import yaml

from irb120_vision.banco import main
from irb120_vision.detector_movil import (Fondo, SeguidorObjeto, ancho_agarre_mm, balancear, medir_color,
                                          parametros_detector, segmentar)
from irb120_vision.evaluador import carpetas, prefijo_de

AMARILLO = (40, 200, 220)
H, W = 240, 320


def perfil(**detector):
    base = {'area_min_px': 800, 'area_max_px': 20000}
    base.update(detector)
    return {'segmentacion': {'roi_xyxy_relativa': [0, .2, 1, .8]},
            'fotometria': {'balance_bgr': [1, 1, 1]}, 'detector': base}


def escena(fondo=AMARILLO, objetos=(), sombras=()):
    img = np.full((H, W, 3), fondo, np.uint8)
    for x, y, w, h, factor in sombras:
        img[y:y + h, x:x + w] = (np.array(fondo) * factor).astype(np.uint8)
    for x, y, w, h, color in objetos:
        xa, xb = max(x, 0), min(x + w, W)
        img[y:y + h, xa:xb] = color
    return img


class SegmentacionYColorTest(unittest.TestCase):
    def setUp(self):
        self.p = parametros_detector(perfil())
        self.fondo = Fondo(escena(), self.p)

    def test_sombra_no_entra_en_la_mascara(self):
        img = escena(objetos=[(100, 90, 50, 50, (8, 8, 8))], sombras=[(150, 96, 22, 50, .6)])
        cands = segmentar(img, self.fondo, self.p)
        self.assertEqual(len(cands), 1)
        c = cands[0]
        self.assertEqual(c.mascara[120, 160], 0)           # píxel de sombra
        self.assertTrue(2000 <= c.area_px <= 2600, c.area_px)
        self.assertAlmostEqual(c.centroide[0], 124.5, delta=1.5)
        self.assertFalse(c.toca_borde)
        self.assertGreater(c.solidez, .95)

    def test_blanco_sobre_amarillo_y_negro(self):
        for color, esperado in (((240, 240, 240), 'blanco'), ((8, 8, 8), 'negro')):
            img = escena(objetos=[(100, 90, 50, 50, color)])
            c = segmentar(img, self.fondo, self.p)[0]
            medida = medir_color(balancear(img, self.p), c.mascara, self.p)
            self.assertEqual(medida.clase, esperado, medida)
            self.assertGreater(medida.confianza, .5)

    def test_color_no_seguro_con_motivo(self):
        for color, motivo in (((0, 0, 200), 'croma_alto'), ((128, 128, 128), 'L_intermedio')):
            img = escena(objetos=[(100, 90, 50, 50, color)])
            c = segmentar(img, self.fondo, self.p)[0]
            medida = medir_color(balancear(img, self.p), c.mascara, self.p)
            self.assertEqual((medida.clase, medida.motivo), ('no_seguro', motivo))

    def test_union_de_piezas_cercanas(self):
        img = escena(objetos=[(100, 90, 24, 50, (240, 240, 240)), (130, 90, 24, 50, (240, 240, 240))])
        self.assertEqual(len(segmentar(img, self.fondo, self.p)), 1)
        p0 = parametros_detector(perfil(union_px=0))
        self.assertEqual(len(segmentar(img, Fondo(escena(), p0), p0)), 2)

    def test_toca_el_borde_de_la_roi(self):
        img = escena(objetos=[(100, 48, 50, 50, (8, 8, 8))])      # arriba de la ROI (y = 48)
        c = segmentar(img, self.fondo, self.p)[0]
        self.assertIn('arriba', c.bordes)
        seguidor = SeguidorObjeto(self.fondo, self.p)
        paso = seguidor.actualizar(img, 0.)
        self.assertEqual((paso.estado, paso.motivo), ('sin_objeto', 'toca_borde'))

    def test_ancho_de_agarre(self):
        self.assertTrue(ancho_agarre_mm(((0, 0), (50., 90.), 0), 1.)['cabe'])
        self.assertFalse(ancho_agarre_mm(((0, 0), (62., 90.), 0), 1.)['cabe'])
        self.assertFalse(ancho_agarre_mm(((0, 0), (40., 90.), 0), 1.)['cabe'])
        self.assertTrue(ancho_agarre_mm(((0, 0), (30., 90.), 0), 1.8)['cabe'])
        self.assertFalse(ancho_agarre_mm(((0, 0), (49.5, 90.), 0), 1., {'pinza_margen_mm': 2})['cabe'])

    def test_validacion(self):
        with self.assertRaises(ValueError):
            parametros_detector(perfil(negro_L_max=90, blanco_L_min=50))
        with self.assertRaises(ValueError):
            parametros_detector(perfil(gaussiano_px=4))
        with self.assertRaises(ValueError):
            parametros_detector(perfil(inventado=1))


class SeguidorTest(unittest.TestCase):
    def setUp(self):
        self.p = parametros_detector(perfil())
        self.fondo = Fondo(escena(), self.p)

    def correr(self, seguidor, posiciones, color, extra=None, dt=.02):
        pasos = []
        for k, x in enumerate(posiciones):
            objetos = [(x, 90, 50, 50, color)] + (extra or [])
            pasos.append(seguidor.actualizar(escena(objetos=objetos), k * dt, k))
        return pasos

    def test_entrando_movimiento_detenido_y_decision_antes_de_parar(self):
        posiciones = list(range(-30, 200, 4)) + [200] * 40
        seg = SeguidorObjeto(self.fondo, self.p)
        pasos = self.correr(seg, posiciones, (8, 8, 8))
        estados = [p.estado for p in pasos]
        orden = [estados.index(e) for e in ('entrando', 'en_movimiento', 'detenido')]
        self.assertEqual(orden, sorted(orden))
        res = seg.resumenes()
        self.assertEqual(len(res), 1)
        r = res[0]
        self.assertEqual(r['clase'], 'negro')
        self.assertTrue(r['antes_de_parada'])
        self.assertLess(r['indice_decision'], estados.index('detenido'))
        par = r['parada']
        self.assertAlmostEqual(par['x_px'], 225, delta=1.5)
        self.assertAlmostEqual(par['y_px'], 115, delta=1.5)
        self.assertLess(par['dispersion_px'], 1.)
        self.assertTrue(par['agarre']['cabe'], par['agarre'])

    def test_dos_objetos_es_no_seguro(self):
        seg = SeguidorObjeto(self.fondo, self.p)
        pasos = self.correr(seg, list(range(-30, 100, 4)) + [100] * 40, (8, 8, 8),
                            extra=[(220, 90, 50, 50, (8, 8, 8))])
        r = seg.resumenes()[0]
        self.assertEqual((r['clase'], r['motivo']), ('no_seguro', 'dos_objetos'))
        self.assertTrue(any(p.motivo == 'dos_objetos' for p in pasos))

    def test_color_ambiguo_no_decide(self):
        seg = SeguidorObjeto(self.fondo, self.p)
        self.correr(seg, list(range(-30, 150, 4)) + [150] * 40, (0, 0, 200))
        r = seg.resumenes()[0]
        self.assertEqual((r['clase'], r['motivo']), ('no_seguro', 'croma_alto'))

    def test_objeto_quieto_exige_movimiento(self):
        for exigir, clase in ((True, 'no_seguro'), (False, 'blanco')):
            seg = SeguidorObjeto(self.fondo, self.p, exigir_movimiento=exigir)
            self.correr(seg, [100] * 50, (240, 240, 240))
            self.assertEqual(seg.resumenes()[0]['clase'], clase)

    def test_sin_objeto(self):
        seg = SeguidorObjeto(self.fondo, self.p)
        paso = seg.actualizar(escena(), 0.)
        self.assertEqual(paso.estado, 'sin_objeto')
        self.assertEqual(seg.resumenes(), [])

    def test_fondo_adaptable_apagado_por_defecto(self):
        self.assertFalse(self.p['fondo_adaptable'])
        p = parametros_detector(perfil(fondo_adaptable=True, fondo_alfa=.5, fondo_excluir_px=0))
        fondo = Fondo(escena(), p)
        antes = fondo.lab.copy()
        SeguidorObjeto(fondo, p).actualizar(escena(fondo=(50, 190, 210)), 0.)
        self.assertFalse(np.array_equal(antes, fondo.lab))


class EvaluadorTest(unittest.TestCase):
    def escribir(self, ruta, imagenes, etiqueta):
        ruta.mkdir()
        for i, img in enumerate(imagenes):
            cv2.imwrite(str(ruta / f'{i:03d}.png'), img)
        (ruta / 'etiqueta.txt').write_text(etiqueta + '\n')

    def test_prefijos_conjuntos_y_fondos(self):
        with TemporaryDirectory() as t:
            t = Path(t)
            ds = t / 'ds'
            ds.mkdir()
            quieto, movil = (40, 200, 220), (60, 190, 235)
            cv2.imwrite(str(t / 'fondo_quieto.png'), escena(quieto))
            cv2.imwrite(str(t / 'fondo_mov.png'), escena(movil))
            self.escribir(ds / 'est_negro_01', [escena(quieto, [(100, 90, 50, 50, (8, 8, 8))])] * 45, 'negro')
            xs = list(range(-30, 150, 4)) + [150] * 40
            self.escribir(ds / 'mov_blanco_01', [escena(movil, [(x, 90, 50, 50, (240, 240, 240))]) for x in xs],
                          'movimiento_blanco')
            self.escribir(ds / 'neg_vacia_01', [escena(quieto)] * 10, 'vacia')
            self.escribir(ds / 'res_negro_03', [escena(quieto)] * 3, 'negro')
            self.escribir(ds / 'neg_mixto_04', [escena(movil)] * 3, 'otro_objeto')
            self.escribir(ds / 'descartado_x', [escena(movil)] * 3, 'vacia')
            self.assertEqual([d.name for d in carpetas(ds, 'ajuste')], ['est_negro_01', 'mov_blanco_01', 'neg_vacia_01'])
            self.assertEqual([d.name for d in carpetas(ds, 'reservado')], ['neg_mixto_04', 'res_negro_03'])
            self.assertEqual(len(carpetas(ds, 'todo')), 5)
            datos = {'captura': {'origen': 'reproduccion', 'fps': 50},
                     'segmentacion': {'roi_xyxy_relativa': [0, .2, 1, .8]},
                     'fotometria': {'balance_bgr': [1, 1, 1]}, 'lectura': {},
                     'detector': {'area_min_px': 800, 'area_max_px': 20000,
                                  'fondos': {'est_': 'fondo_quieto.png', 'neg_vacia_': 'fondo_quieto.png',
                                             'mov_': 'fondo_mov.png'}}}
            (t / 'perfil.yaml').write_text(yaml.safe_dump(datos))
            p = parametros_detector(datos)
            self.assertEqual(prefijo_de('mov_negro_02', p), 'mov_')
            self.assertEqual(prefijo_de('neg_vacia_03', p), 'neg_vacia_')
            salida = t / 'salida'
            self.assertEqual(main(['evaluar', '--perfil', str(t / 'perfil.yaml'), '--dataset', str(ds),
                                   '--conjunto', 'ajuste', '--salida', str(salida)]), 0)
            filas = {f['toma']: f for f in map(json.loads, (salida / 'resultados.jsonl').read_text().splitlines())}
            self.assertEqual(set(filas), {'est_negro_01', 'mov_blanco_01', 'neg_vacia_01'})
            self.assertEqual(filas['est_negro_01']['resultado'], 'negro')
            self.assertFalse(filas['est_negro_01']['exigir_movimiento'])
            self.assertEqual(filas['mov_blanco_01']['resultado'], 'blanco')
            self.assertTrue(filas['mov_blanco_01']['antes_de_parada'])
            self.assertAlmostEqual(filas['mov_blanco_01']['x_px'], 175, delta=2)
            self.assertEqual(filas['neg_vacia_01']['veredicto'], 'acierto')
            self.assertTrue(all(f['veredicto'] == 'acierto' for f in filas.values()))
            self.assertIn('| total | 3 | 3 | 0 | 0 |', (salida / 'resumen.md').read_text())
            self.assertTrue((salida / 'imagenes' / 'mov_blanco_01.png').is_file())
            # Las estadísticas solo usan el conjunto de ajuste y proponen sin escribir el perfil.
            antes = (t / 'perfil.yaml').read_text()
            self.assertEqual(main(['estadisticas', '--perfil', str(t / 'perfil.yaml'), '--dataset', str(ds),
                                   '--salida', str(t / 'est.json')]), 0)
            est = json.loads((t / 'est.json').read_text())
            self.assertEqual(set(est['clases']), {'negro', 'blanco', 'vacia'})
            self.assertLess(est['propuesta']['negro_L_max'], est['propuesta']['blanco_L_min'])
            self.assertEqual(antes, (t / 'perfil.yaml').read_text())


if __name__ == '__main__':
    unittest.main()
