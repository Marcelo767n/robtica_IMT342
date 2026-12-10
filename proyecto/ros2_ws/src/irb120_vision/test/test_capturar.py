"""Captura de ráfagas con cámara falsa: sin /dev/video* ni ROS."""
import csv
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np
import yaml

from irb120_vision import banco

PERFIL = Path(__file__).resolve().parents[1] / 'config/vision_demo.yaml'


class CamaraFalsa:
    fallar_en = None  # número de lectura en que lanza RuntimeError

    def __init__(self, perfil):
        self.n = 0
        self.cerrada = False
        self.efectivos = {'exposición': 100.0, 'ganancia': 10.0}

    def siguiente(self):
        self.n += 1
        if CamaraFalsa.fallar_en is not None and self.n >= CamaraFalsa.fallar_en:
            raise RuntimeError('cámara caída')
        return np.full((12, 16, 3), self.n % 250, np.uint8)

    def cerrar(self):
        self.cerrada = True


class TestCapturar(unittest.TestCase):
    def setUp(self):
        CamaraFalsa.fallar_en = None
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        perfil = yaml.safe_load(PERFIL.read_text(encoding='utf-8'))
        perfil['captura'] = {'origen': 'v4l2', 'dispositivo': '/dev/videoFALSO',
                             'resolucion_px': [16, 12], 'fps': 60}
        self.perfil = self.dir / 'mesa.yaml'
        self.perfil.write_text(yaml.safe_dump(perfil), encoding='utf-8')
        parche = mock.patch('irb120_vision.camara.CamaraV4L2', CamaraFalsa)
        parche.start()
        self.addCleanup(parche.stop)
        self.addCleanup(self.tmp.cleanup)

    def capturar(self, salida, *extra, etiqueta='negro'):
        args = ['capturar', '--perfil', str(self.perfil), '--salida', str(salida),
                '--etiqueta', etiqueta, *extra]
        return banco.main(args)

    def test_cuadros_tiempos_meta_nota(self):
        salida = self.dir / 'r1'
        self.assertEqual(self.capturar(salida, '--cuadros', '5', '--nota', 'cubo 50 mm'), 0)
        self.assertEqual(len(list(salida.glob('*.png'))), 5)
        self.assertEqual((salida / 'etiqueta.txt').read_text().strip(), 'negro')
        self.assertEqual((salida / 'nota.txt').read_text().strip(), 'cubo 50 mm')
        with (salida / 'tiempos.csv').open() as f:
            filas = list(csv.DictReader(f))
        self.assertEqual(list(filas[0]), ['indice', 't_monotonic_s', 'dt_ms'])
        self.assertEqual(len(filas), 5)
        t = [float(r['t_monotonic_s']) for r in filas]
        self.assertTrue(all(b >= a for a, b in zip(t, t[1:])))
        meta = json.loads((salida / 'meta.json').read_text())
        self.assertEqual(meta['cuadros'], 5)
        self.assertEqual(meta['fps_pedido'], 60)
        self.assertEqual(meta['resolucion_px'], [16, 12])
        self.assertEqual(meta['etiqueta'], 'negro')
        self.assertEqual(meta['nota'], 'cubo 50 mm')
        self.assertEqual(meta['controles_efectivos']['ganancia'], 10.0)
        self.assertIn('fecha_hora', meta)
        self.assertEqual(Path(meta['perfil']), self.perfil.resolve())
        self.assertEqual(len(banco.cuadros_en(salida)), 5)

    def test_segundos_usa_fps_del_perfil(self):
        salida = self.dir / 'r2'
        self.capturar(salida, "--segundos", "0.5", etiqueta="movimiento_negro")
        self.assertEqual(len(list(salida.glob('*.png'))), 30)
        self.assertFalse((salida / 'nota.txt').exists())

    def test_cuadros_y_segundos_son_excluyentes(self):
        with self.assertRaises(SystemExit):
            self.capturar(self.dir / 'r3', '--cuadros', '3', '--segundos', '1')

    def test_tope_de_400_cuadros(self):
        with self.assertRaises(SystemExit):
            self.capturar(self.dir / 'r4', '--segundos', '7')  # 420 cuadros
        self.assertFalse((self.dir / 'r4').exists())
        self.capturar(self.dir / 'r5', '--cuadros', '400')
        self.assertEqual(len(list((self.dir / 'r5').glob('*.png'))), 400)

    def test_etiquetas_nuevas(self):
        for et in ('vacia', 'mano', 'cable', 'dos_objetos', 'parcial', 'sombra', 'reflejo',
                   'otro_objeto', 'movimiento_negro', 'movimiento_blanco', 'blanco', 'no_seguro'):
            salida = self.dir / f'e_{et}'
            self.capturar(salida, '--cuadros', '1', etiqueta=et)
            self.assertEqual((salida / 'etiqueta.txt').read_text().strip(), et)
        with self.assertRaises(SystemExit):
            self.capturar(self.dir / 'mala', '--cuadros', '1', etiqueta='gato')

    def test_atomicidad_si_falla_la_camara(self):
        CamaraFalsa.fallar_en = 14  # tras el calentamiento, a mitad de la ráfaga
        salida = self.dir / 'r6'
        with self.assertRaises(SystemExit):
            self.capturar(salida, '--cuadros', '10')
        self.assertFalse(salida.exists())
        self.assertEqual([p.name for p in self.dir.iterdir() if p.name.startswith('r6')], [])

    def test_ensayar_rechaza_etiqueta_negativa(self):
        salida = self.dir / 'neg'
        self.capturar(salida, '--cuadros', '2', etiqueta='mano')
        with self.assertRaisesRegex(ValueError, 'ensayar solo admite'):
            banco.ensayar(mock.Mock(perfil=PERFIL, rafaga=[str(salida)], evidencia=None,
                                    calibracion=None, z_tapa_mm=None, tapa_mm=None))

    def test_ajustar_rechaza_etiqueta_negativa(self):
        salida = self.dir / 'neg2'
        self.capturar(salida, '--cuadros', '2', etiqueta='sombra')
        blanca = self.dir / 'b'
        self.capturar(blanca, '--cuadros', '2', etiqueta='blanco')
        with self.assertRaisesRegex(ValueError, 'no coincide'):
            banco.ajustar(mock.Mock(perfil=PERFIL, salida=str(PERFIL.parent / 'x.yaml'),
                                    negras=[str(salida)], blancas=[str(blanca)]))


ANCHO, ALTO = 160, 120


class CamaraDisparo:
    """Cinta vacía durante `vacios` lecturas posteriores al calentamiento y luego un objeto."""
    vacios = 20
    objeto = (slice(40, 80), slice(50, 100))  # 40x50 = 2000 px (dentro de la ROI)
    ruido = False
    instancias = []

    def __init__(self, perfil):
        self.n = 0
        self.cerrada = False
        self.efectivos = {}
        CamaraDisparo.instancias.append(self)

    def siguiente(self):
        self.n += 1
        img = fondo_cinta()
        if CamaraDisparo.ruido:
            img[10:14, 10:14] = 0  # mancha de 16 px
        elif self.n > 8 + CamaraDisparo.vacios:
            img[CamaraDisparo.objeto] = 10
            img[CamaraDisparo.objeto][:, :, 0] = 10 + self.n % 30  # distingue cuadros
        return img

    def cerrar(self):
        self.cerrada = True


def fondo_cinta():
    img = np.full((ALTO, ANCHO, 3), 140, np.uint8)
    img[:, ::2] += 5
    return img


class TestDisparo(unittest.TestCase):
    def setUp(self):
        CamaraDisparo.vacios, CamaraDisparo.ruido, CamaraDisparo.instancias = 20, False, []
        CamaraDisparo.objeto = (slice(40, 80), slice(50, 100))
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        cv2.imwrite(str(self.dir / 'cinta.png'), fondo_cinta())
        perfil = yaml.safe_load(PERFIL.read_text(encoding='utf-8'))
        perfil['captura'] = {'origen': 'v4l2', 'dispositivo': '/dev/videoFALSO',
                             'resolucion_px': [ANCHO, ALTO], 'fps': 20}
        perfil['segmentacion'].update({'referencia_cinta': 'cinta.png', 'diferencia_min': 18,
                                       'roi_xyxy_relativa': [0.25, 0.25, 0.75, 0.85]})
        self.perfil = self.dir / 'mesa.yaml'
        self.perfil.write_text(yaml.safe_dump(perfil), encoding='utf-8')
        parche = mock.patch('irb120_vision.camara.CamaraV4L2', CamaraDisparo)
        parche.start()
        self.addCleanup(parche.stop)
        self.addCleanup(self.tmp.cleanup)

    def capturar(self, salida, *extra):
        return banco.main(['capturar', '--perfil', str(self.perfil), '--salida', str(salida),
                           '--etiqueta', 'movimiento_negro', '--disparo', '--disparo-area-px', '1500', *extra])

    def test_dispara_y_conserva_previos(self):
        salida = self.dir / 'd1'
        self.assertEqual(self.capturar(salida, '--cuadros', '30', '--previo-s', '0.5'), 0)
        meta = json.loads((salida / 'meta.json').read_text())
        self.assertTrue(meta['disparo'])
        self.assertEqual(meta['cuadros'], 30)
        self.assertEqual(len(list(salida.glob('*.png'))), 30)
        self.assertEqual(meta['cuadros_previos'], 10)  # 0.5 s a 20 fps
        self.assertEqual(meta['disparo_area_px'], 1500)
        self.assertEqual(meta['espera_max_s'], 60.0)
        # El objeto aparece 3 cuadros antes del disparo: de los 10 previos, 7 vacíos y 3 con objeto.
        imgs = [cv2.imread(str(salida / f'{i:03}.png')) for i in range(30)]
        con_objeto = [bool((im[60, 70] < 50).all()) for im in imgs]
        self.assertEqual(con_objeto[:7], [False] * 7)
        self.assertEqual(con_objeto[7:], [True] * 23)
        with (salida / 'tiempos.csv').open() as f:
            t = [float(r['t_monotonic_s']) for r in csv.DictReader(f)]
        self.assertAlmostEqual(meta['t_disparo_s'], t[9] - t[0], places=5)
        self.assertGreaterEqual(meta['t_disparo_s'], 0)
        self.assertTrue(CamaraDisparo.instancias[0].cerrada)

    def test_sin_disparo_no_cambia_meta(self):
        salida = self.dir / 'n1'
        banco.main(['capturar', '--perfil', str(self.perfil), '--salida', str(salida),
                    '--etiqueta', 'vacia', '--cuadros', '3'])
        meta = json.loads((salida / 'meta.json').read_text())
        self.assertFalse(meta['disparo'])
        self.assertNotIn('t_disparo_s', meta)

    def test_ruido_pequeno_no_dispara_y_respeta_espera(self):
        CamaraDisparo.ruido = True
        salida = self.dir / 'd2'
        with self.assertRaises(SystemExit) as cm:
            self.capturar(salida, '--cuadros', '10', '--espera-max-s', '0.2')
        self.assertNotEqual(cm.exception.code, 0)
        self.assertFalse(salida.exists())
        self.assertEqual([p.name for p in self.dir.iterdir() if p.name.startswith('d2')], [])
        self.assertTrue(CamaraDisparo.instancias[0].cerrada)

    def test_roi_excluye_objeto_fuera(self):
        CamaraDisparo.objeto = (slice(0, 25), slice(0, 40))  # fuera de la ROI (x>=40, y>=30)
        salida = self.dir / 'd3'
        with self.assertRaises(SystemExit):
            self.capturar(salida, '--cuadros', '10', '--espera-max-s', '0.2')
        self.assertFalse(salida.exists())
        self.assertTrue(CamaraDisparo.instancias[0].cerrada)

    def test_referencia_inexistente_o_de_otra_resolucion(self):
        (self.dir / 'cinta.png').unlink()
        with self.assertRaises(SystemExit):
            self.capturar(self.dir / 'd4', '--cuadros', '5')
        cv2.imwrite(str(self.dir / 'cinta.png'), np.zeros((50, 60, 3), np.uint8))
        with self.assertRaises(SystemExit):
            self.capturar(self.dir / 'd5', '--cuadros', '5')
        self.assertFalse((self.dir / 'd5').exists())

    def test_camara_cerrada_si_falla(self):
        with mock.patch.object(CamaraDisparo, 'siguiente', side_effect=RuntimeError('caída')):
            with self.assertRaises(SystemExit):
                self.capturar(self.dir / 'd6', '--cuadros', '5')
        self.assertTrue(CamaraDisparo.instancias[0].cerrada)


if __name__ == '__main__':
    unittest.main()
