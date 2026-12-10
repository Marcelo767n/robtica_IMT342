"""Captura de ráfagas con cámara falsa: sin /dev/video* ni ROS."""
import csv
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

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


if __name__ == '__main__':
    unittest.main()
