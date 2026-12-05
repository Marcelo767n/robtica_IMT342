import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import yaml

from irb120_vision.banco import main
from irb120_vision.objetivo import ProyeccionTapa
from irb120_vision.seguimiento import AlineacionTCP, Seguimiento
from irb120_vision.segmentacion import SegmentadorClasico


class SeguimientoTest(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.ruta = Path(self.tmp.name)
        self.fondo = np.full((120, 160, 3), 110, dtype=np.uint8)
        self.perfil = {
            'captura': {'origen': 'reproduccion', 'fps': 20},
            'segmentacion': {'metodo': 'clasico', 'referencia_cinta': 'fondo.png',
                             'roi_xyxy_relativa': [.05, .05, .95, .95], 'diferencia_min': 18,
                             'area_min_relativa': .03},
            'fotometria': {'negro_L_max': 35, 'blanco_L_min': 75, 'fraccion_util_min': .65},
            'lectura': {'cuadros': 3, 'votos_minimos': 2, 'desplazamiento_max_px': 2,
                        'iou_estabilidad_min': .9, 'plazo_local_s': 3},
        }
        self.calibracion = self.ruta / 'camara_base.yaml'
        self.calibracion.write_text(yaml.safe_dump({
            'version': 1, 'marco_base': 'base_link', 'marco_camara': 'camara_optica',
            'unidad_traslacion': 'm',
            'T_base_camara': [[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, .3], [0, 0, 0, 1]],
            'intrinsecos': {'modelo': 'opencv_pinhole', 'resolucion_px': [160, 120],
                            'matriz_camara': [[200, 0, 80], [0, 200, 60], [0, 0, 1]],
                            'distorsion': [0, 0, 0, 0, 0]},
        }), encoding='utf-8')
        self.proyeccion = ProyeccionTapa(self.calibracion, 100., [44, 30], 2.)

    def cuadro(self, x, nivel=25):
        imagen = self.fondo.copy()
        cv2.rectangle(imagen, (x, 45), (x + 44, 75), (nivel,) * 3, -1)
        return imagen

    def motor(self, proyeccion=None):
        return Seguimiento(SegmentadorClasico(self.fondo, self.perfil['segmentacion']),
                           self.perfil, salto_max_px=25, proyeccion=proyeccion)

    def test_movimiento_parada_y_perdida(self):
        motor = self.motor(self.proyeccion)
        filas = [motor.actualizar(self.cuadro(x), n * .05)[0]
                 for n, x in enumerate((35, 40, 45, 50, 50, 50))]
        self.assertEqual({f['id'] for f in filas}, {1})
        self.assertEqual(filas[2]['color'], 'negro')
        self.assertFalse(filas[2]['estable'])
        self.assertTrue(filas[-1]['estable'])
        np.testing.assert_allclose(filas[-1]['posicion_base']['centro_tapa_mm'], [-8, 0, 100], atol=.001)
        perdida, _ = motor.actualizar(self.fondo, .3)
        self.assertIsNone(perdida['centro_px'])
        self.assertIsNone(perdida['posicion_base'])
        nueva, _ = motor.actualizar(self.cuadro(65, 225), .35)
        self.assertEqual(nueva['id'], 2)
        self.assertFalse(nueva['estable'])
        self.assertEqual(motor.actualizar(self.cuadro(65, 225), .95)[0]['id'], 3)

    def test_dos_cajas_y_color_incompatible(self):
        motor = self.motor()
        for n, nivel in enumerate((25, 225, 225)):
            fila, _ = motor.actualizar(self.cuadro(35, nivel), n * .05)
        self.assertEqual(fila['motivo_color'], 'votos_incompatibles')
        doble = self.cuadro(15)
        cv2.rectangle(doble, (85, 35), (125, 67), (225,) * 3, -1)
        fila, mascara = motor.actualizar(doble, .2)
        self.assertEqual(fila['estado'], 'multiples_cajas')
        self.assertIsNone(fila['id'])
        self.assertIsNone(mascara)

    def test_alineacion_y_superposicion_del_tcp(self):
        args = SimpleNamespace(desfase_tcp_mm=[2., 0., 10.], rpy_tcp_grados=[180., 0., 175.],
                               tcp_medido_mm=[-7., 2., 110.], yaw_relativo_caja_grados=0.,
                               limite_alineacion_mm=2., rpy_tcp_medido_grados=[180., 0., -175.])
        alineacion = AlineacionTCP(args, self.proyeccion)
        motor = self.motor(self.proyeccion)
        for n, x in enumerate((40, 50, 50, 50, 55)):
            fila, _ = motor.actualizar(self.cuadro(x), n * .05)
            alineacion.agregar(fila)
            if n != 3:
                self.assertIsNone(fila['tcp_objetivo'])
            else:
                self.assertEqual(fila['tcp_objetivo']['rpy_grados'], [180., 0., 180.])
                np.testing.assert_allclose(fila['tcp_objetivo']['xyz_mm'], [-6, 0, 110], atol=.001)
                np.testing.assert_allclose(fila['alineacion_tcp']['delta_objetivo_menos_medido_mm'],
                                           [1, -2, 0], atol=.001)
                self.assertIsNotNone(fila['alineacion_tcp']['pixel_medido'])
                self.assertFalse(fila['alineacion_tcp']['dentro_limite'])
                self.assertAlmostEqual(fila['alineacion_tcp']['error_angular_deg'], 5.)

    def test_cli_reproduce_rafaga_y_guarda_evidencia(self):
        cv2.imwrite(str(self.ruta / 'fondo.png'), self.fondo)
        rafaga = self.ruta / 'rafaga'
        rafaga.mkdir()
        for n in range(4):
            cv2.imwrite(str(rafaga / f'{n:03}.png'), self.cuadro(50, 225))
        perfil = self.ruta / 'perfil.yaml'
        perfil.write_text(yaml.safe_dump(self.perfil), encoding='utf-8')
        evidencia = self.ruta / 'evidencia'
        codigo = main(['seguir', '--perfil', str(perfil), '--rafaga', str(rafaga), '--evidencia', str(evidencia),
                       '--max-cuadros', '3', '--calibracion', str(self.calibracion), '--z-tapa-mm', '100',
                       '--tapa-mm', '44', '30', '--desfase-tcp-mm', '0', '0', '10',
                       '--rpy-tcp-grados', '180', '0', '0'])
        self.assertEqual(codigo, 0)
        filas = [json.loads(linea) for linea in (evidencia / 'seguimiento.jsonl').read_text().splitlines()]
        self.assertEqual(len(filas), 3)
        self.assertEqual(filas[-1]['color'], 'blanco')
        self.assertEqual(filas[-1]['motivo_tcp'], 'ok')
        self.assertTrue((evidencia / 'ultimo_cuadro.png').is_file())

    def test_cli_directo_cierra_la_camara_al_llegar_al_limite(self):
        cv2.imwrite(str(self.ruta / 'fondo.png'), self.fondo)
        self.perfil['captura']['origen'] = 'v4l2'
        perfil = self.ruta / 'perfil.yaml'
        perfil.write_text(yaml.safe_dump(self.perfil), encoding='utf-8')
        with patch('irb120_vision.camara.CamaraV4L2') as camara:
            fuente = camara.return_value
            fuente.siguiente.return_value = self.cuadro(50)
            codigo = main(['seguir', '--directo', '--perfil', str(perfil), '--max-cuadros', '3',
                           '--evidencia', str(self.ruta / 'directo')])
            self.assertEqual(codigo, 0)
            self.assertEqual(fuente.siguiente.call_count, 11)
            fuente.cerrar.assert_called_once_with()
