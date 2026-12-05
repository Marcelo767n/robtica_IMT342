import json
import tempfile
import unittest
from argparse import Namespace
from pathlib import Path
from unittest.mock import patch
import cv2
import yaml
from irb120_vision.banco import probar_camara
from irb120_vision.perfil import cargar


class CamaraFalsa:
    imagen = None
    fallo = False
    instancia = None
    def __init__(self, config):
        self.cerrada = False
        CamaraFalsa.instancia = self
    def siguiente(self):
        if self.fallo: raise RuntimeError('fallo simulado')
        return self.imagen.copy()
    def cerrar(self): self.cerrada = True


class PruebaCamara(unittest.TestCase):
    def setUp(self):
        self.base = Path(__file__).resolve().parents[1]
        self.perfil, self.directorio = cargar(self.base/'config/vision_demo.yaml')
        self.perfil['captura']['origen'] = 'v4l2'
        CamaraFalsa.imagen = cv2.imread(str(self.base/'fixtures/demo/negra_00.png'))
        CamaraFalsa.fallo = False
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.args = Namespace(perfil='ignorado', evidencia=str(Path(self.tmp.name)/'evidencia'), etiqueta='negro')

    def test_lectura_y_cierre_sin_sobrescribir(self):
        with patch('irb120_vision.banco.cargar', return_value=(self.perfil,self.directorio)), patch('irb120_vision.camara.CamaraV4L2', CamaraFalsa):
            self.assertEqual(probar_camara(self.args), 0)
            p = Path(self.args.evidencia)
            self.assertTrue((p/'fotograma.png').exists())
            self.assertTrue((p/'mascara_util.png').exists())
            fila = json.loads((p/'resultados.jsonl').read_text())
            self.assertEqual(fila['resultado'], 'negro')
            self.assertGreater(fila['centro_px'][0], 110)
            self.assertEqual(fila['motivo_posicion'], 'sin_calibracion')
            self.assertIsNone(fila['posicion_base'])
            self.assertGreaterEqual(fila['latencia_s'], 0)
            self.assertTrue(CamaraFalsa.instancia.cerrada)
            with self.assertRaises(FileExistsError): probar_camara(self.args)

    def test_plazo_real_no_acepta_cuadro_tardio(self):
        with patch('irb120_vision.banco.cargar', return_value=(self.perfil,self.directorio)), patch('irb120_vision.camara.CamaraV4L2', CamaraFalsa), patch('irb120_vision.banco.time.monotonic', side_effect=[0., .1, 4., 4.1]):
            self.args.etiqueta = 'no_seguro'
            self.assertEqual(probar_camara(self.args), 0)
            fila=json.loads((Path(self.args.evidencia)/'resultados.jsonl').read_text())
            self.assertEqual(fila['motivo'], 'plazo_vencido')
            self.assertIsNone(fila['centro_px'])
            self.assertIsNone(fila['posicion_base'])
            self.assertTrue(CamaraFalsa.instancia.cerrada)

    def preparar_calibracion(self, lados):
        self.args.calibracion = Path(self.tmp.name) / 'calibracion.yaml'
        self.args.calibracion.write_text(yaml.safe_dump({
            'version': 1, 'marco_base': 'base_link', 'marco_camara': 'camara_optica',
            'unidad_traslacion': 'm',
            'T_base_camara': [[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, .3], [0, 0, 0, 1]],
            'intrinsecos': {
                'modelo': 'opencv_pinhole', 'resolucion_px': [224, 144],
                'matriz_camara': [[200, 0, 112], [0, 200, 72], [0, 0, 1]],
                'distorsion': [0, 0, 0, 0, 0],
            },
        }), encoding='utf-8')
        self.args.z_tapa_mm = 100.
        self.args.tapa_mm = lados
        self.args.tolerancia_mm = 2.

    def test_color_y_posicion_calibrada(self):
        self.preparar_calibracion([69, 42])
        with patch('irb120_vision.banco.cargar', return_value=(self.perfil, self.directorio)), \
                patch('irb120_vision.camara.CamaraV4L2', CamaraFalsa):
            self.assertEqual(probar_camara(self.args), 0)
        fila = json.loads((Path(self.args.evidencia) / 'resultados.jsonl').read_text())
        self.assertEqual(fila['resultado'], 'negro')
        self.assertEqual(fila['motivo_posicion'], 'ok')
        medida = fila['posicion_base']
        self.assertEqual(medida['marco'], 'base_link')
        for valor, esperado in zip(medida['centro_tapa_mm'], (.5, -1., 100.)):
            self.assertAlmostEqual(valor, esperado, places=3)

    def test_geometria_incompatible_conserva_color_y_rechaza_posicion_calibrada(self):
        self.preparar_calibracion([120, 80])
        with patch('irb120_vision.banco.cargar', return_value=(self.perfil, self.directorio)), \
                patch('irb120_vision.camara.CamaraV4L2', CamaraFalsa):
            self.assertEqual(probar_camara(self.args), 1)
        fila = json.loads((Path(self.args.evidencia) / 'resultados.jsonl').read_text())
        self.assertEqual(fila['resultado'], 'negro')
        self.assertEqual(fila['motivo_posicion'], 'geometria_rechazada')
        self.assertIsNotNone(fila['centro_px'])
        self.assertIsNone(fila['posicion_base'])

    def test_fallo_cierra_y_registra(self):
        CamaraFalsa.fallo = True
        with patch('irb120_vision.banco.cargar', return_value=(self.perfil,self.directorio)), patch('irb120_vision.camara.CamaraV4L2', CamaraFalsa):
            self.assertEqual(probar_camara(self.args), 1)
            fila=json.loads((Path(self.args.evidencia)/'resultados.jsonl').read_text())
            self.assertEqual(fila['motivo'], 'fallo_camara_o_procesamiento')
            self.assertTrue(CamaraFalsa.instancia.cerrada)


if __name__ == '__main__': unittest.main()
