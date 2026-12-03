import json
import tempfile
import unittest
from argparse import Namespace
from pathlib import Path
from unittest.mock import patch
import cv2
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
            self.assertGreaterEqual(fila['latencia_s'], 0)
            self.assertTrue(CamaraFalsa.instancia.cerrada)
            with self.assertRaises(FileExistsError): probar_camara(self.args)

    def test_plazo_real_no_acepta_cuadro_tardio(self):
        with patch('irb120_vision.banco.cargar', return_value=(self.perfil,self.directorio)), patch('irb120_vision.camara.CamaraV4L2', CamaraFalsa), patch('irb120_vision.banco.time.monotonic', side_effect=[0., .1, 4., 4.1]):
            self.args.etiqueta = 'no_seguro'
            self.assertEqual(probar_camara(self.args), 0)
            fila=json.loads((Path(self.args.evidencia)/'resultados.jsonl').read_text())
            self.assertEqual(fila['motivo'], 'plazo_vencido')
            self.assertTrue(CamaraFalsa.instancia.cerrada)

    def test_fallo_cierra_y_registra(self):
        CamaraFalsa.fallo = True
        with patch('irb120_vision.banco.cargar', return_value=(self.perfil,self.directorio)), patch('irb120_vision.camara.CamaraV4L2', CamaraFalsa):
            self.assertEqual(probar_camara(self.args), 1)
            fila=json.loads((Path(self.args.evidencia)/'resultados.jsonl').read_text())
            self.assertEqual(fila['motivo'], 'fallo_camara_o_procesamiento')
            self.assertTrue(CamaraFalsa.instancia.cerrada)


if __name__ == '__main__': unittest.main()
