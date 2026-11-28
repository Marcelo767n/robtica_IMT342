"""La CLI conserva unidades y bloquea YAML que falla en puntos reservados."""
from contextlib import redirect_stdout, redirect_stderr
import csv
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np
import yaml

from irb120_vision.banco import main
from irb120_vision.banco_calibracion import BASE, PIXEL, CAMARA


class BancoCalibracionTest(unittest.TestCase):
    def setUp(self):
        temporal = TemporaryDirectory()
        self.addCleanup(temporal.cleanup)
        self.directorio = Path(temporal.name)
        self.ajuste = self.directorio / 'ajuste.csv'
        self.control = self.directorio / 'control.csv'
        self.salida = self.directorio / 'montaje.yaml'
        self.optica = self.directorio / 'intrinsecos.yaml'
        self.K = np.array([[820., 0., 320.], [0., 815., 240.], [0., 0., 1.]])
        self.d = np.array([-.06, .02, .001, -.001, 0.])
        self.R = np.diag([1., -1., -1.])
        self.camara = np.array([.4, -.1, .85])
        self.a = np.array([[.30,-.18,.08], [.50,-.18,.08], [.30,-.02,.08], [.50,-.02,.08],
                           [.34,-.14,.23], [.46,-.14,.23], [.34,-.06,.23], [.46,-.06,.23]])
        self.v = np.array([[.33,-.12,.08], [.45,-.12,.08], [.39,-.05,.13]])
        datos = {
            'modelo': 'opencv_pinhole', 'matriz_camara': self.K.tolist(),
            'distorsion': self.d.tolist(), 'resolucion_px': [640, 480],
        }
        self.optica.write_text(yaml.safe_dump(datos))

    def cam(self, base):
        return (base - self.camara) @ self.R

    def uv(self, base):
        rvec, _ = cv2.Rodrigues(self.R)
        uv, _ = cv2.projectPoints(base, rvec, -self.R @ self.camara, self.K, self.d)
        return uv.reshape(-1, 2)

    @staticmethod
    def guardar(ruta, base, destino, columnas):
        with ruta.open('w', newline='') as archivo:
            escritor = csv.writer(archivo)
            escritor.writerow(BASE + columnas)
            escritor.writerows(np.column_stack([base * 1000, destino]))

    def cli(self, *args):
        with redirect_stdout(io.StringIO()) as salida:
            self.assertEqual(main(['calibrar', *map(str, args)]), 0)
        return salida.getvalue()

    def comando_ajuste(self, metodo):
        args = [metodo, '--ajuste', self.ajuste, '--verificacion', self.control,
                '--limite-mm', '.5', '--salida', self.salida]
        if metodo == 'extrinsecos':
            args.extend(['--intrinsecos', self.optica])
        return args

    def test_extrinsecos_y_reproyeccion_desde_pixel(self):
        self.guardar(self.ajuste, self.a, self.uv(self.a), PIXEL)
        self.guardar(self.control, self.v, self.uv(self.v), PIXEL)
        self.cli(*self.comando_ajuste('extrinsecos'))
        datos = yaml.safe_load(self.salida.read_text())
        np.testing.assert_allclose(np.array(datos['T_base_camara'])[:3, 3], self.camara, atol=1e-9)
        self.assertLess(datos['verificacion']['error_xy_mm']['max'], .01)
        objetivo = [.4, -.11, .14]
        u, v = self.uv(np.array([objetivo]))[0]
        res = self.cli('punto', '--calibracion', self.salida, '--pixel', u, v, '--z-base-mm', 140)
        np.testing.assert_allclose(json.loads(res)['punto_mm'], np.array(objetivo) * 1000, atol=.001)

    def test_validacion_invalida_no_escribe(self):
        self.guardar(self.ajuste, self.a, self.uv(self.a), PIXEL)
        self.guardar(self.control, self.v, self.uv(self.v) + [9, 0], PIXEL)
        with redirect_stderr(io.StringIO()) as stderr, self.assertRaises(SystemExit) as error:
            main(['calibrar', *map(str, self.comando_ajuste('extrinsecos'))])
        self.assertEqual(error.exception.code, 2)
        self.assertIn('Reproyección independiente', stderr.getvalue())
        self.assertFalse(self.salida.exists())

    def test_rigida_y_conversion_desde_camara_mm(self):
        self.guardar(self.ajuste, self.a, 1000 * self.cam(self.a), CAMARA)
        self.guardar(self.control, self.v, 1000 * self.cam(self.v), CAMARA)
        self.cli(*self.comando_ajuste('rigida'))
        esperado = self.v[0]
        xyz = 1000 * self.cam(esperado)
        res = self.cli('punto', '--calibracion', self.salida, '--camara-mm', *xyz)
        np.testing.assert_allclose(json.loads(res)['punto_mm'], esperado * 1000, atol=1e-6)
