import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request

import numpy as np

from irb120_vision import banco
from irb120_vision.encuadre import Sesion, crear_servidor, dibujar, ganancias_blanco, estadisticas


def datos(**extra):
    base = {'fps': 29.7, 'exposicion': 100, 'ganancia': 20, 'balance': None, 'roi': None}
    base.update(extra)
    return base


class EncuadreTest(unittest.TestCase):
    def test_estadisticas_gris_uniforme(self):
        s = estadisticas(np.full((20, 30, 3), 128, np.uint8))
        self.assertAlmostEqual(s["L_p50"], 53.6, delta=1.5)
        self.assertEqual(s['saturado'], 0)
        self.assertEqual(s['negro'], 0)
        self.assertEqual(s['media_bgr'], [128., 128., 128.])

    def test_estadisticas_saturado_y_negro(self):
        img = np.zeros((10, 10, 3), np.uint8)
        img[:, :3] = 255
        img[:, 3:5] = (255, 255, 100)
        s = estadisticas(img)
        self.assertAlmostEqual(s['saturado'], 0.3)
        self.assertAlmostEqual(s['negro'], 0.5)
        self.assertGreater(s['L_p95'], s['L_p5'])
        with self.assertRaises(ValueError):
            estadisticas(np.zeros((0, 3, 3), np.uint8))

    def test_ganancias_normales(self):
        img = np.zeros((40, 40, 3), np.uint8)
        img[:] = (100, 200, 150)
        g = ganancias_blanco(img, (5, 5, 20, 20))
        np.testing.assert_allclose(g, [2.0, 1.0, 200 / 150])

    def test_ganancias_errores(self):
        sat = np.full((40, 40, 3), 255, np.uint8)
        with self.assertRaisesRegex(ValueError, 'saturado'):
            ganancias_blanco(sat, (0, 0, 10, 10))
        oscuro = np.full((40, 40, 3), 20, np.uint8)
        with self.assertRaisesRegex(ValueError, 'oscuro'):
            ganancias_blanco(oscuro, (0, 0, 10, 10))
        with self.assertRaisesRegex(ValueError, 'vacío'):
            ganancias_blanco(oscuro, (0, 0, 0, 0))
        with self.assertRaisesRegex(ValueError, 'vacío'):
            ganancias_blanco(oscuro, (100, 100, 5, 5))
        fuera = np.zeros((40, 40, 3), np.uint8)
        fuera[:] = (40, 200, 200)
        with self.assertRaisesRegex(ValueError, 'fuera'):
            ganancias_blanco(fuera, (0, 0, 10, 10))

    def test_dibujar_sin_modificar_original(self):
        img = np.full((120, 160, 3), 90, np.uint8)
        copia = img.copy()
        stats = estadisticas(img)
        sin = dibujar(img, datos(stats=stats))
        con = dibujar(img, datos(stats=stats, roi=[.1, .1, .9, .9], balance=[1, 1, 1]))
        np.testing.assert_array_equal(img, copia)
        self.assertEqual(sin.shape, img.shape)
        self.assertFalse(np.array_equal(sin, img))
        self.assertFalse(np.array_equal(sin, con))

    def test_dibujar_imagen_chica(self):
        img = np.full((6, 8, 3), 50, np.uint8)
        out = dibujar(img, datos(stats=estadisticas(img), roi=[0, 0, 1, 1]))
        self.assertEqual(out.shape, img.shape)

    def test_subcomando(self):
        capturado = {}
        def falso(args):
            capturado['args'] = args
            return 0
        with patch('irb120_vision.encuadre.encuadre', falso):
            self.assertEqual(banco.main(['encuadre', '--perfil', 'p.yaml', '--exposicion', '80', '--ganancia', '10', '--puerto', '8123']), 0)
        a = capturado['args']
        self.assertEqual((a.orden, str(a.perfil), a.exposicion, a.ganancia, a.guardar, a.puerto), ('encuadre', 'p.yaml', 80, 10, None, 8123))
        with self.assertRaises(SystemExit):
            banco.main(['encuadre'])


class CamaraFalsa:
    dispositivo = '/dev/falsa'

    def __init__(self):
        self.efectivos = {'exposicion': 100, 'ganancia': 20}
        self.nativos = None
        self.cerrada = False

    def siguiente(self):
        time.sleep(0.005)
        img = np.full((48, 64, 3), 100, np.uint8)
        img[:, :, 1] = 150
        return img

    def cerrar(self):
        self.cerrada = True


class ServidorTest(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.camara = CamaraFalsa()
        self.llamadas = []
        self.sesion = Sesion(self.camara, {'exposicion': 100, 'ganancia': 20}, Path(self.tmp.name) / 'nueva',
                             aplicar=lambda disp, v: self.llamadas.append(dict(v)))
        self.servidor = crear_servidor(self.sesion, 0)
        self.url = f'http://127.0.0.1:{self.servidor.server_address[1]}'
        self.hilos = [threading.Thread(target=self.sesion.bucle, daemon=True),
                      threading.Thread(target=self.servidor.serve_forever, daemon=True)]
        for h in self.hilos:
            h.start()
        self.addCleanup(self.cerrar)
        t = time.monotonic()
        while self.sesion.jpeg is None and time.monotonic() - t < 5:
            time.sleep(0.01)

    def cerrar(self):
        self.sesion.parar.set()
        self.servidor.shutdown()
        self.servidor.server_close()

    def pedir(self, ruta, post=False):
        peticion = urllib.request.Request(self.url + ruta, method='POST' if post else 'GET', data=b'' if post else None)
        try:
            with urllib.request.urlopen(peticion, timeout=5) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as exc:
            return exc.code, exc.read()

    def test_enlace_local(self):
        self.assertEqual(self.servidor.server_address[0], '127.0.0.1')

    def test_pagina_y_estado(self):
        codigo, cuerpo = self.pedir('/')
        self.assertEqual(codigo, 200)
        self.assertIn(b'/flujo', cuerpo)
        codigo, cuerpo = self.pedir('/estado')
        estado = json.loads(cuerpo)
        self.assertEqual((codigo, estado['exposicion'], estado['ganancia']), (200, 100, 20))
        self.assertIn('L_p50', estado['estadisticas'])
        self.assertEqual(self.pedir('/nada')[0], 404)

    def test_blanco(self):
        codigo, cuerpo = self.pedir('/blanco?x=5&y=5&w=20&h=20', True)
        self.assertEqual(codigo, 200)
        self.assertIn(b'balance_bgr', cuerpo)
        self.assertAlmostEqual(self.sesion.balance[0], 1.5, places=3)
        self.sesion.balance = None
        codigo, cuerpo = self.pedir('/blanco?x=0&y=0&w=0&h=0', True)
        self.assertIn('vacío', cuerpo.decode())
        self.assertIsNone(self.sesion.balance)
        self.assertEqual(self.pedir('/blanco?x=1', True)[0], 400)

    def test_controles(self):
        self.assertIn('exposicion = 110', self.pedir('/exposicion?d=10', True)[1].decode())
        self.pedir('/ganancia?d=-2', True)
        self.assertEqual(self.llamadas[-1]['ganancia'], 18)
        self.assertEqual(self.sesion.nativos['exposicion'], 110)

    def test_guardar(self):
        codigo, cuerpo = self.pedir('/guardar', True)
        self.assertEqual(codigo, 200)
        pngs = list((Path(self.tmp.name) / 'nueva').glob('*.png'))
        self.assertEqual(len(pngs), 1)
        info = json.loads(pngs[0].with_suffix('.json').read_text())
        self.assertEqual(info['controles']['exposicion'], 100)
        self.assertIn('L_p50', info['estadisticas'])

    def test_flujo_y_salir(self):
        with urllib.request.urlopen(self.url + '/flujo', timeout=5) as r:
            self.assertIn('multipart/x-mixed-replace', r.headers['Content-Type'])
            datos = r.read(4000)
        self.assertIn(b'image/jpeg', datos)
        self.assertIn(b'\xff\xd8', datos)
        self.pedir('/salir', True)
        self.hilos[0].join(timeout=3)
        self.assertTrue(self.sesion.parar.is_set())
        self.assertFalse(self.hilos[0].is_alive())


if __name__ == '__main__':
    unittest.main()
