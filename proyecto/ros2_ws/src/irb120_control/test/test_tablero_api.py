"""Pruebas de la API de análisis del tablero (solo lectura): transformadas, matemática, plan y rutas HTTP."""
import http.client
import json
import threading
import unittest

import numpy as np

from irb120_control.tablero import api_analisis as A
from irb120_control.tablero import servidor


def _sesion_ok():
    return (A.raiz_proyecto() / 'salidas' / 'vision' / 'sesion_cw' / 'camara_robot.yaml').is_file()


class FalsoTablero:
    mesa = {}
    cond = threading.Condition()
    _estado = {'t': 1.0, 'robot': {'q_deg': [0, 10, -20, 0, 45, 0]}, 'camara': None}


def get(url, tablero=None):
    c, b, t = A.responder(tablero or FalsoTablero(), url)
    return c, (json.loads(b) if t == 'application/json' else b)


@unittest.skipUnless(_sesion_ok(), 'sin sesión de la visión')
class PruebasTransformadas(unittest.TestCase):
    def test_cadena(self):
        c, d = get('/api/transformadas')
        self.assertEqual(c, 200)
        m = {x['id']: np.array(x['matriz']) for x in d['matrices']}
        np.testing.assert_allclose(m['T_bc'], np.linalg.inv(m['T_cb']), atol=1e-6)
        np.testing.assert_allclose(m['T_ktcp'], np.linalg.inv(m['T_bk']) @ m['T_btcp'], atol=1e-6)
        self.assertTrue(d['ejemplo'])                        # sin visión ni diario: ejemplo marcado
        self.assertTrue(d['ik']['ok'])
        self.assertLess(d['ik']['error_fk_mm'], 1e-3)

    def test_fk_de_la_ik_coincide(self):
        from irb120_control.panel.verificacion import fk_matriz
        _, d = get('/api/transformadas?x=430&y=100&yaw=20')
        self.assertEqual(d['fuente'], 'manual')
        T = next(np.array(x['matriz']) for x in d['matrices'] if x['id'] == 'T_btcp')
        fk = fk_matriz(d['ik']['q_deg'], 'tcp')
        np.testing.assert_allclose(fk[:3, 3] * 1000., T[:3, 3], atol=1e-3)
        np.testing.assert_allclose(fk[:3, :3], T[:3, :3], atol=1e-6)


class PruebasMatematica(unittest.TestCase):
    def test_bloques_y_numeros(self):
        c, d = get('/api/matematica?grupo=jacobiano&q=0,10,-20,0,45,0')
        self.assertEqual(c, 200)
        self.assertGreaterEqual(len(d['bloques']), 4)
        self.assertEqual(np.array(d['numerico']['J']).shape, (6, 6))
        self.assertEqual(len(d['numerico']['sigma']), 6)
        c, d = get('/api/matematica?grupo=cinematica')            # q medida del estado
        self.assertEqual(d['origen_q'], 'medida')
        self.assertEqual(len(d['numerico']['A']), 6)
        np.testing.assert_allclose(np.array(d['numerico']['T06'])[3], [0, 0, 0, 1], atol=1e-9)

    def test_errores(self):
        self.assertEqual(get('/api/matematica?grupo=nada')[0], 400)
        self.assertEqual(get('/api/matematica?q=1,2')[0], 400)
        self.assertEqual(get('/api/otra')[0], 404)


class PruebasPlan(unittest.TestCase):
    def test_plan_de_ejemplo(self):
        c, lista = get('/api/trayectorias')
        self.assertEqual(c, 200)
        if not lista['trayectorias']:
            self.skipTest('sin trayectorias de ejemplo')
        arch = lista['trayectorias'][0]['archivo']
        c, d = get(f'/api/plan?nombre={arch}&velocidad=30')
        self.assertEqual(c, 200)
        s, n = d['series'], len(d['series']['t'])
        self.assertTrue(d['solo_analisis'])
        self.assertEqual(len(s['q']), 6)
        self.assertTrue(all(len(v) == n for v in s['q'] + s['qd'] + s['qdd'] + s['tau']))
        self.assertEqual(len(s['sigma']), n)
        self.assertAlmostEqual(s['t'][-1], s['duracion_s'], delta=0.05 * max(1., s['duracion_s']))
        self.assertEqual(len(d['tramos']), len(s['cortes']))
        self.assertIn('sigma_aviso', d['tolerancias'])
        self.assertEqual(get('/api/plan?nombre=../x&velocidad=30')[0], 400)
        self.assertEqual(get(f'/api/plan?nombre={arch}&velocidad=500')[0], 400)

    def test_validacion_solo_lectura(self):
        c, d = get('/api/validacion')
        self.assertEqual(c, 200)
        self.assertTrue(d['solo_lectura'])
        self.assertIn('fk', d['tablas'])


class PruebasHttp(unittest.TestCase):
    def test_rutas_api(self):
        t = servidor.Tablero('demo')
        srv = servidor.crear_servidor(t, 0)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            def pedir(ruta, metodo='GET'):
                con = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=60)
                con.request(metodo, ruta)
                r = con.getresponse()
                datos = r.read()
                con.close()
                return r.status, datos
            self.assertEqual(pedir('/api/trayectorias')[0], 200)
            self.assertEqual(pedir('/api/validacion')[0], 200)
            self.assertEqual(pedir('/api/matematica?grupo=jacobiano&q=0,10,-20,0,45,0')[0], 200)
            self.assertEqual(pedir('/api/nada')[0], 404)
            self.assertEqual(pedir('/api/trayectorias', 'POST')[0], 405)
            self.assertEqual(pedir('/vistas/../servidor.py')[0], 404)
        finally:
            srv.shutdown()
            srv.server_close()


if __name__ == '__main__':
    unittest.main()
