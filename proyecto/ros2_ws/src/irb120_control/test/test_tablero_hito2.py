"""Pruebas de la API del Hito 2 del tablero (solo análisis): FK, Pieper, Jacobiano, LSPB, dinámica y rutas HTTP."""
import http.client
import json
import threading
import unittest

import numpy as np

from irb120_control.analisis.modelo import hito2
from irb120_control.tablero import api_hito2 as H
from irb120_control.tablero import servidor

Q = [10, 20, -30, 15, 40, -25]


class FalsoTablero:
    mesa = {}
    cond = threading.Condition()
    _estado = {'t': 1.0, 'robot': {'q_deg': Q}, 'camara': None}


def get(url):
    c, b, t = H.responder(FalsoTablero(), url)
    return c, (json.loads(b) if t == 'application/json' else b)


class PruebasHito2(unittest.TestCase):
    def test_fk(self):
        c, d = get('/api/hito2/fk?q=' + ','.join(map(str, Q)))
        self.assertEqual(c, 200)
        T = hito2()['dh'].forward_kinematics_tcp(np.deg2rad(Q))
        np.testing.assert_allclose(np.array(d['T_tcp'])[:3, :3], T[:3, :3], atol=1e-9)
        np.testing.assert_allclose(np.array(d['T_tcp'])[:3, 3], T[:3, 3] * 1000, atol=1e-6)
        prod = np.eye(4)
        for A in d['A']:
            A = np.array(A)
            A[:3, 3] /= 1000
            prod = prod @ A
        np.testing.assert_allclose(prod @ hito2()['dh'].tcp_transform(), T, atol=1e-9)
        self.assertEqual(len(d['marcos_mm']), 8)

    def test_fk_usa_postura_medida(self):
        _, d = get('/api/hito2/fk')
        self.assertEqual(d['origen_q'], 'medida')
        self.assertEqual(d['q_deg'], Q)

    def test_ik_ramas_validas_reproducen_la_pose(self):
        dh = hito2()['dh']
        for q in (Q, [0, 30, -20, 0, 50, 0], [-40, 10, 5, 60, -30, 100]):
            c, d = get('/api/hito2/ik?q=' + ','.join(map(str, q)))
            self.assertEqual(c, 200)
            self.assertEqual(len(d['ramas']), 8)
            validas = [r for r in d['ramas'] if r['aceptada']]
            self.assertTrue(validas)
            T = np.array(d['T_tcp'])
            for r in validas:
                self.assertLess(r['e_p_mm'], 1e-3)
                F = dh.forward_kinematics_tcp(np.deg2rad(r['q_deg']))
                self.assertLess(np.linalg.norm(F[:3, 3] * 1000 - T[:3, 3]), 1e-3)
                np.testing.assert_allclose(F[:3, :3], T[:3, :3], atol=1e-6)
            self.assertEqual(sum(r['elegida'] for r in d['ramas']), 1)
            self.assertTrue(d['alcanzable'])

    def test_ik_pose_inalcanzable(self):
        c, d = get('/api/hito2/ik?x=2000&y=0&z=300&r=0&p=180&yw=0')
        self.assertEqual(c, 200)
        self.assertFalse(d['alcanzable'])
        self.assertIsNone(d['elegida'])

    def test_ik_pose_por_rpy(self):
        c, d = get('/api/hito2/ik?x=400&y=100&z=350&r=0&p=180&yw=0')
        self.assertEqual(c, 200)
        self.assertTrue(d['alcanzable'])

    def test_jacobiano_coincide_con_el_numerico(self):
        c, d = get('/api/hito2/jacobiano?q=' + ','.join(map(str, Q)))
        self.assertEqual(c, 200)
        self.assertLess(d['dif_max'], 1e-6)
        J = hito2()['jacobian'].geometric_jacobian(np.deg2rad(Q))
        np.testing.assert_allclose(d['J'], J, atol=1e-12)
        self.assertAlmostEqual(d['abs_det'], d['det_producto'], places=9)
        c, s = get('/api/hito2/jacobiano?q=0,0,0,0,0,0')            # q5 = 0: singularidad de muñeca
        self.assertEqual(s['estado'], 'falla')
        self.assertTrue(s['singular'] or s['sigma_min'] < 0.02)

    def test_barrido(self):
        c, d = get('/api/hito2/barrido?eje=5&eje2=3&q=0,20,-30,0,40,0&n=61')
        self.assertEqual(c, 200)
        self.assertEqual(len(d['x_deg']), 61)
        self.assertEqual(len(d['mapa']['z']), 41)
        self.assertTrue(d['tramos_bloqueo'])                         # J5 = 0 está dentro del barrido

    def test_lspb_reposo_y_limites(self):
        c, d = get('/api/hito2/lspb?q0=0,0,0,0,0,0&qf=40,-30,20,50,30,-60&vel=40')
        self.assertEqual(c, 200)
        qd, qdd = np.array(d['qd_deg_s']), np.array(d['qdd_deg_s2'])
        np.testing.assert_allclose(qd[0], 0, atol=1e-9)
        np.testing.assert_allclose(qd[-1], 0, atol=1e-6)
        np.testing.assert_allclose(d['q_deg'][-1], [40, -30, 20, 50, 30, -60], atol=1e-6)
        self.assertTrue(d['check']['paso'])
        self.assertTrue(np.all(np.abs(qd) <= np.array(d['limites']['vmax_deg_s']) + 1e-6))
        self.assertTrue(np.all(np.abs(qdd) <= np.array(d['limites']['amax_deg_s2']) + 1e-6))
        self.assertGreater(d['tf'], 2 * d['tb'])

    def test_dinamica_coincide_con_inverse_dynamics(self):
        qd, qdd = [5, -10, 8, 20, -15, 30], [10, 20, -10, 5, 0, 40]
        c, d = get('/api/hito2/dinamica?q=%s&qd=%s&qdd=%s' % tuple(','.join(map(str, v)) for v in (Q, qd, qdd)))
        self.assertEqual(c, 200)
        tau = hito2()['dynamics'].inverse_dynamics(*(np.deg2rad(v) for v in (Q, qd, qdd)))
        np.testing.assert_allclose(d['tau'], tau, atol=1e-9)
        np.testing.assert_allclose(np.array(d['inercia']) + d['coriolis'] + d['gravedad'], tau, atol=1e-9)
        self.assertTrue(d['M_simetrica'] and d['M_def_positiva'])
        # sin velocidad ni aceleración solo queda la gravedad; el 1R del hombro la reproduce
        _, e = get('/api/hito2/dinamica?q=' + ','.join(map(str, Q)))
        self.assertAlmostEqual(e['modelo_1r']['tau_gravedad'], e['gravedad'][1], places=6)

    def test_errores_y_rutas(self):
        self.assertEqual(get('/api/hito2/fk?q=1,2')[0], 400)
        self.assertEqual(get('/api/hito2/ik')[0], 400)
        self.assertEqual(get('/api/hito2/nada')[0], 404)
        self.assertEqual(get('/api/hito2/info')[0], 200)
        c, d = get('/api/hito2/latex?grupo=jacobiano&q=0,10,-20,0,30,0')
        if c == 200:
            self.assertGreaterEqual(len(d['bloques']), 4)

    def test_http(self):
        class Tab:
            mesa = {}
            cond = threading.Condition()
            _estado = {'t': 1.0, 'robot': {'q_deg': Q}}

            def cuerpo(self):
                return 200, b'{}'

        srv = servidor.crear_servidor(Tab(), 0)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            con = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=20)
            con.request('GET', '/api/hito2/fk?q=0,0,0,0,0,0')
            r = con.getresponse()
            self.assertEqual(r.status, 200)
            self.assertIn('T_tcp', json.loads(r.read()))
        finally:
            srv.shutdown()
            srv.server_close()


if __name__ == '__main__':
    unittest.main()
