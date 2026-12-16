import json
import shutil
import tempfile
import threading
import unittest
from pathlib import Path

from irb120_vision import ciclo_demo as C
from irb120_vision import mover_cola as M
from irb120_vision import ruta_recipiente as RR
from irb120_vision.proponer_retiro import _buscar, cargar_celda

SESION = _buscar('salidas/vision/sesion_cw')
LEVANTADA = [17.59, 3.0, 24.6, 50.72, -18.7, -45.25]      # caja levantada en la mesa (15/12)
POSTURAS = {'dejar': [-69.93, 12.26, 41.85, 14.92, -34.46, 176.0], 'sobre_dejar': [-69.93, -3.725, 22.182, 103.996, -8.635, 84.241]}
ABRIR = {'pinza': {'senal': 'DO7', 'valor': 0}, 'pausa_s': 1.}


class Ruta(unittest.TestCase):
    def test_ruta_de_la_mesa(self):
        ps = RR.proponer(LEVANTADA, POSTURAS, z_cinta=295., pinza_abrir=ABRIR, prefijo='t')
        self.assertEqual([p['id'] for p in ps], ['t_al_recipiente', 't_bajar_recipiente', 't_soltar', 't_subir_recipiente', 't_a_reposo'])
        self.assertGreaterEqual(ps[0]['z_min'], 295 + RR.COLGANDO_MM + RR.MARGEN_MM)     # el fondo de la caja libra la cinta
        self.assertEqual(ps[1]['secuencia'][-1]['q'], POSTURAS['dejar'])
        self.assertEqual(ps[-1]['secuencia'][-1]['q'], RR.Q_REPOSO)

    def test_sin_sobre_dejar_o_desalineada_rechaza(self):
        with self.assertRaises(RR.ErrorRuta):
            RR.proponer(LEVANTADA, {'dejar': POSTURAS['dejar']}, z_cinta=295., pinza_abrir=ABRIR, prefijo='t')
        with self.assertRaises(RR.ErrorRuta):
            RR.proponer(LEVANTADA, {**POSTURAS, 'sobre_dejar': [-40., 0., 20., 0., 30., 0.]}, z_cinta=295., pinza_abrir=ABRIR, prefijo='t')

    def test_caja_baja_rechaza_el_traslado(self):
        with self.assertRaises(RR.ErrorRuta):          # con la cinta 60 mm más alta el fondo de la caja no libraría
            RR.proponer(LEVANTADA, POSTURAS, z_cinta=355., pinza_abrir=ABRIR, prefijo='t')


class RutaMunecaFija(unittest.TestCase):
    def test_la_muneca_no_se_mueve_y_baja_en_vertical(self):
        rec = {'punta_mm': [143.3, -494.2, 251.8], 'alto_sobre_mm': 180}
        ps = RR.proponer_punto(LEVANTADA, rec, z_cinta=295., pinza_abrir=ABRIR, prefijo='t')
        for p in ps[:2] + ps[3:4]:                      # ida, bajada y subida: J4..J6 iguales a los del agarre
            for paso in p['secuencia']:
                self.assertEqual([round(v, 3) for v in paso['q'][3:]], [round(v, 3) for v in LEVANTADA[3:]])
        fin = M.fk_punta(ps[1]['secuencia'][-1]['q'], 168.)[0]
        self.assertAlmostEqual(fin[0], 143.3, delta=0.1)
        self.assertAlmostEqual(fin[1], -494.2, delta=0.1)
        self.assertAlmostEqual(fin[2], 251.8, delta=0.1)
        self.assertGreaterEqual(ps[0]['z_min'], 295 + RR.COLGANDO_MM + RR.MARGEN_MM)
        xy = [M.fk_punta(s['q'], 168.)[0][:2] for s in ps[1]['secuencia']]
        self.assertLess(max(abs(x - 143.3) + abs(y + 494.2) for x, y in xy), 0.3)   # vertical


class Agrupar(unittest.TestCase):

    def test_viaje_alto_sube_recta_y_no_baja_hasta_el_recipiente(self):
        """15/12 (mesa): a Z 425 casi choca con un motor. Con z_viaje_mm sube recta, viaja alto y recién ahí baja; la salida igual."""
        rec = {'punta_mm': [143.3, -494.2, 251.8], 'alto_sobre_mm': 180, 'z_viaje_mm': 560}
        ps = RR.proponer_punto(LEVANTADA, rec, z_cinta=295., pinza_abrir=ABRIR, prefijo='t')
        p = [[M.fk_punta(s['q'], 168.)[0] for s in x['secuencia'] if 'q' in s] for x in ps]
        x0, y0, _ = M.fk_punta(LEVANTADA, 168.)[0]
        quietos = [a for a in p[0] if a[2] < 555]
        self.assertTrue(quietos)
        for a in quietos:                                   # mientras no está alta no se mueve de lado
            self.assertLess(max(abs(a[0] - x0), abs(a[1] - y0)), 1.)
        for a in p[1] + p[3]:                               # bajada y salida: siempre sobre el recipiente
            self.assertLess(max(abs(a[0] - 143.3), abs(a[1] + 494.2)), 1.)
        self.assertAlmostEqual(p[1][-1][2], 251.8, delta=0.5)
        self.assertAlmostEqual(p[3][-1][2], 560., delta=1.)
    def test_etapas_y_pisos(self):
        ids = ['aprox', 'bajar01', 'bajar02', 'cerrar', 'subir', 'al_recipiente', 'bajar_recipiente', 'soltar',
               'subir_recipiente', 'a_reposo']
        props = [{'id': f'ret_S_{i}', 'z_min': 0 if i in ('cerrar', 'soltar') else 400 - k, 'nota': i,
                  'secuencia': [{'q': [k] * 6}]} for k, i in enumerate(ids)]
        g = C.agrupar(props)
        self.assertEqual([p['id'] for p in g], ['ret_S_bajar', 'ret_S_agarrar', 'ret_S_al_recipiente', 'ret_S_soltar', 'ret_S_salir',
                                                'ret_S_volver'])
        self.assertEqual([len(p['secuencia']) for p in g], [3, 2, 2, 1, 1, 1])
        self.assertEqual(g[1]['z_min'], 396)            # el paso de pinza (0) no baja el piso


class Pose(unittest.TestCase):
    def test_espera_que_se_quede_quieta(self):
        lecturas = iter([(None, 'esperando')] + [((531., 96., 2.7), 'ok')] * 50)
        import time
        t = [0.]
        orig = time.monotonic
        try:
            time.monotonic = lambda: t[0]
            pose = C.esperar_pose(lambda: next(lecturas), estable_s=1., imprimir=lambda *_: None,
                                  dormir=lambda s: t.__setitem__(0, t[0] + s))
        finally:
            time.monotonic = orig
        self.assertEqual(pose, (531., 96., 2.7))


@unittest.skipIf(SESION is None, 'sin la sesión de la visión')
class CicloSimulado(unittest.TestCase):
    def test_una_caja_de_punta_a_punta(self):
        with tempfile.TemporaryDirectory() as d:
            for n in ('perfil.yaml', 'cinta_base.yaml', 'camara_robot.yaml', 'recuadro_cw.yaml'):
                shutil.copy(SESION / n, d)
            carpeta = Path(d)
            res = {}
            hilo = threading.Thread(target=lambda: res.update(r=C.ciclo(carpeta, carpeta / 'perfil.yaml', una_vez=True,
                                                                         leer=lambda: ((531., 96., 2.7), 'fija'),
                                                                         imprimir=lambda *_: None)), daemon=True)
            hilo.start()
            robot = M.Simulado([0.] * 6)
            threading.Thread(target=lambda: M.bucle(robot, carpeta, 168., entrada=lambda *_: 'si'), daemon=True).start()
            hilo.join(400)
            self.assertEqual(res.get('r'), 'ok')
            filas = [json.loads(l) for l in (carpeta / M.RESULTADOS).read_text().splitlines()]
            self.assertEqual([f['id'].rsplit('_', 1)[-1] for f in filas][-7:], ['aprox', 'bajar', 'agarrar', 'recipiente', 'soltar', 'salir', 'volver'])
            self.assertTrue(all(f['resultado'] in ('llegada', 'leido') for f in filas))
            self.assertEqual([round(v, 3) for v in robot.q], RR.Q_ESPERA)


    def test_automatico_se_detiene_ante_un_no(self):
        with tempfile.TemporaryDirectory() as d:
            for n in ('perfil.yaml', 'cinta_base.yaml', 'camara_robot.yaml', 'recuadro_cw.yaml'):
                shutil.copy(SESION / n, d)
            carpeta, res = Path(d), {}
            hilo = threading.Thread(target=lambda: res.update(r=C.ciclo(carpeta, carpeta / 'perfil.yaml', automatico=True,
                                                                         leer=lambda: ((531., 96., 2.7), 'fija'),
                                                                         imprimir=lambda *_: None)), daemon=True)
            hilo.start()
            respuestas = iter(['si', 'no'])                 # verificación sí, «bajar» no
            threading.Thread(target=lambda: M.bucle(M.Simulado([0.] * 6), carpeta, 168.,
                                                    entrada=lambda *_: next(respuestas, 'no')), daemon=True).start()
            hilo.join(300)
            self.assertEqual(res.get('r'), 'fallo')        # no empieza otra caja sola


if __name__ == '__main__':
    unittest.main()


class AgarreLento(unittest.TestCase):
    """16/12: la bajada a la caja y el agarre van marcados «lento» (la cola usa --velocidad-agarre)."""

    def test_bajar_y_agarrar_lentos(self):
        from irb120_vision import ciclo_demo as C
        q0 = [0., 0., 0., 0., 30., 0.]
        etapas = [{'id': f'x_{n}', 'secuencia': [{'q': [0., 5. * i, 5. * i, 0., 30., 0.]} for i in range(1, 3)]}
                  for n in ('verificar', 'bajar', 'agarrar', 'volver')]
        r = C.preparar_rapido(etapas, q0)
        por = {e['id'].rsplit('_', 1)[-1]: e['secuencia'] for e in r}
        bajar = [s for s in por['bajar'] if 'q' in s]
        self.assertTrue(bajar[-1].get('lento'))          # el tramo que llega a la caja, lento
        if len(bajar) > 1:
            self.assertFalse(bajar[0].get('lento'))      # el de por el aire (si aligerar no lo unió), a la normal
        for n in ('verificar', 'agarrar', 'volver'):
            self.assertFalse(any(s.get('lento') for s in por[n]), n)

    def test_cola_usa_velocidad_agarre(self):
        from irb120_vision import mover_cola as M
        sim = M.Simulado([1.] * 6)
        sim.mover([0.] * 6, lento=True)
        self.assertEqual(sim.q, [0.] * 6)
