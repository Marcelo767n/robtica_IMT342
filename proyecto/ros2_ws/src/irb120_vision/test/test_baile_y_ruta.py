"""16/12: rutas sin paradas (v6), baile de camino al recipiente y profundidades de las dos bajadas."""
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path

import numpy as np

from irb120_vision import baile as B
from irb120_vision import ciclo_demo as C
from irb120_vision import mover_cola as M
from irb120_vision import ruta_recipiente as RR

AGARRE = [19.5, 12.1, 30.7, 28.5, -30.5, -21.2]                 # caja apartada en X 538 · Y 129, puntas a Z 338
REC = {'punta_mm': [143.3, -494.2, 251.8], 'alto_sobre_mm': 180, 'z_viaje_mm': 620}
PERFIL = Path(__file__).resolve().parents[4] / 'salidas/vision/sesion_cw/perfil.yaml'
ABRIR = {'pinza': {'senal': 'DO7', 'valor': 0}, 'pausa_s': 1.}
CAMARA = (555., 205., 776.)


def etapas():
    cerrar = {'pinza': {'senal': 'DO7', 'valor': 1}, 'pausa_s': 1.}
    rec = RR.proponer_punto(AGARRE, REC, z_cinta=295., pinza_abrir=ABRIR, prefijo='ret_1')
    return C.preparar_rapido(C.agrupar([{'id': 'ret_1_bajar1', 'z_min': 330, 'secuencia': [{'q': AGARRE}]},
                                        {'id': 'ret_1_cerrar', 'z_min': 0, 'secuencia': [cerrar]}, *rec]), AGARRE)


class Baile(unittest.TestCase):
    def setUp(self):
        self.et = etapas()
        self.rec = next(e for e in self.et if e['id'].endswith('recipiente'))

    def test_cada_rutina_vuelve_y_respeta_todo(self):
        for n in B.RUTINAS:
            sec, quien = B.insertar(self.rec['secuencia'], AGARRE, z_cinta=295., z_viaje=620., camara=CAMARA, nombre=n)
            self.assertIsNotNone(sec, quien)
            self.assertEqual(sec[-1]['q'], self.rec['secuencia'][-1]['q'])           # termina donde siempre
            self.assertFalse(any('pinza' in s for s in sec))                         # nunca toca la pinza
            bailes = [i for i, s in enumerate(sec) if s.get('baile')]
            self.assertGreaterEqual(min(M.fk_punta(s['q'], 168.)[0][2] for s in sec[bailes[0] - 1:bailes[-1] + 1]), 590.)
            a = AGARRE
            for s in sec:
                self.assertIsNone(M.validar(s['q'], a))
                self.assertGreaterEqual(M.tramo_z_min(a, s['q'], 168.), self.rec['z_min'])
                a = s['q']

    def test_rechaza_bajar_la_caja_acercarse_a_la_camara_o_inclinarla(self):
        caja = B.caja_en_pinza(AGARRE, 295.)
        sec = B.insertar(self.rec['secuencia'], AGARRE, z_cinta=295., z_viaje=620., nombre='ola')[0]
        c = next(s['q'] for s in reversed(sec) if s.get('baile'))
        piso = B._puntos(c, caja)[0][:, 2].min() - B.BAJA_MAX_MM
        mas = lambda *d: [[a + b for a, b in zip(c, d)]]
        self.assertIn('bajaría', B.revisar(c, mas(0, 20, 0, 0, 0, 0), caja, piso))
        self.assertIn('inclinaría', B.revisar(c, mas(0, 0, 0, 0, 0, 29) + mas(0, 0, 0, 0, 0, 58), caja, -1e9))
        self.assertIn('cámara', B.revisar(c, mas(0, 0, 0, 0, 0, 5), caja, piso, camara=M.fk_punta(c, 168.)[0]))
        self.assertIn('salto', B.revisar(c, mas(40, 0, 0, 0, 0, 0), caja, piso))

    def test_si_no_hay_tiempo_o_lugar_va_directo(self):
        with tempfile.TemporaryDirectory() as d:
            per = PERFIL
            nuevas, texto = C._baile(self.et, AGARRE, 20., d, per, (30., 70., 10.))
            self.assertIn('baila', texto)
            self.assertGreater(sum(len(e['secuencia']) for e in nuevas), sum(len(e['secuencia']) for e in self.et))
            for seg, vel in ((80., (30., 70., 10.)), (20., (3., 5., 2.))):          # tarde, o el selector del FlexPendant muy bajo
                iguales, texto = C._baile(self.et, AGARRE, seg, d, per, vel)
                self.assertIn('sin baile', texto)
                self.assertEqual(iguales, self.et)


class Ruta(unittest.TestCase):
    def test_juntar(self):
        q = {'q': [0.] * 6}
        self.assertEqual(M.juntar([q, q, {'pinza': {}}, q, {**q, 'pausa_s': 1}, q], 12), [[0, 1], [2], [3, 4], [5]])
        self.assertEqual(M.juntar([q] * 5, 2), [[0, 1], [2, 3], [4]])
        self.assertEqual(M.juntar([q] * 3, 1), [[0], [1], [2]])               # v4: como siempre, una orden por punto
        self.assertEqual(M.juntar([{**q, 'registrar': 'p'}, q], 12), [[0], [1]])

    def test_velocidad_y_curva_por_tramo(self):
        visto = []

        class R(M.Simulado):
            velocidad, velocidad_libre, velocidad_agarre, ruta_max = 30, 70, 10, 12

            def mover_ruta(self, puntos):
                visto.append([(v, z) for _, v, z in puntos])
                return super().mover_ruta(puntos)
        sec = [{'q': [5. * k, 0, 0, 0, 0, 0], **e} for k, e in enumerate(({'libre': True}, {}, {'lento': True}), 1)]
        with tempfile.TemporaryDirectory() as d:
            f = M.ejecutar_secuencia(R([0.] * 6), {'id': 'a', 'z_min': 0, 'secuencia': sec}, Path(d) / 't', Path(d) / 'r', 168., lambda _: 'si')
        self.assertEqual((f['resultado'], f['hechos'][-1]['paso']), ('llegada', 3))
        self.assertEqual(visto, [[(70, 20), (30, 8), (10, 2)]])              # llega a la caja frenando


class Profundidad(unittest.TestCase):
    def test_de_la_pedida_a_las_probadas(self):
        for ciclo, sale in (({}, ((37., 32.), (57., 52., 47.))), ({'profundidad_sujetar_mm': 34, 'profundidad_agarre_mm': 52}, ((34., 32.), (52., 47.)))):
            with patch('irb120_vision.perfil.cargar', lambda _: ({'ciclo': ciclo},)):
                self.assertEqual(C.profundidades('x'), sale)


if __name__ == '__main__':
    unittest.main()
