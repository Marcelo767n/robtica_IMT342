"""15/12: ciclo automático rápido: menos paradas, velocidad por el aire, pinza leída de verdad y arranque solo desde el reposo."""
import json
import tempfile
import threading
import unittest
from pathlib import Path

from irb120_vision import ciclo_demo as C
from irb120_vision import mover_cola as M
from irb120_vision import ruta_recipiente as RR
from irb120_vision.proponer_retiro import ultima_pinza

LEV = [17.624, 5.641, 21.778, 50.552, -18.406, -45.208]        # caja levantada en la mesa el 15/12 19:52 (punta a Z 420)
REC = {'punta_mm': [143.3, -494.2, 251.8], 'alto_sobre_mm': 180, 'z_viaje_mm': 560}
ABRIR = {'pinza': {'senal': 'DO7', 'valor': 0}, 'pausa_s': 1.}


def punta(q):
    return M.fk_punta(q, 168.)[0]


class Rapido(unittest.TestCase):
    def setUp(self):
        props = RR.proponer_punto(LEV, REC, z_cinta=295., pinza_abrir=ABRIR, prefijo='ret_1')
        self.n0 = sum('q' in s for p in props for s in p['secuencia'])
        self.et = C.preparar_rapido(C.agrupar(props), LEV)

    def test_menos_ordenes_y_nunca_de_lado_por_debajo_del_viaje(self):
        self.assertLess(sum('q' in s for e in self.et for s in e['secuencia']), self.n0 / 2)
        prev = LEV
        for e in self.et:
            for s in e['secuencia']:
                if 'q' not in s:
                    continue
                self.assertIsNone(M.validar(s['q'], prev))
                self.assertGreaterEqual(M.tramo_z_min(prev, s['q'], 168.), e['z_min'])
                for k in range(21):                     # todo el recorrido real (MoveAbsJ), no solo los extremos
                    p = punta([a + (b - a) * k / 20 for a, b in zip(prev, s['q'])])
                    if p[2] < 550:
                        self.assertLess(min(abs(p[0] - x) + abs(p[1] - y) for x, y in (punta(LEV)[:2], REC['punta_mm'][:2])), 10.)
                prev = s['q']

    def test_lento_al_entrar_y_salir_del_recipiente(self):
        rec = next(e for e in self.et if e['id'].endswith('recipiente'))['secuencia']
        salir = next(e for e in self.et if e['id'].endswith('salir'))['secuencia']
        self.assertFalse(rec[-1]['libre'])
        self.assertFalse(salir[0]['libre'])
        self.assertTrue(rec[0]['libre'] and salir[-1]['libre'])

    def test_la_pinza_no_se_quita(self):
        self.assertEqual([s['pinza']['valor'] for e in self.et for s in e['secuencia'] if 'pinza' in s], [0])


class Inicio(unittest.TestCase):
    def _cola(self, q, do7=0):
        d = Path(tempfile.mkdtemp())
        r = M.Simulado(q)
        r.do7 = do7
        threading.Thread(target=M.bucle, args=(r, d, 168.), kwargs={'entrada': lambda _: 'si', 'periodo': .05}, daemon=True).start()
        return d

    def test_en_el_reposo_empieza_y_fuera_no(self):
        self.assertEqual(C.revisar_inicio(self._cola([0.] * 6)), '')
        d = self._cola([-18.24, 1.8, 25.1, 50.5, -18.4, -45.2])
        dichos = []
        self.assertEqual(C.ciclo(d, d / 'perfil.yaml', automatico=True, imprimir=dichos.append), 'fallo')
        self.assertTrue(any('NO está en el reposo' in t for t in dichos))
        self.assertEqual(len((d / M.COLA).read_text().splitlines()), 1)      # solo la lectura: ningún movimiento propuesto

    def test_pinza_cerrada_al_empezar(self):
        from unittest.mock import patch
        from irb120_vision import presentacion as P
        for vacia, llega in ((False, False), (True, True)):
            d, pasos = self._cola([0.] * 6, do7=1), []
            with patch.object(C, 'ciclo', lambda *a, **k: pasos.append('ciclo') or 'parado'):
                P.orquestar(d, d / 'perfil.yaml', simulado=True, pinza_vacia=vacia, imprimir=lambda _: None)
            self.assertEqual(pasos, ['ciclo'] if llega else [])
            self.assertEqual(C.pinza_cerrada(d), not llega)

    def test_con_plc_exige_el_selector_de_velocidad(self):
        from unittest.mock import patch
        from irb120_vision import presentacion as P
        from irb120_vision import puente_plc as L
        for sel, llega in ((40, False), (100, True), (None, True)):
            d, pasos = self._cola([0.] * 6), []
            with patch.object(P.M, 'selector_robot', lambda: sel), patch.object(L, 'correr', lambda *a, **k: pasos.append(1)), \
                    patch.object(L, 'plc_simulado', lambda **k: None):
                P.orquestar(d, d / 'perfil.yaml', simulado=True, plc=True, imprimir=lambda _: None)
            self.assertEqual(bool(pasos), llega, sel)

    def test_vale_la_pinza_leida_aunque_el_registro_diga_otra_cosa(self):
        d = self._cola([0.] * 6, do7=0)
        with open(d / M.RESULTADOS, 'a') as f:
            f.write(json.dumps({'id': 'v', 'resultado': 'llegada', 'hechos': [{'paso': 1, 'pinza': {'senal': 'DO7', 'valor': 1}}]}) + '\n')
        self.assertEqual(ultima_pinza(d / M.RESULTADOS, 'DO7'), 1)
        self.assertTrue(C.leer_brazo(d)[0])
        self.assertEqual(ultima_pinza(d / M.RESULTADOS, 'DO7'), 0)


if __name__ == '__main__':
    unittest.main()
