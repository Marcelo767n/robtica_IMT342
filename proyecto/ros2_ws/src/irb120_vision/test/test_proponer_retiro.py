"""Propuestas de retiro para la cola (proponer_retiro): ids, z_min, etapas y comparación con p3_z320 del 12/12."""
import json
import tempfile
import unittest
from pathlib import Path

from irb120_vision import mover_cola as M
from irb120_vision import pose_caja as PC
from irb120_vision import proponer_retiro as P

# Agarre del 12/12 (sesion_cw/perfil.yaml) con inclinación 30° y agarre «radial» como p3_z320
CFG = PC.ConfigAgarre(inclinaciones_deg=(30,), desfase_dedos_mm=(-0.03, 1.71), inclinar_sobre_dedos=False)
CFG_PERFIL = PC.ConfigAgarre(inclinaciones_deg=(0, 15, 30, 35, 45), desfase_dedos_mm=(-0.03, 1.71),
                             inclinar_sobre_dedos=True)
Q_PREVIA = [11.022, 27.026, -39.677, 0.076, 72.612, 55.053]     # un paso de p3_aprox
CELDA = {'pinza': {'senal': None, 'valor_cerrar': 1}, 'posturas': {'dejar': None, 'fuera_de_zona': None}}


def proponer(**kw):
    base = dict(cfg=CFG, celda=CELDA, q_previa=Q_PREVIA, senal='DO7', cerrar_con=1, sello='T1', avisos=[])
    base.update(kw)
    return P.proponer(513.5, 101.3, -44., **base)


class Propuestas(unittest.TestCase):
    def test_ids_unicos_y_etapas(self):
        props = proponer()
        ids = [p['id'] for p in props]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertTrue(all(i.startswith('ret_T1_') for i in ids))
        self.assertEqual(ids[0], 'ret_T1_aprox')
        self.assertEqual(sum('_bajar' in i for i in ids), 10)       # 50 mm / 5 mm
        self.assertEqual(ids[-2:], ['ret_T1_cerrar', 'ret_T1_subir'])

    def test_z_min_es_el_minimo_de_los_tramos(self):
        props = proponer()
        previo = Q_PREVIA
        for p in props:
            zs = []
            for paso in p['secuencia']:
                if 'q' in paso:
                    zs.append(M.tramo_z_min(previo, paso['q'], 168.))
                    previo = paso['q']
            if zs:
                self.assertEqual(p['z_min'], int(min(zs) // 1), p['id'])
                self.assertLessEqual(p['z_min'], min(zs))
            else:
                self.assertEqual(p['z_min'], 0)

    def test_sin_dejar_ni_fuera_no_hay_etapa_y_se_avisa(self):
        avisos = []
        props = proponer(avisos=avisos)
        ids = ' '.join(p['id'] for p in props)
        self.assertNotIn('dejar', ids)
        self.assertNotIn('fuera_de_zona', ids)
        self.assertTrue(any('PENDIENTE: postura dejar' in a for a in avisos))

    def test_con_dejar_y_fuera_se_generan_con_saltos_validos(self):
        celda = {'pinza': {}, 'posturas': {'dejar': [40, 20, -10, 0, 50, 0], 'fuera_de_zona': [0, 20, -10, 0, 50, 0]}}
        props = proponer(celda=celda)
        d = next(p for p in props if p['id'].endswith('_dejar'))
        self.assertEqual(d['secuencia'][-1]['pinza'], {'senal': 'DO7', 'valor': 0})   # abre al dejar
        self.assertEqual(d['secuencia'][-2]['q'], [40, 20, -10, 0, 50, 0])
        previo = next(p for p in props if p['id'].endswith('_subir'))['secuencia'][-1]['q']
        for p in props[props.index(d):]:
            for paso in p['secuencia']:
                if 'q' in paso:
                    self.assertIsNone(M.validar(paso['q'], previo))
                    previo = paso['q']
        self.assertTrue(props[-1]['id'].endswith('_fuera_de_zona'))

    def test_sin_senal_se_omiten_los_pasos_de_pinza(self):
        avisos = []
        props = proponer(senal=None, cerrar_con=None, avisos=avisos)
        self.assertFalse(any('pinza' in paso for p in props for paso in p['secuencia']))
        self.assertFalse(any(p['id'].endswith('_cerrar') for p in props))
        self.assertTrue(any('sin señal' in a for a in avisos))

    def test_pinza_abre_antes_de_la_aproximacion(self):
        paso = proponer()[0]['secuencia'][0]
        self.assertEqual(paso['pinza'], {'senal': 'DO7', 'valor': 0})

    def test_reproduce_p3_z320_del_12_12(self):
        # p3_z320 (caja a X=513,5 Y=101,3, girada −44°, equivalente 136°): la última bajada
        props = proponer()
        q = next(p for p in props if p['id'].endswith('_bajar10'))['secuencia'][0]['q']
        real = [11.022, 19.927, -7.084, 0.099, 47.118, 55.008]
        for a, b in zip(q, real):
            self.assertAlmostEqual(a, b, delta=0.2)
        punta, inc = M.fk_punta(q, 168.)
        self.assertAlmostEqual(inc, 30., delta=0.3)

    def test_rechaza_si_la_ik_falla(self):
        with self.assertRaises(P.ErrorPropuesta):
            P.proponer(900., 0., 0., cfg=CFG, celda=CELDA, senal='DO7', cerrar_con=1)

    def test_rechaza_salto_desde_la_previa(self):
        with self.assertRaises(P.ErrorPropuesta):
            proponer(q_previa=[-90, 0, 0, 0, 0, 0])

    def test_rechaza_si_baja_de_cinta_mas_margen(self):
        with self.assertRaises(P.ErrorPropuesta):      # el agarre quedaría a Z=320 y el piso es 295+60
            proponer(margen_cinta=60.)

    def test_con_el_perfil_del_12_12_tambien_propone(self):
        props = P.proponer(500.4, 107.5, 3., cfg=CFG_PERFIL, celda=CELDA, senal='DO7', cerrar_con=1, sello='T2',
                           q_previa=None, avisos=[])
        self.assertGreater(len(props), 12)

    def test_escribir_agrega_y_rechaza_ids_repetidos(self):
        ruta = Path(tempfile.mkdtemp()) / 'cola.jsonl'
        props = proponer()
        P.escribir(ruta, props)
        filas = [json.loads(l) for l in ruta.read_text(encoding='utf-8').splitlines()]
        self.assertEqual([f['id'] for f in filas], [p['id'] for p in props])
        with self.assertRaises(P.ErrorPropuesta):
            P.escribir(ruta, props)
        self.assertEqual(len(ruta.read_text(encoding='utf-8').splitlines()), len(props))

    def test_las_propuestas_son_aceptadas_por_mover_cola(self):
        d = Path(tempfile.mkdtemp())
        r = M.Simulado(Q_PREVIA)
        dormir, M.time.sleep = M.time.sleep, lambda _: None
        try:
            for p in proponer()[:4]:
                fila = M.ejecutar_secuencia(r, p, d / 't.csv', d / 'r.jsonl', 168., lambda _: 'si')
                self.assertEqual(fila['resultado'], 'llegada', p['id'])
        finally:
            M.time.sleep = dormir




class TestTraslado(unittest.TestCase):
    """13/12: traslado desde la posición inicial (todo en 0) hasta la aproximación, en tramos <= 25°."""

    def test_desde_cero(self):
        from irb120_vision import mover_cola as M
        from irb120_vision.proponer_retiro import anteponer_traslado, proponer
        props = proponer(532.9, 93.3, -15., aprox_mm=60., cfg=_cfg_traslado(), celda={})
        n = anteponer_traslado(props, [0, 0, 0, 0, 0, 0], piso=385.)
        self.assertGreaterEqual(n, 4)
        qs = [p['q'] for p in props[0]['secuencia'] if 'q' in p]
        q = [0.] * 6
        for qi in qs:
            self.assertIsNone(M.validar(qi, q))
            q = qi
        self.assertGreaterEqual(props[0]['z_min'], 380)

    def test_piso(self):
        from irb120_vision.proponer_retiro import ErrorPropuesta, anteponer_traslado, proponer
        props = proponer(532.9, 93.3, -15., aprox_mm=60., cfg=_cfg_traslado(), celda={})
        with self.assertRaises(ErrorPropuesta):
            anteponer_traslado(props, [0, 0, 0, 0, 0, 0], piso=700.)


class TestCeldaReal(unittest.TestCase):
    """15/12: el YAML real no se encontraba y el agarre salía sin pasos de pinza."""

    def test_encuentra_el_yaml_y_la_pinza(self):
        from irb120_vision.proponer_retiro import cargar_celda
        c = cargar_celda()
        self.assertEqual((c['pinza']['senal'], c['pinza']['valor_cerrar']), ('DO7', 1))

    def test_yaml_ausente_se_rechaza(self):
        from irb120_vision.proponer_retiro import ErrorPropuesta, cargar_celda
        with self.assertRaises(ErrorPropuesta):
            cargar_celda('/no/existe.yaml')

    def test_abre_antes_cierra_abajo_y_no_se_va_con_la_caja(self):
        from irb120_vision.proponer_retiro import cargar_celda, proponer
        celda = cargar_celda()
        celda['posturas'] = {'dejar': None, 'fuera_de_zona': [0, 0, 0, 0, 30, 0]}
        props = proponer(532.9, 93.3, -15., cfg=_cfg_traslado(), celda=celda)
        self.assertEqual(props[0]['secuencia'][0]['pinza'], {'senal': 'DO7', 'valor': 0})
        etapas = [p['id'].split('_')[-1] for p in props]
        self.assertEqual(etapas[-2:], ['cerrar', 'subir'])
        self.assertEqual(props[-2]['secuencia'][0]['pinza'], {'senal': 'DO7', 'valor': 1})


class TestSoloAprox(unittest.TestCase):
    def test_solo_escribe_la_aproximacion(self):
        import json
        import tempfile
        from pathlib import Path
        from irb120_vision.proponer_retiro import main
        base = ['--x', '532.9', '--y', '93.3', '--yaw', '-15', '--aprox-mm', '60', '--inclinacion', '30',
                '--desde', '0', '0', '0', '0', '0', '0']
        with tempfile.TemporaryDirectory() as d:
            uno, todo = Path(d) / 'uno.jsonl', Path(d) / 'todo.jsonl'
            self.assertEqual(main([*base, '--solo-aprox', '--escribir', str(uno)]), 0)
            self.assertEqual(main([*base, '--escribir', str(todo)]), 0)
            ids = [json.loads(x)['id'] for x in uno.read_text().splitlines()]
            self.assertEqual(len(ids), 1)
            self.assertTrue(ids[0].endswith('_aprox'))
            self.assertGreater(len(todo.read_text().splitlines()), 10)


def _cfg_traslado():
    from irb120_vision import pose_caja as PC
    return PC.ConfigAgarre(**{**PC.ConfigAgarre().__dict__, 'inclinaciones_deg': (30.,)})


if __name__ == '__main__':
    unittest.main()
