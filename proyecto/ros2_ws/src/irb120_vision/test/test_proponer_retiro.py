"""Propuestas de retiro para la cola (proponer_retiro): ids, z_min, etapas y comparación con p3_z320 del 12/12."""
import json
import tempfile
import unittest
from unittest.mock import patch
from unittest import mock
from pathlib import Path

from irb120_vision import mover_cola as M
from irb120_vision import pose_caja as PC
from irb120_vision import proponer_retiro as P

# Agarre del 12/12 (sesion_cw/perfil.yaml) con inclinación 30° y agarre «radial» como p3_z320
CFG = PC.ConfigAgarre(inclinaciones_deg=(30,), desfase_dedos_mm=(-0.03, 1.71), inclinar_sobre_dedos=False)
CFG_PERFIL = PC.ConfigAgarre(inclinaciones_deg=(0, 15, 30, 35, 45), desfase_dedos_mm=(-0.03, 1.71),
                             inclinar_sobre_dedos=True)
Q_PREVIA = [11.022, 27.026, -39.677, 0.076, 72.612, 55.053]     # un paso de p3_aprox
# 15/12: el perfil real pasó a 75° y a la caja de 90 mm de alto; estas pruebas fijan la configuración vieja (cubo de 50 mm,
# inclinaciones 0-45°) con un perfil de prueba explícito.
_PERFIL_VIEJO = Path(tempfile.mkdtemp()) / 'perfil.yaml'
_PERFIL_VIEJO.write_text('agarre:\n  inclinaciones_deg: [0, 15, 30, 35, 45]\n  desfase_dedos_mm: [-0.03, 1.71]\n  inclinar_sobre_dedos: true\n',
                         encoding='utf-8')


def _main(argv):
    # 15/12 noche: estas cajas usan la pinza casi vertical del 12/12, que no alcanza el viaje alto (z_viaje_mm) de la celda de hoy;
    # el viaje alto se prueba en test_ciclo_demo
    celda = P.cargar_celda()
    (celda.get('recipiente') or {}).pop('z_viaje_mm', None)
    with patch.object(P, 'cargar_celda', lambda *a, **k: celda):
        return P.main(list(argv) if '--perfil' in argv else [*argv, '--perfil', str(_PERFIL_VIEJO)])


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
        celda['recipiente'] = {}                      # sin recipiente: termina arriba con la caja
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
        main = _main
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


CELDA_PINZA = {'pinza': {'senal': 'DO7', 'valor_cerrar': 1}, 'posturas': {'dejar': None, 'fuera_de_zona': None}}
CAJA = (532.5, 93.2, -15.)


def _ultima_q(p):
    return [s['q'] for s in p['secuencia'] if 'q' in s][-1]


class InclinacionComun(unittest.TestCase):
    """15/12: verificación (60 mm) y agarre (25 mm) elegían inclinaciones distintas (30° y 15°): salto de 32° rechazado."""

    def test_caja_del_15_12_misma_inclinacion_y_salto_valido(self):
        inc, q_verif, q_aprox, giro = P._comun(*CAJA, cfg=CFG_PERFIL, celda=CELDA_PINZA, aprox_mm=25.)
        self.assertEqual(P.inclinacion_comun(*CAJA, cfg=CFG_PERFIL, celda=CELDA_PINZA, aprox_mm=25.), (inc, q_verif, q_aprox))
        cfg = PC.ConfigAgarre(**{**CFG_PERFIL.__dict__, 'inclinaciones_deg': (inc,)})
        # como main: verificación y agarre con el giro que eligió _comun (el de menor recorrido)
        verif = P.proponer(*CAJA, cfg=cfg, celda=CELDA_PINZA, aprox_mm=60., sello='V', avisos=[], giro_tcp=giro)[0]
        agarre = P.proponer(*CAJA, cfg=cfg, celda=CELDA_PINZA, aprox_mm=25., sello='V', avisos=[], giro_tcp=giro)
        self.assertEqual(_ultima_q(verif), q_verif)
        self.assertIsNone(M.validar(_ultima_q(agarre[0]), _ultima_q(verif)))   # con q_previa = q_verif (lo que valida inclinacion_comun)
        self.assertIsNone(M.validar(q_aprox, q_verif))
        for p in (verif, agarre[0]):
            self.assertAlmostEqual(M.fk_punta(_ultima_q(p), 168.)[1], inc, delta=0.3)

    def test_por_separado_el_caso_malo_existia(self):
        # sin inclinación común, cada orden elige la suya (la causa del rechazo): 60 mm → 30°, 25 mm → 15°
        def inc(aprox):
            p = P.proponer(*CAJA, cfg=CFG_PERFIL, celda=CELDA_PINZA, aprox_mm=aprox, sello='V', avisos=[])
            return round(M.fk_punta(_ultima_q(p[0]), 168.)[1])
        self.assertNotEqual(inc(60.), inc(25.))

    def test_no_depende_de_la_postura_del_usuario_y_se_respeta_la_inclinacion_dada(self):
        self.assertEqual(P.inclinacion_comun(*CAJA, cfg=CFG_PERFIL, celda=CELDA_PINZA, aprox_mm=25.)[0],
                         P.inclinacion_comun(*CAJA, cfg=CFG_PERFIL, celda=CELDA_PINZA, aprox_mm=25., q_previa=[90, 0, 0, 0, 0, 0])[0])
        cfg1 = PC.ConfigAgarre(**{**CFG_PERFIL.__dict__, 'inclinaciones_deg': (45,)})
        self.assertEqual(P.inclinacion_comun(*CAJA, cfg=cfg1, celda=CELDA_PINZA, aprox_mm=25.)[0], 45)

    def test_ninguna_sirve_da_error_claro(self):
        with self.assertRaises(P.ErrorPropuesta) as cm:
            P.inclinacion_comun(900., 0., 0., cfg=CFG_PERFIL, celda=CELDA_PINZA, aprox_mm=25.)
        self.assertIn('ninguna inclinación sirve', str(cm.exception))

    def test_barrido_siempre_salto_valido_y_mismo_giro(self):
        resueltos = 0
        for x in (490., 520., 550.):
            for y in (40., 85., 130.):
                for yaw in range(-45, 45, 9):
                    try:
                        inc, qv, qa, giro = P._comun(x, y, float(yaw), cfg=CFG_PERFIL, celda=CELDA_PINZA, aprox_mm=25.)
                    except P.ErrorPropuesta:
                        continue
                    resueltos += 1
                    self.assertIsNone(M.validar(qa, qv), (x, y, yaw))
                    cfg = PC.ConfigAgarre(**{**CFG_PERFIL.__dict__, 'inclinaciones_deg': (inc,)})
                    kw = dict(cfg=cfg, celda=CELDA_PINZA, sello='B', avisos=[], giro_tcp=giro)   # como main: el agarre parte de q_verif
                    p60 = P.proponer(x, y, float(yaw), aprox_mm=60., **kw)[0]
                    p25 = P.proponer(x, y, float(yaw), aprox_mm=25., q_ref=qv, **kw)[0]
                    self.assertIsNone(M.validar(_ultima_q(p25), _ultima_q(p60)), (x, y, yaw))
        self.assertGreater(resueltos, 20)

    def test_main_da_la_misma_inclinacion_y_giro_en_las_dos_ordenes(self):
        import contextlib
        import io
        salida = []
        for extra in (['--aprox-mm', '60', '--solo-aprox'], ['--aprox-mm', '25']):
            err = io.StringIO()
            with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(_main(['--x', '532.5', '--y', '93.2', '--yaw', '-15', *extra]), 0)
            salida.append(next(l for l in err.getvalue().splitlines() if l.startswith('inclinación común')))
        self.assertEqual(salida[0], salida[1])


class Partida(unittest.TestCase):
    def test_encadenada(self):
        props = proponer(celda=CELDA_PINZA)
        self.assertEqual(props[0]['partida'], Q_PREVIA)
        ultima = Q_PREVIA
        for p in props:
            self.assertEqual(p['partida'], P._redondear(ultima), p['id'])
            ultima = ([s['q'] for s in p['secuencia'] if 'q' in s] or [ultima])[-1]
        cerrar = next(p for p in props if p['id'].endswith('_cerrar'))
        self.assertEqual(cerrar['partida'], P._redondear(_ultima_q(props[props.index(cerrar) - 1])))
        self.assertTrue(all(len(p['partida']) == 6 for p in props))

    def test_sin_previa_solo_falta_en_la_primera(self):
        props = proponer(q_previa=None)
        self.assertNotIn('partida', props[0])
        self.assertTrue(all('partida' in p for p in props[1:]))

    def test_anteponer_traslado_fija_la_partida(self):
        props = P.proponer(532.9, 93.3, -15., aprox_mm=60., cfg=_cfg_traslado(), celda={})
        P.anteponer_traslado(props, [0, 0, 0, 0, 0, 0], piso=385.)
        self.assertEqual(props[0]['partida'], [0.] * 6)

    def test_desde_y_q_previa_juntos_es_error(self):
        import contextlib
        import io
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            r = _main(['--x', '532.9', '--y', '93.3', '--yaw', '-15', '--desde', *['0'] * 6, '--q-previa', *['0'] * 6])
        self.assertEqual(r, 1)
        self.assertIn('incompatibles', err.getvalue())


class DesdeUltima(unittest.TestCase):
    def _archivo(self, filas):
        ruta = Path(tempfile.mkdtemp()) / 'cola_resultados.jsonl'
        ruta.write_text('\n'.join(json.dumps(f) for f in filas) + '\n', encoding='utf-8')
        return ruta

    Q1, Q2 = [1., 2., 3., 4., 5., 6.], [10.1234, 20., -30., 0., 45., 7.]

    def test_secuencia_usa_el_ultimo_hecho_con_ejes(self):
        ruta = self._archivo([
            {'fecha': 'f1', 'id': 'a', 'resultado': 'llegada', 'ejes': self.Q1},
            {'fecha': 'f2', 'id': 'b', 'resultado': 'llegada', 'hechos': [
                {'paso': 1, 'ejes': self.Q1}, {'paso': 2, 'ejes': self.Q2}, {'paso': 3, 'pinza': {}, 'leido': 1}]},
            {'fecha': 'f3', 'id': 'c', 'resultado': 'no_confirmada', 'respuesta': 'no'}])
        self.assertEqual(P.ultima_postura(ruta), ('f2', 'b', [10.123, 20., -30., 0., 45., 7.]))

    def test_error_usa_la_postura_medida_y_nunca_una_mas_vieja(self):
        fila = {'fecha': 'f', 'id': 'e', 'resultado': 'error', 'paso': 2, 'motivo': 'no llegó', 'hechos': [{'paso': 1, 'ejes': self.Q2}]}
        self.assertEqual(P.ultima_postura(self._archivo([{**fila, 'ejes': self.Q1}]))[2], P._redondear(self.Q1))
        previa = {'fecha': 'f0', 'id': 'a', 'resultado': 'llegada', 'ejes': self.Q1}
        for mala in (fila, {'id': 'm', 'resultado': 'error', 'motivo': 'red'}, {'id': 'i', 'resultado': 'interrumpida'}):
            with self.assertRaises(P.ErrorPropuesta):
                P.ultima_postura(self._archivo([previa, mala]))

    def test_mover_y_leido(self):
        ruta = self._archivo([{'fecha': 'f1', 'id': 'a', 'resultado': 'llegada', 'ejes': self.Q1},
                              {'fecha': 'f2', 'id': 'l', 'resultado': 'leido', 'ejes': self.Q2, 'punta': [0, 0, 0]}])
        self.assertEqual(P.ultima_postura(ruta)[1], 'l')

    def test_sin_datos_o_con_error_sin_postura(self):
        with self.assertRaises(P.ErrorPropuesta):
            P.ultima_postura(self._archivo([{'fecha': 'f', 'id': 'r', 'resultado': 'rechazada', 'motivo': 'x'}]))
        with self.assertRaises(P.ErrorPropuesta):
            P.ultima_postura(Path(tempfile.mkdtemp()) / 'no_existe.jsonl')
        con_error = self._archivo([{'fecha': 'f1', 'id': 'a', 'resultado': 'llegada', 'ejes': self.Q1},
                                   {'fecha': 'f2', 'id': 'e', 'resultado': 'error', 'paso': 1, 'motivo': 'x', 'hechos': []}])
        with self.assertRaises(P.ErrorPropuesta):      # lo último que se movió no deja postura conocida
            P.ultima_postura(con_error)

    def test_main_usa_la_ultima_como_q_previa_y_como_partida(self):
        import contextlib
        import io
        ruta = self._archivo([{'fecha': 'f', 'id': 'a', 'resultado': 'llegada', 'ejes': Q_PREVIA}])
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            r = _main(['--x', '513.5', '--y', '101.3', '--yaw', '-44', '--desde-ultima', '--resultados', str(ruta),
                        '--inclinacion', '30', '--solo-aprox'])
        self.assertEqual(r, 0, err.getvalue())
        self.assertIn('--desde-ultima', err.getvalue())
        self.assertEqual(json.loads(out.getvalue().splitlines()[0])['partida'], Q_PREVIA)

    def test_en_alto_hace_de_desde_y_parte_el_traslado(self):
        import contextlib
        import io
        q0 = [-0.789, 0.151, -1.289, 3.086, -0.2, -1.11]           # leído el 13/12 «en cero»
        out, ruta = io.StringIO(), self._archivo([{'fecha': 'f', 'id': 'l', 'resultado': 'leido', 'ejes': q0}])
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(_main(['--x', '532.5', '--y', '93.2', '--yaw', '-15', '--aprox-mm', '60', '--solo-aprox',
                                     '--desde-ultima', '--resultados', str(ruta)]), 0)
        p = json.loads(out.getvalue().splitlines()[0])
        self.assertEqual(p['partida'], q0)
        self.assertGreater(len([s for s in p['secuencia'] if 'q' in s]), 1)   # partido en tramos (15/12: menos, la muñeca gira menos)

    def test_no_abre_la_pinza_si_la_cola_la_dejo_cerrada(self):
        import contextlib
        import io
        cerrada = [{'id': 'c', 'resultado': 'llegada', 'hechos': [{'paso': 1, 'pinza': {'senal': 'DO7', 'valor': 1}, 'leido': 1}]},
                   {'id': 's', 'resultado': 'llegada', 'hechos': [{'paso': 1, 'ejes': Q_PREVIA}]}]
        ruta, err = self._archivo(cerrada), io.StringIO()
        orden = ['--x', '513.5', '--y', '101.3', '--yaw', '-44', '--inclinacion', '30', '--desde-ultima', '--resultados', str(ruta)]
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(err):
            self.assertEqual(_main(orden), 1)
            self.assertEqual(_main(orden + ['--pinza-vacia']), 0)
        self.assertIn('CERRADA', err.getvalue())

    def test_incompatible_con_desde_y_q_previa(self):
        import contextlib
        import io
        for otro in (['--desde', *['0'] * 6], ['--q-previa', *['0'] * 6]):
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                r = _main(['--x', '513.5', '--y', '101.3', '--yaw', '-44', '--desde-ultima', *otro])
            self.assertEqual(r, 1)
            self.assertIn('incompatible', err.getvalue())


class Devolver(unittest.TestCase):
    def _props(self, **kw):
        return proponer(celda=CELDA_PINZA, devolver=True, **kw)

    def test_orden_exacto(self):
        ids = [p['id'].split('_', 2)[2] for p in self._props()]
        self.assertEqual(ids[-6:], ['bajar10', 'cerrar', 'subir', 'devolver', 'soltar', 'subir_vacia'])

    def test_sin_dejar_ni_avisos_pendiente(self):
        avisos = []
        ids = ' '.join(p['id'] for p in self._props(avisos=avisos))
        self.assertNotIn('_dejar', ids)
        self.assertNotIn('fuera_de_zona', ids)
        self.assertFalse(any('PENDIENTE' in a for a in avisos))
        celda = {'pinza': {'senal': 'DO7', 'valor_cerrar': 1}, 'posturas': {'dejar': [40, 20, -10, 0, 50, 0], 'fuera_de_zona': [0, 20, -10, 0, 50, 0]}}
        ids = ' '.join(p['id'] for p in proponer(celda=celda, devolver=True))
        self.assertNotIn('_dejar', ids)

    def test_la_pinza_solo_se_abre_abajo(self):
        props = self._props()
        i_cerrar = next(i for i, p in enumerate(props) if p['id'].endswith('_cerrar'))
        abren = [p['id'] for p in props[i_cerrar:] for s in p['secuencia'] if s.get('pinza', {}).get('valor') == 0]
        self.assertEqual(len(abren), 1)
        self.assertTrue(abren[0].endswith('_soltar'))
        soltar = props[-2]
        self.assertEqual(soltar['secuencia'], [{'pinza': {'senal': 'DO7', 'valor': 0}, 'pausa_s': 1.}])
        self.assertEqual(soltar['z_min'], 0)
        self.assertEqual(soltar['partida'], props[-3]['secuencia'][-1]['q'])

    def test_alturas_y_pasos(self):
        props = self._props()
        z = lambda q: M.fk_punta(q, 168.)[0][2]
        z_agarre = z(props[-6]['secuencia'][0]['q'])               # última bajada
        z_seg = z(_ultima_q(props[-4]))                            # fin de subir
        dev, vacia = props[-3], props[-1]
        zs = [z_seg] + [z(s['q']) for s in dev['secuencia']]
        self.assertAlmostEqual(zs[-1], z_agarre + 2., delta=0.3)
        self.assertTrue(all(0 < a - b <= 20.5 for a, b in zip(zs, zs[1:])), zs)
        zs = [zs[-1]] + [z(s['q']) for s in vacia['secuencia']]
        self.assertAlmostEqual(zs[-1], z_seg, delta=0.3)
        self.assertTrue(all(0 < b - a <= 20.5 for a, b in zip(zs, zs[1:])), zs)
        self.assertEqual(dev['partida'], P._redondear(_ultima_q(props[-4])))
        # misma orientación: la inclinación no cambia
        incs = {round(M.fk_punta(s['q'], 168.)[1], 1) for p in (dev, vacia) for s in p['secuencia']}
        self.assertEqual(len(incs), 1)

    def test_soltar_mm_configurable(self):
        z = lambda q: M.fk_punta(q, 168.)[0][2]
        props = self._props(soltar_mm=5.)
        self.assertAlmostEqual(z(_ultima_q(props[-3])), z(props[-6]['secuencia'][0]['q']) + 5., delta=0.3)

    def test_sin_senal_es_error(self):
        with self.assertRaises(P.ErrorPropuesta):
            proponer(senal=None, cerrar_con=None, devolver=True)

    def test_con_solo_aprox_es_error_en_main(self):
        import contextlib
        import io
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            r = _main(['--x', '513.5', '--y', '101.3', '--yaw', '-44', '--devolver', '--solo-aprox'])
        self.assertEqual(r, 1)
        self.assertIn('--solo-aprox', err.getvalue())

    def test_recorrido_completo_con_el_robot_simulado(self):
        d = Path(tempfile.mkdtemp())
        r = M.Simulado(Q_PREVIA)
        dormir, M.time.sleep = M.time.sleep, lambda _: None
        try:
            props = self._props()
            for p in props:
                if 'partida' in p:
                    self.assertEqual(p['partida'], P._redondear(r.joints()[0]), p['id'])
                fila = M.ejecutar_secuencia(r, p, d / 't.csv', d / 'r.jsonl', 168., lambda _: 'si')
                self.assertEqual(fila['resultado'], 'llegada', p['id'])
        finally:
            M.time.sleep = dormir
        self.assertEqual(props[-1]['id'].split('_', 2)[2], 'subir_vacia')


def _cfg_traslado():
    from irb120_vision import pose_caja as PC
    return PC.ConfigAgarre(**{**PC.ConfigAgarre().__dict__, 'inclinaciones_deg': (30.,)})


if __name__ == '__main__':
    unittest.main()


class MenorRecorrido(unittest.TestCase):
    """15/12 (mesa): con la caja en X 552 Y 101,5 yaw −1,2 el primer giro equivalente giraba la muñeca ~174° (J4 −104°, J6 −70°);
    el de 180° entra igual y la gira ~6°. Se elige el de menor recorrido desde el reposo entre los de la misma entrada."""

    def test_caja_de_la_mesa_elige_el_giro_que_menos_mueve(self):
        cfg = PC.ConfigAgarre(**{**CFG_PERFIL.__dict__, 'inclinaciones_deg': (75.,)})
        inc, q_verif, _, giro = P._comun(552., 101.5, -1.2, cfg=cfg, celda=CELDA_PINZA, aprox_mm=25., z_cinta=295., z_tapa=385.)
        self.assertAlmostEqual(abs(P._dif360(giro, 178.8)), 0., delta=0.5)
        self.assertLess(abs(q_verif[3] + q_verif[5]), 20.)                    # giro visible de la muñeca (J4 + J6) pequeño
        self.assertLess(P._recorrido(q_verif), 215.)

    def test_elige_entre_la_misma_entrada(self):
        a = (75., [0, 0, 0, 100., 20., -70.], None, 0.)
        b = (75., [0, 0, 0, 70., -20., -70.], None, 180.)
        with mock.patch.object(P, '_entrada_deg', side_effect=[3., 4.]):
            self.assertIs(P._menor_recorrido([a, b], 500., 100.), b)
        with mock.patch.object(P, '_entrada_deg', side_effect=[3., 60.]):   # b entraría de costado: no se elige aunque mueva menos
            self.assertIs(P._menor_recorrido([a, b], 500., 100.), a)
