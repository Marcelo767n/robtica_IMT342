"""Cola de movimientos confirmados (mover_cola) y punta de la pinza (toque_robot), sin red."""
import json
import tempfile
import unittest
from pathlib import Path

from irb120_vision import mover_cola as M
from irb120_vision.toque_robot import punta

Q0 = [10, 6, 20.902, 0, 0, 0]


class Fin(Exception):
    pass


def correr(cola, respuestas, q0=Q0, robot=None, previos=None):
    d = Path(tempfile.mkdtemp())
    (d / M.COLA).write_text('\n'.join(json.dumps(x) for x in cola) + '\n', encoding='utf-8')
    if previos:
        (d / M.RESULTADOS).write_text('\n'.join(json.dumps(x) for x in previos) + '\n', encoding='utf-8')
    r = robot or M.Simulado(q0)
    it = iter(respuestas)

    def ent(_):
        try:
            return next(it)
        except StopIteration:
            raise Fin

    dormir = M.time.sleep
    M.time.sleep = lambda _: (_ for _ in ()).throw(Fin)
    try:
        M.bucle(r, d, 168., entrada=ent)
    except Fin:
        pass
    finally:
        M.time.sleep = dormir
    res = [json.loads(l) for l in (d / M.RESULTADOS).read_text(encoding='utf-8').splitlines()] \
        if (d / M.RESULTADOS).exists() else []
    return r, {x['id']: x for x in res}, d


class NoLlega(M.Simulado):
    """Se queda a 2° del destino en J5."""
    def mover(self, q):
        self.q = list(q[:4]) + [q[4] - 2.] + list(q[5:])
        return {'max_error_deg': 2.}


class SinLectura(M.Simulado):
    """Mueve, pero luego no se pueden leer los ejes."""
    def mover(self, q):
        self.q, self.roto = list(q), True
        return {}

    def joints(self):
        if getattr(self, 'roto', False):
            raise OSError('sin RWS')
        return super().joints()


class PinzaFalla(M.Simulado):
    def pinza(self, senal, valor):
        raise RuntimeError('la pinza no confirmó')


class Punta(unittest.TestCase):
    def test_vertical_abajo(self):
        p, inc = punta([400, 0, 500], [0, 0, 1, 0], 168)
        self.assertAlmostEqual(p[2], 332, places=6)
        self.assertAlmostEqual(inc, 0, places=6)

    def test_fk_coincide_con_rws_del_12_12(self):
        # ejes y punta leídos del IRC5 el 12/12 (orden w3)
        p, inc = M.fk_punta([10.2254, 31.0289, -34.851, 0, 78.0543, 0.226534], 168)
        self.assertAlmostEqual(p[0], 493.10, delta=0.5)
        self.assertAlmostEqual(p[2], 380.37, delta=0.5)
        self.assertAlmostEqual(inc, 15.77, delta=0.2)


class Cola(unittest.TestCase):
    def test_solo_mueve_con_si(self):
        r, res, _ = correr([{'id': 'a', 'q': [10, 6, 20.902, 0, 10, 0]}], ['no'])
        self.assertEqual(res['a']['resultado'], 'no_confirmada')
        self.assertEqual(r.q, Q0)

    def test_salto_grande_rechazado_y_resto_omitido(self):
        r, res, _ = correr([{'id': 'a', 'q': [10, 6, 20.902, 0, 60, 0]}, {'id': 'b', 'q': Q0}], [])
        self.assertEqual(res['a']['resultado'], 'rechazada')
        self.assertEqual(res['b']['resultado'], 'omitida')
        self.assertEqual(r.q, Q0)

    def test_secuencia_un_si_y_registro(self):
        sec = {'id': 's', 'z_min': 300, 'secuencia': [{'q': [10, 6, 20.902, 0, 10, 0]},
                                                       {'q': [10, 6, 20.902, 0, 20, 0], 'registrar': 'p1'}]}
        r, res, d = correr([sec], ['si'])
        self.assertEqual(res['s']['resultado'], 'llegada')
        self.assertEqual(r.q, [10, 6, 20.902, 0, 20, 0])
        self.assertIn('p1', (d / 'toques_robot.csv').read_text(encoding='utf-8'))

    def test_secuencia_respeta_piso_en_todo_el_tramo(self):
        sec = {'id': 's', 'z_min': 330, 'secuencia': [{'q': [10, 6, 20.902, 0, 20, 0]}]}
        r, res, _ = correr([sec], ['si'])
        self.assertEqual(res['s']['resultado'], 'rechazada')
        self.assertEqual(r.q, Q0)

    def test_id_repetido_se_rechaza_a_la_vista(self):
        r, res, d = correr([{'id': 'a', 'q': [10, 6, 20.902, 0, 10, 0]}, {'id': 'a', 'q': [10, 6, 20.902, 0, 20, 0]}], ['si', 'si'])
        filas = [json.loads(l) for l in (d / M.RESULTADOS).read_text(encoding='utf-8').splitlines()]
        self.assertEqual([f['resultado'] for f in filas], ['llegada', 'rechazada'])
        self.assertEqual(filas[1]['motivo'], 'id repetido')
        self.assertEqual(r.q, [10, 6, 20.902, 0, 10, 0])

    def test_secuencia_sin_piso_rechazada(self):
        r, res, _ = correr([{'id': 's', 'secuencia': [{'q': Q0}]}], ['si'])
        self.assertEqual(res['s']['resultado'], 'rechazada')


def cambia(robot, resp='si'):
    """Entrada que mueve el brazo al preguntar."""
    def ent(_):
        robot.q = [robot.q[0] + 5.] + robot.q[1:]
        return resp
    return ent


def correr_ent(cola, robot, ent, previos=None):
    """Como correr() pero con una entrada propia; devuelve (excepción o None, resultados por id, carpeta)."""
    d = Path(tempfile.mkdtemp())
    (d / M.COLA).write_text('\n'.join(json.dumps(x) for x in cola) + '\n', encoding='utf-8')
    dormir, exc = M.time.sleep, None
    M.time.sleep = lambda _: (_ for _ in ()).throw(Fin)
    try:
        M.bucle(robot, d, 168., entrada=ent)
    except (Fin, KeyboardInterrupt) as e:
        exc = e
    finally:
        M.time.sleep = dormir
    res = [json.loads(l) for l in (d / M.RESULTADOS).read_text(encoding='utf-8').splitlines()] \
        if (d / M.RESULTADOS).exists() else []
    return exc, res, d


Q1 = [10, 6, 20.902, 0, 10, 0]


class Partida(unittest.TestCase):
    def test_partida_distinta_rechaza_con_eje_previsto_y_real(self):
        r, res, _ = correr([{'id': 'a', 'q': Q1, 'partida': [10, 6, 20.902, 0, 3, 0]}, {'id': 'b', 'q': Q1}], [])
        self.assertEqual(res['a']['resultado'], 'rechazada')
        for txt in ('J5', '3.00', '0.00'):
            self.assertIn(txt, res['a']['motivo'])
        self.assertEqual(res['b']['resultado'], 'omitida')
        self.assertEqual(r.q, Q0)

    def test_partida_dentro_de_tolerancia_pregunta_y_mueve(self):
        r, res, _ = correr([{'id': 'a', 'q': Q1, 'partida': [10.9, 6, 20.902, 0, 0, 0]}], ['si'])
        self.assertEqual(res['a']['resultado'], 'llegada')
        self.assertEqual(r.q, Q1)

    def test_partida_mal_formada_rechaza(self):
        for mala in ([1, 2, 3], 'x', [0, 0, 0, 0, 0, None]):
            r, res, _ = correr([{'id': 'a', 'q': Q1, 'partida': mala}], ['si'])
            self.assertEqual(res['a']['resultado'], 'rechazada')
            self.assertEqual(r.q, Q0)

    def test_partida_en_secuencia_y_pinza(self):
        sec = {'id': 's', 'z_min': 300, 'partida': [0, 0, 0, 0, 0, 0], 'secuencia': [{'q': Q1}]}
        pz = {'id': 'g', 'partida': [0, 0, 0, 0, 0, 0], 'pinza': {'senal': 'DO7', 'valor': 1}}
        r, res, _ = correr([sec, pz], ['si', 'si'])
        self.assertEqual(res['s']['resultado'], 'rechazada')
        self.assertEqual(res['g']['resultado'], 'omitida')
        self.assertEqual(r.q, Q0)
        r, res, _ = correr([pz], ['si'])
        self.assertEqual(res['g']['resultado'], 'rechazada')

    def test_postura_cambia_durante_la_pregunta_no_mueve(self):
        r = M.Simulado(Q0)
        for prop in ({'id': 'a', 'q': Q1, 'partida': Q0},
                     {'id': 'a', 'z_min': 300, 'partida': Q0, 'secuencia': [{'q': Q1}]},
                     {'id': 'a', 'partida': Q0, 'pinza': {'senal': 'DO7', 'valor': 1}}):
            r = M.Simulado(Q0)
            _, res, _ = correr_ent([prop, {'id': 'b', 'q': Q1}], r, cambia(r))
            self.assertEqual(res[0]['resultado'], 'error', prop)
            self.assertIn('cambió', res[0]['motivo'])
            self.assertEqual(r.q, [Q0[0] + 5.] + Q0[1:])
            self.assertEqual(res[1]['resultado'], 'omitida')


class Llegada(unittest.TestCase):
    def test_mover_que_no_llega_es_error_con_ejes_reales_y_omite(self):
        r, res, _ = correr([{'id': 'a', 'q': Q1}, {'id': 'b', 'q': Q1}], ['si'], robot=NoLlega(Q0))
        self.assertEqual(res['a']['resultado'], 'error')
        self.assertIn('no llegó', res['a']['motivo'])
        self.assertAlmostEqual(res['a']['ejes'][4], 8.)
        self.assertEqual(res['b']['resultado'], 'omitida')

    def test_secuencia_que_no_llega_se_detiene(self):
        sec = {'id': 's', 'z_min': 300, 'secuencia': [{'q': Q1}, {'q': [10, 6, 20.902, 0, 20, 0]}]}
        r, res, _ = correr([sec], ['si'], robot=NoLlega(Q0))
        self.assertEqual(res['s']['resultado'], 'error')
        self.assertEqual(res['s']['paso'], 1)
        self.assertIn('no llegó', res['s']['motivo'])
        self.assertAlmostEqual(res['s']['ejes'][4], 8.)
        self.assertEqual(res['s']['hechos'], [])

    def test_sin_lectura_tras_mover_es_error(self):
        r, res, _ = correr([{'id': 'a', 'q': Q1}], ['si'], robot=SinLectura(Q0))
        self.assertEqual(res['a']['resultado'], 'error')
        self.assertIn('no llegó', res['a']['motivo'])
        sec = {'id': 's', 'z_min': 300, 'secuencia': [{'q': Q1}]}
        r, res, _ = correr([sec], ['si'], robot=SinLectura(Q0))
        self.assertEqual(res['s']['resultado'], 'error')
        self.assertIsNone(res['s']['ejes'])

    def test_llegada_correcta_conserva_ejes(self):
        r, res, _ = correr([{'id': 'a', 'q': Q1}], ['si'])
        self.assertEqual(res['a']['ejes'], Q1)


class Pinza(unittest.TestCase):
    def test_suelta_que_falla_omite_el_resto(self):
        cola = [{'id': 'g', 'pinza': {'senal': 'DO7', 'valor': 1}}, {'id': 'b', 'q': Q1}]
        r, res, _ = correr(cola, ['si'], robot=PinzaFalla(Q0))
        self.assertEqual(res['g']['resultado'], 'error')
        self.assertEqual(res['b']['resultado'], 'omitida')

    def test_suelta_ok_no_omite(self):
        cola = [{'id': 'g', 'pinza': {'senal': 'DO7', 'valor': 1}}, {'id': 'b', 'q': Q1}]
        r, res, _ = correr(cola, ['si', 'si'])
        self.assertEqual(res['g']['resultado'], 'escrita')
        self.assertEqual(res['b']['resultado'], 'llegada')

    def test_secuencia_con_pinza_que_falla(self):
        sec = {'id': 's', 'z_min': 300, 'secuencia': [{'pinza': {'senal': 'DO7', 'valor': 1}}, {'q': Q1}]}
        r, res, _ = correr([sec], ['si'], robot=PinzaFalla(Q0))
        self.assertEqual(res['s']['resultado'], 'error')
        self.assertEqual(r.q, Q0)

    def test_estado_pinza(self):
        ok = {'lvalue': '1', 'pvalue': '1', 'lstate': 'not simulated', 'phstate': 'valid'}
        self.assertEqual(M.estado_pinza(ok, 1)[0], 'ok')
        self.assertEqual(M.estado_pinza({**ok, 'lstate': 'simulated'}, 1)[0], 'mal')
        self.assertEqual(M.estado_pinza({**ok, 'phstate': 'invalid'}, 1)[0], 'mal')
        self.assertEqual(M.estado_pinza({**ok, 'pvalue': '0'}, 1)[0], 'mal')
        self.assertEqual(M.estado_pinza({**ok, 'lvalue': '0'}, 1)[0], 'mal')
        e, txt = M.estado_pinza({**ok, 'pvalue': None}, 1)
        self.assertEqual(e, 'sin_fisico')
        self.assertIn('NO leído', txt)
        self.assertEqual(M.estado_pinza({**ok, 'phstate': None}, 1)[0], 'sin_fisico')
        self.assertEqual(M.estado_pinza({'lvalue': '0', 'pvalue': '0', 'lstate': 'x', 'phstate': 'valid'}, 0)[0], 'ok')

    def _real(self, detalles):
        class Io:
            def __init__(s):
                s.escrito, s.n = [], 0
            def escribir(s, n, v):
                s.escrito.append((n, v))
            def detalle_senal(s, n):
                s.n += 1
                return detalles[min(s.n - 1, len(detalles) - 1)]
        import threading
        r = M.Real.__new__(M.Real)
        r.io, r.m = Io(), type('M', (), {'lock': threading.RLock()})()
        return r

    def test_real_pinza_espera_al_valor_fisico(self):
        ok = {'lvalue': '1', 'pvalue': '1', 'lstate': 'not simulated', 'phstate': 'valid'}
        r = self._real([{**ok, 'pvalue': '0'}, ok])
        dormir, M.time.sleep = M.time.sleep, lambda _: None
        try:
            self.assertEqual(r.pinza('DO7', 1), 1)
        finally:
            M.time.sleep = dormir
        self.assertEqual(r.io.escrito, [('DO7', 1)])
        self.assertEqual(r.io.n, 2)
        self.assertIsNone(r.aviso)

    def test_real_pinza_sin_confirmar_lanza(self):
        r = self._real([{'lvalue': '1', 'pvalue': '0', 'lstate': 'x', 'phstate': 'valid'}])
        t = iter(range(100))
        dormir, mono = M.time.sleep, M.time.monotonic
        M.time.sleep, M.time.monotonic = (lambda _: None), (lambda: next(t) * 0.5)
        try:
            with self.assertRaises(RuntimeError) as c:
                r.pinza('DO7', 1)
        finally:
            M.time.sleep, M.time.monotonic = dormir, mono
        self.assertIn('pvalue=0', str(c.exception))

    def test_real_pinza_sin_fisico_avisa(self):
        r = self._real([{'lvalue': '1', 'pvalue': None, 'lstate': 'x', 'phstate': None}])
        self.assertEqual(r.pinza('DO7', 1), 1)
        self.assertIn('NO leído', r.aviso)
        _, res, _ = correr([{'id': 'g', 'pinza': {'senal': 'DO7', 'valor': 1}}], ['si'], robot=_ConAviso(Q0))
        self.assertIn('NO leído', res['g']['aviso'])

    def test_valores_numericos_de_rws(self):
        for v in (1, 1.0, '1', '1.0'):
            self.assertEqual(M.estado_pinza({'lvalue': v, 'pvalue': v, 'lstate': 'not simulated', 'phstate': 'valid'}, 1)[0], 'ok')


class _ConAviso(M.Simulado):
    aviso = 'valor físico NO leído: mira la pinza'


class Interrupcion(unittest.TestCase):
    def test_ctrl_c_en_la_pregunta_escribe_interrumpida_y_no_se_reofrece(self):
        def ent(_):
            raise KeyboardInterrupt
        r = M.Simulado(Q0)
        exc, res, d = correr_ent([{'id': 'a', 'q': Q1}, {'id': 'b', 'q': Q1}], r, ent)
        self.assertIsInstance(exc, KeyboardInterrupt)
        self.assertEqual([(f['id'], f['resultado']) for f in res], [('a', 'interrumpida'), ('b', 'omitida')])
        self.assertEqual(r.q, Q0)
        # al relanzar, «a» NO vuelve a ofrecerse (pudo quedar a medias): hay que proponerla con un id nuevo
        r2, res2, _ = correr([{'id': 'a', 'q': Q1}], ['si'], previos=[{'id': 'a', 'resultado': 'interrumpida'}])
        self.assertEqual(res2['a']['resultado'], 'interrumpida')
        self.assertEqual(r2.q, Q0)

    def test_ctrl_c_durante_la_ejecucion(self):
        class Corta(M.Simulado):
            def mover(self, q):
                raise KeyboardInterrupt
        r = Corta(Q0)
        exc, res, _ = correr_ent([{'id': 'a', 'q': Q1}], r, lambda _: 'si')
        self.assertIsInstance(exc, KeyboardInterrupt)
        self.assertEqual(res[0]['resultado'], 'interrumpida')

    def test_ctrl_c_esperando_propuestas_no_escribe(self):
        d = Path(tempfile.mkdtemp())
        (d / M.COLA).write_text('', encoding='utf-8')
        dormir = M.time.sleep
        M.time.sleep = lambda _: (_ for _ in ()).throw(KeyboardInterrupt)
        try:
            with self.assertRaises(KeyboardInterrupt):
                M.bucle(M.Simulado(Q0), d, 168.)
        finally:
            M.time.sleep = dormir
        self.assertFalse((d / M.RESULTADOS).exists())

    def test_aviso_de_pendientes_al_arrancar(self):
        import io
        import contextlib
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            correr([{'id': 'a', 'q': Q1}, {'id': 'b', 'q': Q1}], [], previos=[{'id': 'a', 'resultado': 'llegada'}])
        self.assertIn('1 propuesta', buf.getvalue())
        self.assertIn('b', buf.getvalue())


if __name__ == '__main__':
    unittest.main()


class RutinaAjena(unittest.TestCase):
    """15/12: RAPID corría ServeJointOrders (otro programa) con rbActivo = 1 de antes: las órdenes se quedaban sin respuesta."""

    def test_otra_rutina_es_problema_y_servidorpc_no(self):
        from irb120_vision.mover_cola import rutina_ajena
        pp = "rap-text progpointer 30,13 30,26 Imt342JointServer ServeJointOrders -1 normal"
        self.assertTrue(rutina_ajena(pp) and 'ServeJointOrders' in rutina_ajena(pp)[0])
        self.assertEqual(rutina_ajena('progpointer 1,2 LabJointRws ServidorPC -1 normal'), [])
