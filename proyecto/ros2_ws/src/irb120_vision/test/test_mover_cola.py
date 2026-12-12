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


def correr(cola, respuestas, q0=Q0):
    d = Path(tempfile.mkdtemp())
    (d / M.COLA).write_text('\n'.join(json.dumps(x) for x in cola) + '\n', encoding='utf-8')
    r = M.Simulado(q0)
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
    res = [json.loads(l) for l in (d / M.RESULTADOS).read_text(encoding='utf-8').splitlines()]
    return r, {x['id']: x for x in res}, d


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


if __name__ == '__main__':
    unittest.main()
