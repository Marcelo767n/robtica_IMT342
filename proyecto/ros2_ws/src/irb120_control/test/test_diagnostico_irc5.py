"""Avisos del registro del IRC5 (sin red)."""
import unittest

from irb120_control.diagnostico_irc5 import avisos, estados


def ev(*codigos):
    return [{'code': c} for c in codigos]


class Avisos(unittest.TestCase):
    def test_sin_actualizar(self):
        self.assertIn('SIN ACTUALIZAR', avisos(ev('10017', '20032'))[0])
        self.assertIn('SIN ACTUALIZAR', avisos(ev('20032', '10292'))[0])      # se volvió a perder después

    def test_actualizado_no_prueba_las_marcas(self):
        t = avisos(ev('10292', '38215', '20032'))
        self.assertIn('NO prueba', t[0])
        self.assertIn('batería', t[1])

    def test_limpio_y_vacio(self):
        self.assertEqual(avisos(ev('10017')), [])
        self.assertEqual(estados({}), [])


if __name__ == '__main__':
    unittest.main()
