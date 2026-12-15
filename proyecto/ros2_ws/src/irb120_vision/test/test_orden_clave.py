"""15/12: el hilo de la presentación no arranca hasta tener la contraseña y el robot conectado."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from irb120_vision import mover_cola as M
from irb120_vision import presentacion as P


class OrdenClave(unittest.TestCase):
    def _correr(self, real):
        pasos = []

        class Hilo:
            def __init__(self, target=None, **_):
                self.target = target

            def start(self):
                pasos.append('hilo' if self.target is P.orquestar else 'otro')

        class Robot:
            def __init__(self, *a):
                pasos.append('conectar')
                if not real:
                    raise RuntimeError('clave mala')

            def arrancar_si_hace_falta(self, entrada):
                pasos.append('arrancar')

            def problemas(self):
                return []

            def cerrar(self):
                pass

        with tempfile.TemporaryDirectory() as d, patch.object(M.threading, 'Thread', Hilo), patch.object(M, 'Real', Robot), \
                patch.object(M.getpass, 'getpass', lambda _: pasos.append('clave') or 'x'), \
                patch.object(M, 'bucle', lambda *a, **k: pasos.append('bucle')), patch.dict(M.ROBOT_ACTUAL):
            try:
                M.main(['--perfil', str(Path(d) / 'perfil.yaml'), '--presentacion'])
            except RuntimeError:
                pasos.append('error')
        return pasos

    def test_hilo_despues_de_conectar(self):
        self.assertEqual(self._correr(True), ['clave', 'conectar', 'arrancar', 'hilo', 'bucle'])

    def test_clave_mala_no_arranca_el_hilo(self):
        self.assertEqual(self._correr(False), ['clave', 'conectar', 'error'])


if __name__ == '__main__':
    unittest.main()
