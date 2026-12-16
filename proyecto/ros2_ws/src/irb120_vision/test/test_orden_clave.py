"""15/12: el hilo de la presentación no arranca hasta tener la contraseña y el robot conectado."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from irb120_vision import mover_cola as M
from irb120_vision import presentacion as P


class OrdenClave(unittest.TestCase):
    def _correr(self, real, otras=()):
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
                patch.object(M, 'bucle', lambda *a, **k: pasos.append('bucle')), patch.dict(M.ROBOT_ACTUAL), \
                patch.object(M, 'otras_colas', lambda: otras):
            try:
                M.main(['--perfil', str(Path(d) / 'perfil.yaml'), '--presentacion'])
            except RuntimeError:
                pasos.append('error')
        return pasos

    def test_hilo_despues_de_conectar(self):
        self.assertEqual(self._correr(True), ['clave', 'conectar', 'arrancar', 'hilo', 'bucle'])

    def test_otra_cola_abierta_no_pide_ni_la_clave(self):
        self.assertEqual(self._correr(True, otras=(123,)), [])

    def test_clave_mala_no_arranca_el_hilo(self):
        self.assertEqual(self._correr(False), ['clave', 'conectar', 'error'])


class Bloqueo(unittest.TestCase):
    def test_bloqueado_no_empieza(self):
        with tempfile.TemporaryDirectory() as d, patch.object(M.getpass, 'getpass', lambda _: self.fail('no debe pedir la clave')):
            (Path(d) / M.BLOQUEO).write_text('herramienta rota')
            self.assertEqual(M.main(['--perfil', str(Path(d) / 'perfil.yaml'), '--presentacion']), 1)


class Pendientes(unittest.TestCase):
    def test_el_automatico_anula_lo_viejo(self):
        import json
        with tempfile.TemporaryDirectory() as d:
            c = Path(d)
            (c / M.COLA).write_text('\n'.join(json.dumps({'id': i, 'secuencia': []}) for i in 'ab') + '\n')
            (c / M.RESULTADOS).write_text(json.dumps({'id': 'a', 'resultado': 'llegada'}) + '\n')
            self.assertEqual(M.anular_pendientes(c), 1)
            self.assertEqual(M.ids_con_resultado(c / M.RESULTADOS), {'a', 'b'})
            self.assertEqual(M.anular_pendientes(c), 0)


class OtrasColas(unittest.TestCase):
    def test_ve_la_real_y_no_la_simulada_ni_el_shell(self):
        with tempfile.TemporaryDirectory() as d:
            for pid, args in ((11, ['python', '-m', 'irb120_vision.mover_cola', '--perfil', 'x']),
                              (12, ['python', '-m', 'irb120_vision.mover_cola', '--simulado']),
                              (13, ['bash', '-c', 'irb120_vision.mover_cola'])):
                (Path(d) / str(pid)).mkdir()
                (Path(d) / str(pid) / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in args) + b'\0')
            self.assertEqual(M.otras_colas(d), [11])


if __name__ == '__main__':
    unittest.main()
