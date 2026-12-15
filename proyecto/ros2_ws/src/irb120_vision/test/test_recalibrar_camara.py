import shutil
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from irb120_vision import mover_cola as M
from irb120_vision import recalibrar_camara as R


def _escena(seed=0):
    rng = np.random.default_rng(seed)
    img = cv2.GaussianBlur(rng.integers(0, 255, (480, 640, 3), dtype=np.uint8), (0, 0), 3)
    return cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX)


class Propuestas(unittest.TestCase):
    def test_desde_el_reposo_y_desde_una_postura_cualquiera_son_validas(self):
        for q0 in ([0.] * 6, [18.1, 6.3, 14.5, 75.7, -19.2, -69.7]):
            props = R.propuestas(q0, 'rc')
            self.assertEqual([p['id'] for p in props], ['rc_traslado', 'rc_cal_1', 'rc_cal_2', 'rc_cal_3', 'rc_regreso'])
            self.assertEqual(props[0]['partida'], q0)
            regs = [s['registrar'] for p in props for s in p['secuencia'] if 'registrar' in s]
            self.assertEqual(regs, [e for e, _ in R.CAL_POSTURAS])
            self.assertEqual(props[-1]['secuencia'][-1]['q'], list(R.Q_REPOSO))
            for p in props:                                   # encadenadas: cada partida es la última q de la anterior
                self.assertGreaterEqual(p['z_min'], R.Z_PISO_MM)

    def test_rechaza_un_salto_o_una_bajada_imposible(self):
        with self.assertRaises(R.ErrorRecalibracion):
            R.propuestas([0., 0., 0., 0., 200., 0.], 'rc')    # J5 fuera de límites


class Camara(unittest.TestCase):
    def test_mide_el_desplazamiento(self):
        a = _escena()
        b = R.mover_imagen(a, (-9.7, 16.))
        dx, dy = R.desplazamiento(a, b)
        self.assertAlmostEqual(dx, -9.7, delta=0.5)
        self.assertAlmostEqual(dy, 16., delta=0.5)

    def test_detecta_algo_en_la_cw(self):
        a = _escena()
        pol = [[100, 100], [400, 100], [400, 300], [100, 300]]
        self.assertLess(R.fraccion_objeto(a, a.copy(), pol), R.FRAC_OBJETO_MAX)
        b = a.copy()
        cv2.rectangle(b, (200, 150), (260, 210), (20, 20, 20), -1)
        self.assertGreater(R.fraccion_objeto(a, b, pol), R.FRAC_OBJETO_MAX)


class Archivo(unittest.TestCase):
    def test_mueve_los_datos_y_copia_la_calibracion(self):
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            (base / 'toques_robot.csv').write_text('x')
            (base / 'calib_robot').mkdir()
            (base / 'cinta_base.yaml').write_text('estado: medida')
            dest = R.archivar(base, 'S', imprimir=lambda *_: None)
            self.assertTrue((dest / 'toques_robot.csv').is_file() and (dest / 'calib_robot').is_dir())
            self.assertFalse((base / 'toques_robot.csv').exists())
            self.assertTrue((base / 'cinta_base.yaml').is_file() and (dest / 'cinta_base.yaml').is_file())
            self.assertIsNone(R.archivar(Path(d) / 'calib_robot_archivo_S' / 'calib_robot', 'T', imprimir=lambda *_: None))


class LeerPostura(unittest.TestCase):
    def test_lee_lo_que_responde_la_cola(self):
        import json
        import threading
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)

            def cola():
                import time
                while not (base / M.COLA).exists():
                    time.sleep(0.05)
                (base / M.RESULTADOS).write_text(json.dumps({'id': 'S_leer', 'resultado': 'leido', 'ejes': [1, 2, 3, 4, 5, 6]}) + '\n')
            threading.Thread(target=cola, daemon=True).start()
            self.assertEqual(R.leer_postura(base, 'S', espera_s=5, imprimir=lambda *_: None), [1., 2., 3., 4., 5., 6.])

    def test_sin_cola_avisa(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(R.ErrorRecalibracion):
                R.leer_postura(Path(d), 'S', espera_s=0.3, imprimir=lambda *_: None)


if __name__ == '__main__':
    unittest.main()
