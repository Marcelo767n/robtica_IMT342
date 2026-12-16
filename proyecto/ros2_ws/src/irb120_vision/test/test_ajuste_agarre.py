"""15/12 23:00: calibración de la herramienta con flechas (ajuste_agarre) con el robot simulado."""
import json
import shutil
import tempfile
import threading
import time
import unittest
from pathlib import Path

from irb120_vision import ajuste_agarre as AJ
from irb120_vision import correccion as K
from irb120_vision import mover_cola as M
from irb120_vision import ruta_recipiente as RR

SESION = Path(__file__).resolve().parents[4] / 'salidas' / 'vision' / 'sesion_cw'
SESION = SESION if (SESION / 'perfil.yaml').is_file() else None


@unittest.skipIf(SESION is None, 'sin la sesión de la visión')
class AjusteSimulado(unittest.TestCase):
    def test_flechas_cerca_y_terminar(self):
        with tempfile.TemporaryDirectory() as d:
            for n in ('perfil.yaml', 'cinta_base.yaml', 'camara_robot.yaml', 'recuadro_cw.yaml'):
                shutil.copy(SESION / n, d)
            carpeta, res, lineas = Path(d), {}, []
            robot = M.Simulado([0.] * 6)
            threading.Thread(target=lambda: M.bucle(robot, carpeta, 168., entrada=lambda *_: 'si'), daemon=True).start()
            hilo = threading.Thread(target=lambda: res.update(r=AJ.sesion(carpeta, carpeta / 'perfil.yaml',
                                                                          leer=lambda: ((531., 96., 2.7), 'fija'),
                                                                          imprimir=lineas.append)), daemon=True)
            hilo.start()

            def esperar_lineas(n, t=240):
                t0 = time.time()
                while len([x for x in lineas if 'pinza a' in x]) < n and time.time() - t0 < t:
                    time.sleep(0.2)
            esperar_lineas(1)
            q_alto = list(robot.q)
            K.ajustar(carpeta, dy=-2)                 # «◀ 1» dos veces
            esperar_lineas(2)
            self.assertNotEqual([round(v, 2) for v in robot.q], [round(v, 2) for v in q_alto])
            AJ.escribir_orden(carpeta, 'cerca')
            esperar_lineas(3)
            self.assertTrue(any('25 mm' in x for x in lineas))
            AJ.escribir_orden(carpeta, 'terminar')
            hilo.join(300)
            self.assertEqual(res.get('r'), 'ok', lineas[-3:])
            self.assertEqual(K.leer(carpeta), (0., -2.))
            self.assertEqual([round(v, 3) for v in robot.q], RR.Q_ESPERA)
            filas = [json.loads(l) for l in (carpeta / M.RESULTADOS).read_text().splitlines()]
            self.assertTrue(all(f['resultado'] in ('llegada', 'leido') for f in filas), filas[-1])


    def test_agarrar_esta_caja(self):
        with tempfile.TemporaryDirectory() as d:
            for n in ('perfil.yaml', 'cinta_base.yaml', 'camara_robot.yaml', 'recuadro_cw.yaml'):
                shutil.copy(SESION / n, d)
            carpeta, res, lineas = Path(d), {}, []
            robot = M.Simulado([0.] * 6)
            threading.Thread(target=lambda: M.bucle(robot, carpeta, 168., entrada=lambda *_: 'si'), daemon=True).start()
            hilo = threading.Thread(target=lambda: res.update(r=AJ.sesion(carpeta, carpeta / 'perfil.yaml',
                                                                          leer=lambda: ((531., 96., 2.7), 'fija'),
                                                                          imprimir=lineas.append)), daemon=True)
            hilo.start()
            t0 = time.time()
            while not any('pinza a' in x for x in lineas) and time.time() - t0 < 240:
                time.sleep(0.2)
            AJ.escribir_orden(carpeta, 'cerca')
            while len([x for x in lineas if 'pinza a' in x]) < 2 and time.time() - t0 < 240:
                time.sleep(0.2)
            K.ajustar(carpeta, dy=-2)              # corrección estando cerca: sube y se recoloca
            while len([x for x in lineas if 'pinza a' in x]) < 3 and time.time() - t0 < 300:
                time.sleep(0.2)
            AJ.escribir_orden(carpeta, 'agarrar')
            hilo.join(600)
            self.assertEqual(res.get('r'), 'ok', lineas[-4:])
            self.assertEqual([round(v, 3) for v in robot.q], RR.Q_ESPERA)


if __name__ == '__main__':
    unittest.main()
