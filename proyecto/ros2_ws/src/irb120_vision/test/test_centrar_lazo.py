"""16/12 03:45: el lazo de centrado con un robot que se comporta como el de la mesa: los dedos reales están corridos una cantidad FIJA
respecto de la cinemática. Tras la bajada los dedos reales tienen que quedar sobre la caja."""
import shutil
import tempfile
import threading
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from irb120_vision import centrado as Z
from irb120_vision import ciclo_demo as C
from irb120_vision import mover_cola as M
from irb120_vision.proponer_retiro import _buscar

SESION = _buscar('salidas/vision/sesion_cw')


@unittest.skipIf(SESION is None, 'sin la sesión de la visión')
class Lazo(unittest.TestCase):
    def correr(self, real, caja):
        d, dichos, bajos = Path(tempfile.mkdtemp()), [], []
        for n in ('perfil.yaml', 'cinta_base.yaml', 'camara_robot.yaml', 'recuadro_cw.yaml'):
            shutil.copy(SESION / n, d)
        r, self.zs = M.Simulado([0.] * 6), []
        mover = r.mover

        def anotar(q, **k):
            p = M.fk_punta(q, 168.)[0]
            if p[0] > 400.:
                self.zs.append(p[2])
            if p[2] < 380. and p[0] > 400.:            # sobre la cinta, no en el recipiente
                from irb120_control.panel.verificacion import fk_matriz
                from irb120_vision.perfil import cargar
                des = cargar(d / 'perfil.yaml')[0]['agarre']['desfase_dedos_mm'][1]
                bajos.append(np.array(p[:2]) + fk_matriz(list(q), 'brida')[:2, 1] * des + real[:2])     # dedos REALES al agarrar
            return mover(q, **k)
        r.mover = anotar
        threading.Thread(target=M.bucle, args=(r, d, 168.), kwargs={'entrada': lambda _: 'si', 'periodo': .02}, daemon=True).start()
        import time
        time.sleep(.3)
        with mock.patch.dict(M.ROBOT_ACTUAL, {'simulado': False}), mock.patch.object(C, 'FOTO', lambda: np.zeros((480, 640, 3), np.uint8)), \
                mock.patch.object(Z, 'desvio', lambda *a: (real, 'fijo')), mock.patch.object(C, 'revisar_piston', lambda *a, **k: ''), \
                mock.patch.object(C, 'LEER', lambda: (None, 'nada')):
            res = C.retirar(d, d / 'perfil.yaml', caja, imprimir=dichos.append, apertura=lambda *a, **k: '')
        return res, r, dichos, bajos

    def test_corrimiento_fijo_se_corrige_y_agarra(self):
        for real, caja, final in (((3., -2., -.4), (550.3, 141.5, -34.2), (550.3, 128.)),
                                  ((.1, -1.6, 1.1), (515.5, 141.5, 2.6), (515.5, 128.))):        # 16/12: a 57 mm las dos se apartan del pistón
            res, r, dichos, bajos = self.correr(real, caja)
            self.assertEqual(res[0], 'ok', dichos)
            self.assertEqual([round(v, 2) for v in r.q], [0.] * 6)
            self.assertTrue(bajos)
            self.assertLess(np.linalg.norm(bajos[-1] - np.array(final)), .8, (caja, bajos[-1]))

    def test_caja_contra_el_piston_se_aparta_y_se_agarra_mas_abajo(self):
        res, r, dichos, bajos = self.correr((-.1, -1.3, 1.), (543.5, 146.1, -4.1))
        self.assertEqual(res[0], 'ok', dichos)
        self.assertTrue(any('se corre 18 mm' in t for t in dichos), dichos)
        self.assertEqual([round(v, 2) for v in r.q], [0.] * 6)
        self.assertLess(np.linalg.norm(bajos[-1] - np.array([543.5, 128.])), .8)          # los dedos, sobre la caja ya apartada
        self.assertAlmostEqual(min(self.zs), 338., delta=2.)                               # 16/12: 57 mm bajo la tapa (los primeros agarres reales, 348)


if __name__ == '__main__':
    unittest.main()
