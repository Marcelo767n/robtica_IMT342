"""15/12: frenos tras el choque que rompió la herramienta: zonas prohibidas para los dedos y apertura vista con la cámara."""
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from irb120_vision import ciclo_demo as C
from irb120_vision import mover_cola as M
from irb120_vision import seguridad_pinza as S
from irb120_vision.calib_robot import CamaraRobot
from irb120_vision.proponer_retiro import cargar_celda

DESFASE = (-0.03, -5.4)
Q_ALTO_CHOQUE = [23.460, 2.618, 24.999, 66.337, -26.211, -57.161]         # 20:52, punta Z 420
Q_ABAJO_CHOQUE = [23.460, 7.704, 32.362, 47.825, -33.085, -35.956]        # 20:52, punta Z 355


class Zonas(unittest.TestCase):
    def test_la_bajada_del_choque_se_rechaza(self):
        # el pistón donde estaba ese día (15/12); sus coordenadas cambian cuando se recalibra el robot
        piston = [{'nombre': 'pistón verde', 'x': [521, 578], 'y': [143, 261], 'z': [300, 345], 'margen_mm': 5}]
        m = S.revisar_zonas(Q_ALTO_CHOQUE, [Q_ABAJO_CHOQUE], piston, DESFASE)
        self.assertIn('pistón verde', m)

    def test_lejos_pasa_y_sin_zonas_tambien(self):
        lejos = [Q_ALTO_CHOQUE[0] - 6., *Q_ALTO_CHOQUE[1:]]
        self.assertEqual(S.revisar_zonas(lejos, [[lejos[0], *Q_ABAJO_CHOQUE[1:]]], cargar_celda()['obstaculos'], DESFASE), '')
        self.assertEqual(S.revisar_zonas(Q_ALTO_CHOQUE, [Q_ABAJO_CHOQUE], [], DESFASE), '')


class PistonVisto(unittest.TestCase):
    def test_es_la_cabeza_de_la_cinta_y_no_el_marco_del_robot(self):
        from irb120_vision.calib_robot import CamaraRobot as CR, base_a_pixel
        cam = CR(np.array([[515., 0, 320], [0, 515., 240], [0, 0, 1.]]), np.zeros(5),
                 cv2.Rodrigues(np.array([[-1., 0, 0], [0, 1., 0], [0, 0, -1.]]))[0], np.array([[560.], [-200.], [776.]]))
        im = np.full((480, 640, 3), (150, 220, 230), np.uint8)
        cabeza = base_a_pixel(cam, np.array([[523., 172, 345], [560, 172, 345], [560, 190, 345], [523, 190, 345]]))
        cv2.fillConvexPoly(im, np.rint(cabeza).astype(np.int32), (40, 160, 20))
        cv2.rectangle(im, (590, 0), (639, 479), (100, 110, 10), -1)
        z = S.piston_visto(im, cam)
        self.assertAlmostEqual(z['y'][0], 172., delta=2.)
        self.assertAlmostEqual(z['x'][0], 523., delta=2.)
        self.assertIsNone(S.piston_visto(np.full_like(im, 200), cam))


class Apertura(unittest.TestCase):
    def setUp(self):
        K = np.array([[695., 0, 320], [0, 695., 240], [0, 0, 1]])
        self.cam = CamaraRobot(K, np.zeros(5), np.array([[-0.168], [-3.1], [0.19]]), np.array([[509.8], [-120.3], [743.]]), (640, 480))

    def foto(self, medio):
        """Dos dedos azules dibujados en la postura, con sus centros en ±medio mm."""
        im = np.full((480, 640, 3), (90, 190, 205), np.uint8)
        o, R = S._marco(Q_ALTO_CHOQUE)
        x = -10. if R[2, 0] < 0 else 10.
        for s in (-1, 1):
            P = np.array([o + R @ np.array([x, s * medio + d, l]) for d, l in ((-2.5, 100), (2.5, 100), (2.5, 168), (-2.5, 168))])
            px = cv2.projectPoints(P, self.cam.rvec, self.cam.tvec, self.cam.K, self.cam.dist)[0]
            cv2.fillConvexPoly(im, np.rint(px.reshape(-1, 2)).astype(np.int32), (190, 120, 20))
        return im

    def test_abre_no_abre_y_no_se_ve(self):
        self.assertTrue(S.comparar_apertura(self.foto(26.), self.foto(30.), self.cam, Q_ALTO_CHOQUE)[0])
        ok, t = S.comparar_apertura(self.foto(26.), self.foto(26.2), self.cam, Q_ALTO_CHOQUE)
        self.assertFalse(ok)
        self.assertIn('NO abre', t)
        self.assertFalse(S.comparar_apertura(self.foto(26.), np.zeros((480, 640, 3), np.uint8), self.cam, Q_ALTO_CHOQUE)[0])


class Piston(unittest.TestCase):
    def test_recogido_extendido_y_sin_fondo(self):
        vacia = np.full((480, 640, 3), (90, 190, 205), np.uint8)
        casa = cv2.rectangle(vacia.copy(), (233, 316), (303, 350), (60, 150, 30), -1)
        fuera = cv2.rectangle(vacia.copy(), (233, 60), (303, 95), (60, 150, 30), -1)
        self.assertTrue(S.piston_recogido(casa, casa)[0])
        self.assertFalse(S.piston_recogido(fuera, casa)[0])
        self.assertFalse(S.piston_recogido(casa, vacia)[0])


class Retirar(unittest.TestCase):
    """retirar() no baja si un freno salta."""

    def _correr(self, pose, apertura):
        d, res = Path(tempfile.mkdtemp()), []
        from irb120_vision.proponer_retiro import _buscar
        import shutil
        import threading
        for n in ('perfil.yaml', 'cinta_base.yaml', 'camara_robot.yaml', 'recuadro_cw.yaml'):
            shutil.copy(_buscar('salidas/vision/sesion_cw') / n, d)
        r = M.Simulado([0.] * 6)
        mover = r.mover
        r.mover = lambda q, libre=False: (res.append(M.fk_punta(q, 168.)[0][2]), mover(q))[1]
        threading.Thread(target=M.bucle, args=(r, d, 168.), kwargs={'entrada': lambda _: 'si', 'periodo': .05}, daemon=True).start()
        return C.retirar(d, d / 'perfil.yaml', pose, imprimir=lambda *_: None, apertura=apertura), res

    def test_zona_prohibida_no_mueve_nada(self):
        from unittest import mock            # a la profundidad mínima los dedos pasan por encima del pistón: se finge la zona
        with mock.patch.object(C, '_zonas', return_value='un dedo pasaría a menos de 5 mm de «pistón verde»'):
            (r, detalle), z = self._correr((545., 148., 0.), False)
        self.assertEqual((r, z), ('fallo', []))
        self.assertIn('pistón', detalle)

    def test_pinza_que_no_abre_no_baja(self):
        (r, detalle), z = self._correr((531., 96., 0.), lambda *a, **k: 'la pinza NO abre')
        self.assertEqual(r, 'fallo')
        self.assertIn('NO se baja', detalle)
        self.assertGreater(min(z), 450.)


if __name__ == '__main__':
    unittest.main()
