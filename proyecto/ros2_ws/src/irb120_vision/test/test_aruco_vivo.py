"""Ventana de calibración con ArUco (aruco_vivo): desvío esperado/detectado y consejo (funciones puras) y recalibrar y guardar."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from irb120_vision import aruco_cw as A
from irb120_vision import aruco_vivo as V
from irb120_vision.calib_robot import base_a_pixel, guardar_camara
from test_aruco_cw import CAM0, CAM1, Z_CINTA, imagen

CUADRADO = np.array([[100., 100], [150, 100], [150, 150], [100, 150]])


def esp(**mov):
    """Dos marcadores esperados; `mov` = dx, dy, giro (deg), escala aplicados a los detectados."""
    e = {1: CUADRADO, 2: CUADRADO + [300, 200]}
    return e


def mueve(e, dx=0., dy=0., giro=0., escala=1.):
    c = np.vstack(list(e.values())).mean(0)
    a = np.radians(giro)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return {i: ((p - c) @ R.T) * escala + c + [dx, dy] for i, p in e.items()}


class TestPuras(unittest.TestCase):
    def test_desviaciones(self):
        e = esp()
        d = V.desviaciones(mueve(e, 3, -4), e)
        self.assertAlmostEqual(d[1]['dx'], 3., 6)
        self.assertAlmostEqual(d[2]['dy'], -4., 6)
        self.assertAlmostEqual(d[1]['px'], 5., 6)
        self.assertEqual(V.desviaciones({7: CUADRADO}, e), {})          # un marcador no registrado no cuenta

    def test_similitud_recupera_giro_escala_y_traslacion(self):
        e = esp()
        s, g, (dx, dy) = V.similitud(mueve(e, 5, -7, 3., 1.05), e)
        self.assertAlmostEqual(s, 1.05, 4)
        self.assertAlmostEqual(g, 3., 3)
        self.assertAlmostEqual(dx, 5., 3)
        self.assertAlmostEqual(dy, -7., 3)
        self.assertIsNone(V.similitud({}, e))

    def test_consejo_ok(self):
        e = esp()
        self.assertTrue(V.consejo(mueve(e, 1, -1.5), e).startswith('ok'))

    def test_consejo_direcciones(self):
        e = esp()
        self.assertIn('gira la cámara a la derecha', V.consejo(mueve(e, 20), e))      # lo visto se corrió a la derecha
        self.assertIn('gira la cámara a la izquierda', V.consejo(mueve(e, -20), e))
        self.assertIn('inclina la cámara hacia abajo', V.consejo(mueve(e, 0, 15), e))
        self.assertIn('inclina la cámara hacia arriba', V.consejo(mueve(e, 0, -15), e))
        self.assertIn('rota la cámara en sentido horario', V.consejo(mueve(e, giro=4), e))
        self.assertIn('rota la cámara en sentido antihorario', V.consejo(mueve(e, giro=-4), e))
        self.assertIn('sube la cámara', V.consejo(mueve(e, escala=1.1), e))
        self.assertIn('baja la cámara', V.consejo(mueve(e, escala=.9), e))
        varios = V.consejo(mueve(e, 20, 15, 4), e)
        self.assertEqual(varios.count(';'), 2)

    def test_consejo_sin_marcadores(self):
        e = esp()
        self.assertIn('no se ve ningún marcador', V.consejo({}, e))
        self.assertIn('no hay marcadores registrados', V.consejo({}, {}))
        self.assertIn('no se ve ningún marcador', V.consejo({9: CUADRADO}, e))

    def test_un_solo_marcador_no_da_giro_ni_escala(self):
        e = esp()
        self.assertTrue(V.consejo({1: mueve(e, giro=10, escala=1.2)[1]}, e).startswith(('gira', 'inclina', 'ok')))

    def test_discontinua_dibuja(self):
        img = np.zeros((60, 120, 3), np.uint8)
        V._discontinua(img, (5, 30), (115, 30), (0, 255, 255))
        fila = img[30, :, 1] > 0
        self.assertTrue(0.3 < fila.mean() < 0.8)


def marcadores():
    return A.registrar(CAM0, [imagen(CAM0)])[0]


class TestVista(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.marc = marcadores()

    def test_esperadas_coinciden_con_las_detectadas_en_la_misma_camara(self):
        det = A.detectar(imagen(CAM0))
        d = V.desviaciones(det, V.esperadas(CAM0, self.marc))
        self.assertEqual(sorted(d), list(range(6)))
        self.assertLess(max(v['px'] for v in d.values()), 1.5)

    def test_camara_movida_da_consejo_y_el_boton_la_arregla(self):
        with TemporaryDirectory() as t:
            t = Path(t)
            guardar_camara(CAM0, t / 'camara_robot.yaml', {'z_cinta_mm': Z_CINTA, 'origen': 'robot'})
            vista = V.VistaAruco(t, self.marc, CAM0, Z_CINTA)
            self.assertIn('Aún no', vista.recalibrar_y_guardar())
            img = imagen(CAM1)
            for _ in range(3):
                vista.procesar(img)
            self.assertFalse(vista.consejo.startswith('ok'), vista.consejo)
            self.assertIn('>>>', vista.texto)
            r = vista.recalibrar_y_guardar()
            print('\n  ' + r.replace('\n', '\n  '))
            self.assertTrue(r.startswith('Recalibrada y guardada'), r)
            self.assertTrue((t / 'cinta_base.yaml').is_file() and (t / 'referencia_camara.png').is_file())
            self.assertLess(np.linalg.norm(vista.cam.centro_mm - CAM1.centro_mm), 10.)
            vista.procesar(img)
            self.assertTrue(vista.consejo.startswith('ok'), vista.consejo)      # con la calibración nueva los amarillos caen sobre los verdes

    def test_recalibrar_con_pocos_marcadores_no_escribe(self):
        with TemporaryDirectory() as t:
            vista = V.VistaAruco(t, self.marc, CAM0, Z_CINTA)
            vista.procesar(imagen(CAM1, ids=(0, 1)))
            self.assertTrue(vista.recalibrar_y_guardar().startswith('NO se recalibró'))
            self.assertEqual(list(Path(t).iterdir()), [])

    def test_anotar_con_esperados(self):
        img = imagen(CAM0)
        out = V.anotar(img, A.detectar(img), set(self.marc), V.esperadas(CAM0, self.marc), 'ok: x')
        self.assertEqual(out.shape, img.shape)
        self.assertFalse(np.array_equal(out, img))

    def test_fuente_imagenes(self):
        with TemporaryDirectory() as t:
            import cv2
            p = Path(t) / 'a.png'
            cv2.imwrite(str(p), imagen(CAM0))
            f = V.FuenteImagenes([p, p])
            self.assertEqual(f.siguiente().shape, (480, 640, 3))
            with self.assertRaises(ValueError):
                V.FuenteImagenes([Path(t) / 'no.png'])


if __name__ == '__main__':
    unittest.main()
