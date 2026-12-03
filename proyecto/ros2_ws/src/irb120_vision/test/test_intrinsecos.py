"""Calibración con un tablero sintético visto desde poses conocidas."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from irb120_vision.intrinsecos import calibrar_intrinsecos


COLUMNAS, FILAS, LADO = 9, 6, .025
RESOLUCION = (640, 480)
MATRIZ = np.array([[720., 0., 318.], [0., 716., 238.], [0., 0., 1.]])
POSES = (
    (-.40, .18, .05), (.33, .24, -.08), (.13, -.48, -.08), (-.22, -.30, .17),
    (.09, .40, -.14), (-.46, -.13, .20), (.42, -.14, -.18), (.27, -.34, .12),
    (-.34, .34, -.09), (.12, -.07, .3),
)


def _escribir_foto(ruta, rotacion, translacion):
    lado_px = 64
    ancho = (COLUMNAS + 1) * lado_px
    alto = (FILAS + 1) * lado_px
    tablero = np.zeros((alto, ancho), np.uint8)
    for fila in range(FILAS + 1):
        for columna in range(COLUMNAS + 1):
            tablero[fila * lado_px:(fila + 1) * lado_px,
                    columna * lado_px:(columna + 1) * lado_px] = 245 if (fila + columna) % 2 else 15
    contorno = LADO * np.array([[-1., -1., 0.], [COLUMNAS, -1., 0.],
                               [COLUMNAS, FILAS, 0.], [-1., FILAS, 0.]])
    t = np.array(translacion) - cv2.Rodrigues(np.array(rotacion, float))[0] @ np.array(
        [(COLUMNAS - 1) * LADO / 2, (FILAS - 1) * LADO / 2, 0.]
    )
    vista, _ = cv2.projectPoints(contorno, np.array(rotacion, float), t, MATRIZ, None)
    pixeles = np.float32([[-.5, -.5], [ancho - .5, -.5], [ancho - .5, alto - .5], [-.5, alto - .5]])
    h = cv2.getPerspectiveTransform(pixeles, vista.reshape(4, 2).astype(np.float32))
    gris = cv2.warpPerspective(tablero, h, RESOLUCION, borderValue=180)
    assert cv2.imwrite(str(ruta), gris)


class IntrinsecosTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)

    def _fotos(self, poses):
        fotos = []
        for i, pose in enumerate(poses):
            ruta = self.base / f'{i:02}.png'
            _escribir_foto(ruta, pose, ((i % 4 - 1.5) * .04, (i % 3 - 1) * .035, .6 + (i % 5) * .05))
            fotos.append(ruta)
        return fotos

    def test_recupera_intrinsecos_y_error_por_vista(self):
        fotos = self._fotos(POSES)
        sin_tablero = self.base / 'vacia.png'
        cv2.imwrite(str(sin_tablero), np.zeros((480, 640), np.uint8))
        resultado = calibrar_intrinsecos([*fotos, sin_tablero], COLUMNAS, FILAS, LADO)
        self.assertEqual(resultado.resolucion_px, RESOLUCION)
        self.assertEqual(len(resultado.vistas), len(fotos))
        self.assertEqual(resultado.omitidas, (str(sin_tablero),))
        self.assertLess(resultado.rms_px, .35)
        self.assertTrue(all(vista.rms_px < .45 for vista in resultado.vistas))
        np.testing.assert_allclose(
            [resultado.matriz_camara[0, 0], resultado.matriz_camara[1, 1]],
            [MATRIZ[0, 0], MATRIZ[1, 1]], rtol=.02,
        )

    def test_rechaza_pocas_vistas_y_resoluciones_incompatibles(self):
        fotos = self._fotos(POSES[:2])
        with self.assertRaisesRegex(ValueError, 'insuficientes'):
            calibrar_intrinsecos(fotos * 5, COLUMNAS, FILAS, LADO)
        otra = self.base / 'otra.png'
        cv2.imwrite(str(otra), np.zeros((481, 640), np.uint8))
        with self.assertRaisesRegex(ValueError, 'resolución incompatible'):
            calibrar_intrinsecos([*fotos, otra], COLUMNAS, FILAS, LADO)

    def test_rechaza_vistas_sin_variedad_de_inclinacion(self):
        fotos = self._fotos([(0., 0., i * .055) for i in range(10)])
        with self.assertRaisesRegex(ValueError, 'no plausible|inclinaciones'):
            calibrar_intrinsecos(fotos, COLUMNAS, FILAS, LADO)

    def test_rechaza_fotos_ilegibles(self):
        with self.assertRaisesRegex(ValueError, 'no se pudo leer'):
            calibrar_intrinsecos([self.base / 'ausente.png'], COLUMNAS, FILAS, LADO)


if __name__ == '__main__':
    unittest.main()
