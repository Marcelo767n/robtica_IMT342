import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
from irb120_vision.intrinsecos import (_geometria_aprilgrid, _correspondencias_april,
                         detectar_aprilgrid, calibrar_aprilgrid)


class AprilGridTest(unittest.TestCase):
    def test_geometria_orden_y_parcial(self):
        g = _geometria_aprilgrid(3, 2, .04, .01, 10)
        np.testing.assert_allclose(g[10][:,:2], [[0,0],[.04,0],[.04,.04],[0,.04]], atol=1e-8)
        np.testing.assert_allclose(g[14][0], [.05,.05,0], atol=1e-8)
        c = [np.full((1,4,2), 14), np.full((1,4,2), 10)]
        obj, img = _correspondencias_april(c, [[14],[10]], g, 2)
        np.testing.assert_allclose(obj[:4],g[10])
        self.assertEqual(img[0,0,0],10)
        self.assertIsNone(_correspondencias_april(c[:1], [[14]], g, 2))
        with self.assertRaises(ValueError): _correspondencias_april(c, [[10],[10]], g, 2)
        with self.assertRaises(ValueError): _geometria_aprilgrid(3,2,.04,-.01)

    def test_deteccion_real_y_fuera_de_rango(self):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        img = np.full((300,500), 255, np.uint8)
        img[50:200,50:200] = cv2.aruco.generateImageMarker(d,0,150)
        img[50:200,280:430] = cv2.aruco.generateImageMarker(d,100,150)
        hallados = detectar_aprilgrid(img, 3, 2)
        self.assertEqual(set(hallados),{0})
        self.assertEqual(hallados[0].shape,(4,2))
        self.assertLess(hallados[0][0,0], hallados[0][1,0])
        self.assertLess(hallados[0][0,1], hallados[0][3,1])

    def test_calibracion_con_vistas_parciales(self):
        k = np.array([[700.,0,320],[0,710,240],[0,0,1.]])
        geometria = _geometria_aprilgrid(3,3,.04,.012)
        angulos = [[.25,.1,0],[-.25,.12,.1],[.12,-.3,-.1],[-.14,-.25,.08],
                   [.3,.22,-.1],[-.3,-.18,.1],[.15,.28,.2],[-.2,.3,-.1], [.28,-.16,.1]]
        detecciones = []
        for i,ang in enumerate(angulos):
            vistos = {j:v for j,v in geometria.items() if (j+i)%5 != 0}
            detecciones.append({j:cv2.projectPoints(v, np.array(ang, dtype=float),
                                np.array([-.08,-.07,.7+i*.02]),k,None)[0].reshape(4,2)
                                for j,v in vistos.items()})
        with tempfile.TemporaryDirectory() as tmp:
            rutas = []
            for i in range(len(angulos)):
                ruta = Path(tmp)/f'{i}.png'
                cv2.imwrite(str(ruta), np.full((480,640),255,np.uint8))
                rutas.append(ruta)
            with patch('irb120_vision.intrinsecos.detectar_aprilgrid', side_effect=detecciones):
                res = calibrar_aprilgrid(rutas,3,3,.04,.012)
            self.assertLess(res.rms_px, .01)
            np.testing.assert_allclose(res.matriz_camara[:2,:2],k[:2,:2],atol=.3)
            self.assertEqual(len(res.vistas),9)


if __name__ == '__main__': unittest.main()


class ReferenciasTest(unittest.TestCase):
    def test_empareja_esquina_por_id(self):
        import csv
        from argparse import Namespace
        from irb120_vision.banco_calibracion import referencias

        with tempfile.TemporaryDirectory() as salida:
            base = Path(salida)
            imagen, medida, resultado = (base / nombre for nombre in ('tablero.png', 'medida.csv', 'pares.csv'))
            d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            gris = np.full((240, 240), 255, np.uint8)
            gris[50:190, 50:190] = cv2.aruco.generateImageMarker(d, 3, 140)
            cv2.imwrite(str(imagen), gris)
            medida.write_text('id,esquina,x_base_mm,y_base_mm,z_base_mm\n3,ID,220,45,65\n')
            referencias(Namespace(par=[(str(imagen), str(medida))], rejilla=(5, 4), id_inicial=0, salida=resultado))
            with resultado.open() as archivo:
                fila = next(csv.DictReader(archivo))
            self.assertEqual([float(fila[k]) for k in ('x_base_mm','y_base_mm','z_base_mm')], [220,45,65])
            self.assertAlmostEqual(float(fila['u_px']), 189.5, delta=1)
            self.assertAlmostEqual(float(fila['v_px']), 189.5, delta=1)
