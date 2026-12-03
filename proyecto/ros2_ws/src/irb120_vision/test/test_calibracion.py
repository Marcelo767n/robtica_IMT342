import unittest
import cv2
import numpy as np
from irb120_vision.calibracion import (ajustar_rigida, ajustar_pnp, pixel_a_plano,
                         transformar_punto, validar_intrinsecos, validar_transformacion)


class CalibracionTest(unittest.TestCase):
    def setUp(self):
        self.K = np.array([[700.,0,320],[0,710,240],[0,0,1]])
        self.d = np.zeros(5)
        self.puntos = np.array([[-.12,-.09,1.], [.12,-.09,1.], [-.12,.09,1.], [.12,.09,1.],
                                [-.08,-.06,1.15], [.08,-.06,1.15], [-.08,.06,1.15], [.08,.06,1.15]])

    def test_kabsch_y_reflexion(self):
        c = self.puntos
        r = cv2.Rodrigues(np.array([.2,-.1,.3]))[0]
        t = np.array([.1,.3,-.2])
        b = c@r.T+t
        T, e = ajustar_rigida(c,b)
        self.assertLess(e, 1e-12)
        np.testing.assert_allclose(transformar_punto(T,c[0]), b[0],atol=1e-10)
        reflejo = c.copy(); reflejo[:,0] *= -1
        with self.assertRaisesRegex(ValueError, 'reflexión'): ajustar_rigida(c,reflejo)
        with self.assertRaises(ValueError): ajustar_rigida([[0,0,0],[1,0,0],[2,0,0]], [[0,0,0],[1,0,0],[2,0,0]])

    def test_pnp_no_planar_con_ruido(self):
        uv = cv2.projectPoints(self.puntos, np.zeros(3), np.zeros(3), self.K, self.d)[0].reshape(-1,2)
        uv += np.random.default_rng(3).normal(0,.05,uv.shape)
        T, error = ajustar_pnp(self.puntos,uv,self.K,self.d)
        self.assertLess(error,.2)
        np.testing.assert_allclose(T,np.eye(4),atol=.005)
        with self.assertRaises(ValueError): ajustar_pnp(self.puntos, uv+np.array([[0,0]]*7+[[100,100]]),self.K,self.d)

    def test_cuatro_puntos_no_planares_y_repetidos(self):
        puntos = np.array([[0., 0., 1.], [.3, 0., 1.], [0., .25, 1.], [.1, .1, 1.4]])
        uv = cv2.projectPoints(puntos, np.zeros(3), np.zeros(3), self.K, self.d)[0].reshape(-1, 2)
        T, error = ajustar_pnp(puntos, uv, self.K, self.d)
        self.assertLess(error, 1e-4)
        np.testing.assert_allclose(T, np.eye(4), atol=1e-4)
        puntos[1] = puntos[0]
        with self.assertRaisesRegex(ValueError, 'repetidas'):
            ajustar_pnp(puntos, uv, self.K, self.d)

    def test_plano_ambiguo(self):
        b = self.puntos[:4]
        uv = cv2.projectPoints(b,np.zeros(3),np.zeros(3),self.K,self.d)[0].reshape(-1,2)
        with self.assertRaisesRegex(ValueError, 'ambiguas'): ajustar_pnp(b,uv,self.K,self.d)

    def test_interseccion_y_rechazos(self):
        T = np.eye(4)
        p = pixel_a_plano([390.,311.],self.K,self.d,T,1.)
        np.testing.assert_allclose(p,[.1,.1,1.],atol=1e-8)
        with self.assertRaises(ValueError): pixel_a_plano([320,240],self.K,self.d,T,-1.)
        T[:3,:3] = cv2.Rodrigues(np.array([0.,np.pi/2,0.]))[0]
        with self.assertRaises(ValueError): pixel_a_plano([320,240],self.K,self.d,T,1.)
        with self.assertRaises(ValueError): validar_intrinsecos([[0,0,0],[0,1,0],[0,0,1]], self.d)
        T[0,0] = float('nan')
        with self.assertRaises(ValueError): validar_transformacion(T)


if __name__ == '__main__': unittest.main()
