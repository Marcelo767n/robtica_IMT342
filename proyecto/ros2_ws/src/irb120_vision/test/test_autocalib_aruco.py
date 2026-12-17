"""Autorrecalibración con ArUco (autocalib_aruco + gancho de SesionCW): imágenes sintéticas de test_aruco_cw, sin cámara ni ROS."""
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest

import numpy as np

from irb120_vision import aruco_cw as A
from irb120_vision import autocalib_aruco as AC
from irb120_vision.calib_robot import cargar_camara, guardar_camara, pixel_a_plano
from irb120_vision.cinta_base import CalibracionCinta, ResultadoMovimiento
from irb120_vision.detector_cw import ParametrosCW
from test_aruco_cw import CAM0, CAM1, Z_CINTA, imagen

MOVIDA = ResultadoMovimiento(60., 60, 0, .9, True)
QUIETA = ResultadoMovimiento(.2, 0, 0, .9, False)
DUDOSA = ResultadoMovimiento(0., 0, 0, 0., False, False)


class Reloj:
    def __init__(self):
        self.t = 100.

    def __call__(self):
        return self.t


def marcadores():
    return A.registrar(CAM0, [imagen(CAM0)])[0]


def error_z295(cal, cam_real):
    uv = np.stack(np.meshgrid(np.linspace(100, 540, 6), np.linspace(80, 400, 5)), -1).reshape(-1, 2)
    return float(np.nanmax(np.linalg.norm(cal.pixel_a_base(uv, Z_CINTA) - pixel_a_plano(cam_real, uv, Z_CINTA), axis=1)))


def correr(auto, imgs, mov, n=40):
    """Alimenta `n` cuadros (cíclicos); devuelve el primer Resultado o None."""
    for k in range(n):
        r = auto.paso(imgs[k % len(imgs)], mov)
        if r is not None:
            return r
    return None


class TestEstables(unittest.TestCase):
    def test_exige_n_detecciones_y_poco_jitter(self):
        c = np.array([[10., 10], [60, 10], [60, 60], [10, 60]])
        hist = [{1: c + .1 * k, 2: c + 100} for k in range(4)]
        self.assertEqual(AC.estables(hist, {1, 2}), {})                    # solo 4 detecciones
        hist.append({1: c + .4, 2: c + 100})
        self.assertEqual(sorted(AC.estables(hist, {1, 2})), [1, 2])
        hist.append({1: c + 3., 2: c + 100})                               # el 1 salta 3 px
        self.assertEqual(sorted(AC.estables(hist, {1, 2})), [2])
        self.assertEqual(AC.estables(hist, {1, 2, 3}).keys(), {2})         # el 3 no está registrado/visto

    def test_marcador_que_falta_en_una_deteccion(self):
        c = np.array([[10., 10], [60, 10], [60, 60], [10, 60]])
        hist = [{1: c} for _ in range(5)]
        hist[2] = {}
        self.assertEqual(AC.estables(hist, {1}), {})


class TestAuto(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.marc = marcadores()
        cls.imgs1 = [imagen(CAM1, seed=s) for s in range(3)]

    def auto(self, marc=None, reloj=None, base='/tmp/no_se_usa'):
        return AC.AutoCalibAruco(base, marc or self.marc, CAM0.K, CAM0.dist, Z_CINTA, (640, 480), cada=3, reloj=reloj or Reloj())

    def test_camara_movida_recalibra_y_acierta_en_z295(self):
        a = self.auto()
        r = correr(a, self.imgs1, MOVIDA)
        self.assertIsNotNone(r)
        e = error_z295(r.cal, CAM1)
        print(f'\n  autocalibración: error píxel→base z=295 máx {e:.2f} mm, rms {a.estado["rms_px"]:.2f} px, calibrados {a.estado["calibrados"]}')
        self.assertLess(e, 2.)
        self.assertLessEqual(a.estado['rms_px'], 1.5)
        self.assertEqual((a.estado['estado'], a.estado['origen']), ('ok', 'aruco_auto'))
        self.assertEqual(a.estado['calibrados'], sorted(self.marc))
        self.assertIsNotNone(a.estado['ultima'])
        self.assertLess(np.linalg.norm(a.estado['centro_mm'] - CAM1.centro_mm), 10.)
        self.assertEqual(r.cal.estado, 'medida')

    def test_sin_disparador_no_recalibra(self):
        a = self.auto()
        self.assertIsNone(correr(a, self.imgs1, QUIETA, 60))
        self.assertIsNone(correr(a, self.imgs1, None, 60))
        self.assertEqual(a.estado['estado'], 'ok')
        self.assertEqual(a.estado['vistos'], sorted(self.marc))

    def test_verificacion_dudosa_dispara(self):
        self.assertIsNotNone(correr(self.auto(), self.imgs1, DUDOSA))

    def test_a_demanda(self):
        a = self.auto()
        self.assertIsNone(correr(a, self.imgs1, QUIETA, 20))
        self.assertIn('pedida', a.pedir())
        self.assertEqual(a.estado['estado'], 'esperando marcadores')
        self.assertIsNotNone(correr(a, self.imgs1, QUIETA))

    def test_menos_de_3_marcadores_no_cambia_y_espera(self):
        reloj = Reloj()
        a = self.auto(reloj=reloj)
        pocas = [imagen(CAM1, ids=(0, 1), seed=s) for s in range(3)]
        self.assertIsNone(correr(a, pocas, MOVIDA, 60))
        self.assertEqual(a.estado['estado'], 'esperando marcadores')
        self.assertEqual(a.estado['vistos'], [0, 1])
        a.pedir()
        reloj.t += AC.ESPERA_DEMANDA_S + 1
        a.paso(pocas[0], QUIETA)
        self.assertTrue(a.estado['estado'].startswith('rechazada'), a.estado)

    def test_rms_alto_se_rechaza_y_no_cambia(self):
        malos = {i: E + np.array([[9., -7, 0]]) * (k + 1) for k, (i, E) in enumerate(self.marc.items())}
        a = self.auto(marc=malos)
        self.assertIsNone(correr(a, self.imgs1, MOVIDA, 80))
        self.assertTrue(a.estado['estado'].startswith('rechazada'), a.estado)
        self.assertIsNone(a.estado['ultima'])

    def test_no_repite_enseguida_si_solo_es_dudosa(self):
        reloj = Reloj()
        a = self.auto(reloj=reloj)
        self.assertIsNotNone(correr(a, self.imgs1, DUDOSA))
        reloj.t += 5.
        self.assertIsNone(correr(a, self.imgs1, DUDOSA))          # < 30 s desde la última aceptada
        self.assertIsNone(correr(a, self.imgs1, MOVIDA))          # 17/12: los ArUco siguen en su sitio: fue una mano o una caja
        self.assertIsNotNone(correr(a, [imagen(CAM0, seed=s) for s in range(3)], QUIETA))       # movida de verdad: sí, lo diga quien lo diga

    def test_guardar_con_bak_y_origen(self):
        with TemporaryDirectory() as d:
            d = Path(d)
            cal0 = AC.calibrar(imagen(CAM0), self.marc, CAM0.K, CAM0.dist, Z_CINTA)[1]
            cal0.guardar(d / 'cinta_base.yaml')
            guardar_camara(CAM0, d / 'camara_robot.yaml', {'z_cinta_mm': Z_CINTA, 'origen': 'robot'})
            (d / 'referencia_camara.png').write_bytes(b'x')
            a = self.auto(base=d)
            r = correr(a, self.imgs1, MOVIDA)
            self.assertIn('guardada', a.guardar(r))
            self.assertEqual(len(list(d.glob('cinta_base_*.bak'))), 1)
            self.assertEqual(len(list(d.glob('camara_robot_*.bak'))), 1)
            self.assertEqual(len(list(d.glob('referencia_camara_*.bak'))), 1)
            self.assertLess(np.linalg.norm(cargar_camara(d / 'camara_robot.yaml').centro_mm - CAM1.centro_mm), 10.)
            self.assertLess(error_z295(CalibracionCinta.cargar(d / 'cinta_base.yaml'), CAM1), 2.)
            import yaml
            self.assertEqual(yaml.safe_load((d / 'camara_robot.yaml').read_text())['origen'], 'aruco_auto')
            self.assertEqual(tuple(__import__('cv2').imread(str(d / 'referencia_camara.png')).shape[:2]), (480, 640))

    def test_en_simulacion_no_escribe_la_calibracion_real(self):
        with TemporaryDirectory() as d:
            d = Path(d)
            a = self.auto(base=d)
            a.escribir = False
            r = correr(a, self.imgs1, MOVIDA)
            self.assertIn('solo en memoria', a.guardar(r))
            self.assertEqual(list(d.iterdir()), [])

    def test_desde_carpeta(self):
        with TemporaryDirectory() as d:
            d = Path(d)
            cal0 = AC.calibrar(imagen(CAM0), self.marc, CAM0.K, CAM0.dist, Z_CINTA)[1]
            with self.assertRaisesRegex(ValueError, 'faltan'):
                AC.AutoCalibAruco.desde_carpeta(d, cal0)
            A.guardar_marcadores(self.marc, d / A.NOMBRE_MARCADORES)
            guardar_camara(CAM0, d / 'camara_robot.yaml', {'z_cinta_mm': Z_CINTA, 'origen': 'robot'})
            a = AC.AutoCalibAruco.desde_carpeta(d, cal0)
            self.assertEqual((a.estado['origen'], a.estado['registrados']), ('robot', sorted(self.marc)))
            self.assertEqual(a.z_cinta_mm, Z_CINTA)


class FuenteImagenes:
    def __init__(self, imgs):
        self.imgs, self.k = imgs, 0

    def siguiente(self):
        time.sleep(0.01)
        self.k += 1
        return self.imgs[self.k % len(self.imgs)].copy()

    def cerrar(self):
        pass


class DetectorFalso:
    """Movimiento siempre «movida» (hasta que la sesión lo reemplaza al recalibrar)."""

    def medir(self, gris):
        return MOVIDA


class TestSesion(unittest.TestCase):
    def test_bloqueo_hasta_recalibrar_y_cambio_en_caliente(self):
        from irb120_vision.vista_cw import SesionCW
        marc = marcadores()
        cal0 = AC.calibrar(imagen(CAM0), marc, CAM0.K, CAM0.dist, Z_CINTA)[1]
        with TemporaryDirectory() as d:
            d = Path(d)
            cal0.guardar(d / 'cinta_base.yaml')
            guardar_camara(CAM0, d / 'camara_robot.yaml', {'z_cinta_mm': Z_CINTA, 'origen': 'robot'})
            A.guardar_marcadores(marc, d / A.NOMBRE_MARCADORES)
            auto = AC.AutoCalibAruco(d, marc, CAM0.K, CAM0.dist, Z_CINTA, (640, 480), cada=2)
            params = ParametrosCW(poligono_px=[[100, 150], [540, 150], [540, 340], [100, 340]], area_min_px=1500, area_max_px=14000)
            ref = np.full((480, 640), 110, np.uint8)
            s = SesionCW(FuenteImagenes([imagen(CAM1, seed=k) for k in range(3)]), params, d, cal0, referencia=ref, simulado=True, autocalib=auto)
            s.mov_det = DetectorFalso()
            avisos = []
            s.al_recalibrar.append(avisos.append)
            hilo = threading.Thread(target=s.bucle, daemon=True)
            hilo.start()
            try:
                t = time.monotonic()
                while time.monotonic() - t < 3. and not any('cámara movida' in m for m in s.instantanea()['motivos']):
                    time.sleep(0.02)
                self.assertTrue(any('cámara movida' in m for m in s.instantanea()['motivos']), 'el bloqueo debe estar mientras no se recalibra')
                self.assertIs(s.calib, cal0)
                s.manejar('/recalibrar_aruco', {})
                t = time.monotonic()
                while time.monotonic() - t < 15. and s.calib is cal0:
                    time.sleep(0.05)
                self.assertIsNot(s.calib, cal0, s.autocalib.estado)
                time.sleep(0.2)
                inst = s.instantanea()
                self.assertFalse(any('cámara movida' in m for m in inst['motivos']), inst['motivos'])
                self.assertIs(s.calib, avisos[0])
                self.assertLess(error_z295(s.calib, CAM1), 2.)
                self.assertEqual(s.estado()['aruco']['estado'], 'ok')
                self.assertEqual(s.estado()['aruco']['origen'], 'aruco_auto')
                self.assertLess(np.linalg.norm(cargar_camara(d / 'camara_robot.yaml').centro_mm - CAM1.centro_mm), 10.)
                self.assertTrue(list(d.glob('cinta_base_*.bak')))
                self.assertFalse(s.mov is not None and s.mov.movida)
            finally:
                s.parar.set()
                hilo.join(3)

    def test_sin_autocalib_el_endpoint_lo_dice(self):
        from irb120_vision.vista_cw import SesionCW
        s = SesionCW(FuenteImagenes([imagen(CAM1)]), ParametrosCW(), '/tmp', None)
        self.assertIn('desactivada', s.manejar('/recalibrar_aruco', {}))
        self.assertIsNone(s.estado()['aruco'])
        self.assertIsNone(s.datos_aruco())


if __name__ == '__main__':
    unittest.main()
