import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
import urllib.request

import cv2
import numpy as np
import yaml

from irb120_vision.detector_cw import DetectorCW, ParametrosCW, ResultadoCW, VotoCW
from irb120_vision.encuadre import crear_servidor
from irb120_vision.vista_cw import SesionCW, leer_recuadro, parametros_con_recuadro

POL = [[100, 100], [400, 110], [400, 230], [100, 220]]
AMARILLO, NEGRO, BLANCO = (100, 185, 215), (15, 15, 15), (240, 240, 240)


def escena(color=None, rect=(200, 120, 80, 80), fondo=AMARILLO, extra=()):
    img = np.empty((300, 500, 3), np.uint8)
    img[:] = fondo
    for c, (x, y, w, h) in ([(color, rect)] if color else []) + list(extra):
        img[y:y + h, x:x + w] = c
    return img


def detectar(img, **kw):
    return DetectorCW(ParametrosCW(poligono_px=POL, **kw)).procesar(img)


def perfil(**cw):
    p = {'fotometria': {'balance_bgr': None}}
    if cw:
        p['cw'] = cw
    return p


class DetectorTest(unittest.TestCase):
    def test_negro_y_blanco(self):
        r = detectar(escena(NEGRO))
        self.assertEqual((r.clase, r.motivo), ('negro', 'ok'))
        self.assertAlmostEqual(r.centro[0], 239.5, delta=1.5)
        self.assertAlmostEqual(r.centro[1], 159.5, delta=1.5)
        self.assertGreater(r.relleno, 0.95)
        self.assertLess(r.L_mediana, 10)
        self.assertEqual(r.rect[1][0] * r.rect[1][1] > 5000, True)
        self.assertEqual(detectar(escena(BLANCO)).clase, 'blanco')

    def test_sombra_no_es_objeto(self):
        sombra = tuple(int(c * 0.6) for c in AMARILLO)
        self.assertEqual(detectar(escena(sombra)).clase, 'nada')

    def test_colores_no_negro_ni_blanco(self):
        for c in ((120, 120, 120), (30, 30, 200), (5, 40, 15)):
            self.assertNotIn(detectar(escena(c)).clase, ('negro', 'blanco'), c)

    def test_verde_oscuro_croma_alto(self):
        c = (0, 40, 8)
        lab = cv2.cvtColor(np.uint8([[c]]), cv2.COLOR_BGR2LAB)[0, 0].astype(int)
        self.assertLess(lab[0] * 100 / 255, 25)
        r = detectar(escena(c))
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'color_oscuro'))
        self.assertGreater(r.croma_mediana, 25)

    def test_area_chica_y_grande(self):
        self.assertEqual(detectar(escena(NEGRO, (200, 120, 30, 30))).clase, 'nada')
        r = detectar(escena(NEGRO, (200, 115, 80, 80)), area_max_px=5000)
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'area_grande'))

    def test_relleno_bajo(self):
        img = escena(NEGRO, (120, 125, 200, 14), extra=[(NEGRO, (120, 125, 14, 100))])  # forma en L
        r = detectar(img, area_min_px=500)
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'relleno'))

    def test_dos_colores(self):
        r = detectar(escena(NEGRO, (130, 120, 70, 70), extra=[(BLANCO, (260, 120, 70, 70))]))
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'mezcla'))

    def test_fuera_del_poligono_ignorado(self):
        self.assertEqual(detectar(escena(NEGRO, (200, 240, 80, 40))).clase, 'nada')

    def test_parcial(self):
        r = detectar(escena(NEGRO, (60, 120, 80, 80)))
        self.assertEqual((r.clase, r.motivo), ('parcial', 'toca_borde'))

    def test_poligono_fuera_de_imagen_y_sin_poligono(self):
        with self.assertRaises(ValueError):
            DetectorCW(ParametrosCW()).procesar(escena())
        with self.assertRaises(ValueError):
            DetectorCW(ParametrosCW(poligono_px=[[100, 100], [900, 100], [900, 200], [100, 200]])).procesar(escena())

    def test_balance_se_aplica(self):
        d = DetectorCW(ParametrosCW(poligono_px=POL, balance_bgr=[1.0, 1.0, 1.0]))
        self.assertEqual(d.procesar(escena(NEGRO)).clase, 'negro')


class ParametrosTest(unittest.TestCase):
    def test_defectos_y_perfil(self):
        p = ParametrosCW.desde_perfil(perfil(area_min_px=2000, poligono_px=POL))
        self.assertEqual((p.area_min_px, p.votos, p.L_negro_max), (2000, 5, 25))
        r = ParametrosCW.desde_perfil({'fotometria': {'balance_bgr': [1.6, 1, 1.1]}}, recuadro=POL)
        self.assertEqual((r.poligono_px, r.balance_bgr), (POL, [1.6, 1, 1.1]))

    def test_invalidos(self):
        for cw in ({'rara': 1}, {'votos': 0}, {'votos': 2.5}, {'relleno_min': 0}, {'area_min_px': 99999},
                   {'poligono_px': [[0, 0], [1, 1]]}, {'poligono_px': [[0, 0]] * 4}, {'L_negro_max': 'a'}):
            with self.assertRaises(ValueError, msg=cw):
                ParametrosCW.desde_perfil(perfil(**cw))
        with self.assertRaises(ValueError):
            ParametrosCW.desde_perfil({'cw': [], 'fotometria': {}})


def R(clase, centro=(100., 100.)):
    return ResultadoCW(clase, 'ok', 3000, centro)


class VotoTest(unittest.TestCase):
    def alimentar(self, voto, clases):
        return [voto.actualizar(R(c) if c != 'nada' else ResultadoCW()) for c in clases]

    def test_decide_a_los_cinco(self):
        v = VotoCW(ParametrosCW())
        out = self.alimentar(v, ['negro'] * 5)
        self.assertIsNone(out[3]['decision'])
        self.assertEqual((out[4]['decision'], out[4]['id']), ('negro', 1))

    def test_cuadro_suelto_malo(self):
        v = VotoCW(ParametrosCW())
        self.alimentar(v, ['negro'] * 5)
        out = self.alimentar(v, ['blanco', 'negro', 'nada', 'negro'])
        self.assertTrue(all(o['decision'] == 'negro' for o in out))

    def test_contrario_y_no_seguro(self):
        v = VotoCW(ParametrosCW())
        self.alimentar(v, ['negro'] * 5)
        out = self.alimentar(v, ['blanco'] * 5 + ['negro'] * 9)
        self.assertEqual(out[3]['decision'], 'negro')
        self.assertEqual(out[4]['decision'], 'no_seguro')
        self.assertEqual(out[-1]['decision'], 'no_seguro')
        v = VotoCW(ParametrosCW())
        self.alimentar(v, ['blanco'] * 5)
        self.assertEqual(self.alimentar(v, ['no_seguro'] * 5)[-1]['decision'], 'no_seguro')
        v = VotoCW(ParametrosCW())
        self.assertEqual(self.alimentar(v, ['no_seguro'] * 5)[-1]['decision'], 'no_seguro')

    def test_salida_y_nuevo_id(self):
        v = VotoCW(ParametrosCW())
        self.alimentar(v, ['blanco'] * 6)
        out = self.alimentar(v, ['nada'] * 4)
        self.assertEqual(out[-1]['decision'], 'blanco')
        self.assertIsNone(self.alimentar(v, ['nada'])[0]['decision'])
        out = self.alimentar(v, ['negro'] * 5)
        self.assertEqual((out[-1]['decision'], out[-1]['id']), ('negro', 2))

    def test_detenido(self):
        v = VotoCW(ParametrosCW())
        for i in range(9):
            o = v.actualizar(R('negro', (100. + i * 10, 50.)))
        self.assertFalse(o['detenido'])
        for _ in range(10):
            o = v.actualizar(R('negro', (200., 60.)))
        self.assertTrue(o['detenido'])
        self.assertEqual(o['posicion'], (200., 60.))
        o = v.actualizar(R('negro', (205., 60.)))
        self.assertFalse(o['detenido'])
        self.assertIsNone(o['posicion'])


class Fuente:
    def __init__(self, img):
        self.img, self.efectivos, self.cerrada = img, {}, False

    def siguiente(self):
        return self.img.copy()

    def cerrar(self):
        self.cerrada = True


class WebTest(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.base = Path(self.tmp.name)
        self.fuente = Fuente(escena(NEGRO))
        self.sesion = SesionCW(self.fuente, ParametrosCW(), self.base)
        self.srv = crear_servidor(self.sesion, 0)
        self.url = f'http://127.0.0.1:{self.srv.server_address[1]}'
        self.hilos = [threading.Thread(target=self.sesion.bucle, daemon=True),
                      threading.Thread(target=self.srv.serve_forever, daemon=True)]
        for h in self.hilos:
            h.start()

    def tearDown(self):
        self.sesion.parar.set()
        self.srv.shutdown()
        self.srv.server_close()
        for h in self.hilos:
            h.join(3)
        self.tmp.cleanup()

    def pedir(self, ruta, post=False):
        req = urllib.request.Request(self.url + ruta, method='POST' if post else 'GET', data=b'' if post else None)
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.read().decode()

    def esperar(self, cond):
        with self.sesion.cond:
            self.assertTrue(self.sesion.cond.wait_for(cond, timeout=5))

    def test_flujo_completo(self):
        self.esperar(lambda: self.sesion.numero > 1)
        self.assertIn('Dibujar recuadro', self.pedir('/'))
        e = json.loads(self.pedir('/estado'))
        self.assertIsNone(e['poligono'])
        self.assertIn('recuadro', e['error'])
        # recuadro: se guarda, se aplica y se respalda el anterior
        p = ','.join(f'{x},{y}' for x, y in POL)
        self.assertIn('guardado', self.pedir('/recuadro?p=' + p, True))
        self.assertEqual(leer_recuadro(self.base)['poligono_px'], POL)
        self.assertFalse((self.base / 'recuadro_cw.yaml.bak').exists())
        self.pedir('/recuadro?p=' + p.replace('100,100', '101,100'), True)
        self.assertEqual(yaml.safe_load((self.base / 'recuadro_cw.yaml.bak').read_text())['poligono_px'], POL)
        self.assertIn('fuera', self.pedir('/recuadro?p=0,0,900,0,900,50,0,50', True))
        self.esperar(lambda: self.sesion.res is not None and self.sesion.res.clase == 'negro')
        e = json.loads(self.pedir('/estado'))
        self.assertEqual(e['clase'], 'negro')
        self.assertGreater(e['area_px'], 5000)
        with self.assertRaises(urllib.error.HTTPError):
            self.pedir('/recuadro', True)
        # área de referencia
        self.pedir('/area_ref', True)
        self.esperar(lambda: self.sesion.areas is None)
        a = leer_recuadro(self.base)
        self.assertEqual(a['area_min_px'], round(0.6 * a['area_referencia_px']))
        self.assertEqual(self.sesion.params.area_max_px, round(1.6 * a['area_referencia_px']))
        self.assertEqual(leer_recuadro(self.base)['poligono_px'], [[101, 100]] + POL[1:])
        # el yaml tiene prioridad sobre cw.poligono_px
        pr = parametros_con_recuadro(perfil(poligono_px=POL), self.base)
        self.assertEqual(pr.poligono_px, [[101, 100]] + POL[1:])
        self.assertEqual(pr.area_min_px, a['area_min_px'])
        # salir
        self.pedir('/salir', True)
        self.assertTrue(self.sesion.parar.wait(3))


if __name__ == '__main__':
    unittest.main()
