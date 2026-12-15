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


def con_fondo(img, fondo=None, **kw):
    """Detector con fondo (CW vacía = escena() sin objeto salvo que se pase otro) y su resultado sobre `img`."""
    d = DetectorCW(ParametrosCW(poligono_px=POL, **kw), escena() if fondo is None else fondo)
    return d, d.procesar(img)


def ruido(img, sigma=2., semilla=1):
    r = np.random.default_rng(semilla)
    return np.clip(img.astype(float) + r.normal(0, sigma, img.shape), 0, 255).astype(np.uint8)


class DetectorFondoTest(unittest.TestCase):
    """13/12: presencia por sustracción de fondo (ΔE en Lab) y clasificación por fracciones."""

    def test_negro_y_blanco_con_fondo(self):
        for c, clase in ((NEGRO, 'negro'), (BLANCO, 'blanco')):
            d, r = con_fondo(escena(c))
            self.assertEqual((d.modo, r.clase, r.motivo), ('fondo', clase, 'ok'))
            self.assertAlmostEqual(r.centro[0], 239.5, delta=1.5)
            self.assertAlmostEqual(r.centro[1], 159.5, delta=1.5)
            self.assertGreater(r.frac_negra if clase == 'negro' else r.frac_blanca, 0.95)

    def test_caja_negra_con_marco_blanco_entera(self):
        # 15/12: la tapa con marco blanco parte la mancha negra; la caja debe salir entera (tapa + caras), no solo un trozo
        img = escena(NEGRO, rect=(190, 120, 100, 90))
        cv2.rectangle(img, (190, 120), (250, 170), BLANCO, 4)          # marco de la tapa: separa la tapa de las caras
        d, r = con_fondo(img)
        self.assertEqual((r.clase, r.motivo), ('negro', 'ok'))
        self.assertGreater(r.area_px, 0.9 * 100 * 90)
        r0 = con_fondo(img, marco_cierre_px=0)[1]                      # sin unir: queda solo el trozo mayor
        self.assertLess(r0.area_px, 0.8 * 100 * 90)

    def test_objeto_de_color_es_no_seguro(self):
        for c in ((30, 30, 200), (200, 60, 30), (40, 160, 40), (120, 120, 120), (70, 110, 160), (60, 70, 90)):
            r = con_fondo(escena(c))[1]
            self.assertEqual((r.clase, r.motivo), ('no_seguro', 'color_desconocido'), c)

    def test_objeto_de_color_sin_fondo_sigue_invisible(self):
        self.assertEqual(detectar(escena((30, 30, 200))).clase, 'nada')      # modo antiguo: solo negro y blanco

    def test_vacia_con_ruido_y_cambio_de_luz_es_nada(self):
        d = DetectorCW(ParametrosCW(poligono_px=POL), escena())
        for k in range(8):
            self.assertEqual(d.procesar(ruido(escena(), 3., k)).clase, 'nada')
        self.assertEqual(d.procesar(ruido(escena(fondo=(90, 166, 194)), 2.)).clase, 'nada')   # exposición -10 %
        self.assertEqual(d.procesar(ruido(escena(fondo=(110, 204, 236)), 2.)).clase, 'nada')  # +10 %

    def test_sombra_no_es_objeto(self):
        sombra = tuple(int(c * 0.75) for c in AMARILLO)
        self.assertEqual(con_fondo(escena(sombra))[1].clase, 'nada')

    def test_partes_del_fondo_no_cuentan(self):
        # el fondo ya trae un sensor blanco, una etiqueta negra y una guarda oscura junto a donde cae la caja
        fijas = [(BLANCO, (330, 120, 25, 30)), ((20, 20, 20), (110, 190, 40, 25)), ((25, 25, 25), (150, 112, 120, 6))]
        fondo = escena(extra=fijas)
        d, r = con_fondo(fondo.copy(), fondo)
        self.assertEqual(r.clase, 'nada')
        for c, clase in ((NEGRO, 'negro'), (BLANCO, 'blanco')):
            img = escena(c, (250, 118, 75, 75), extra=fijas)      # junto al sensor y bajo la guarda, sin tocarlos
            r = d.procesar(img)
            self.assertEqual((r.clase, r.motivo), (clase, 'ok'), c)
            self.assertAlmostEqual(r.area_px / 75 ** 2, 1., delta=0.1)
        # una caja de color con las mismas partes fijas: no_seguro, no «nada»
        self.assertEqual(d.procesar(escena((30, 30, 200), (250, 118, 75, 75), extra=fijas)).clase, 'no_seguro')

    def test_fraccion_mixta_no_es_negro(self):
        img = escena(NEGRO, (200, 120, 80, 80), extra=[((30, 30, 200), (200, 120, 80, 30))])   # 37 % rojo
        r = con_fondo(img)[1]
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'color_desconocido'))
        self.assertLess(r.frac_negra, 0.8)

    def test_objeto_gris_oscuro_no_es_negro(self):
        r = con_fondo(escena((60, 60, 60)))[1]
        self.assertEqual(r.clase, 'no_seguro')

    def test_parcial_en_el_borde_del_area(self):
        r = con_fondo(escena(NEGRO, (60, 120, 80, 80)))[1]              # sale 40 px del recuadro: pasa del margen (20)
        self.assertEqual((r.clase, r.motivo), ('parcial', 'toca_borde'))
        r = con_fondo(escena(NEGRO, (330, 120, 150, 80)), None)[1]
        self.assertEqual(r.clase, 'parcial')

    def test_margen_mide_completo_un_objeto_que_asoma(self):
        # 10 px fuera del polígono por la izquierda, centro dentro: con margen se mide entero y se decide
        r = con_fondo(escena(NEGRO, (90, 130, 80, 80)))[1]
        self.assertEqual((r.clase, r.motivo), ('negro', 'ok'))
        self.assertGreater(r.area_px, 5900)   # 13/12: geometría del color, ~2 px por lado bajo el difuminado del borde
        # con margen 0 la misma caja queda cortada por el borde
        self.assertEqual(con_fondo(escena(NEGRO, (90, 130, 80, 80)), margen_px=0)[1].clase, 'parcial')

    def test_objeto_fuera_del_recuadro_ignorado(self):
        self.assertEqual(con_fondo(escena(NEGRO, (200, 260, 80, 40)))[1].clase, 'nada')

    def test_areas(self):
        self.assertEqual(con_fondo(escena(NEGRO, (200, 120, 20, 20)))[1].clase, 'nada')                       # < area_ruido
        r = con_fondo(escena(NEGRO, (200, 120, 35, 35)))[1]                                                    # 1225: entre ruido y mínimo
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'area_pequena'))
        r = con_fondo(escena(NEGRO, (200, 115, 80, 80)), area_max_px=5000)[1]
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'area_grande'))

    def test_dos_objetos(self):
        r = con_fondo(escena(NEGRO, (130, 120, 70, 70), extra=[(BLANCO, (260, 120, 70, 70))]))[1]
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'mezcla'))
        r = con_fondo(escena(NEGRO, (130, 120, 70, 70), extra=[((30, 30, 200), (260, 120, 70, 70))]))[1]
        self.assertEqual((r.clase, r.motivo), ('no_seguro', 'varios_objetos'))

    def test_fondo_con_caja_se_descarta_con_aviso(self):
        d = DetectorCW(ParametrosCW(poligono_px=POL), escena(NEGRO))
        self.assertEqual(d.modo, 'sin_fondo')
        self.assertIn('recalibra', d.aviso_fondo)
        self.assertEqual(d.procesar(escena(NEGRO)).clase, 'negro')       # modo antiguo: la caja sigue viéndose

    def test_fondo_adaptable_solo_en_vacio(self):
        d = DetectorCW(ParametrosCW(poligono_px=POL, fondo_vacio_cuadros=5, fondo_alfa=0.1), escena())
        L0 = d.fondo[0].copy()
        mas_claro = escena(fondo=(106, 197, 229))                         # +6 %, dentro de lo que la compensación no absorbe del todo
        for _ in range(40):
            self.assertEqual(d.procesar(mas_claro).clase, 'nada')
        self.assertGreater(float(np.median(d.fondo[0] - L0)), 2.)          # el fondo siguió la luz
        # con un objeto presente el fondo no cambia, ni siquiera donde está el objeto
        antes = [c.copy() for c in d.fondo]
        for _ in range(60):
            self.assertEqual(d.procesar(escena(NEGRO, fondo=(106, 197, 229))).clase, 'negro')
        self.assertTrue(all(np.array_equal(a, b) for a, b in zip(antes, d.fondo)))

    def test_imagen_de_otro_tamano_cae_a_modo_antiguo(self):
        d = DetectorCW(ParametrosCW(poligono_px=POL), escena())
        img = np.full((360, 600, 3), AMARILLO, np.uint8)
        img[120:200, 200:280] = NEGRO
        self.assertEqual(d.procesar(img).clase, 'negro')


class ParametrosTest(unittest.TestCase):
    def test_defectos_y_perfil(self):
        p = ParametrosCW.desde_perfil(perfil(area_min_px=2000, poligono_px=POL))
        self.assertEqual((p.area_min_px, p.votos, p.L_negro_max), (2000, 5, 25))
        self.assertEqual((p.margen_px, p.dE_umbral, p.acuerdo_min, p.parada_px), (30, 14, 0.8, 3.0))
        r = ParametrosCW.desde_perfil({'fotometria': {'balance_bgr': [1.6, 1, 1.1]}}, recuadro=POL)
        self.assertEqual((r.poligono_px, r.balance_bgr), (POL, [1.6, 1, 1.1]))

    def test_invalidos(self):
        for cw in ({'rara': 1}, {'votos': 0}, {'votos': 2.5}, {'relleno_min': 0}, {'area_min_px': 99999},
                   {'poligono_px': [[0, 0], [1, 1]]}, {'poligono_px': [[0, 0]] * 4}, {'L_negro_max': 'a'},
                   {'acuerdo_min': 0.4}, {'fondo_alfa': 0.9}, {'frac_negra_min': 0}, {'parada_salida_px': 1, 'parada_px': 3},
                   {'fondo_vacio_cuadros': 0}, {'dE_umbral': 0}):
            with self.assertRaises(ValueError, msg=cw):
                ParametrosCW.desde_perfil(perfil(**cw))
        with self.assertRaises(ValueError):
            ParametrosCW.desde_perfil({'cw': [], 'fotometria': {}})


def R(clase, centro=(100., 100.)):
    return ResultadoCW(clase, 'ok', 3000, centro)


def correr(voto, clases, centro=(100., 100.)):
    return [voto.actualizar(R(c, centro) if c != 'nada' else ResultadoCW()) for c in clases]


class VotoTest(unittest.TestCase):
    def test_decide_con_objeto_detenido(self):
        v = VotoCW(ParametrosCW())
        out = correr(v, ['negro'] * 10)
        self.assertTrue(all(o['decision'] is None for o in out[:9]))
        self.assertEqual((out[9]['decision'], out[9]['id'], out[9]['estado']), ('negro', 1, 'DECIDIDO'))
        self.assertTrue(out[9]['detenido'])
        self.assertEqual(out[9]['posicion'], (100., 100.))

    def test_en_movimiento_no_decide(self):
        v = VotoCW(ParametrosCW())
        for i in range(40):
            o = v.actualizar(R('negro', (100. + i * 5, 50.)))
        self.assertIsNone(o['decision'])
        self.assertFalse(o['detenido'])
        self.assertEqual(o['estado'], 'LLEGANDO')

    def test_cuadro_suelto_no_altera(self):
        v = VotoCW(ParametrosCW())
        correr(v, ['negro'] * 4 + ['blanco'] + ['negro'] * 5)       # un blanco suelto en la ventana: 90 % de acuerdo
        o = correr(v, ['blanco', 'negro', 'nada', 'negro', 'no_seguro', 'negro'])
        self.assertTrue(all(x['decision'] == 'negro' and x['id'] == 1 for x in o))

    def test_sin_acuerdo_no_seguro(self):
        v = VotoCW(ParametrosCW())
        out = correr(v, ['negro', 'blanco'] * 5)
        self.assertEqual(out[-1]['decision'], 'no_seguro')
        v = VotoCW(ParametrosCW())
        self.assertEqual(correr(v, ['no_seguro'] * 10)[-1]['decision'], 'no_seguro')

    def test_latch_nunca_cambia_hasta_ausencia(self):
        v = VotoCW(ParametrosCW())
        correr(v, ['negro'] * 10)
        o = correr(v, ['blanco'] * 30 + ['no_seguro'] * 30)
        self.assertTrue(all(x['decision'] == 'negro' and x['id'] == 1 for x in o))
        o = correr(v, ['nada'] * 4)                                # 4 < 5 cuadros ausentes: sigue
        self.assertEqual(o[-1]['decision'], 'negro')
        o = correr(v, ['nada'])
        self.assertIsNone(o[0]['decision'])
        self.assertEqual(o[0]['estado'], 'VACIO')
        o = correr(v, ['blanco'] * 10)
        self.assertEqual((o[-1]['decision'], o[-1]['id']), ('blanco', 2))

    def test_ausencia_aislada_no_reinicia(self):
        v = VotoCW(ParametrosCW())
        correr(v, ['negro'] * 10)
        o = correr(v, ['nada', 'negro', 'nada', 'nada', 'negro'])
        self.assertTrue(all(x['decision'] == 'negro' for x in o))

    def test_parcial_no_decide(self):
        v = VotoCW(ParametrosCW())
        o = correr(v, ['parcial'] * 30)
        self.assertIsNone(o[-1]['decision'])
        self.assertTrue(o[-1]['detenido'])
        o = correr(v, ['negro'] * 10)                               # ya recortado del todo: decide
        self.assertEqual(o[-1]['decision'], 'negro')

    def test_detenido_con_tolerancia_e_histeresis(self):
        v = VotoCW(ParametrosCW())
        for i in range(9):
            o = v.actualizar(R('negro', (100. + i * 10, 50.)))
        self.assertFalse(o['detenido'])
        for i in range(10):                                         # vibra 2,5 px: detenido
            o = v.actualizar(R('negro', (200. + (i % 2) * 2.5, 60.)))
        self.assertTrue(o['detenido'])
        self.assertAlmostEqual(o['posicion'][0], 201.25, delta=1.3)
        o = v.actualizar(R('negro', (205.5, 60.)))                   # rango 5,5: sale del umbral de entrada (3) pero no del de salida (6)
        self.assertTrue(o['detenido'])
        o = v.actualizar(R('negro', (215., 60.)))                    # un centro errático suelto no rompe el «detenido»
        o = v.actualizar(R('negro', (200., 60.)))
        self.assertTrue(o['detenido'])
        for i in range(10):
            o = v.actualizar(R('negro', (210. + i * 3, 60.)))        # se mueve de verdad
        self.assertFalse(o['detenido'])
        self.assertIsNone(o['posicion'])
        self.assertEqual(o['decision'], 'negro')                     # la decisión sigue enganchada

    def test_otro_objeto_sin_pasar_por_vacio(self):
        v = VotoCW(ParametrosCW())
        correr(v, ['negro'] * 10)
        o = correr(v, ['blanco'] * 20, centro=(300., 100.))          # centro a 200 px del decidido, sostenido
        self.assertEqual(o[-1]['decision'], 'blanco')
        self.assertEqual(o[-1]['id'], 2)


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
