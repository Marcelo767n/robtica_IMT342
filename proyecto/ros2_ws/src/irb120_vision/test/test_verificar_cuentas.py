"""verificar_cuentas: posturas altas para la cola, comparación punta vista vs controlador, veredicto y pista de eje.

Todo con datos constantes (sin salidas/, que no está en git): cámara sintética con los números de la calibración del 12/12
y las 6 posturas altas reales. Sin robot ni cámara reales."""
import csv
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np

from irb120_control.panel.verificacion import fk_matriz
from irb120_vision import calib_robot as CR
from irb120_vision import mover_cola as M
from irb120_vision import proponer_retiro as PR
from irb120_vision import verificar_cuentas as V
from irb120_vision.toque_robot import CAMPOS

# Cámara del 12/12 (camara_robot_20261212_030348.yaml): f = 740 px, sin distorsión
CAM = CR.CamaraRobot(np.array([[740., 0, 320.], [0, 740., 240.], [0, 0, 1.]]), np.zeros(5),
                     np.array([[0.1924843119529095], [-3.005111090964104], [0.8163567068683619]]),
                     np.array([[590.2902146300366], [208.3626207449706], [944.6373191044103]]), (640, 480))
Q = V.POSTURAS_12_12


def _cuaternion(R):
    w = np.sqrt(1. + R[0, 0] + R[1, 1] + R[2, 2]) / 2.
    return [w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)]


def fila_de(q, etiqueta):
    """Fila tipo toques_robot.csv que escribiría el controlador estando en q (por FK)."""
    T = fk_matriz(list(q), 'brida')
    brida = T[:3, 3] * 1000.
    punta = brida + T[:3, 2] * 168.
    w, x, y, z = _cuaternion(T[:3, :3])
    f = {'fecha': '2026-12-15T10:00:00', 'etiqueta': etiqueta, 'X': f'{punta[0]:.2f}', 'Y': f'{punta[1]:.2f}', 'Z': f'{punta[2]:.2f}',
         'brida_x': f'{brida[0]:.2f}', 'brida_y': f'{brida[1]:.2f}', 'brida_z': f'{brida[2]:.2f}', 'qw': w, 'qx': x, 'qy': y, 'qz': z,
         'inclinacion_deg': 35., 'punta_mm': 168.}
    f.update({f'j{i + 1}': f'{q[i]:.3f}' for i in range(6)})
    return f


FILAS = [fila_de(q, f'cta_{i}') for i, q in enumerate(Q.values(), 1)]


def deteccion_real(q_real, fila_ctrl):
    """Lo que vería la cámara con los dedos en q_real (el controlador cree estar en fila_ctrl)."""
    real = fila_de(q_real, fila_ctrl['etiqueta'])
    uv = CR.base_a_pixel(CAM, np.array([float(real['X']), float(real['Y']), float(real['Z'])]))
    return {'u': float(uv[0]), 'v': float(uv[1]), 'area': 900., 'ang': V.angulo_previsto(CAM, real)}


def detecciones(delta=None, eje=0, n=6):
    d = {}
    for i, (q, f) in enumerate(zip(Q.values(), FILAS)):
        qr = list(q)
        if delta:
            qr[eje] += delta
        d[f['etiqueta']] = (deteccion_real(qr, f), '') if i < n else (None, 'se ven 0 dedos azules (se necesitan 2)')
    return d


class Veredicto(unittest.TestCase):
    def test_sin_error_es_coherente(self):
        inf = V.evaluar(CAM, FILAS, detecciones())
        self.assertEqual(inf['veredicto'], 'COHERENTE')
        self.assertEqual(V.codigo_salida(inf), 0)
        self.assertLess(inf['resumen']['max_mm'], 0.05)
        self.assertLess(inf['resumen']['ang_max_deg'], 0.05)
        self.assertIsNone(inf['pista'])
        self.assertIn('COHERENTE no autoriza a bajar', V.texto_informe(inf))

    def test_funcion_veredicto_en_los_limites(self):
        self.assertEqual(V.veredicto([4., 4., 4., 8.]), 'COHERENTE')
        self.assertEqual(V.veredicto([4., 4., 4., 8.1]), 'DUDOSO')
        self.assertEqual(V.veredicto([4.1, 4.1, 4.1, 4.1]), 'DUDOSO')
        self.assertEqual(V.veredicto([15., 15., 15., 15.]), 'DUDOSO')
        self.assertEqual(V.veredicto([15.1, 15.1, 15.1, 15.1]), 'MAL CONTADO')
        self.assertEqual(V.veredicto([1., 1., 1.]), 'INSUFICIENTE')
        self.assertEqual(V.veredicto([]), 'INSUFICIENTE')

    def test_una_mala_deteccion_se_descarta(self):
        d = detecciones()                                  # como cal22 (12/12): un dedo tapado, línea de puntas a 56°
        et = FILAS[3]['etiqueta']
        det = d[et][0]
        d[et] = ({**det, 'u': det['u'] + 30., 'ang': (det['ang'] + 56.) % 180.}, '')
        inf = V.evaluar(CAM, FILAS, d)
        self.assertEqual(inf['veredicto'], 'COHERENTE')
        self.assertEqual(inf['resumen']['n_validas'], 5)
        self.assertIn('mala detección', V.texto_informe(inf))

    def test_error_real_del_eje_6_no_se_descarta(self):
        inf = V.evaluar(CAM, FILAS, detecciones(30., eje=5))      # gira la línea en todas: se conserva y se avisa
        self.assertEqual(inf['resumen']['n_validas'], 6)
        self.assertIn('revisa el eje 6', V.texto_informe(inf))

    def test_error_de_3_grados_en_j1(self):
        d = detecciones(3., eje=0)
        inf = V.evaluar(CAM, FILAS, d)
        self.assertNotEqual(inf['veredicto'], 'COHERENTE')
        self.assertEqual(V.codigo_salida(inf), 1)
        self.assertGreater(inf['resumen']['mediana_mm'], 20.)       # 3° en J1 a ~0,5 m del eje: ~27 mm
        mejor = inf['pista'][0]
        self.assertEqual(mejor['eje'], 'J1')
        self.assertAlmostEqual(mejor['delta_deg'], 3., delta=0.3)
        self.assertLess(mejor['residuo_px'], 1.)
        self.assertIn('HIPÓTESIS', V.texto_informe(inf))

    def test_error_en_j2_y_j3_con_las_posturas_altas(self):
        """J2 y J3 mueven la punta casi en el mismo plano vertical; con una sola cámara y estas 6 posturas pueden
        confundirse. La prueba exige solo lo cierto: que no sea COHERENTE y que el eje verdadero ajuste con residuo
        ~0 y con su δ (el ajuste con el eje verdadero siempre es exacto); si hay ambigüedad, el texto la dice.
        Medido sin ruido (δ = 3°): el eje verdadero deja 0,01 px y el siguiente 4-27 px (J3: J1 4 px, J2 11 px), o sea que
        en teoría se distinguen; con ruido de detección de ~1 px y pocas posturas J3 puede acercarse a J1, y J2 a J3."""
        for eje, nombre in ((1, 'J2'), (2, 'J3')):
            with self.subTest(eje=nombre):
                inf = V.evaluar(CAM, FILAS, detecciones(3., eje=eje))
                self.assertNotEqual(inf['veredicto'], 'COHERENTE')
                verdadero = next(s for s in inf['pista'] if s['eje'] == nombre)
                self.assertAlmostEqual(verdadero['delta_deg'], 3., delta=0.3)
                self.assertLess(verdadero['residuo_px'], 1.)
                otros = [s for s in inf['pista'] if s['eje'] != nombre]
                if min(s['residuo_px'] for s in otros) < V.AMBIGUO_FACTOR * max(verdadero['residuo_px'], .3):
                    self.assertIn('no se distinguen', V.texto_informe(inf))

    def test_menos_de_4_validas_es_insuficiente(self):
        inf = V.evaluar(CAM, FILAS, detecciones(n=3))
        self.assertEqual(inf['veredicto'], 'INSUFICIENTE')
        self.assertEqual(inf['resumen']['n_validas'], 3)
        self.assertEqual(V.codigo_salida(inf), 1)
        self.assertIn('SIN VALOR: se ven 0 dedos azules', V.texto_informe(inf))

    def test_rayo_que_no_baja_al_plano_es_sin_deteccion(self):
        fila = {**FILAS[0], 'Z': '5000'}                # el plano queda detrás de la cámara/encima de ella
        r = V.comparar_fila(CAM, fila, {'u': 320., 'v': 240., 'area': 1., 'ang': None})
        self.assertFalse(r['valida'])
        self.assertIn('no corta el plano', r['motivo'])


class Posturas(unittest.TestCase):
    def test_constantes_son_las_del_12_12(self):
        self.assertEqual(len(Q), 6)
        for q in Q.values():
            p, inc = M.fk_punta(q, 168.)
            self.assertGreaterEqual(p[2], 429.9)
            self.assertAlmostEqual(inc, 35., delta=.1)

    def test_propuestas(self):
        props = V.posturas(sello='T1')
        self.assertEqual(len(props), 2)
        etiquetas, previo, q_ant = [], [0.] * 6, None
        for pr, esperados in zip(props, (1, 5)):
            self.assertEqual(pr['partida'], [round(v, 3) for v in previo])
            self.assertEqual(pr['z_min'], 400)
            regs = [p for p in pr['secuencia'] if 'registrar' in p]
            self.assertEqual(len(regs), esperados)
            for paso in pr['secuencia']:
                self.assertIsNone(M.validar(paso['q'], previo))                       # salto ≤ 30° y límites
                self.assertLessEqual(max(abs(a - b) for a, b in zip(paso['q'], previo)), 25. + 1e-6)
                self.assertGreaterEqual(M.tramo_z_min(previo, paso['q'], 168.), 400.)
                previo = paso['q']
                if 'registrar' in paso:
                    self.assertEqual(paso['pausa_s'], 3)
                    etiquetas.append(paso['registrar'])
        self.assertEqual(etiquetas, [f'ctaT1_{i:02d}' for i in range(1, 7)])
        self.assertFalse(any(e.lower().startswith('cal') for e in etiquetas))
        # copia exacta de las 6 posturas, cada una una sola vez
        vistas = [p['q'] for pr in props for p in pr['secuencia'] if 'registrar' in p]
        self.assertEqual(sorted(vistas), sorted([PR._redondear(q) for q in Q.values()]))

    def test_la_primera_es_la_mas_cercana_a_desde(self):
        desde = Q['cal24']
        props = V.posturas(desde=desde, sello='T2')
        self.assertEqual(props[0]['secuencia'][-1]['q'], PR._redondear(Q['cal24']))
        self.assertEqual(len(props[0]['secuencia']), 1)                                # ya está ahí: sin traslado
        self.assertEqual(props[0]['partida'], list(desde))
        self.assertEqual(props[1]['partida'], PR._redondear(Q['cal24']))

    def test_desde_lejos_parte_en_tramos_y_falla_bajo_el_piso(self):
        props = V.posturas(desde=[0, 0, 0, 0, 0, 0], sello='T3')
        self.assertGreaterEqual(len(props[0]['secuencia']), 3)
        with self.assertRaises(PR.ErrorPropuesta):                 # una postura de partida con la punta muy baja
            V.posturas(desde=[0, 100, -100, 0, 0, 0], sello='T4')

    def test_ids_repetidos_no_se_escriben(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = Path(d) / 'cola.jsonl'
            props = V.posturas(sello='T5')
            PR.escribir(ruta, props)
            with self.assertRaises(PR.ErrorPropuesta):
                PR.escribir(ruta, props)
            self.assertEqual(len(ruta.read_text().splitlines()), 2)

    def test_ensayo_no_escribe(self):
        with mock.patch('builtins.print'):
            self.assertEqual(V.main(['posturas']), 0)

    def test_recorrido_completo_con_robot_simulado(self):
        props = V.posturas(sello='T6')
        with tempfile.TemporaryDirectory() as d:
            toques = Path(d) / 'toques_robot.csv'
            robot = M.Simulado(props[0]['partida'])
            with mock.patch.object(M.time, 'sleep'), mock.patch('builtins.print'):
                for pr in props:
                    self.assertEqual(robot.q, pr['partida'])                  # la cola comprobaría esto
                    r = M.ejecutar_secuencia(robot, pr, toques, None, 168., lambda _: 'si')
                    self.assertEqual(r['resultado'], 'llegada', r)
            with toques.open(encoding='utf-8') as f:
                filas = list(csv.DictReader(f))
        self.assertEqual([f['etiqueta'] for f in filas], [f'ctaT6_{i:02d}' for i in range(1, 7)])
        self.assertTrue(all(float(f['Z']) >= 429.9 for f in filas))
        self.assertEqual(len(V.leer_filas(Path(d) / 'nada.csv')), 0)


# --- Imágenes sintéticas con dos dedos azules -----------------------------------------------------------------------

def imagen_dedos(u, v, separacion=24):
    """640×480 gris con dos dedos azules (dentro de HSV_PUNTAS) cuyos extremos izquierdos quedan en (u, v ± separacion/2)."""
    img = np.full((480, 640, 3), 200, np.uint8)
    azul = tuple(int(c) for c in cv2.cvtColor(np.uint8([[[98, 200, 110]]]), cv2.COLOR_HSV2BGR)[0, 0])
    for dv in (-separacion / 2., separacion / 2.):
        x0, y0 = int(round(u)), int(round(v + dv)) - 6
        img[y0:y0 + 12, x0:min(x0 + 40, 540)] = azul
    return img


def imagen_de(q, delta=0.):
    qr = list(q)
    qr[0] += delta
    real = fila_de(qr, 'x')
    uv = CR.base_a_pixel(CAM, np.array([float(real['X']), float(real['Y']), float(real['Z'])]))
    return imagen_dedos(uv[0], uv[1])


class CamaraFalsa:
    def __init__(self, img):
        self.img, self.cerrada = img, False

    def siguiente(self):
        return self.img.copy()

    def cerrar(self):
        self.cerrada = True


def escribir_toques(ruta, filas):
    nuevo = not Path(ruta).exists()
    with Path(ruta).open('a', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, CAMPOS)
        if nuevo:
            w.writeheader()
        w.writerows(filas)


class DeteccionYCaptura(unittest.TestCase):
    def test_detectar_da_punto_medio_y_angulo(self):
        det, motivo = V.detectar(imagen_dedos(250., 200.))
        self.assertEqual(motivo, '')
        self.assertAlmostEqual(det['u'], 250., delta=.6)
        self.assertAlmostEqual(det['v'], 200., delta=1.5)
        self.assertAlmostEqual(det['ang'], 90., delta=1.)             # extremos uno sobre otro: línea vertical
        self.assertIsNone(V.detectar(np.full((480, 640, 3), 200, np.uint8))[0])

    def test_capturar_con_camara_falsa(self):
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            ruta = base / CR.NOMBRE_TOQUES
            escribir_toques(ruta, [fila_de(Q['cal14'], 'cal01')])           # una fila vieja que no cuenta
            cam_yaml = {**CAM.a_dict(), 'fecha': time.strftime('%Y-%m-%dT%H:%M:%S')}
            import yaml
            (base / CR.NOMBRE_CAMARA).write_text(yaml.safe_dump(cam_yaml), encoding='utf-8')
            q = Q['cal20']
            fila = fila_de(q, 'ctaX_01')
            fila_otra = fila_de(Q['cal22'], 'otra')                                # etiqueta ajena: se ignora

            def despues():
                time.sleep(.3)
                escribir_toques(ruta, [fila_otra, fila])
            hilo = threading.Thread(target=despues)
            hilo.start()
            falsa, salida = CamaraFalsa(imagen_de(q)), []
            inf = V.capturar({'captura': {}}, base, camara=falsa, puntos=1, cam_modelo=CAM, espera_s=0, sondeo_s=.02,
                             imprimir=salida.append)
            hilo.join()
            self.assertTrue((base / V.NOMBRE_CARPETA / 'ctaX_01.png').is_file())
            guardado = json.loads((base / V.NOMBRE_CARPETA / V.NOMBRE_INFORME).read_text(encoding='utf-8'))
            self.assertEqual(guardado['veredicto'], 'INSUFICIENTE')               # 1 sola postura
            p = inf['posturas'][0]
            self.assertTrue(p['valida'])
            self.assertLess(p['dist_mm'], 3.)                                    # redondeo a píxel entero
            self.assertEqual(len(inf['posturas']), 1)
            self.assertFalse(falsa.cerrada)                                      # la cámara inyectada no se cierra
            self.assertIn('un solo dueño', salida[0])
            self.assertTrue(any('no autoriza a bajar' in s for s in salida))

    def test_informe_desde_fotos_sin_escribir_nada(self):
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            fotos = base / 'fotos'
            fotos.mkdir()
            ruta = base / 'toques.csv'
            filas = [fila_de(q, f'cta{i}') for i, q in enumerate(Q.values(), 1)]
            escribir_toques(ruta, filas)
            for f, q in zip(filas, Q.values()):
                cv2.imwrite(str(fotos / f"{f['etiqueta']}.png"), imagen_de(q))
            import yaml
            (base / 'cam.yaml').write_text(yaml.safe_dump({**CAM.a_dict(), 'fecha': '2026-12-12T02:24:03'}), encoding='utf-8')
            antes = sorted(p.name for p in base.rglob('*'))
            salida = []
            inf = V.informe({}, base, 'cta', fotos, ruta, base / 'cam.yaml', imprimir=salida.append,
                            ahora=__import__('datetime').datetime(2026, 12, 15, 12))
            self.assertEqual(inf['veredicto'], 'COHERENTE')
            self.assertEqual(sorted(p.name for p in base.rglob('*')), antes)      # `informe` no escribe nada
            self.assertIn('AVISO', salida[0])                                      # calibración de hace > 12 h
            # una foto con los dedos corridos 3° en J1: ya no es coherente
            cv2.imwrite(str(fotos / 'cta1.png'), imagen_de(Q['cal14'], 3.))
            self.assertNotEqual(V.informe({}, base, 'cta', fotos, ruta, base / 'cam.yaml', imprimir=lambda *_: None)['veredicto'], 'COHERENTE')

    def test_aviso_de_calibracion(self):
        import datetime
        import yaml
        with tempfile.TemporaryDirectory() as d:
            r = Path(d) / 'c.yaml'
            r.write_text(yaml.safe_dump({'fecha': '2026-12-15T08:00:00'}), encoding='utf-8')
            self.assertEqual(V.aviso_calibracion(r, datetime.datetime(2026, 12, 15, 12)), '')
            self.assertIn('recalibra', V.aviso_calibracion(r, datetime.datetime(2026, 12, 16, 12)))
            r.write_text('{}', encoding='utf-8')
            self.assertIn('no tiene una fecha', V.aviso_calibracion(r))


if __name__ == '__main__':
    unittest.main()
