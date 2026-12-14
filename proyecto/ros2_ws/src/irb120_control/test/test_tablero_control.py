"""Pruebas del centro de control del tablero: lista blanca de servicios, token/CSRF, proxy a la visión y ajustes de cámara."""
import http.client
import json
import pathlib
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from irb120_control.tablero import api_control, servicios, servidor
from irb120_control.tablero.servicios import Definicion, ErrorServicio, Servicios

PERFIL = """captura:
  origen: v4l2
  controles_v4l2:
    exposicion_auto: 1
    exposicion: 70  # comentario que debe sobrevivir
    ganancia: 20
segmentacion:
  metodo: clasico
"""


class VisionFalsa:
    """Servidor mínimo con /estado y las rutas POST de la visión; registra lo que recibe."""

    def __init__(self):
        self.recibido = []
        vf = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                d = json.dumps({'fps': 50, 'aruco': {'estado': 'ok', 'vistos': [1, 3, 5], 'registrados': [1, 3, 5], 'rms_px': 0.8},
                                'camara_movida': False, 'calibracion': 'medida', 'mensaje': 'hola', 'midiendo': None}).encode()
                self.send_response(200); self.send_header('Content-Length', str(len(d))); self.end_headers(); self.wfile.write(d)

            def do_POST(self):
                vf.recibido.append(self.path)
                d = b'Hecho en la visi\xc3\xb3n'
                self.send_response(200); self.send_header('Content-Length', str(len(d))); self.end_headers(); self.wfile.write(d)
        self.srv = ThreadingHTTPServer(('127.0.0.1', 0), H)
        self.url = f'http://127.0.0.1:{self.srv.server_address[1]}'
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def cerrar(self):
        self.srv.shutdown(); self.srv.server_close()


class FalsoTablero:
    vision = None
    demo = None
    cond = threading.Condition()
    _estado = {}

    def cuadro(self):
        return 0, None, None


def defs_prueba():
    return {'dormir': Definicion('dormir', 'Dormilón', 'prueba', ['sleep', '30'], opciones={'x': ('opción x', ['1'])}),
            'otro': Definicion('otro', 'Otro', 'prueba', ['sleep', '30'], grupos=('g',)),
            'otro2': Definicion('otro2', 'Otro 2', 'prueba', ['sleep', '30'], grupos=('g',))}


class PruebasServicios(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.s = Servicios(defs_prueba(), carpeta_registros=self.tmp.name, cwd=self.tmp.name)

    def tearDown(self):
        self.s.cerrar(); self.tmp.cleanup()

    def test_nombre_desconocido_rechazado(self):
        for f in (self.s.iniciar, self.s.parar, self.s.reiniciar):
            with self.assertRaises(ErrorServicio):
                f('rm -rf /')
        with self.assertRaises(ErrorServicio):
            self.s.iniciar('dormir', ['--peligro'])

    def test_iniciar_y_parar(self):
        self.assertIn('lanzado', self.s.iniciar('dormir', ['x']))
        e = self.s.estado_de('dormir')
        self.assertIn(e['estado'], ('iniciando', 'corriendo'))
        self.assertTrue(e['pid'])
        with self.assertRaises(ErrorServicio):
            self.s.iniciar('dormir')                      # no se duplica
        self.s.parar('dormir')
        self.assertEqual(self.s.estado_de('dormir')['estado'], 'parado')
        self.assertTrue(list(pathlib.Path(self.tmp.name).glob('dormir_*.log')))

    def test_conflicto_de_grupo_y_catalogo_real_sin_shell(self):
        self.s.iniciar('otro')
        with self.assertRaises(ErrorServicio):
            self.s.iniciar('otro2')
        for d in servicios.catalogo('/x/ws', '/x/sesion').values():
            self.assertIsInstance(d.argv, list)
            self.assertTrue(all(isinstance(a, str) for a in d.argv))

    def test_fallo_y_registro(self):
        s = Servicios({'f': Definicion('f', 'F', 'p', ['sh', '-c', 'echo hola; exit 3'])}, carpeta_registros=self.tmp.name, cwd=self.tmp.name)
        s.iniciar('f')
        for _ in range(50):
            if s.estado_de('f')['estado'] == 'fallo':
                break
            time.sleep(0.1)
        self.assertEqual(s.estado_de('f')['estado'], 'fallo')
        self.assertIn('hola', s.registro('f')['lineas'])


class PruebasApi(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.sesion = pathlib.Path(cls.tmp.name) / 'sesion'
        cls.sesion.mkdir()
        (cls.sesion / 'perfil.yaml').write_text(PERFIL, encoding='utf-8')
        cls.vf = VisionFalsa()
        cls.t = FalsoTablero()
        cls.serv = Servicios(defs_prueba(), carpeta_registros=cls.tmp.name, cwd=cls.tmp.name)
        cls.t.control = api_control.Control(cls.t, cls.serv, cls.vf.url, sesion=cls.sesion)
        cls.srv = servidor.crear_servidor(cls.t, 0)
        cls.puerto = cls.srv.server_address[1]
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.serv.cerrar(); cls.srv.shutdown(); cls.srv.server_close(); cls.vf.cerrar(); cls.tmp.cleanup()

    def pedir(self, ruta, metodo='GET', cuerpo=None, token=None, origen=None):
        c = http.client.HTTPConnection('127.0.0.1', self.puerto, timeout=10)
        h = {}
        if token:
            h['X-Token'] = token
        if origen:
            h['Origin'] = origen
        c.request(metodo, ruta, body=json.dumps(cuerpo) if cuerpo is not None else None, headers=h)
        r = c.getresponse()
        d = r.read()
        c.close()
        try:
            return r.status, json.loads(d)
        except ValueError:
            return r.status, d

    def token(self):
        return self.pedir('/api/control/token')[1]['token']

    def test_post_sin_token_o_origen_ajeno(self):
        self.assertEqual(self.pedir('/api/control/servicio/iniciar', 'POST', {'id': 'dormir'})[0], 403)
        self.assertEqual(self.pedir('/api/control/servicio/iniciar', 'POST', {'id': 'dormir'}, token='falso')[0], 403)
        self.assertEqual(self.pedir('/api/control/servicio/iniciar', 'POST', {'id': 'dormir'}, token=self.token(), origen='http://malo.example')[0], 403)
        self.assertEqual(self.serv.estado_de('dormir')['estado'], 'parado')

    def test_post_fuera_de_control_sigue_405(self):
        self.assertEqual(self.pedir('/estado', 'POST')[0], 405)
        self.assertEqual(self.pedir('/api/trayectorias', 'POST')[0], 405)

    def test_servicio_por_http(self):
        t = self.token()
        c, j = self.pedir('/api/control/servicio/iniciar', 'POST', {'id': 'dormir'}, token=t)
        self.assertEqual(c, 200, j)
        c, j = self.pedir('/api/control/servicio/iniciar', 'POST', {'id': 'no_existe'}, token=t)
        self.assertEqual(c, 404)
        c, j = self.pedir('/api/control/servicio/parar', 'POST', {'id': 'dormir'}, token=t)
        self.assertEqual(c, 200, j)

    def test_proxy_a_la_vision(self):
        t = self.token()
        c, j = self.pedir('/api/control/vision/recalibrar_aruco', 'POST', {}, token=t)
        self.assertEqual(c, 200)
        self.assertIn('/recalibrar_aruco', self.vf.recibido)
        self.assertEqual(self.pedir('/api/control/vision/fondo_cw', 'POST', {}, token=t)[0], 400)      # sin confirmar «CW vacía»
        self.assertNotIn('/fondo_cw', self.vf.recibido)
        self.assertEqual(self.pedir('/api/control/vision/fondo_cw', 'POST', {'cw_vacia': True}, token=t)[0], 200)
        self.assertEqual(self.pedir('/api/control/vision/recuadro', 'POST', {'puntos': [[1, 2], [3, 4], [5, 6], [7, 8]]}, token=t)[0], 200)
        self.assertIn('/recuadro?p=1,2,3,4,5,6,7,8', self.vf.recibido)
        self.assertEqual(self.pedir('/api/control/vision/recuadro', 'POST', {'puntos': [[1, 2]]}, token=t)[0], 400)
        self.assertEqual(self.pedir('/api/control/vision/grabar', 'POST', {'etiqueta': 'a/../b'}, token=t)[0], 400)
        self.assertEqual(self.pedir('/api/control/vision/grabar', 'POST', {'etiqueta': 'negro_1'}, token=t)[0], 200)

    def test_sin_vision(self):
        ctl = api_control.Control(FalsoTablero(), self.serv, 'http://127.0.0.1:9', sesion=self.sesion)
        c, _, _ = ctl.post('vision/recalibrar_aruco', {})
        self.assertEqual(c, 503)

    def test_ajustes_con_bak(self):
        t = self.token()
        c, j = self.pedir('/api/control/camara/ajustes', 'POST', {'exposicion': 55, 'ganancia': 18}, token=t)
        self.assertEqual(c, 200, j)
        nuevo = (self.sesion / 'perfil.yaml').read_text(encoding='utf-8')
        self.assertIn('exposicion: 55  # comentario que debe sobrevivir', nuevo)
        self.assertIn('ganancia: 18', nuevo)
        self.assertEqual((self.sesion / 'perfil.yaml.bak').read_text(encoding='utf-8'), PERFIL)
        self.assertEqual(self.pedir('/api/control/camara/ajustes', 'POST', {'exposicion': 999}, token=t)[0], 400)
        self.assertEqual(self.pedir('/api/control/camara/ajustes', 'POST', {'exposicion': 'x'}, token=t)[0], 400)

    def test_estado_y_diagnostico_solo_lectura(self):
        c, j = self.pedir('/api/control/estado')
        self.assertEqual(c, 200)
        self.assertEqual({s['id'] for s in j['servicios']}, set(defs_prueba()))
        self.assertTrue(j['vision'])
        self.assertTrue(j['no_web'])
        c, j = self.pedir('/api/control/diagnostico')
        self.assertEqual(c, 200)
        self.assertIn('ip', {i['id'] for i in j['items']})

    def test_evaluar_con_comando_inyectado(self):
        d = self.sesion / 'rafagas' / '20261213_000000_vacia'
        d.mkdir(parents=True)
        (d / 'cuadro_00000.png').write_bytes(b'x')
        self.t.control.comando_detector = lambda carpeta, et: ['printf', '| etiqueta | n |\\n|---|---|\\n| negro | 5 |\\n']
        t = self.token()
        self.assertEqual(self.pedir('/api/control/detector/evaluar', 'POST', {}, token=t)[0], 200)
        for _ in range(50):
            est = self.pedir('/api/control/detector')[1]
            if est['estado'] != 'corriendo':
                break
            time.sleep(0.1)
        self.assertEqual(est['estado'], 'listo')
        self.assertEqual(est['tabla']['filas'], [['negro', '5']])


if __name__ == '__main__':
    unittest.main()
