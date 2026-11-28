"""Configuración UDPUC y módulo LabEgm por RWS con una sesión HTTP falsa. Sin red."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[3] / 'src/irb120_conexion')]
from irb120_control.egm import configurar as C
from irb120_control.egm import rws_egm
from irb120_control.rws_j6 import Refused

IFACES = lambda: [('lo', '127.0.0.1', 8), ('wlp2', '10.0.0.5', 24), ('enx1', '192.168.125.77', 24)]


def com_trp(ip=None, puerto='6510', nombre='ROB_1'):
    inst = [{'_type': 'cfg-dt-instance-li', '_title': 'PC_SERIAL',
             'attrib': [{'_type': 'cfg-ia-t-li', '_title': 'Name', 'value': 'PC_SERIAL'}]}]
    if nombre:
        inst.append({'_type': 'cfg-dt-instance-li', '_title': nombre, 'attrib': [
            {'_type': 'cfg-ia-t-li', '_title': 'Name', 'value': nombre},
            {'_type': 'cfg-ia-t-li', '_title': 'Type', 'value': 'UDPUC'},
            {'_type': 'cfg-ia-t-li', '_title': 'RemoteAdress', 'value': ip},
            {'_type': 'cfg-ia-t-li', '_title': 'RemotePortNumber', 'value': puerto}]})
    return json.dumps({'_embedded': {'_state': inst}})


class Resp:
    def __init__(self, status=200, text='', content=b''):
        self.status_code, self.text, self.content = status, text, content


class SesionFalsa:
    def __init__(self, cfg_texto, tras_reinicio=None):
        self.cfg, self.tras, self.llamadas, self.reiniciado = cfg_texto, tras_reinicio, [], False
        self.caidas = 2           # tras el reinicio, /rw/system no responde un par de veces

    def get(self, url, **kw):
        self.llamadas.append(('GET', url))
        if self.reiniciado and url.endswith('/rw/system') and self.caidas:
            self.caidas -= 1
            return Resp(503)
        if url.endswith(C.INSTANCIAS):
            return Resp(200, self.tras if self.reiniciado and self.tras else self.cfg)
        return Resp(200, '{}')

    def put(self, url, **kw):
        self.llamadas.append(('PUT', url, kw.get('data')))
        return Resp(201)

    def post(self, url, params=None, data=None, **kw):
        self.llamadas.append(('POST', url, (params or {}).get('action'), data))
        if url.endswith('/ctrl'):
            self.reiniciado = True
        return Resp(204)

    def posts(self):
        return [c for c in self.llamadas if c[0] in ('POST', 'PUT')]


class ConfigurarTests(unittest.TestCase):
    def run_cfg(self, sesion, respuesta='SI', solo_leer=False, respaldos=None):
        respaldos = [] if respaldos is None else respaldos
        return C.configurar(sesion, 'http://x', '192.168.125.1', solo_leer=solo_leer, confirmar=lambda _: respuesta,
                            respaldar=lambda: respaldos.append(1),
                            dormir=lambda _: None, interfaces=IFACES, echo=lambda *_: None)

    def test_deteccion_de_interfaz(self):
        self.assertEqual(C.detectar_ip_pc('192.168.125.1', IFACES), '192.168.125.77')
        with self.assertRaises(Refused):
            C.detectar_ip_pc('192.168.125.1', lambda: [('lo', '127.0.0.1', 8)])

    def test_coincide_no_escribe_nada(self):
        s = SesionFalsa(com_trp('192.168.125.77'))
        self.assertEqual(self.run_cfg(s)['estado'], 'ok')
        self.assertEqual(s.posts(), [])

    def test_solo_leer_nunca_escribe(self):
        for texto in (com_trp(None, nombre=None), com_trp('192.168.125.9')):
            s = SesionFalsa(texto)
            self.assertIn(self.run_cfg(s, solo_leer=True)['estado'], ('ausente', 'distinto'))
            self.assertEqual(s.posts(), [])

    def test_diagnostico_sin_dispositivo_y_con_ip_o_puerto_distintos(self):
        det = lambda t: C.comprobar(C.instancias(t), 'ROB_1', '192.168.125.77', 6510)[0]
        self.assertEqual(det(com_trp(nombre=None)), 'ausente')
        self.assertEqual(det(com_trp('192.168.125.9')), 'distinto')
        self.assertEqual(det(com_trp('192.168.125.77', '6511')), 'distinto')
        self.assertEqual(det(com_trp('192.168.125.77')), 'ok')

    def test_sin_si_no_se_reinicia_nunca(self):
        for respuesta in ('', 'no', 'si ', 'S', 'Sí', 'SI?'):
            s = SesionFalsa(com_trp(nombre=None))
            r = self.run_cfg(s, respuesta=respuesta, respaldos=[])
            self.assertEqual(r['estado'], 'pendiente_reinicio', respuesta)
            self.assertFalse(any(c[1].endswith('/ctrl') for c in s.posts()), respuesta)

    def test_respalda_antes_de_cargar_y_reinicia_con_si(self):
        orden = []
        s = SesionFalsa(com_trp(nombre=None), tras_reinicio=com_trp('192.168.125.77'))
        original_put = s.put
        s.put = lambda *a, **k: (orden.append('put'), original_put(*a, **k))[1]
        r = C.configurar(s, 'http://x', '192.168.125.1', confirmar=lambda _: 'SI', respaldar=lambda: orden.append('respaldo'),
                         dormir=lambda _: None, interfaces=IFACES, echo=lambda *_: None)
        self.assertEqual(orden[0], 'respaldo')
        self.assertEqual(orden[1], 'put')
        self.assertEqual(r['estado'], 'verificado')
        carga = next(c for c in s.posts() if c[1].endswith('/rw/cfg') and c[2] == 'load')
        self.assertEqual(carga[3]['action-type'], 'add-with-reject')
        put = next(c for c in s.posts() if c[0] == 'PUT')
        self.assertIn(b'192.168.125.77', put[2])
        self.assertNotIn(b'PENDIENTE', put[2])
        self.assertTrue(any(c[1].endswith('/ctrl') and c[2] == 'restart' for c in s.posts()))

    def test_distinto_usa_add_nunca_replace(self):
        s = SesionFalsa(com_trp('192.168.125.9'))
        self.run_cfg(s, respuesta='no')
        carga = next(c for c in s.posts() if c[1].endswith('/rw/cfg') and c[2] == 'load')
        self.assertEqual(carga[3]['action-type'], 'add')

    def test_cfg_generado(self):
        t = C.generar_cfg('192.168.125.77', 6510, 'ROB_1')
        self.assertIn('-Name "ROB_1" -Type "UDPUC" -RemoteAdress "192.168.125.77" -RemotePortNumber 6510', t)


class SesionOpciones(SesionFalsa):
    def __init__(self, opciones, *a, **k):
        super().__init__(*a, **k)
        self.opciones = opciones

    def get(self, url, **kw):
        if url.endswith(C.OPCIONES):
            self.llamadas.append(('GET', url))
            return Resp(200, self.opciones)
        return super().get(url, **kw)


class OpcionEgmTests(unittest.TestCase):
    CON = json.dumps({'_embedded': {'_state': [{'option': '616-1 PC Interface'},
                                               {'option': '689-1 Externally Guided Motion (EGM)'}]}})
    SIN = json.dumps({'_embedded': {'_state': [{'option': '616-1 PC Interface'}]}})

    def test_detecta_689(self):
        estado, detalle = C.opcion_egm(SesionOpciones(self.CON, com_trp('192.168.125.77')), 'http://x')
        self.assertEqual(estado, 'si')
        self.assertIn('689-1', detalle)

    def test_sin_opcion_detiene_antes_de_escribir(self):
        s = SesionOpciones(self.SIN, com_trp(nombre=None))
        with self.assertRaises(Refused) as ctx:
            C.configurar(s, 'http://x', '192.168.125.1', confirmar=lambda _: 'SI', respaldar=lambda: None,
                         dormir=lambda _: None, interfaces=IFACES, echo=lambda *_: None)
        self.assertIn('689-1', str(ctx.exception))
        self.assertEqual(s.posts(), [])                 # nada escrito en el controlador

    def test_desconocido_no_bloquea(self):
        self.assertEqual(C.opcion_egm(SesionFalsa(com_trp('192.168.125.77')), 'http://x')[0], 'desconocido')


class EsperaTests(unittest.TestCase):
    def test_esperar_rws_sin_caida_termina(self):
        """Si RWS nunca se cae, la espera acaba (reloj falso) y nunca es un bucle sin fin."""
        t = [0.]
        s = SesionFalsa(com_trp('192.168.125.77'))
        C.esperar_rws(s, 'http://x', dormir=lambda d: t.__setitem__(0, t[0] + d), reloj=lambda: t[0])
        self.assertLess(len(s.llamadas), 50)

    def test_esperar_rws_reloj_parado_acotado(self):
        s = SesionFalsa(com_trp('192.168.125.77'))
        with self.assertRaises(C.Refused):
            C.esperar_rws(s, 'http://x', dormir=lambda _: None, reloj=lambda: 0.)
        self.assertLessEqual(len(s.llamadas), 200)


class MoverFalso:
    """Lo mínimo de Mover que usa rws_egm."""
    def __init__(self, modulo_texto=None, opmode='AUTO'):
        self.texto, self.opmode, self.base, self.timeout = modulo_texto, opmode, 'http://x', 1.
        self.extra_reads, self.posts, self.puts = set(), [], []
        self.session = self
        self.rmmp = type('R', (), {'keep': lambda s: None})()

    # sesión
    def get(self, url, **kw):
        return Resp(404)

    def post(self, url, params=None, data=None, **kw):
        self.posts.append((url, (params or {}).get('action'), data))
        if (params or {}).get('action') == 'loadmod' or (params or {}).get('action') == 'set-module-text':
            self.texto = self.puts[-1] if (params or {}).get('action') == 'loadmod' else data['text']
        return Resp(204)

    def put(self, url, data=None, **kw):
        self.puts.append(data.decode())
        return Resp(201)

    # mover
    def record(self, **kw):
        pass

    def assert_stopped_off(self):
        return {}

    def status(self):
        return {'opmode': self.opmode}

    def read(self, path, **kw):
        if path == '/rw/rapid/modules':
            return [{'_type': 'rap-module-info-li', 'name': 'LabJointRws'}] + (
                [{'_type': 'rap-module-info-li', 'name': 'LabEgm'}] if self.texto is not None else [])
        return [{'_type': 'x', 'module-text': self.texto}]


class InstalarModuloTests(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp())
        self.fuente = rws_egm.candidato()

    def test_huella_ignora_valores_actuales_de_pers(self):
        vivo = self.fuente.replace('PERS bool pcEgmPedir := FALSE;', 'PERS bool pcEgmPedir := TRUE;').replace('\n', '\r\n')
        self.assertEqual(rws_egm.huella(vivo), rws_egm.huella(self.fuente))
        self.assertNotEqual(rws_egm.huella(self.fuente + ' '), rws_egm.huella(self.fuente + 'x'))

    def test_ya_instalado_no_reinstala(self):
        m = MoverFalso(self.fuente)
        self.assertEqual(rws_egm.instalar_modulo(m, self.dir, echo=lambda *_: None), 'ya_instalado')
        self.assertEqual(m.posts + m.puts, [])

    def test_ausente_sube_y_carga_y_verifica(self):
        m = MoverFalso(None)
        self.assertEqual(rws_egm.instalar_modulo(m, self.dir, echo=lambda *_: None), 'cargado')
        self.assertEqual(m.puts, [self.fuente])
        self.assertTrue(any(p[1] == 'loadmod' for p in m.posts))
        self.assertEqual(rws_egm.estado_modulo(m), 'instalado')

    def test_distinto_se_actualiza_con_respaldo(self):
        m = MoverFalso(self.fuente + '\n! viejo')
        self.assertEqual(rws_egm.estado_modulo(m), 'distinto')
        self.assertEqual(rws_egm.instalar_modulo(m, self.dir, echo=lambda *_: None), 'actualizado')
        self.assertTrue((self.dir / 'LabEgm_anterior.mod').is_file())

    def test_exige_auto(self):
        with self.assertRaises(Refused):
            rws_egm.instalar_modulo(MoverFalso(None, opmode='MANR'), self.dir, echo=lambda *_: None)


if __name__ == '__main__':
    unittest.main()
