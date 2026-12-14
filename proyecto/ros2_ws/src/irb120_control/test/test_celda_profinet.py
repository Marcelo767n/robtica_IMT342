"""Pruebas del lado robot de la celda PROFINET: señales, telegrama, enlace, rws_io, zona, color, secuencias,
configuración y lógica del PLC simulado (sin ROS ni red)."""
import json
import unittest

from irb120_control.celda_profinet import config, rws_io, senales, telegrama, zona
from irb120_control.celda_profinet.color import decision, fuentes
from irb120_control.celda_profinet.logica_plc import LogicaPlc
from irb120_control.celda_profinet.reafirmador import Reafirmador
from irb120_control.celda_profinet.secuencias import Secuencia


class TestSenales(unittest.TestCase):
    def test_tabla_y_bytes(self):
        self.assertEqual(senales.PLC_SENALES['PLC_Emergencia'], 3)
        self.assertEqual(senales.RB_SENALES['RB_FueraDeZona'], 5)
        b = senales.empaquetar({'RB_Listo': 1, 'RB_ResBlanco': 1, 'RB_FueraDeZona': 1}, senales.RB_SENALES)
        self.assertEqual(b, 0b100101)
        self.assertEqual(senales.desempaquetar(b, senales.RB_SENALES)['RB_ResBlanco'], 1)

    def test_resultado_valido_exige_un_solo_bit(self):
        self.assertFalse(senales.resultado_valido({}))
        self.assertTrue(senales.resultado_valido({'RB_ResNegro': 1}))
        self.assertFalse(senales.resultado_valido({'RB_ResNegro': 1, 'RB_ResBlanco': 1}))
        self.assertEqual(senales.resultado_de({'RB_ResNoSeguro': 1}), 'no_seguro')
        self.assertIsNone(senales.resultado_de({'RB_ResNegro': 1, 'RB_ResNoSeguro': 1}))


class TestTelegrama(unittest.TestCase):
    def test_ida_y_vuelta_plc(self):
        t = telegrama.TramaPlc({'PLC_CajaEnLectura': 1, 'PLC_Emergencia': 1}, vida=True, etapa=7)
        datos = t.pack()
        self.assertEqual(len(datos), 4)
        self.assertEqual(datos, bytes([0x80, 0x09, 0x00, 0x07]))          # big-endian, vida = bit 15
        r = telegrama.TramaPlc.unpack(datos)
        self.assertEqual((r.senales['PLC_CajaEnLectura'], r.senales['PLC_Emergencia'], r.vida, r.etapa), (1, 1, True, 7))

    def test_ida_y_vuelta_robot(self):
        t = telegrama.TramaRobot({'RB_Listo': 1, 'RB_RetiroCompleto': 1}, vida=False, fase=telegrama.codigo_fase('retiro'))
        r = telegrama.TramaRobot.unpack(t.pack())
        self.assertEqual((r.senales['RB_Listo'], r.senales['RB_RetiroCompleto'], r.vida, r.fase), (1, 1, False, 5))
        self.assertEqual(telegrama.codigo_fase('sin_enlace'), 12)

    def test_longitud_erronea(self):
        for malo in (b'', b'\x00' * 3, b'\x00' * 5, None):
            with self.assertRaises(ValueError):
                telegrama.TramaPlc.unpack(malo)
            with self.assertRaises(ValueError):
                telegrama.TramaRobot.unpack(malo)

    def test_enlace_exige_vida_que_cambia(self):
        reloj = [0.]
        enlace = telegrama.EnlacePlc(1., lambda: reloj[0])
        self.assertFalse(enlace.vivo)
        for i in range(6):                                   # vida alterna: enlace vivo
            enlace.registrar(telegrama.TramaPlc({}, vida=bool(i % 2)))
            reloj[0] += .3
            self.assertTrue(enlace.vivo)
        for _ in range(6):                                   # tramas válidas pero vida congelada
            enlace.registrar(telegrama.TramaPlc({}, vida=True))
            reloj[0] += .3
        self.assertFalse(enlace.vivo)
        enlace.registrar(telegrama.TramaPlc({}, vida=False))  # la vida vuelve a cambiar
        self.assertTrue(enlace.vivo)
        reloj[0] += 1.5                                      # sin tramas
        self.assertFalse(enlace.vivo)


class TestTransporteTcp(unittest.TestCase):
    """El telegrama celda por el Transporte real, en localhost (servidor = PC, cliente = PLC simulado)."""

    def test_ida_y_vuelta_local(self):
        import time
        from irb120_control.plc.transporte import Transporte
        enlace = telegrama.EnlacePlc(1.)
        servidor = Transporte(enlace.registrar, modo='servidor', host='127.0.0.1', puerto=0, largo=telegrama.LARGO,
                              decodificar=telegrama.TramaPlc.unpack).iniciar()
        recibido = []
        cliente = Transporte(lambda t: recibido.append(t), modo='cliente', ip='127.0.0.1', puerto=servidor.puerto,
                             largo=telegrama.LARGO, decodificar=telegrama.TramaRobot.unpack).iniciar()
        try:
            def esperar(cond, limite=5.):
                fin = time.monotonic() + limite
                while time.monotonic() < fin and not cond():
                    time.sleep(.02)
                return cond()
            self.assertTrue(esperar(lambda: cliente.conectado and servidor.conectado))
            self.assertTrue(esperar(lambda: cliente.enviar(telegrama.TramaPlc({'PLC_CajaEnLectura': 1}, True, 3).pack())
                                    and enlace.ultima is not None))
            self.assertEqual((enlace.ultima.senales['PLC_CajaEnLectura'], enlace.ultima.etapa), (1, 3))
            self.assertTrue(enlace.vivo)
            servidor.enviar(telegrama.TramaRobot({'RB_Listo': 1}, True, 1).pack())
            self.assertTrue(esperar(lambda: recibido))
            self.assertEqual(recibido[0].senales['RB_Listo'], 1)
            for _ in range(8):                               # vida congelada: tramas válidas pero sin cambio
                cliente.enviar(telegrama.TramaPlc({}, True, 3).pack())
                time.sleep(.2)
            self.assertFalse(enlace.vivo)
        finally:
            cliente.cerrar()
            servidor.cerrar()


class Resp:
    def __init__(self, codigo=200, datos=None):
        self.status_code, self.datos = codigo, datos

    def json(self):
        if self.datos is None:
            raise ValueError('no json')
        return self.datos


class SesionFalsa:
    def __init__(self, respuestas):
        self.respuestas, self.llamadas = respuestas, []

    def _hacer(self, metodo, url, **kw):
        self.llamadas.append((metodo, url, kw))
        r = self.respuestas.get((metodo, url.split('/signals')[-1])) or self.respuestas.get(metodo)
        if isinstance(r, Exception):
            raise r
        return r

    def get(self, url, **kw):
        return self._hacer('get', url, **kw)

    def post(self, url, **kw):
        return self._hacer('post', url, **kw)


LISTA = {'_embedded': {'_state': [
    {'_type': 'ios-signal', '_title': 'PROFINET/PN/PinzaX', 'name': 'PinzaX', 'lvalue': '1'},
    {'_title': 'RB_Listo', 'lvalue': '0'}, {'name': 'raro', 'lvalue': 'abc'}]}}


class TestRwsIo(unittest.TestCase):
    base = 'http://127.0.0.1'

    def test_diagnostico_valor_fisico_y_unidad(self):
        sen = {'_embedded': {'_state': [{'name': 'DO7', 'lvalue': '1', 'pvalue': '0', 'lstate': 'not simulated', 'phstate': 'invalid'}]}}
        dev = {'_embedded': {'_state': [{'_title': 'd652', 'lstate': 'enabled', 'pstate': 'not running'}]}}
        ses = SesionFalsa({('get', '/DeviceNet/d652/DO7'): Resp(200, sen), 'get': Resp(200, dev)})
        c = rws_io.RwsIo(ses, self.base, 'DeviceNet', 'd652')
        d = c.detalle_senal('DO7')
        self.assertEqual((d['lvalue'], d['pvalue'], d['phstate']), ('1', '0', 'invalid'))
        self.assertEqual(c.detalle_dispositivo()['pstate'], 'not running')
        self.assertTrue(all(m == 'get' for m, _, _ in ses.llamadas))      # solo lectura

    def test_parseo_defensivo(self):
        self.assertEqual(rws_io.parsear_senales(LISTA), {'PinzaX': 1, 'RB_Listo': 0})
        self.assertEqual(rws_io.parsear_senales({'nada': 1}), {})
        self.assertEqual(rws_io.parsear_senales(None), {})

    def test_lee_todas_en_una_peticion(self):
        s = SesionFalsa({'get': Resp(200, LISTA)})
        io = rws_io.RwsIo(s, self.base)
        self.assertEqual(io.leer_todas()['PinzaX'], 1)
        self.assertEqual(len(s.llamadas), 1)
        self.assertEqual(s.llamadas[0][2]['params'], {'network': 'PROFINET', 'device': 'PN_Internal_Device', 'json': '1'})
        self.assertLessEqual(s.llamadas[0][2]['timeout'], .5)

    def test_respaldo_senal_a_senal(self):
        s = SesionFalsa({('get', ''): Resp(404),
                         ('get', '/PROFINET/PN_Internal_Device/RB_Listo'): Resp(200, {'_embedded': {'_state': [
                             {'name': 'RB_Listo', 'lvalue': '1'}]}})})
        self.assertEqual(rws_io.RwsIo(s, self.base).leer_todas(['RB_Listo']), {'RB_Listo': 1})

    def test_escritura(self):
        s = SesionFalsa({'post': Resp(204)})
        rws_io.RwsIo(s, self.base, 'Red', 'Disp').escribir('Pinza', 1)
        metodo, url, kw = s.llamadas[0]
        self.assertEqual((metodo, url), ('post', self.base + '/rw/iosystem/signals/Red/Disp/Pinza'))
        self.assertEqual((kw['params'], kw['data']), ({'action': 'set'}, {'lvalue': '1'}))
        rws_io.RwsIo(s, self.base).escribir('Pinza', 0)
        self.assertEqual(s.llamadas[1][2]['data'], {'lvalue': '0'})

    def test_403_explica_access_level(self):
        io = rws_io.RwsIo(SesionFalsa({'post': Resp(403)}), self.base)
        with self.assertRaises(rws_io.ErrorPermiso) as cm:
            io.escribir('Pinza', 1)
        self.assertIn('Access Level', str(cm.exception))
        with self.assertRaises(rws_io.ErrorPermiso):
            rws_io.RwsIo(SesionFalsa({'get': Resp(403)}), self.base).leer_todas(['A'])

    def test_errores_de_red_y_json(self):
        with self.assertRaises(rws_io.ErrorRws):
            rws_io.RwsIo(SesionFalsa({'get': OSError('caído')}), self.base).leer_todas()
        with self.assertRaises(rws_io.ErrorRws):
            rws_io.RwsIo(SesionFalsa({'get': Resp(200, None)}), self.base).leer_todas()


class TestReafirmador(unittest.TestCase):
    def test_solo_cambios_y_reafirma(self):
        r = Reafirmador(1.)
        r.fijar({'A': 1})
        self.assertEqual(r.pendientes(0.), [('A', 1)])
        r.confirmar('A', 1, 0.)
        self.assertEqual(r.pendientes(.5), [])
        r.fijar({'A': 0})
        self.assertEqual(r.pendientes(.6), [('A', 0)])
        r.confirmar('A', 0, .6)
        self.assertEqual(r.pendientes(1.7), [('A', 0)])


class TestZona(unittest.TestCase):
    def test_fk_real_reposo_y_caja(self):
        p = zona.puntos_fk([0, 0, 0, 0, 30, 0])
        self.assertEqual(set(p), {'codo', 'muneca', 'brida', 'tcp'})
        from irb120_control.panel.cinematica import pose_of            # el TCP debe coincidir con el del panel
        for a, b in zip(p['tcp'], pose_of([0, 0, 0, 0, 30, 0], 'tcp')[:3]):
            self.assertAlmostEqual(a * 1000., b, places=3)
        self.assertGreater(p['codo'][2], .5)                            # el codo está sobre el hombro (290 mm)
        x, y, z = p['tcp']
        caja = [{'nombre': 'c', 'min': [x - .05, y - .05, z - .05], 'max': [x + .05, y + .05, z + .05]}]
        fuera, choques = zona.fuera_de_zona([0, 0, 0, 0, 30, 0], caja)
        self.assertFalse(fuera)
        self.assertTrue(any('tcp' in c for c in choques))
        self.assertTrue(zona.fuera_de_zona([0, 0, 0, 0, 30, 0], [{'nombre': 'l', 'min': [2, 2, 2], 'max': [3, 3, 3]}])[0])

    def test_margen(self):
        fk = lambda q: {'tcp': [1.04, 0., 0.]}
        caja = [{'nombre': 'c', 'min': [0, -1, -1], 'max': [1, 1, 1]}]
        self.assertTrue(zona.fuera_de_zona(None, caja, 0., fk)[0])
        self.assertFalse(zona.fuera_de_zona(None, caja, .05, fk)[0])

    def test_validacion_de_cajas(self):
        with self.assertRaises(ValueError):
            zona.cajas_validas([{'min': [0, 0, 0]}])
        with self.assertRaises(ValueError):
            zona.cajas_validas([{'min': [1, 0, 0], 'max': [0, 1, 1]}])
        self.assertEqual(zona.cajas_validas([{'min': [0, 0, 0], 'max': [1, 1, 1]}])[0]['nombre'], 'caja1')


P = {'umbral_negro': 60, 'umbral_blanco': 190, 'saturacion_max': 80, 'confianza_min': .5}


class TestColor(unittest.TestCase):
    def test_decision(self):
        self.assertEqual(decision.decidir(20, 10, P)[0], 'negro')
        self.assertEqual(decision.decidir(230, 10, P)[0], 'blanco')
        self.assertEqual(decision.decidir(120, 10, P)[0], 'no_seguro')            # banda intermedia
        self.assertEqual(decision.decidir(20, 200, P)[0], 'no_seguro')            # muy saturado: no es gris
        self.assertEqual(decision.decidir(None, None, P), ('no_seguro', 0.))
        self.assertEqual(decision.decidir(float('nan'), 1, P)[0], 'no_seguro')
        self.assertEqual(decision.decidir(59, 0, {**P, 'confianza_min': .99})[0], 'no_seguro')   # poca confianza
        with self.assertRaises(ValueError):
            decision.decidir(1, 1, {**P, 'umbral_blanco': 10})

    def test_manual_contesta_solo_con_pulsacion_posterior(self):
        m = fuentes.Manual()
        m.recibir_manual('negro', 1.)
        m.solicitar(5, 2.)
        self.assertIsNone(m.consultar(3.))                          # la pulsación es anterior a la solicitud
        m.recibir_manual('blanco', 4.)
        r = m.consultar(4.1)
        self.assertEqual((r['id'], r['resultado'], r['fuente']), (5, 'blanco', 'manual'))
        self.assertIsNone(m.consultar(5.))                          # ya contestada

    def test_manual_ignora_valor_invalido_y_misma_solicitud_no_reinicia(self):
        m = fuentes.Manual()
        m.solicitar(1, 1.)
        m.recibir_manual('rojo', 2.)
        m.solicitar(1, 3.)
        self.assertIsNone(m.consultar(3.))
        m.recibir_manual('negro', 2.5)
        self.assertEqual(m.consultar(3.)['resultado'], 'negro')

    def test_simulado_secuencia_y_azar_con_semilla(self):
        s = fuentes.Simulado(['negro', 'blanco'], retardo_s=1.)
        s.solicitar(1, 0.)
        self.assertIsNone(s.consultar(.5))
        self.assertEqual(s.consultar(1.1)['resultado'], 'negro')
        s.solicitar(2, 2.)
        self.assertEqual(s.consultar(3.1)['resultado'], 'blanco')
        a = [self._azar(7) for _ in range(2)]
        self.assertEqual(a[0], a[1])

    @staticmethod
    def _azar(semilla):
        s = fuentes.Simulado([], semilla, 0.)
        salida = []
        for i in range(10):
            s.solicitar(i, 0.)
            salida.append(s.consultar(1.)['resultado'])
        return salida

    def test_camara_sin_opencv_responde_no_seguro(self):
        c = fuentes.Camara({}, cv2=None)
        c.cv2 = None
        c.solicitar(3, 0.)
        self.assertEqual(c.consultar(1.)['resultado'], 'no_seguro')

    def test_camara_con_medida(self):
        c = fuentes.Camara(P, cv2=object())
        c.medir = lambda: (30., 5.)
        c.solicitar(1, 0.)
        self.assertEqual(c.consultar(1.)['resultado'], 'negro')

    def test_crear(self):
        cfg = config.cargar()['color']
        self.assertEqual(fuentes.crear('simulado', cfg).nombre, 'simulado')
        with self.assertRaises(ValueError):
            fuentes.crear('x', cfg)


class TestConfig(unittest.TestCase):
    def test_carga_por_defecto(self):
        cfg = config.cargar()
        self.assertEqual(cfg['io']['modo'], 'tcp')
        self.assertTrue(cfg['zona']['pendiente_medir'])
        self.assertEqual(len(cfg['zona']['cajas']), 2)
        self.assertEqual((cfg['pinza']['senal'], cfg['pinza']['valor_cerrar']), ('DO7', 1))   # medido en la mesa el 13/12

    def test_demo_se_superpone(self):
        cfg = config.cargar(config.YAML.with_name('celda_profinet_demo.yaml'))
        self.assertTrue(cfg['habilitar_al_inicio'])
        self.assertEqual(cfg['color']['fuente'], 'simulado')
        self.assertEqual(len(cfg['zona']['cajas']), 2)               # lo no redefinido se conserva

    def test_valida(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as d:
            malo = Path(d) / 'x.yaml'
            malo.write_text('celda_profinet: {io: {modo: raro}}', encoding='utf-8')
            with self.assertRaises(ValueError):
                config.cargar(malo)
            malo.write_text('celda_profinet: {posturas: {a: [1, 2]}}', encoding='utf-8')
            with self.assertRaises(ValueError):
                config.cargar(malo)


def estado_brazo(**kw):
    d = {'medido': [0, 0, 0, 0, 30, 0], 'modo': 'AUTO', 'motores': 'motoron', 'rapid': 'running', 'ocupado': False,
         'servidor_activo': True, 'trayectoria': {'fase': 'lista'}, 'respuesta': None}
    d.update(kw)
    return d


class TestSecuencias(unittest.TestCase):
    def hacer(self, pasos):
        n = iter(range(1, 100))
        return Secuencia(pasos, lambda k: '31_x.json' if k == 31 else None, {'p': [1, 2, 3, 4, 5, 6]}, lambda: next(n), 10.)

    def test_trayectoria_espera_a_que_termine(self):
        s = self.hacer([{'trayectoria': 31}, {'pinza': 1}])
        s.iniciar(0.)
        o = s.avanzar(0., estado_brazo())
        self.assertEqual(o, [{'id': 1, 'accion': 'trayectoria_ejecutar', 'archivo': '31_x.json', 'bucle': False}])
        self.assertEqual(s.avanzar(1., estado_brazo(respuesta={'id': 1, 'ok': True})), [])
        s.avanzar(1.1, estado_brazo(ocupado=True, trayectoria={'fase': 'ejecutando'}))
        self.assertTrue(s.activa)
        s.avanzar(2., estado_brazo(trayectoria={'fase': 'terminada'}))
        self.assertEqual((s.estado, s.pinza), ('terminada', 1))

    def test_errores(self):
        s = self.hacer([{'trayectoria': 99}])
        s.iniciar(0.)
        s.avanzar(0., estado_brazo())
        self.assertEqual(s.estado, 'error')
        self.assertIn('99', s.error)
        s = self.hacer([{'trayectoria': 31}])
        s.iniciar(0.)
        s.avanzar(0., estado_brazo())
        s.avanzar(1., estado_brazo(respuesta={'id': 1, 'ok': False, 'error': 'ocupado'}))
        self.assertEqual(s.estado, 'error')
        s = self.hacer([{'trayectoria': 31}])
        s.iniciar(0.)
        s.avanzar(0., estado_brazo())
        s.avanzar(.1, estado_brazo(respuesta={'id': 1, 'ok': True}))
        s.avanzar(1., estado_brazo(trayectoria={'fase': 'error', 'mensaje': 'x'}))
        self.assertEqual(s.estado, 'error')
        s = self.hacer([{'trayectoria': 31}])
        s.iniciar(0.)
        s.avanzar(0., estado_brazo())
        s.avanzar(11., estado_brazo())
        self.assertEqual(s.estado, 'error')                          # sin respuesta / tiempo agotado

    def test_posicion_espera(self):
        s = self.hacer([{'posicion': 'p'}, {'espera': 1}])
        s.iniciar(0.)
        o = s.avanzar(0., estado_brazo())
        self.assertEqual((o[0]['accion'], o[0]['q']), ('enviar', [1., 2., 3., 4., 5., 6.]))
        s.avanzar(.1, estado_brazo(respuesta={'id': 1, 'ok': True}))
        s.avanzar(.2, estado_brazo(ocupado=True))
        s.avanzar(.6, estado_brazo(ocupado=False))
        self.assertTrue(s.activa)                                   # falta la espera de 1 s
        s.avanzar(1.7, estado_brazo())
        self.assertEqual(s.estado, 'terminada')

    def test_pasos_invalidos_y_vacia(self):
        for paso in ({'pinza': 5}, {'espera': 'x'}, {'foo': 1}, {'posicion': 'nada'}, 'texto', {'a': 1, 'b': 2}):
            s = self.hacer([paso])
            s.iniciar(0.)
            s.avanzar(0., estado_brazo())
            self.assertEqual(s.estado, 'error', paso)
        s = self.hacer([])
        s.iniciar(0.)
        self.assertEqual(s.estado, 'terminada')

    def test_abortar(self):
        s = self.hacer([{'espera': 5}])
        s.iniciar(0.)
        s.abortar()
        self.assertEqual(s.avanzar(1., None), [])
        self.assertFalse(s.activa)


class TestLogicaPlc(unittest.TestCase):
    def correr(self, plc, robot, hasta, dt=.1, t0=0.):
        """Corre `plc` con una función robot(t, plc_bits)→rb hasta que se cumpla `hasta()` o pasen 120 s."""
        t, bits = t0, {}
        while t - t0 < 120 and not hasta():
            bits = plc.tick(t, robot(t, bits))
            t += dt
        return t, bits

    def test_cuenta_dos_bits_como_no_seguro(self):
        p = LogicaPlc(pausa_s=0.)
        p.tick(0., {'RB_Listo': 1})
        p.tick(.1, {'RB_Listo': 1})
        self.assertEqual(p.fase, 'caja')
        p.tick(.2, {'RB_Listo': 1, 'RB_ResNegro': 1, 'RB_ResBlanco': 1})
        self.assertEqual(p.resultado, 'no_seguro')

    def test_t_robot_falla(self):
        p = LogicaPlc(pausa_s=0., t_robot=15.)
        self.correr(p, lambda t, b: {'RB_Listo': 1}, lambda: p.fallas > 0)
        self.assertEqual(p.fallas, 1)
        self.assertIn('T_Robot', ''.join(p.log))

    def test_negra_espera_flanco_no_nivel(self):
        p = LogicaPlc(pausa_s=0.)
        rb = {'RB_Listo': 1, 'RB_RetiroCompleto': 1, 'RB_ResNegro': 1}      # RetiroCompleto viejo a 1
        p.tick(0., rb), p.tick(.1, rb), p.tick(.2, rb)
        self.assertEqual(p.fase, 'ack')
        p.tick(.3, {'RB_Listo': 1, 'RB_RetiroCompleto': 1})
        self.assertEqual(p.fase, 'espera_retiro')
        p.tick(.4, {'RB_Listo': 1, 'RB_RetiroCompleto': 1})
        self.assertEqual(p.fase, 'espera_retiro')                           # el nivel viejo no vale
        p.tick(.5, {'RB_Listo': 1})
        p.tick(.6, {'RB_Listo': 1, 'RB_RetiroCompleto': 1})
        self.assertEqual(p.fase, 'pausa')

    def test_emergencia_inyectada(self):
        p = LogicaPlc(pausa_s=0., inyectar={'caja': 1, 'fase': 'caja', 'duracion_s': 1.})
        bits = []
        for i in range(40):
            bits.append(p.tick(i * .1, {'RB_Listo': 1})['PLC_Emergencia'])
        self.assertIn(1, bits)
        self.assertEqual(bits[-1], 0)


if __name__ == '__main__':
    unittest.main()
