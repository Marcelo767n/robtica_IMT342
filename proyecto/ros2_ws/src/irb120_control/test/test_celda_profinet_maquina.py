"""Pruebas de la máquina de estados del lado robot (reglas de la sección 3 del contrato) y de un ciclo completo
contra la lógica del PLC simulado. Reloj falso: sin ROS, sin red, sin esperas reales."""
import unittest

from irb120_control.celda_profinet import config
from irb120_control.celda_profinet.logica_plc import LogicaPlc
from irb120_control.celda_profinet.maquina import Entrada, Maquina
from irb120_control.celda_profinet.senales import BITS_RESULTADO

REPOSO = [0, 0, 0, 0, 30, 0]
CAJA_PROHIBIDA = [{'nombre': 'cw', 'min': [-1., -1., -1.], 'max': [1., 1., .5]}]


def fk_falso(q):
    """z del punto = q[0] / 100: q[0] = 60 → dentro de la caja prohibida; 0 → fuera."""
    return {'tcp': [0., 0., 1. - q[0] / 100.]}


def robot(**kw):
    d = {'medido': REPOSO, 'modo': 'AUTO', 'motores': 'motoron', 'rapid': 'running', 'ocupado': False,
         'servidor_activo': True, 'simulado': False, 'trayectoria': {'fase': 'lista'}, 'respuesta': None}
    d.update(kw)
    return d


def cfg_base(**cambios):
    cfg = config.cargar()
    cfg['habilitar_al_inicio'] = True
    cfg['zona']['cajas'] = CAJA_PROHIBIDA
    cfg['zona']['margen_m'] = .05
    cfg['retiro'] = [{'pinza': 1}, {'espera': 1.}, {'pinza': 0}]
    cfg['pinza']['senal'] = 'DO_PINZA'      # pinza configurada: el retiro la exige (sin ella no se mueve)
    cfg.update(cambios)
    return cfg


class Banco:
    """Simula el entorno: reloj, bits del PLC, estado del brazo, medida y respuestas de color."""

    def __init__(self, **cambios):
        self.m = Maquina(cfg_base(**cambios), lambda n: f'{n}_x.json', fk_falso)
        self.t, self.plc, self.enlace = 100., {}, True
        self.robot, self.q, self.q_edad, self.color = robot(), [0, 0, 0, 0, 30, 0], .1, None
        self.out, self.ordenes, self.solicitudes = None, [], []
        self.historial = []
        self.pinza, self.auto_confirmar = None, True      # estado de la pinza (eco de lo pedido) y operador que confirma

    def paso(self, dt=.1, **plc):
        self.plc.update(plc)
        self.t += dt
        if self.auto_confirmar and self.m.fase == 'retiro' and self.m._espera_conf:
            self.m.confirmar_retiro()
        self.out = self.m.tick(Entrada(self.t, dict(self.plc), self.enlace, self.robot, .1, self.q, self.q_edad, self.color,
                                       pinza=self.pinza, pinza_edad=.1 if self.pinza else None))
        if self.out.pinza is not None:
            self.pinza = {'pedida': self.out.pinza, 'leida': self.out.pinza, 'ok': True, 'error': ''}
        self.ordenes += self.out.ordenes
        self.solicitudes += self.out.color_solicitudes
        self.historial.append(dict(self.out.rb))
        assert sum(self.out.rb[n] for n in BITS_RESULTADO) <= 1, 'dos bits de resultado a la vez'
        return self.out

    def correr(self, s, **plc):
        n = round(s / .1)
        for _ in range(n):
            self.paso(**plc)
        return self.out

    @property
    def fase(self):
        return self.m.fase

    def hasta(self, fase, limite=30.):
        for _ in range(round(limite / .1)):
            if self.fase == fase:
                return True
            self.paso()
        return self.fase == fase

    def responder_color(self, resultado):
        ident = self.solicitudes[-1]['id']
        self.color = {'id': ident, 'resultado': resultado, 'confianza': 1., 'fuente': 'simulado'}

    def leer(self, resultado, **plc):
        """Caja en lectura → color → resultado puesto."""
        self.paso(PLC_CajaEnLectura=1, **plc)
        self.paso()
        assert self.fase == 'lectura', self.fase
        self.paso()
        self.responder_color(resultado)
        self.paso()
        assert self.fase == 'resultado', self.fase

    def ack(self):
        self.paso(PLC_CajaEnLectura=0, PLC_ResultadoRecibido=1)
        self.paso()
        self.paso(PLC_ResultadoRecibido=0)


class TestCiclos(unittest.TestCase):
    def test_negra_completa_con_retiro(self):
        b = Banco()
        b.paso()
        self.assertEqual(b.fase, 'espera_caja')
        self.assertEqual((b.out.rb['RB_Listo'], b.out.rb['RB_FueraDeZona']), (1, 1))
        b.leer('negro')
        self.assertEqual((b.out.rb['RB_ResNegro'], b.out.rb['RB_ResBlanco'], b.out.rb['RB_ResNoSeguro']), (1, 0, 0))
        b.paso(PLC_CajaEnLectura=0, PLC_ResultadoRecibido=1)
        self.assertEqual(sum(b.out.rb[n] for n in BITS_RESULTADO), 0)           # el robot borra el resultado
        self.assertEqual(b.fase, 'borrado')
        b.paso(PLC_ResultadoRecibido=0)
        self.assertEqual(b.fase, 'retiro')
        self.assertEqual(b.out.rb['RB_FueraDeZona'], 0)                          # 0 ANTES de mover
        self.assertEqual(b.out.ordenes, [])
        self.assertTrue(b.hasta('espera_caja'))
        self.assertEqual((b.out.rb['RB_RetiroCompleto'], b.out.rb['RB_FueraDeZona'], b.out.pinza), (1, 1, 0))
        self.assertEqual(b.m.contadores, {'negras': 1, 'blancas': 0, 'no_seguras': 0, 'retiros': 1})
        fz = [h['RB_FueraDeZona'] for h in b.historial]
        self.assertEqual(fz[fz.index(0):], sorted(fz[fz.index(0):]))              # 0 durante todo el retiro, luego 1

    def test_blanca_sin_retiro(self):
        b = Banco()
        b.paso()
        b.leer('blanco')
        self.assertEqual(b.out.rb['RB_ResBlanco'], 1)
        b.ack()
        b.correr(3.)
        self.assertEqual(b.fase, 'espera_caja')
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 0)
        self.assertEqual(b.m.contadores['blancas'], 1)
        self.assertEqual(b.out.rb['RB_FueraDeZona'], 1)

    def test_no_seguro_de_la_fuente(self):
        b = Banco()
        b.paso()
        b.leer('no_seguro')
        self.assertEqual(b.out.rb['RB_ResNoSeguro'], 1)
        b.ack()
        b.correr(2.)
        self.assertEqual((b.fase, b.out.rb['RB_RetiroCompleto']), ('espera_caja', 0))

    def test_resultado_desconocido_es_no_seguro(self):
        b = Banco()
        b.paso()
        b.leer('rojo')
        self.assertEqual(b.out.rb['RB_ResNoSeguro'], 1)

    def test_plazo_de_lectura_sin_respuesta(self):
        b = Banco()
        b.paso(PLC_CajaEnLectura=1)
        b.correr(9.5, PLC_CajaEnLectura=1)
        self.assertEqual(b.fase, 'lectura')
        self.assertEqual(sum(b.out.rb[n] for n in BITS_RESULTADO), 0)
        b.correr(1., PLC_CajaEnLectura=1)
        self.assertEqual((b.fase, b.out.rb['RB_ResNoSeguro']), ('resultado', 1))
        self.assertEqual(b.m.contadores['no_seguras'], 1)

    def test_solicitud_de_color_con_id_nuevo_por_caja(self):
        b = Banco()
        b.paso()
        b.leer('blanco')
        b.ack()
        b.correr(1.)
        b.leer('blanco')
        self.assertEqual(sorted({s['id'] for s in b.solicitudes}), [1, 2])

    def test_respuesta_vieja_se_ignora(self):
        b = Banco()
        b.paso()
        b.paso(PLC_CajaEnLectura=1)
        b.color = {'id': 99, 'resultado': 'negro'}
        b.correr(1., PLC_CajaEnLectura=1)
        self.assertEqual(b.fase, 'lectura')

    def test_nunca_dos_bits_en_ciclos_seguidos(self):
        b = Banco()
        b.paso()
        for r in ('negro', 'blanco', 'no_seguro', 'negro'):
            b.leer(r)
            b.ack()
            b.hasta('espera_caja')
            b.paso(PLC_CajaEnLectura=0)
        self.assertEqual(b.m.contadores['retiros'], 2)


class TestCiclico(unittest.TestCase):
    def test_ciclico_en_la_lectura_no_retira(self):
        b = Banco()
        b.paso()
        b.leer('negro', PLC_ModoCiclico=1)
        self.assertEqual(b.out.rb['RB_ResNegro'], 1)                              # informa el color real
        b.ack()
        b.correr(4.)
        self.assertEqual((b.fase, b.out.rb['RB_RetiroCompleto'], b.m.contadores['retiros']), ('espera_caja', 0, 0))

    def test_ciclico_se_toma_al_leer(self):
        b = Banco()
        b.paso()
        b.leer('negro', PLC_ModoCiclico=0)
        b.paso(PLC_ModoCiclico=1, PLC_CajaEnLectura=0, PLC_ResultadoRecibido=1)   # cambia después: no cuenta
        b.paso(PLC_ResultadoRecibido=0)
        self.assertEqual(b.fase, 'retiro')
        b2 = Banco()
        b2.paso()
        b2.leer('negro', PLC_ModoCiclico=1)
        b2.paso(PLC_ModoCiclico=0, PLC_CajaEnLectura=0, PLC_ResultadoRecibido=1)
        b2.paso(PLC_ResultadoRecibido=0)
        self.assertEqual(b2.fase, 'espera_caja')


class TestRetiroCompleto(unittest.TestCase):
    def retirada(self):
        b = Banco()
        b.paso()
        b.leer('negro')
        b.ack()
        self.assertTrue(b.hasta('espera_caja'))
        return b

    def test_se_mantiene_hasta_el_flanco_de_caja(self):
        b = self.retirada()
        b.correr(20.)
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 1)
        b.paso(PLC_CajaEnLectura=1)                                               # flanco de subida
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 0)

    def test_se_borra_con_emergencia(self):
        b = self.retirada()
        b.paso(PLC_Emergencia=1)
        self.assertEqual((b.fase, b.out.rb['RB_RetiroCompleto']), ('emergencia', 0))


class TestFueraDeZona(unittest.TestCase):
    def test_depende_de_la_postura_medida(self):
        b = Banco()
        b.q = [60, 0, 0, 0, 30, 0]                                                # TCP dentro de la caja prohibida
        b.paso()
        self.assertEqual(b.out.rb['RB_FueraDeZona'], 0)
        self.assertTrue(b.out.estado['puntos_en_zona'])
        b.q = [0, 0, 0, 0, 30, 0]
        b.paso()
        self.assertEqual(b.out.rb['RB_FueraDeZona'], 1)

    def test_margen(self):
        b = Banco()
        b.q = [48, 0, 0, 0, 30, 0]                                                # z = 0,52: fuera pero dentro del margen de 5 cm
        b.paso()
        self.assertEqual(b.out.rb['RB_FueraDeZona'], 0)

    def test_medida_vieja_o_ausente(self):
        b = Banco()
        b.q_edad = 1.5
        b.paso()
        self.assertEqual(b.out.rb['RB_FueraDeZona'], 0)
        b.q, b.q_edad = None, None
        b.paso()
        self.assertEqual(b.out.rb['RB_FueraDeZona'], 0)

    def test_deshabilitada(self):
        b = Banco()
        b.paso()
        b.m.deshabilitar()
        b.paso()
        self.assertEqual((b.fase, b.out.rb['RB_FueraDeZona'], b.out.rb['RB_Listo']), ('deshabilitada', 0, 0))
        b.m.habilitar()
        b.paso()
        self.assertEqual((b.fase, b.out.rb['RB_FueraDeZona']), ('espera_caja', 1))

    def test_lectura_con_movimiento(self):
        b = Banco(lectura=[{'espera': 2.}])
        b.paso()
        b.paso(PLC_CajaEnLectura=1)
        b.paso()
        self.assertEqual((b.fase, b.out.rb['RB_FueraDeZona']), ('lectura', 0))
        self.assertEqual(b.solicitudes, [])                                       # el color se pide al terminar la secuencia
        b.correr(2.2, PLC_CajaEnLectura=1)
        self.assertTrue(b.solicitudes)


class TestEmergencia(unittest.TestCase):
    def test_normal_cancela_borra_y_vuelve(self):
        b = Banco()
        b.paso()
        b.leer('blanco')
        b.robot = robot(ocupado=True)
        b.paso(PLC_Emergencia=1)
        self.assertEqual(b.fase, 'emergencia')
        self.assertEqual((b.out.rb['RB_Listo'], sum(b.out.rb[n] for n in BITS_RESULTADO)), (0, 0))
        self.assertIn('emergencia del PLC', b.out.estado['motivos_no_listo'])
        self.assertTrue(any(o['accion'] == 'cancelar' for o in b.ordenes))
        b.paso(PLC_Emergencia=0, PLC_CajaEnLectura=0)
        self.assertEqual(b.fase, 'espera_caja')
        b.paso()
        self.assertEqual(b.out.rb['RB_Listo'], 1)

    def test_durante_retiro_es_falla_hasta_acusar(self):
        b = Banco()
        b.paso()
        b.leer('negro')
        b.ack()
        b.hasta('retiro')
        b.correr(1.)
        b.robot = robot(ocupado=True)
        b.paso(PLC_Emergencia=1)
        self.assertEqual(b.fase, 'falla')
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 0)
        self.assertTrue(any(o['accion'] == 'cancelar' for o in b.ordenes))
        b.robot = robot()
        b.paso(PLC_Emergencia=0)
        self.assertEqual(b.fase, 'falla')                                         # liberar la emergencia no basta
        self.assertEqual(b.out.rb['RB_Listo'], 0)
        b.correr(5.)
        self.assertEqual(b.fase, 'falla')
        b.m.acusar()
        b.paso()
        self.assertEqual((b.fase, b.out.rb['RB_Listo']), ('espera_caja', 1))

    def test_acusar_con_emergencia_activa(self):
        b = Banco()
        b.paso()
        b.m.fase = 'falla'
        b.m.falla = 'x'
        b.paso(PLC_Emergencia=1)
        b.m.acusar()
        b.paso()
        self.assertEqual(b.fase, 'emergencia')
        b.paso(PLC_Emergencia=0)
        self.assertEqual(b.fase, 'espera_caja')


class TestEnlace(unittest.TestCase):
    def test_perdida_y_recuperacion(self):
        b = Banco()
        b.paso()
        b.robot = robot(ocupado=True)
        b.enlace = False
        b.paso()
        self.assertEqual(b.fase, 'sin_enlace')
        self.assertEqual(b.out.rb['RB_Listo'], 0)
        self.assertTrue(any(o['accion'] == 'cancelar' for o in b.ordenes))
        b.enlace, b.robot = True, robot()
        b.paso()
        self.assertEqual(b.fase, 'espera_caja')

    def test_perdida_en_resultado_borra_resultado_al_volver(self):
        b = Banco()
        b.paso()
        b.leer('blanco')
        b.paso(PLC_CajaEnLectura=0)
        b.enlace = False
        b.paso()
        self.assertEqual(b.out.rb['RB_ResBlanco'], 1)                             # las salidas quedan como estaban
        b.enlace = True
        b.paso()
        self.assertEqual((b.fase, b.out.rb['RB_ResBlanco']), ('espera_caja', 0))

    def test_perdida_durante_retiro_es_falla(self):
        b = Banco()
        b.paso()
        b.leer('negro')
        b.ack()
        b.hasta('retiro')
        b.enlace = False
        b.paso()
        b.enlace = True
        b.paso()
        self.assertEqual(b.fase, 'falla')


class TestPlazosDelPlc(unittest.TestCase):
    def test_resultado_recibido_no_llega(self):
        b = Banco()
        b.paso()
        b.leer('blanco')
        b.correr(14.5)
        self.assertEqual(b.fase, 'resultado')
        b.correr(1.)
        self.assertEqual(b.fase, 'falla')
        self.assertEqual((b.out.rb['RB_Listo'], sum(b.out.rb[n] for n in BITS_RESULTADO)), (0, 0))

    def test_resultado_recibido_no_baja(self):
        b = Banco()
        b.paso()
        b.leer('blanco')
        b.paso(PLC_CajaEnLectura=0, PLC_ResultadoRecibido=1)
        b.correr(15.5, PLC_ResultadoRecibido=1)
        self.assertEqual(b.fase, 'falla')


class TestListo(unittest.TestCase):
    def motivos(self, b):
        b.paso()
        return ' | '.join(b.out.estado['motivos_no_listo'])

    def test_listo_normal(self):
        b = Banco()
        self.assertEqual(self.motivos(b), '')
        self.assertEqual(b.out.rb['RB_Listo'], 1)

    def test_cada_motivo(self):
        casos = [
            (lambda b: setattr(b, 'robot', robot(modo='MANR')), 'AUTO'),
            (lambda b: setattr(b, 'robot', robot(motores='guardstop')), 'motores'),
            (lambda b: setattr(b, 'robot', robot(rapid='stopped')), 'RAPID'),
            (lambda b: setattr(b, 'robot', robot(medido=None)), 'lectura'),
            (lambda b: setattr(b, 'robot', robot(servidor_activo=False)), 'servidor'),
            (lambda b: setattr(b, 'robot', None), 'sin estado'),
            (lambda b: setattr(b, 'enlace', False), 'enlace'),
            (lambda b: b.m.deshabilitar(), 'deshabilitada'),
            (lambda b: b.plc.update(PLC_Emergencia=1), 'emergencia'),
        ]
        for preparar, texto in casos:
            b = Banco()
            preparar(b)
            self.assertIn(texto, self.motivos(b), texto)
            self.assertEqual(b.out.rb['RB_Listo'], 0)

    def test_falla_pendiente(self):
        b = Banco()
        b.paso()
        b.m._fallar('prueba')
        b.paso()
        self.assertIn('falla pendiente', ' '.join(b.out.estado['motivos_no_listo']))

    def test_modo_simulado_vale(self):
        b = Banco()
        b.robot = robot(modo='SIMULADO', simulado=True)
        self.assertEqual(self.motivos(b), '')

    def test_estado_antiguo(self):
        b = Banco()
        b.paso()
        b.m._robot, b.q = b.robot, b.q
        out = b.m.tick(Entrada(b.t + .1, {}, True, b.robot, 5., b.q, .1))
        self.assertIn('sin estado reciente del brazo', out.estado['motivos_no_listo'])

    def test_no_empieza_lectura_si_no_esta_listo(self):
        b = Banco()
        b.robot = robot(rapid='stopped')
        b.paso(PLC_CajaEnLectura=1)
        b.correr(1., PLC_CajaEnLectura=1)
        self.assertEqual(b.fase, 'espera_caja')


class TestRetiroConTrayectorias(unittest.TestCase):
    def test_ordenes_al_panel(self):
        b = Banco(retiro=[{'trayectoria': 31}, {'posicion': 'fuera_de_zona'}])
        b.paso()
        b.leer('negro')
        b.ack()
        b.hasta('retiro')
        b.correr(1.)
        o = [x for x in b.ordenes if x['accion'] == 'trayectoria_ejecutar']
        self.assertEqual(o[0]['archivo'], '31_x.json')
        b.robot = robot(respuesta={'id': o[0]['id'], 'ok': True}, ocupado=True, trayectoria={'fase': 'ejecutando'})
        b.correr(.5)
        b.robot = robot(trayectoria={'fase': 'terminada'})
        b.correr(.5)
        q = [x for x in b.ordenes if x['accion'] == 'enviar']
        self.assertEqual(q[0]['q'], [0., 0., 0., 0., 30., 0.])
        b.robot = robot(respuesta={'id': q[0]['id'], 'ok': True}, ocupado=True)
        b.correr(.5)
        b.robot = robot()
        b.correr(1.)
        self.assertEqual((b.fase, b.out.rb['RB_RetiroCompleto']), ('espera_caja', 1))

    def test_trayectoria_inexistente_es_falla(self):
        b = Banco(retiro=[{'trayectoria': 31}])
        b.m.archivo_de = lambda n: None
        b.paso()
        b.leer('negro')
        b.ack()
        b.hasta('falla', 5.)
        self.assertEqual((b.fase, b.out.rb['RB_RetiroCompleto']), ('falla', 0))
        self.assertIn('trayectoria', b.m.falla)


class TestExtremoAExtremo(unittest.TestCase):
    """Lógica del PLC simulado acoplada a la máquina del robot: tres cajas (negra, blanca, no segura)."""

    def test_tres_cajas(self):
        b = Banco()
        plc = LogicaPlc(pausa_s=.5, t_cw=1.)
        colores = iter(['negro', 'blanco', 'no_seguro'])
        rb, resultados = {}, []
        for _ in range(round(120 / .1)):
            bits = plc.tick(b.t, rb)
            out = b.paso(**bits)
            rb = out.rb
            for s in out.color_solicitudes:
                if b.color is None or b.color['id'] != s['id']:
                    b.color = {'id': s['id'], 'resultado': next(colores, 'blanco'), 'confianza': 1., 'fuente': 'simulado'}
            if plc.cajas_hechas >= 3:
                break
        self.assertEqual(plc.fallas, 0, plc.log[-5:])
        self.assertEqual(plc.historial[:3], ['negro', 'blanco', 'no_seguro'])
        self.assertEqual(b.m.contadores, {'negras': 1, 'blancas': 1, 'no_seguras': 1, 'retiros': 1})
        self.assertGreaterEqual(plc.cajas_hechas, 3)

    def test_ciclico_extremo_a_extremo(self):
        b = Banco()
        plc = LogicaPlc(ciclico=True, pausa_s=.5, t_cw=.5)
        b.color, rb = None, {}
        for _ in range(round(60 / .1)):
            out = b.paso(**plc.tick(b.t, rb))
            rb = out.rb
            for s in out.color_solicitudes:
                b.color = {'id': s['id'], 'resultado': 'negro', 'confianza': 1., 'fuente': 'simulado'}
            if plc.cajas_hechas >= 2:
                break
        self.assertEqual((plc.fallas, b.m.contadores['retiros'], b.m.contadores['negras']), (0, 0, 2))


if __name__ == '__main__':
    unittest.main()
