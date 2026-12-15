"""Pruebas del cierre del lazo visión → color → retiro con pinza: FuenteCW, objetivo y plan del retiro, paso `vision`
de las secuencias, confirmación del operador, comprobaciones antes de mover, pinza (SMC MHZ2-20S por RWS) y la
herramienta `brazo pinza`. Sin ROS, sin red, reloj falso."""
import json
import unittest
from pathlib import Path
from unittest import mock

from irb120_control.celda_profinet import config, pinza_cli, retiro_vision, rws_io
from irb120_control.celda_profinet.color.fuente_cw import FuenteCW
from irb120_control.celda_profinet.maquina import Entrada, Maquina
from irb120_control.celda_profinet.pinza import PinzaIo
from irb120_control.celda_profinet.retiro_vision import ErrorRetiro, objetivo_desde_lectura, planificar
from irb120_control.celda_profinet.secuencias import Secuencia
from test_celda_profinet_maquina import Banco, robot


def lectura(**kw):
    d = {'seq': 1, 'decision': 'negro', 'clase': 'negro', 'motivo': 'ok', 'id_pasada': 1, 'detenido': True,
         'confianza': 1., 'calibracion': 'medida', 'camara_movida': False, 'simulado': False, 'edad_s': .05, 'cuadro': 1.,
         'listo': True, 'motivos': [], 'pose': {'estimado': False, 'iou': .9},
         'agarre': {'aprox': [400., 0., 200., 180., 0., 0.], 'agarre': [400., 0., 100., 180., 0., 0.],
                    'inclinacion': 0., 'alcanzable': True, 'cabe': True}}
    d.update(kw)
    return d


def ik_lineal(pose, ref):
    """IK falsa: q = (x, y, z)/10 y ceros; sirve para ver pasos y saltos."""
    return [pose[0] / 10., pose[1] / 10., pose[2] / 10., 0., 0., 0.], None


# ===================================================================================================== config

class TestConfig(unittest.TestCase):
    def test_valores_nuevos_y_yaml(self):
        cfg = config.cargar()
        self.assertTrue(cfg['retiro_confirmar'])
        self.assertEqual(len(cfg['posturas']['dejar']), 6)                 # 15/12: medida en la mesa (recipiente)
        self.assertEqual(len(cfg['posturas']['sobre_dejar']), 6)
        self.assertEqual(cfg['pinza']['valor_cerrar'], 1)
        self.assertEqual((cfg['tiempos']['t_pinza_s'], cfg['tiempos']['t_confirmar_max_s']), (2., 45))
        cam = cfg['color']['camara']
        self.assertEqual((cam['plazo_s'], cam['lecturas_minimas']), (4., 5))
        self.assertLess(cam['plazo_s'], cfg['tiempos']['t_lectura_max_s'])
        self.assertEqual([next(iter(p)) for p in cfg['retiro']],
                         ['pinza', 'vision', 'vision', 'pinza', 'espera', 'vision', 'posicion', 'posicion', 'pinza', 'espera', 'posicion',
                          'posicion'])

    def test_plazo_de_la_camara_menor_que_t_lectura(self):
        import tempfile
        import os
        with tempfile.TemporaryDirectory() as d:
            ruta = os.path.join(d, 'c.yaml')
            with open(ruta, 'w') as f:
                f.write('celda_profinet:\n  color:\n    camara: {plazo_s: 12}\n')
            with self.assertRaises(ValueError):
                config.cargar(ruta)


# ===================================================================================================== FuenteCW

class Reloj:
    """Entrega lecturas a 10 Hz con un cuadro nuevo cada vez."""

    def __init__(self, fuente, t=100.):
        self.f, self.t, self.n = fuente, t, 0

    def lecturas(self, k, **kw):
        out = []
        for _ in range(k):
            self.t += .1
            self.n += 1
            l = lectura(cuadro=float(self.n), seq=self.n, **kw)
            self.f.recibir(l, self.t)
            r = self.f.consultar(self.t)
            if r:
                out.append(r)
        return out


class TestFuenteCW(unittest.TestCase):
    def nueva(self, ident=1, t=100.):
        f = FuenteCW()
        f.solicitar(ident, t, 's')
        return f, Reloj(f, t)

    def test_negro_con_cinco_lecturas_detenidas(self):
        f, r = self.nueva()
        self.assertEqual(r.lecturas(4), [])
        res = r.lecturas(1)
        self.assertEqual((res[0]['id'], res[0]['resultado'], res[0]['fuente']), (1, 'negro', 'camara'))
        self.assertEqual(res[0]['motivo'], 'consenso')

    def test_blanco(self):
        f, r = self.nueva()
        res = r.lecturas(5, decision='blanco', clase='blanco')
        self.assertEqual(res[0]['resultado'], 'blanco')

    def test_no_seguro_en_cinco_seguidas(self):
        f, r = self.nueva()
        res = r.lecturas(5, decision='no_seguro', clase='no_seguro', detenido=False)
        self.assertEqual(res[0]['resultado'], 'no_seguro')

    def test_solo_cuentan_lecturas_posteriores_a_la_solicitud(self):
        f = FuenteCW()
        for i in range(10):
            f.recibir(lectura(cuadro=float(i)), 99.9)                     # llegaron antes de solicitar
        f.solicitar(1, 100., 's')
        self.assertIsNone(f.consultar(100.))
        self.assertEqual(Reloj(f).lecturas(5)[0]['resultado'], 'negro')

    def test_lectura_vieja_no_cuenta_y_da_sin_camara(self):
        f, r = self.nueva()
        self.assertEqual(r.lecturas(20, edad_s=.6), [])                  # edad ≥ 0,5 s: se descarta (cámara muerta)
        res = r.lecturas(25, edad_s=3.)
        self.assertEqual((res[0]['resultado'], res[0]['motivo']), ('no_seguro', 'sin_camara'))

    def test_edad_none_se_descarta(self):
        f, r = self.nueva()
        r.lecturas(10, edad_s=None)
        self.assertIsNone(f.resultado)

    def test_en_movimiento_a_plazo(self):
        f, r = self.nueva()
        res = r.lecturas(45, detenido=False)
        self.assertEqual((res[0]['resultado'], res[0]['motivo']), ('no_seguro', 'en_movimiento'))
        self.assertGreaterEqual(r.t - 100., 4.)

    def test_sin_objeto(self):
        f, r = self.nueva()
        res = r.lecturas(45, decision=None, clase='nada', detenido=False)
        self.assertEqual(res[0]['motivo'], 'sin_objeto')

    def test_camara_movida_no_cuenta(self):
        f, r = self.nueva()
        res = r.lecturas(45, camara_movida=True)
        self.assertEqual((res[0]['resultado'], res[0]['motivo']), ('no_seguro', 'camara_movida'))

    def test_negro_y_blanco_alternados(self):
        f, r = self.nueva()
        out = []
        for i in range(50):
            out += r.lecturas(1, **({'decision': 'negro', 'clase': 'negro'} if i % 2 else {'decision': 'blanco', 'clase': 'blanco'}))
        self.assertEqual((out[0]['resultado'], out[0]['motivo']), ('no_seguro', 'votos_mezclados'))

    def test_una_respuesta_por_id_y_reenvio(self):
        f, r = self.nueva()
        self.assertEqual(len(r.lecturas(5)), 1)
        self.assertEqual(r.lecturas(10), [])                              # no responde dos veces al mismo id
        f.solicitar(1, r.t, 's')                                          # repiten la solicitud ya contestada
        again = f.consultar(r.t)
        self.assertEqual((again['id'], again['resultado']), (1, 'negro'))
        self.assertIsNone(f.consultar(r.t))

    def test_id_repetido_no_reinicia(self):
        f, r = self.nueva()
        r.lecturas(3)
        f.solicitar(1, r.t, 's')
        self.assertEqual(len(r.lecturas(2)), 1)                           # sigue la cuenta: 3 + 2 = 5

    def test_id_viejo_no_pisa_al_actual(self):
        f, r = self.nueva(ident=5)
        f.solicitar(3, r.t, 's')
        self.assertEqual(f.pendiente, 5)

    def test_cancelar_y_cerrar(self):
        f, r = self.nueva()
        f.cancelar('otra')
        self.assertEqual(f.pendiente, 1)
        f.cancelar('s')
        self.assertIsNone(f.pendiente)
        self.assertEqual(r.lecturas(10), [])
        f.cerrar()

    def test_mismo_cuadro_no_es_un_voto_nuevo(self):
        f, r = self.nueva()
        for _ in range(10):
            f.recibir(lectura(cuadro=7.), r.t + .1)
        self.assertIsNone(f.consultar(r.t + .1))

    def test_plazo_por_debajo_de_t_lectura_max(self):
        self.assertLess(FuenteCW().plazo_s, config.DEFECTO['tiempos']['t_lectura_max_s'])


# ===================================================================================================== objetivo y plan

class TestObjetivo(unittest.TestCase):
    def test_valido(self):
        o, motivo = objetivo_desde_lectura(lectura(), .1, False)
        self.assertIsNone(motivo)
        self.assertEqual(o['aprox'][2], 200.)

    def test_cada_condicion_bloquea(self):
        casos = {
            'no negro': lectura(decision='blanco'), 'no detenido': lectura(detenido=False),
            'movida': lectura(camara_movida=True), 'calibración provisional': lectura(calibracion='provisional'),
            'sin agarre': lectura(agarre=None), 'sin pose': lectura(pose=None),
            'no alcanzable': lectura(agarre=dict(lectura()['agarre'], alcanzable=False)),
            'no cabe': lectura(agarre=dict(lectura()['agarre'], cabe=False)),
            'tamaño estimado': lectura(pose={'estimado': True}),
            'poses inválidas': lectura(agarre=dict(lectura()['agarre'], aprox=[1, 2])),
        }
        for nombre, l in casos.items():
            o, motivo = objetivo_desde_lectura(l, .1, False)
            self.assertIsNone(o, nombre)
            self.assertTrue(motivo, nombre)

    def test_edad(self):
        self.assertIsNone(objetivo_desde_lectura(lectura(), 1.0, False)[0])
        self.assertIsNone(objetivo_desde_lectura(lectura(), None, False)[0])
        self.assertIsNone(objetivo_desde_lectura(None, .1, False)[0])

    def test_provisional_solo_con_brazo_simulado(self):
        l = lectura(calibracion='provisional')
        self.assertIsNone(objetivo_desde_lectura(l, .1, False)[0])
        self.assertIsNotNone(objetivo_desde_lectura(l, .1, True)[0])


class TestPlan(unittest.TestCase):
    OBJ = {'aprox': [400., 0., 200., 180., 0., 0.], 'agarre': [400., 0., 100., 180., 0., 0.]}

    def test_pasos_de_20_mm_en_z_misma_orientacion(self):
        plan = planificar(self.OBJ, [0] * 6, ik_lineal)
        self.assertEqual(len(plan['bajar']), 5)
        self.assertEqual(len(plan['subir']), 5)
        zs = [q[2] * 10 for q in plan['bajar']]
        self.assertEqual(zs, [180., 160., 140., 120., 100.])
        self.assertEqual([q[2] * 10 for q in plan['subir']], [120., 140., 160., 180., 200.])   # vuelve a la aproximación
        self.assertEqual(plan['aproximar'][0][2] * 10, 200.)

    def test_paso_menor_de_20_si_no_divide_exacto(self):
        obj = dict(self.OBJ, agarre=[400., 0., 105., 180., 0., 0.])
        plan = planificar(obj, [0] * 6, ik_lineal)
        zs = [200.] + [q[2] * 10 for q in plan['bajar']]
        self.assertTrue(all(0 < a - b <= 20.0001 for a, b in zip(zs, zs[1:])))
        self.assertAlmostEqual(zs[-1], 105.)

    def test_ik_que_falla_en_un_paso_no_mueve(self):
        def ik(pose, ref):
            return (None, 'fuera de alcance') if pose[2] < 130 else ik_lineal(pose, ref)
        with self.assertRaisesRegex(ErrorRetiro, 'bajar.*fuera de alcance'):
            planificar(self.OBJ, [0] * 6, ik)

    def test_salto_articular_mayor_de_25_grados(self):
        def ik(pose, ref):
            q, _ = ik_lineal(pose, ref)
            return ([q[0] + (30. if pose[2] < 150 else 0.)] + q[1:]), None
        with self.assertRaisesRegex(ErrorRetiro, 'salto articular'):
            planificar(self.OBJ, [0] * 6, ik)

    def test_ik_de_la_aproximacion_y_sin_medida(self):
        with self.assertRaisesRegex(ErrorRetiro, 'aproximación'):
            planificar(self.OBJ, [0] * 6, lambda p, r: (None, 'no'))
        with self.assertRaisesRegex(ErrorRetiro, 'postura medida'):
            planificar(self.OBJ, None, ik_lineal)

    def test_agarre_no_mas_bajo(self):
        with self.assertRaises(ErrorRetiro):
            planificar(dict(self.OBJ, agarre=self.OBJ['aprox']), [0] * 6, ik_lineal)

    def test_ik_real_del_panel_para_una_pose_alcanzable(self):
        q, motivo = retiro_vision.ik_panel([400., 0., 250., 180., 0., 0.], [0, 0, 0, 0, 30, 0])
        self.assertIsNone(motivo)
        self.assertEqual(len(q), 6)
        q2, motivo2 = retiro_vision.ik_panel([5000., 0., 0., 180., 0., 0.], [0] * 6)
        self.assertIsNone(q2)


# ===================================================================================================== Secuencia

class TestSecuenciaVision(unittest.TestCase):
    def secuencia(self, pasos, **kw):
        n = iter(range(1, 999))
        plan = {'aproximar': [[1, 0, 0, 0, 0, 0]], 'bajar': [[2, 0, 0, 0, 0, 0], [3, 0, 0, 0, 0, 0]], 'subir': [[2, 0, 0, 0, 0, 0]]}
        return Secuencia(pasos, lambda k: None, {}, lambda: next(n), 30., plan=plan, **kw)

    def test_una_orden_por_pose_esperando_cada_una(self):
        s = self.secuencia([{'vision': 'bajar'}])
        s.iniciar(0.)
        t, ordenes = 0., []
        o = s.avanzar(t, {})
        self.assertEqual([x['q'][0] for x in o], [2])
        self.assertEqual(s.avanzar(.1, {}), [])                          # sin respuesta no hay otra orden
        for i in range(60):
            t += .1
            resp = {'id': ordenes[-1]['id'] if ordenes else o[0]['id'], 'ok': True}
            nuevas = s.avanzar(t, {'respuesta': resp, 'ocupado': False})
            ordenes += nuevas
            if s.estado == 'terminada':
                break
        self.assertEqual(s.estado, 'terminada')
        self.assertEqual([x['q'][0] for x in ordenes], [3])             # la segunda pose, tras la primera
        self.assertTrue(all(x['accion'] == 'enviar' for x in ordenes + o))

    def test_sin_plan_es_error(self):
        s = Secuencia([{'vision': 'aproximar'}], lambda k: None, {}, lambda: 1, 30.)
        s.iniciar(0.)
        self.assertEqual(s.avanzar(0., {}), [])
        self.assertEqual(s.estado, 'error')
        self.assertIn('sin plan', s.error)

    def test_pinza_espera_la_confirmacion(self):
        s = self.secuencia([{'pinza': 1}], t_pinza_s=2.)
        s.iniciar(0.)
        s.avanzar(0., {}, None)
        self.assertTrue(s.activa)
        s.avanzar(1., {}, {'pedida': 1, 'leida': 0, 'ok': False, 'edad': .1})
        self.assertTrue(s.activa)
        s.avanzar(1.2, {}, {'pedida': 1, 'leida': 1, 'ok': True, 'edad': .1})
        self.assertEqual(s.estado, 'terminada')

    def test_pinza_sin_confirmar_es_error(self):
        s = self.secuencia([{'pinza': 0}], t_pinza_s=2.)
        s.iniciar(0.)
        s.avanzar(0., {}, {'pedida': 1, 'leida': 1, 'ok': True, 'edad': .1})   # confirma OTRO valor
        s.avanzar(2.5, {}, {'pedida': 1, 'leida': 1, 'ok': True, 'edad': .1})
        self.assertEqual(s.estado, 'error')
        self.assertIn('pinza no confirmó abrir', s.error)

    def test_pinza_estado_viejo_no_confirma(self):
        s = self.secuencia([{'pinza': 1}], t_pinza_s=2.)
        s.iniciar(0.)
        s.avanzar(1., {}, {'pedida': 1, 'leida': 1, 'ok': True, 'edad': 5.})
        self.assertTrue(s.activa)

    def test_pinza_sin_exigir_confirmacion(self):
        s = self.secuencia([{'pinza': 1}])
        s.iniciar(0.)
        s.avanzar(0., {})
        self.assertEqual((s.estado, s.pinza), ('terminada', 1))


# ===================================================================================================== Maquina

class BancoV(Banco):
    """Banco de la máquina con lectura de visión, IK falsa y estado de la pinza controlable."""

    def __init__(self, retiro=None, lec=None, simulado=False, senal='DO_PINZA', confirmar=True, **cambios):
        super().__init__(**cambios)
        cfg = self.m
        self.m.confirmar = confirmar
        self.m.pinza_configurada = bool(senal)
        self.m.pasos_retiro = retiro if retiro is not None else [
            {'pinza': 0}, {'vision': 'aproximar'}, {'vision': 'bajar'}, {'pinza': 1}, {'espera': .5},
            {'vision': 'subir'}, {'posicion': 'dejar'}, {'pinza': 0}, {'posicion': 'fuera_de_zona'}]
        self.m.posturas = dict(self.m.posturas, dejar=[-30., 0., 0., 0., 30., 0.])
        self.m.ik = ik_lineal
        self.lec, self.simulado, self.auto_confirmar, self.bloquear_cerrar = (lec if lec is not None else lectura()), simulado, False, False
        self.robot = robot(simulado=simulado)
        self.t_lec = None

    def paso(self, dt=.1, **plc):
        self.plc.update(plc)
        self.t += dt
        self.robot['simulado'] = self.simulado
        self._brazo()
        self.out = self.m.tick(Entrada(self.t, dict(self.plc), self.enlace, self.robot, .1, self.q, self.q_edad, self.color,
                                       vision=self.lec, vision_edad=.1, pinza=self.pinza, pinza_edad=.1 if self.pinza else None))
        if self.out.pinza is not None and not (self.bloquear_cerrar and self.out.pinza == 1):
            self.pinza = {'pedida': self.out.pinza, 'leida': self.out.pinza, 'ok': True, 'error': ''}
        self.ordenes += self.out.ordenes
        self.solicitudes += self.out.color_solicitudes
        self.historial.append(dict(self.out.rb))
        return self.out

    def _brazo(self):
        """Brazo que acepta cada `enviar` y termina al tic siguiente."""
        ultimo = next((o for o in reversed(self.ordenes) if o['accion'] in ('enviar', 'cancelar')), None)
        if ultimo is not None:
            self.robot['respuesta'] = {'id': ultimo['id'], 'ok': True}
            if ultimo['accion'] == 'enviar':
                self.q = list(ultimo['q'])

    def hasta_retiro(self):
        self.paso()
        self.leer('negro')
        self.ack()
        assert self.fase == 'retiro', self.fase

    def movimientos(self):
        return [o for o in self.ordenes if o['accion'] == 'enviar']


class TestConfirmacion(unittest.TestCase):
    def test_no_mueve_hasta_confirmar(self):
        b = BancoV()
        b.hasta_retiro()
        self.assertEqual(b.m.detalle, 'espera confirmación del operador')
        b.correr(10.)
        self.assertEqual((b.fase, b.movimientos(), b.out.estado['espera_confirmacion']), ('retiro', [], True))
        self.assertEqual(b.out.rb['RB_FueraDeZona'], 0)
        self.assertEqual(b.out.pinza, None)                              # ni la pinza se toca
        self.assertTrue(b.m.confirmar_retiro())
        self.assertTrue(b.hasta('espera_caja', 60.))
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 1)
        self.assertEqual([x['q'][0] for x in b.movimientos()][:1], [40.])  # aproximación: x/10

    def test_vale_para_una_sola_caja(self):
        b = BancoV()
        b.hasta_retiro()
        b.m.confirmar_retiro()
        self.assertTrue(b.hasta('espera_caja', 60.))
        b.paso(PLC_CajaEnLectura=1)
        self.assertFalse(b.m.confirmar_retiro())                         # no hay retiro esperando
        b.paso(PLC_CajaEnLectura=0)
        b.leer('negro')
        b.ack()
        self.assertEqual(b.fase, 'retiro')
        b.correr(3.)
        self.assertTrue(b.out.estado['espera_confirmacion'])
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 0)

    def test_confirmar_antes_de_tiempo_se_ignora(self):
        b = BancoV()
        b.paso()
        self.assertFalse(b.m.confirmar_retiro())                         # en espera_caja
        b.leer('negro')
        self.assertFalse(b.m.confirmar_retiro())                         # en resultado
        b.ack()
        b.correr(2.)
        self.assertEqual(b.movimientos(), [])

    def test_vence_a_t_confirmar_max(self):
        b = BancoV()
        b.hasta_retiro()
        b.correr(44.)
        self.assertEqual(b.fase, 'retiro')
        b.correr(2.)
        self.assertEqual(b.fase, 'falla')
        self.assertIn('Sin confirmación', b.m.falla)
        self.assertEqual(b.movimientos(), [])
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 0)

    def test_con_robot_real_no_se_puede_desactivar(self):
        b = BancoV(confirmar=False, simulado=False)
        b.hasta_retiro()
        b.correr(3.)
        self.assertEqual((b.fase, b.movimientos()), ('retiro', []))

    def test_con_robot_simulado_si_se_puede_desactivar(self):
        b = BancoV(confirmar=False, simulado=True, lec=lectura(calibracion='provisional', simulado=True))
        b.hasta_retiro()
        self.assertEqual(b.m.detalle.startswith('Caja negra'), True)
        self.assertTrue(b.hasta('espera_caja', 60.))

    def test_emergencia_esperando_confirmacion_es_falla_sin_mover(self):
        b = BancoV()
        b.hasta_retiro()
        b.paso(PLC_Emergencia=1)
        self.assertEqual((b.fase, b.movimientos()), ('falla', []))


class TestComprobacionesAntesDeMover(unittest.TestCase):
    def sin_mover(self, b, texto):
        b.hasta_retiro() if b.fase != 'falla' else None
        self.assertEqual(b.fase, 'falla')
        self.assertIn(texto, b.m.falla)
        self.assertEqual(b.movimientos(), [])
        self.assertIsNone(b.out.pinza)
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 0)

    def correr_hasta_falla(self, b):
        b.paso()
        b.leer('negro')
        b.ack()

    def test_dejar_sin_definir(self):
        b = BancoV()
        b.m.posturas = dict(b.m.posturas, dejar=None)
        self.correr_hasta_falla(b)
        self.sin_mover(b, 'PENDIENTE')
        self.assertIn('dejar', b.m.falla)

    def test_pinza_sin_configurar_con_robot_real(self):
        b = BancoV(senal=None)
        self.correr_hasta_falla(b)
        self.sin_mover(b, 'pinza sin configurar')

    def test_pinza_sin_configurar_vale_con_brazo_simulado(self):
        b = BancoV(senal=None, simulado=True, lec=lectura(calibracion='provisional'))
        b.hasta_retiro()
        b.m.confirmar_retiro()
        self.assertTrue(b.hasta('espera_caja', 60.))

    def test_sin_lectura_de_vision(self):
        b = BancoV(lec={})
        b.lec = None
        self.correr_hasta_falla(b)
        self.sin_mover(b, 'sin objetivo de visión válido')

    def test_lectura_vieja_al_dar_el_resultado(self):
        b = BancoV(lec=lectura(edad_s=.9))                               # .9 + .1 de tránsito ≥ 1 s
        self.correr_hasta_falla(b)
        self.sin_mover(b, 'vieja')

    def test_calibracion_provisional_con_robot_real(self):
        b = BancoV(lec=lectura(calibracion='provisional'))
        self.correr_hasta_falla(b)
        self.sin_mover(b, 'calibración')

    def test_no_cabe_o_no_alcanzable(self):
        for clave in ('cabe', 'alcanzable'):
            b = BancoV(lec=lectura(agarre=dict(lectura()['agarre'], **{clave: False})))
            self.correr_hasta_falla(b)
            self.sin_mover(b, 'Retiro imposible')

    def test_ik_del_plan_falla_antes_del_primer_movimiento(self):
        b = BancoV()
        b.m.ik = lambda pose, ref: ((None, 'fuera de alcance') if pose[2] < 150 else ik_lineal(pose, ref))
        self.correr_hasta_falla(b)
        self.sin_mover(b, 'fuera de alcance')

    def test_sin_postura_medida(self):
        b = BancoV()
        b.q_edad = 5.
        self.correr_hasta_falla(b)
        self.sin_mover(b, 'postura medida')

    def test_trayectoria_grabada_sin_archivo(self):
        b = BancoV(retiro=[{'trayectoria': 31}, {'pinza': 1}])
        b.m.archivo_de = lambda n: None
        self.correr_hasta_falla(b)
        self.sin_mover(b, 'sin archivo')

    def test_se_pueden_usar_trayectorias_grabadas(self):
        b = BancoV(retiro=[{'trayectoria': 31}, {'pinza': 1}, {'espera': .2}, {'trayectoria': 32}, {'pinza': 0},
                           {'posicion': 'fuera_de_zona'}], confirmar=False, simulado=True)
        b.m.archivo_de = lambda n: f'{n}_x.json'
        b.hasta_retiro()
        b.correr(1.)
        self.assertEqual(b.ordenes[0]['accion'], 'trayectoria_ejecutar')


class TestObjetivoCongelado(unittest.TestCase):
    def llegar_a_retiro(self):
        b = BancoV()
        b.hasta_retiro()
        return b

    def test_se_congela_al_dar_el_resultado(self):
        b = BancoV()
        b.paso()
        b.leer('negro')
        b.lec = lectura(agarre={'aprox': [300., 50., 200., 180., 0., 0.], 'agarre': [300., 50., 100., 180., 0., 0.],
                                'inclinacion': 0., 'alcanzable': True, 'cabe': True}, id_pasada=1)   # otra posición
        b.ack()
        self.assertEqual(b.m.objetivo['aprox'][:2], [400., 0.])         # el objetivo es el de antes

    def test_si_la_caja_se_movio_despues_no_se_retira(self):
        b = BancoV()
        b.paso()
        b.leer('negro')
        b.lec = lectura(agarre={'aprox': [300., 50., 200., 180., 0., 0.], 'agarre': [300., 50., 100., 180., 0., 0.],
                                'inclinacion': 0., 'alcanzable': True, 'cabe': True})
        b.ack()
        self.assertEqual(b.fase, 'falla')
        self.assertIn('se movió', b.m.falla)
        self.assertEqual(b.movimientos(), [])

    def test_si_ya_no_esta_la_caja_no_se_retira(self):
        b = BancoV()
        b.paso()
        b.leer('negro')
        b.lec = lectura(decision=None, clase='nada', detenido=False, agarre=None, pose=None)
        b.ack()
        self.assertEqual(b.fase, 'falla')
        self.assertEqual(b.movimientos(), [])

    def test_no_se_toma_objetivo_de_blanco(self):
        b = BancoV(lec=lectura(decision='blanco'))
        b.paso()
        b.leer('blanco')
        self.assertIsNone(b.m.objetivo)


class TestRetiroConVision(unittest.TestCase):
    def test_secuencia_completa_ordenes_y_pinza(self):
        b = BancoV()
        b.hasta_retiro()
        b.m.confirmar_retiro()
        self.assertTrue(b.hasta('espera_caja', 60.))
        qs = [o['q'] for o in b.movimientos()]
        self.assertEqual(len(qs), 1 + 5 + 5 + 2)                         # aproximar, bajar×5, subir×5, dejar, fuera
        self.assertEqual(qs[-2:], [[-30., 0., 0., 0., 30., 0.], [0., 0., 0., 0., 30., 0.]])
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 1)
        self.assertEqual(b.m.contadores['retiros'], 1)

    def test_fuera_de_zona_en_cero_todo_el_retiro(self):
        b = BancoV()
        b.hasta_retiro()
        b.m.confirmar_retiro()
        while b.fase == 'retiro':
            self.assertEqual(b.out.rb['RB_FueraDeZona'], 0)
            b.paso()

    def test_pinza_que_no_confirma_falla_y_no_sube(self):
        b = BancoV()
        b.hasta_retiro()
        b.m.confirmar_retiro()
        b.bloquear_cerrar = True                                         # al pedir cerrar, el estado no cambia
        for _ in range(900):
            b.paso()
            if b.fase == 'falla':
                break
        self.assertEqual(b.fase, 'falla')
        self.assertIn('pinza no confirmó cerrar', b.m.falla)
        self.assertEqual(len(b.movimientos()), 1 + 5)                    # aproximó y bajó; no subió
        self.assertEqual(b.out.pinza, 1)                                 # no soltó sola
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 0)


class TestLaPinzaNoCambiaSola(unittest.TestCase):
    def a_media_subida(self):
        b = BancoV()
        b.hasta_retiro()
        b.m.confirmar_retiro()
        for _ in range(900):
            b.paso()
            if b.out.pinza == 1 and len(b.movimientos()) >= 8:
                return b
        self.fail('no llegó a la subida')

    def test_emergencia(self):
        b = self.a_media_subida()
        n = len(b.movimientos())
        b.robot['ocupado'] = True                                        # el brazo se está moviendo
        b.paso(PLC_Emergencia=1)
        b.correr(5.)
        self.assertEqual(b.fase, 'falla')
        self.assertEqual(b.out.pinza, 1)
        self.assertEqual(len(b.movimientos()), n)                        # nada nuevo
        self.assertTrue(any(o['accion'] == 'cancelar' for o in b.ordenes))
        self.assertEqual(b.pinza['pedida'], 1)

    def test_perdida_de_enlace(self):
        b = self.a_media_subida()
        n = len(b.movimientos())
        b.enlace = False
        b.correr(3.)
        b.enlace = True
        b.correr(2.)
        self.assertEqual(b.fase, 'falla')
        self.assertEqual(b.out.pinza, 1)
        self.assertEqual(len(b.movimientos()), n)

    def test_falla_y_acuse_no_tocan_la_pinza(self):
        b = self.a_media_subida()
        b.paso(PLC_Emergencia=1)
        b.paso(PLC_Emergencia=0)
        b.m.acusar()
        b.correr(2.)
        self.assertEqual(b.out.pinza, 1)
        self.assertEqual(b.out.rb['RB_RetiroCompleto'], 0)


class TestEstado(unittest.TestCase):
    def test_estado_publica_la_espera_y_el_objetivo(self):
        b = BancoV()
        b.hasta_retiro()
        e = b.out.estado
        self.assertTrue(e['espera_confirmacion'])
        self.assertEqual(e['objetivo_retiro']['aprox'][2], 200.)
        json.dumps(e)


# ===================================================================================================== pinza y RWS

class Sesion:
    """Sesión HTTP falsa: guarda las peticiones; `senales` = {nombre: valor}."""

    def __init__(self, senales=None, estado=200, lista=None):
        self.senales, self.estado, self.pedidos, self.lista = dict(senales or {}), estado, [], lista

    def _resp(self, cuerpo, codigo=None):
        r = mock.Mock()
        r.status_code = codigo or self.estado
        r.json.return_value = cuerpo
        return r

    def get(self, url, timeout=None, allow_redirects=None, params=None, **kw):
        self.pedidos.append(('get', url, params))
        if url.endswith('/rw/iosystem/signals'):
            return self._resp(self.lista or {'_embedded': {'_state': []}})
        nombre = url.rsplit('/', 1)[-1]
        return self._resp({'_embedded': {'_state': [{'_title': nombre, 'lvalue': str(self.senales.get(nombre, 0))}]}})

    def post(self, url, timeout=None, allow_redirects=None, params=None, data=None, **kw):
        self.pedidos.append(('post', url, data))
        if self.estado in (200, 204):
            self.senales[url.rsplit('/', 1)[-1]] = int(data['lvalue'])
        return self._resp({})


class TestRws(unittest.TestCase):
    def test_ruta_con_red_y_dispositivo(self):
        s = Sesion()
        rws_io.RwsIo(s, 'http://1.2.3.4', 'DeviceNet', 'd651').escribir('DO_P', 1)
        self.assertEqual(s.pedidos[0][1], 'http://1.2.3.4/rw/iosystem/signals/DeviceNet/d651/DO_P')

    def test_ruta_sin_red_ni_dispositivo(self):
        s = Sesion()
        c = rws_io.RwsIo(s, 'http://1.2.3.4', None, None)
        c.escribir('DO_P', 1)
        self.assertEqual(c.leer_senal('DO_P'), 1)
        self.assertEqual([p[1] for p in s.pedidos], ['http://1.2.3.4/rw/iosystem/signals/DO_P'] * 2)

    def test_listar(self):
        lista = {'_embedded': {'_state': [
            {'_title': '/rw/iosystem/signals/DeviceNet/d651/do_pinza', 'name': 'do_pinza', 'type': 'DO', 'lvalue': '0'},
            {'_title': 'di_x', 'type': 'DI', 'lvalue': '1'}]}}
        filas = rws_io.RwsIo(Sesion(lista=lista), 'http://1.2.3.4', None, None).listar()
        self.assertEqual([f['nombre'] for f in filas], ['do_pinza', 'di_x'])
        self.assertEqual((filas[0]['tipo'], filas[0]['red'], filas[0]['dispositivo']), ('DO', 'DeviceNet', 'd651'))
        self.assertIsNone(filas[1]['red'])


class TestPinzaIo(unittest.TestCase):
    def cliente(self, **kw):
        from irb120_control.celda_profinet.prueba_vision import RwsFalso
        return RwsFalso(**kw)

    def test_emulada_con_retardo_de_0_2_s(self):
        p = PinzaIo()
        self.assertEqual(p.estado(), {'pedida': None, 'leida': None, 'ok': False, 'error': '', 'simulada': True, 'configurada': False})
        p.fijar(1, 10.)
        p.paso(10.1)
        self.assertFalse(p.estado()['ok'])
        p.paso(10.25)
        e = p.estado()
        self.assertEqual((e['pedida'], e['leida'], e['ok'], e['simulada'], e['configurada']), (1, 1, True, True, False))

    def test_escribe_y_relee(self):
        c = self.cliente()
        p = PinzaIo('DO_P', c)
        p.fijar(1, 0.)
        p.paso(0.)
        self.assertEqual((c.escrituras, p.estado()['ok'], p.estado()['configurada']), ([1], True, True))
        p.paso(.5)
        self.assertEqual(c.escrituras, [1])                              # no reescribe antes de 1 s
        p.paso(1.2)
        self.assertEqual(c.escrituras, [1, 1])                           # reafirma

    def test_valor_cerrar_cero_invierte_el_do(self):
        c = self.cliente()
        p = PinzaIo('DO_P', c, valor_cerrar=0)
        p.fijar(1, 0.)
        p.paso(0.)
        self.assertEqual(c.escrituras, [0])
        self.assertEqual((p.estado()['pedida'], p.estado()['leida']), (1, 1))     # valores lógicos
        p.fijar(0, 2.)
        p.paso(2.)
        self.assertEqual(c.escrituras, [0, 1])

    def test_pinza_atascada_no_confirma(self):
        c = self.cliente(atasca_cerrar=True)
        p = PinzaIo('DO_P', c)
        p.fijar(1, 0.)
        p.paso(0.)
        self.assertEqual((p.estado()['pedida'], p.estado()['leida'], p.estado()['ok']), (1, 0, False))

    def test_error_de_red_se_informa_sin_lanzar(self):
        c = self.cliente()
        c.escribir = mock.Mock(side_effect=rws_io.ErrorRws('RWS sin respuesta'))
        p = PinzaIo('DO_P', c)
        p.fijar(1, 0.)
        p.paso(0.)
        e = p.estado()
        self.assertFalse(e['ok'])
        self.assertIn('RWS', e['error'])

    def test_valor_cerrar_invalido(self):
        with self.assertRaises(ValueError):
            PinzaIo(valor_cerrar=2)


class TestPinzaCli(unittest.TestCase):
    def ejecutar(self, args, sesion, respuestas=('SI',)):
        salida, it = [], iter(respuestas)
        codigo = pinza_cli.main(['--host', '127.0.0.1', *args], sesion=sesion, entrada=lambda p: next(it), salida=salida.append)
        return codigo, '\n'.join(salida)

    def test_senales_es_solo_lectura(self):
        lista = {'_embedded': {'_state': [{'_title': '/rw/iosystem/signals/DeviceNet/d651/do_pinza', 'type': 'DO', 'lvalue': '0'},
                                          {'_title': 'di_x', 'type': 'DI', 'lvalue': '1'}]}}
        s = Sesion(lista=lista)
        codigo, texto = self.ejecutar(['senales'], s)
        self.assertEqual(codigo, 0)
        self.assertIn('do_pinza', texto)
        self.assertNotIn('di_x', texto)
        self.assertTrue(all(p[0] == 'get' for p in s.pedidos))

    def test_estado_es_solo_lectura(self):
        s = Sesion({'DO_P': 1})
        codigo, texto = self.ejecutar(['estado', '--senal', 'DO_P'], s)
        self.assertEqual(codigo, 0)
        self.assertTrue(all(p[0] == 'get' for p in s.pedidos))

    def test_cerrar_escribe_solo_tras_si(self):
        s = Sesion()
        codigo, texto = self.ejecutar(['cerrar', '--senal', 'DO_P'], s, ('SI',))
        self.assertEqual(codigo, 0)
        self.assertEqual(s.senales['DO_P'], 1)
        self.assertIn('mueve aire y', texto)
        self.assertIn('Relectura', texto)

    def test_no_escribe_sin_si(self):
        for resp in ('', 'si', 'no', 'SI?'):
            s = Sesion()
            codigo, texto = self.ejecutar(['abrir', '--senal', 'DO_P'], s, (resp,))
            self.assertEqual(codigo, 1, resp)
            self.assertFalse([p for p in s.pedidos if p[0] == 'post'], resp)

    def test_abrir_usa_el_contrario_de_valor_cerrar(self):
        s = Sesion({'DO_P': 1})
        self.ejecutar(['abrir', '--senal', 'DO_P', '--cerrar-con', '1'], s)
        self.assertEqual(s.senales['DO_P'], 0)
        s = Sesion({'DO_P': 0})
        self.ejecutar(['abrir', '--senal', 'DO_P', '--cerrar-con', '0'], s)
        self.assertEqual(s.senales['DO_P'], 1)

    def test_sin_senal_no_hace_nada(self):
        # 13/12: el YAML ya trae DO7; con una configuración sin señal, «cerrar» no escribe nada
        import tempfile
        from irb120_control.celda_profinet import config as cfg_mod
        with tempfile.TemporaryDirectory() as d:
            ruta = Path(d) / 'sin_pinza.yaml'
            texto_yaml = cfg_mod.YAML.read_text(encoding='utf-8').replace('senal: DO7 ', 'senal: null')
            self.assertIn('senal: null', texto_yaml)
            ruta.write_text(texto_yaml, encoding='utf-8')
            s = Sesion()
            codigo, texto = self.ejecutar(['cerrar', '--config', str(ruta)], s)
        self.assertEqual((codigo, s.pedidos), (2, []))

    def test_error_403_se_informa(self):
        s = Sesion(estado=403)
        codigo, texto = self.ejecutar(['cerrar', '--senal', 'DO_P'], s)
        self.assertEqual(codigo, 1)
        self.assertIn('403', texto)


if __name__ == '__main__':
    unittest.main()
