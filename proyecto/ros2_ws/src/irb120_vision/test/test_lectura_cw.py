"""Lectura de visión para la celda (`lectura_dict`, tópico /irb120/vision/lectura), botón «Confirmar retiro» del puente
y cierre del demo por SIGINT/SIGTERM. Sin ROS real ni cámara: instantáneas y publicadores falsos."""
import json
import os
import time
import unittest
from types import SimpleNamespace

os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')

from irb120_vision.puente_rviz import PuenteRviz, lectura_dict

CLAVES = {'seq', 'decision', 'clase', 'motivo', 'id_pasada', 'detenido', 'confianza', 'calibracion', 'camara_movida',
          'simulado', 'edad_s', 'cuadro', 'listo', 'motivos', 'pose', 'agarre'}


def inst(decision='negro', clase='negro', sello=100., pose=True, agarre=True, movida=False, **kw):
    d = {'cuadro': None, 'resultado': SimpleNamespace(clase=clase, motivo='ok'),
         'decision': {'decision': decision, 'id': 3, 'detenido': True, 'posicion': (1., 2.)},
         'pose': SimpleNamespace(nombre='cubo_50', dims_mm=(50., 50., 50.), centro_base_mm=(500., 50., 325.), z_tapa_mm=350.,
                                 yaw_deg=8., modulo_yaw=90, iou=.9, tamano_estimado=False) if pose else None,
         'agarre': SimpleNamespace(pose_aproximacion=(500., 50., 430., 180., 0., 8.), pose_agarre=(500., 50., 325., 180., 0., 8.),
                                   inclinacion_deg=0., alcanzable=True, cabe_en_pinza=True) if agarre else None,
         'movimiento': SimpleNamespace(movida=movida), 'calibracion': 'provisional', 'motivos': ('calibración provisional',),
         'listo': False, 'sello': sello, 'sello_pose': sello, 'simulado': True}
    d.update(kw)
    return d


class TestLecturaDict(unittest.TestCase):
    def test_claves_y_valores(self):
        l = lectura_dict(inst(), 100.04, 7)
        self.assertEqual(set(l), CLAVES)
        self.assertEqual((l['seq'], l['decision'], l['clase'], l['id_pasada'], l['detenido']), (7, 'negro', 'negro', 3, True))
        self.assertEqual((l['calibracion'], l['camara_movida'], l['simulado'], l['listo']), ('provisional', False, True, False))
        self.assertAlmostEqual(l['edad_s'], .04, 3)
        self.assertEqual(l['motivos'], ['calibración provisional'])
        self.assertEqual(set(l['agarre']), {'aprox', 'agarre', 'inclinacion', 'alcanzable', 'cabe'})
        self.assertEqual((len(l['agarre']['aprox']), len(l['agarre']['agarre'])), (6, 6))
        self.assertEqual((l['agarre']['alcanzable'], l['agarre']['cabe']), (True, True))
        self.assertEqual((l['pose']['centro'], l['pose']['estimado']), ([500., 50., 325.], False))
        self.assertEqual(l['confianza'], 1.)

    def test_es_json(self):
        json.dumps(lectura_dict(inst(), 100., 1))
        json.dumps(lectura_dict(inst(decision=None, clase='nada', pose=False, agarre=False, sello=None), 100., 2))

    def test_la_edad_crece_si_la_camara_muere(self):
        i = inst(sello=100.)
        edades = [lectura_dict(i, 100. + k, k)['edad_s'] for k in (0, 1, 5)]
        self.assertEqual(edades, [0., 1., 5.])

    def test_sin_cuadros_edad_none(self):
        l = lectura_dict(inst(sello=None), 100., 1)
        self.assertIsNone(l['edad_s'])
        self.assertIsNone(l['cuadro'])

    def test_sin_pose_ni_agarre_ni_decision(self):
        l = lectura_dict(inst(decision=None, clase='nada', pose=False, agarre=False), 100., 1)
        self.assertEqual((l['decision'], l['pose'], l['agarre'], l['confianza']), (None, None, None, 0.))

    def test_camara_movida_y_sin_verificar(self):
        self.assertTrue(lectura_dict(inst(movida=True), 100., 1)['camara_movida'])
        self.assertIsNone(lectura_dict(inst(movimiento=None), 100., 1)['camara_movida'])

    def test_confianza(self):
        self.assertEqual(lectura_dict(inst(clase='blanco'), 100., 1)['confianza'], .5)      # el cuadro no coincide con la decisión
        self.assertEqual(lectura_dict(inst(decision='no_seguro', clase='no_seguro'), 100., 1)['confianza'], 0.)

    def test_decision_no_segura_y_motivo_de_la_clase(self):
        l = lectura_dict(inst(decision='no_seguro', clase='no_seguro'), 100., 1)
        self.assertEqual((l['decision'], l['clase'], l['motivo']), ('no_seguro', 'no_seguro', 'ok'))


class Pub:
    def __init__(self, n=1):
        self.n, self.enviados = n, []

    def get_subscription_count(self):
        return self.n

    def publish(self, m):
        self.enviados.append(m)


class Msg:
    def __init__(self, data=''):
        self.data = data


def puente(estado=None, edad=0., suscriptores=1):
    p = PuenteRviz.__new__(PuenteRviz)
    p.dominio, p._String = 121, Msg
    p.pub_orden, p._ultima_confirmacion = Pub(suscriptores), -1e9
    p.celda_estado = estado
    p._t_celda = time.monotonic() - edad
    return p


class TestConfirmarRetiro(unittest.TestCase):
    ESPERA = {'fase': 'retiro', 'espera_confirmacion': True, 'detalle': 'espera confirmación del operador'}

    def test_publica_confirmar_retiro_si_la_celda_espera(self):
        p = puente(self.ESPERA)
        t = p.confirmar_retiro()
        self.assertIn('CONFIRMADO', t)
        self.assertEqual([json.loads(m.data) for m in p.pub_orden.enviados], [{'accion': 'confirmar_retiro'}])

    def test_no_publica_si_la_celda_no_espera(self):
        p = puente({'fase': 'espera_caja', 'espera_confirmacion': False})
        self.assertIn('NO confirmado', p.confirmar_retiro())
        self.assertEqual(p.pub_orden.enviados, [])

    def test_no_publica_sin_estado_o_con_estado_viejo(self):
        for p in (puente(None), puente(self.ESPERA, edad=5.)):
            self.assertIn('NO confirmado', p.confirmar_retiro())
            self.assertEqual(p.pub_orden.enviados, [])

    def test_sin_suscriptor(self):
        p = puente(self.ESPERA, suscriptores=0)
        self.assertIn('nadie escucha', p.confirmar_retiro())
        self.assertEqual(p.pub_orden.enviados, [])

    def test_antidoble_clic(self):
        p = puente(self.ESPERA)
        p.confirmar_retiro()
        self.assertIn('Espera', p.confirmar_retiro())
        self.assertEqual(len(p.pub_orden.enviados), 1)

    def test_estado_celda_resumen(self):
        self.assertEqual(puente(self.ESPERA).estado_celda()['espera_confirmacion'], True)
        self.assertIsNone(puente(None).estado_celda())


class TestRutaConfirmar(unittest.TestCase):
    def sesion(self):
        from irb120_vision.vista_cw import SesionCW
        s = SesionCW.__new__(SesionCW)
        s.token_confirmar, s.confirmador, s.mensaje = 'tok', None, ''
        return s

    def test_exige_el_token_de_la_pagina(self):
        s = self.sesion()
        llamadas = []
        s.confirmador = lambda: llamadas.append(1) or 'ok'
        self.assertIn('NO confirmado', s.manejar('/confirmar_retiro', {}))
        self.assertIn('NO confirmado', s.manejar('/confirmar_retiro', {'t': ['otro']}))
        self.assertEqual(llamadas, [])
        self.assertEqual(s.manejar('/confirmar_retiro', {'t': ['tok']}), 'ok')
        self.assertEqual(llamadas, [1])

    def test_sin_rviz(self):
        s = self.sesion()
        self.assertIn('Sin RViz', s.manejar('/confirmar_retiro', {'t': ['tok']}))


if __name__ == '__main__':
    unittest.main()
