"""Puente RViz: envío al buzón (bloqueado/permitido, nodo falso) e integración con rclpy real en el dominio 99."""
import os
import time
import unittest

import numpy as np

os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')

from irb120_vision.puente_rviz import PuenteRviz
from test_marcadores_cw import PERFIL_PX, agarre, calib, inst, pose


class Publicador:
    def __init__(self, suscriptores=1):
        self.suscriptores, self.enviados = suscriptores, []

    def get_subscription_count(self):
        return self.suscriptores

    def publish(self, m):
        self.enviados.append(m)


class Mensaje:
    class header:
        stamp = None


class Reloj:
    def now(self):
        class T:
            def to_msg(self):
                return 'sello'
        return T()


class NodoFalso:
    def get_clock(self):
        return Reloj()


class SesionFalsa:
    def __init__(self, **kw):
        self.kw, self.enviador = kw, None

    def instantanea(self):
        i = inst(**{k: v for k, v in self.kw.items() if k in ('decision', 'edad', 'p', 'ag', 'cal')})
        i.update(self.kw.get('extra', {}))
        i['sello_pose'] = time.monotonic() - 0.1 if self.kw.get('edad', 0.1) is not None else None
        i.setdefault('motivos', self.kw.get('motivos', ()))
        i['cuadro'] = None
        return i


def puente_falso(motivos=(), suscriptores=1, dominio=121, cal=None, **kw):
    """PuenteRviz sin rclpy: solo la lógica de envío con publicador y nodo falsos."""
    p = PuenteRviz.__new__(PuenteRviz)
    p.sesion = SesionFalsa(motivos=tuple(motivos), **kw)
    p.dominio, p.calib = dominio, cal or calib()
    p.pub_punto, p.nodo = Publicador(suscriptores), NodoFalso()
    p._ultimo_envio = -1e9

    def mensaje_pose(xyz, rpy):
        m = Mensaje()
        m.header = type('H', (), {'stamp': None})()
        m.xyz, m.rpy = xyz, rpy
        return m
    p._mensaje_pose = mensaje_pose
    return p


class TestEnviar(unittest.TestCase):
    def test_bloqueado_no_publica_y_dice_el_motivo(self):
        p = puente_falso(motivos=['objeto no detenido', 'no alcanzable por el IK'])
        t = p.enviar()
        self.assertIn('BLOQUEADO', t)
        self.assertIn('objeto no detenido', t)
        self.assertEqual(p.pub_punto.enviados, [])

    def test_permitido_publica_una_pose_de_aproximacion(self):
        p = puente_falso()
        t = p.enviar()
        self.assertTrue(t.startswith('Enviado al buzón'), t)
        self.assertEqual(len(p.pub_punto.enviados), 1)
        m = p.pub_punto.enviados[0]
        self.assertEqual(m.xyz, (450., 90., 430.))        # aproximación, no agarre
        self.assertEqual(m.rpy, (180., 0., 8.))
        self.assertEqual(m.header.stamp, 'sello')

    def test_antidoble_clic(self):
        p = puente_falso()
        p.enviar()
        self.assertIn('Espera', p.enviar())
        self.assertEqual(len(p.pub_punto.enviados), 1)
        p._ultimo_envio -= 2.5
        p.enviar()
        self.assertEqual(len(p.pub_punto.enviados), 2)

    def test_sin_suscriptor(self):
        p = puente_falso(suscriptores=0)
        t = p.enviar()
        self.assertIn('nadie escucha', t)
        self.assertEqual(p.pub_punto.enviados, [])

    def test_sin_agarre(self):
        p = puente_falso(ag=None)
        self.assertIn('sin objetivo de agarre', p.enviar())
        self.assertEqual(p.pub_punto.enviados, [])

    def test_dominio_real_exige_calibracion_medida(self):
        p = puente_falso(dominio=120)
        t = p.enviar()
        self.assertIn('BLOQUEADO', t)
        self.assertIn('medida', t)
        self.assertEqual(p.pub_punto.enviados, [])
        c = calib()
        c.estado, c.errores = 'medida', {'reserva_mm_max': 1., 'n_reserva': 3}
        self.assertTrue(puente_falso(dominio=120, cal=c).enviar().startswith('Enviado'))


class TestDemoYBucle(unittest.TestCase):
    def test_fuente_cuenta_vueltas(self):
        import tempfile
        from pathlib import Path
        import cv2
        from irb120_vision.vista_cw import FuenteArchivo
        with tempfile.TemporaryDirectory() as d:
            for i in range(3):
                cv2.imwrite(str(Path(d) / f'{i:03d}.png'), np.full((8, 8, 3), i, np.uint8))
            f = FuenteArchivo(d, 1000, rafaga=True)
            for _ in range(7):
                f.siguiente()
            self.assertEqual(f.vueltas, 2)

    def test_reinicio_de_voto_y_pose_al_dar_la_vuelta(self):
        from irb120_vision.detector_cw import ParametrosCW, VotoCW
        from irb120_vision.vista_cw import SesionCW
        s = SesionCW.__new__(SesionCW)
        import threading
        s.cond, s.params, s._vueltas = threading.Condition(), ParametrosCW(), 0
        s.camara = type('C', (), {'vueltas': 1})()
        s.voto = VotoCW(s.params)
        s.voto.decision = 'negro'
        s.res, s.info, s.pose, s.agarre, s.sello_pose = 1, {'a': 1}, pose(), agarre(), 5.
        from irb120_vision.pose_caja import SuavizadorPose
        s.suavizador = SuavizadorPose(5)
        s.suavizador.poses = [pose()]
        s._si_reinicio_fuente()
        self.assertIsNone(s.voto.decision)
        self.assertIsNone(s.pose)
        self.assertEqual(s.suavizador.poses, [])
        s.voto.decision = 'blanco'
        s._si_reinicio_fuente()            # misma vuelta: no reinicia otra vez
        self.assertEqual(s.voto.decision, 'blanco')

    def test_demo_toma_inexistente(self):
        from types import SimpleNamespace
        from irb120_vision.vista_cw import demo
        with self.assertRaisesRegex(ValueError, 'no existe la toma'):
            demo(SimpleNamespace(toma='no_hay', dataset='/tmp/no_existe_dataset', puerto=0, rviz=False, dominio=None))
        with self.assertRaisesRegex(ValueError, '120'):
            import tempfile, os
            with tempfile.TemporaryDirectory() as d:
                os.mkdir(os.path.join(d, 't'))
                demo(SimpleNamespace(toma='t', dataset=d, puerto=0, rviz=True, dominio=120))

    def test_perfil_y_calibracion_de_demo(self):
        from pathlib import Path
        from irb120_vision.cinta_base import CalibracionCinta
        from irb120_vision.marcadores_cw import celda_desde_perfil
        from irb120_vision.perfil import cargar
        from irb120_vision.pose_caja import cajas_desde_perfil
        cfg = Path(__file__).resolve().parents[1] / 'config'
        perfil, _ = cargar(cfg / 'demo_cw.yaml')
        self.assertEqual(perfil['captura']['resolucion_px'], [640, 480])
        self.assertEqual(set(celda_desde_perfil(perfil)), {'cinta_px', 'cw_px', 'recuadro_px'})
        self.assertEqual(cajas_desde_perfil(perfil)[0].nombre, 'cubo_50')
        c = CalibracionCinta.cargar(cfg / 'cinta_base.provisional.yaml')
        self.assertEqual((c.estado, c.z_cinta_mm, float(c.camara_mm[2])), ('provisional', 300., 1000.))
        np.testing.assert_allclose(c.pixel_a_base([528, 372]), [430, 110], atol=1e-6)


def ros_disponible():
    try:
        import rclpy  # noqa: F401
        import visualization_msgs.msg  # noqa: F401
        import tf2_msgs.msg  # noqa: F401
        return True
    except ImportError:
        return False


@unittest.skipUnless(ros_disponible(), 'rclpy no disponible')
class TestIntegracion(unittest.TestCase):
    DOMINIO = 99

    def test_marcadores_escena_tf_imagen_delete_y_envio(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import Image
        from tf2_msgs.msg import TFMessage
        from visualization_msgs.msg import MarkerArray
        from irb120_vision.imagen_ros import QOS_IMAGEN

        class Sesion:
            hay = True
            enviador = None
            params = None

            def instantanea(self):
                i = inst(edad=None)
                i.update(sello_pose=time.monotonic() - 0.05 if self.hay else None, pose=pose() if self.hay else None,
                         cuadro=np.zeros((48, 64, 3), np.uint8), sello=time.monotonic(), resultado=None, motivos=())
                return i

        sesion = Sesion()
        ctx = Context()
        rclpy.init(context=ctx, domain_id=self.DOMINIO)
        nodo = rclpy.create_node('prueba_suscriptor', context=ctx)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(nodo)
        recibido = {'objeto': [], 'escena': [], 'tf': [], 'imagen': [], 'punto': []}
        latch = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        nodo.create_subscription(MarkerArray, '/irb120/vision/objeto', recibido['objeto'].append, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        nodo.create_subscription(MarkerArray, '/irb120/vision/escena', recibido['escena'].append,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        nodo.create_subscription(TFMessage, '/irb120/control/tf_static', recibido['tf'].append, latch)
        nodo.create_subscription(Image, '/irb120/vision/imagen_anotada', recibido['imagen'].append, QOS_IMAGEN)
        nodo.create_subscription(PoseStamped, '/irb120/trayectoria/punto_externo', recibido['punto'].append, 10)

        def hasta(cond, plazo=8.):
            fin = time.monotonic() + plazo
            while time.monotonic() < fin and not cond():
                ex.spin_once(timeout_sec=0.05)
            return cond()

        puente = PuenteRviz(sesion, self.DOMINIO, calib(), {'celda': {'cinta_px': PERFIL_PX['cinta_px'], 'cw_px': PERFIL_PX['cw_px']},
                                                           'cw': {'poligono_px': PERFIL_PX['recuadro_px']}},
                            anotar=lambda i: i['cuadro'], mensaje_pose=lambda xyz, rpy: PoseStamped())
        try:
            puente.iniciar()
            self.assertTrue(hasta(lambda: any(any(m.ns == 'caja' for m in a.markers) for a in recibido['objeto'])), 'no llegó la caja')
            cubo = next(m for a in recibido['objeto'] for m in a.markers if m.ns == 'caja')
            self.assertAlmostEqual(cubo.pose.position.x, 0.45)
            self.assertEqual(cubo.lifetime.sec, 1)
            self.assertTrue(hasta(lambda: recibido['escena'] and recibido['tf'] and recibido['imagen']), 'faltan escena/tf/imagen')
            self.assertEqual(recibido['tf'][0].transforms[0].child_frame_id, 'camara_cw')
            self.assertEqual(recibido['imagen'][0].encoding, 'bgr8')
            self.assertIn('celda_cinta', {m.ns for m in recibido['escena'][0].markers})
            # envío
            self.assertTrue(hasta(lambda: puente.pub_punto.get_subscription_count() > 0))
            self.assertTrue(puente.enviar().startswith('Enviado'))
            self.assertTrue(hasta(lambda: len(recibido['punto']) == 1))
            self.assertIn('Espera', puente.enviar())
            # el objeto desaparece: DELETEALL
            sesion.hay = False
            self.assertTrue(hasta(lambda: any(m.action == 3 for a in recibido['objeto'][-5:] for m in a.markers)), 'no llegó el DELETE')
            self.assertEqual(len(recibido['punto']), 1)
        finally:
            puente.cerrar()
            ex.shutdown()
            nodo.destroy_node()
            ctx.try_shutdown()
        self.assertFalse(puente.hilo.is_alive())
        self.assertIsNone(sesion.enviador)


if __name__ == '__main__':
    unittest.main()
