import shutil
import socket
import struct
import tempfile
import threading
import time
import unittest
from pathlib import Path

from irb120_control.celda_profinet.logica_plc import LogicaPlc
from irb120_control.celda_profinet.telegrama import TramaPlc, TramaRobot
from irb120_vision import mover_cola as M
from irb120_vision import puente_plc as PP
from irb120_vision.proponer_retiro import _buscar

SESION = _buscar('salidas/vision/sesion_cw')


class Maquina(unittest.TestCase):
    """CeldaPlc por tics, sin red."""

    def _celda(self, colores, retiro='ok'):
        estado = {'r': None}
        it = iter(colores)
        c = PP.CeldaPlc(lambda: next(it), lambda pose: estado.update(r=(retiro, 'x')), lambda: estado['r'],
                        imprimir=lambda *_: None, estable_s=0.)
        return c

    def test_negra_se_retira_y_avisa(self):
        c = self._celda([(None, None, 'midiendo')] + [('negro', (531., 96., 2.7), 'negro')] * 3)
        self.assertEqual(c.tick(0, {})['RB_Listo'], 1)
        c.tick(1, {'PLC_CajaEnLectura': 1}); c.tick(2, {'PLC_CajaEnLectura': 1}); c.tick(2.5, {'PLC_CajaEnLectura': 1})
        rb = c.tick(3, {'PLC_CajaEnLectura': 1})                  # la segunda lectura igual confirma
        self.assertEqual(rb['RB_ResNegro'], 1)
        self.assertEqual(c.tick(4, {'PLC_ResultadoRecibido': 1})['RB_ResNegro'], 0)
        rb = c.tick(5, {})
        self.assertEqual((c.fase, rb['RB_FueraDeZona']), ('midiendo', 0))
        c.tick(5.5, {})
        self.assertEqual(c.fase, 'retiro')
        rb = c.tick(6, {})
        self.assertEqual((rb['RB_RetiroCompleto'], rb['RB_FueraDeZona'], c.fase), (1, 1, 'espera_caja'))

    def test_blanca_no_mueve_y_sin_decision_es_no_segura(self):
        c = self._celda([('blanco', None, 'blanco')] * 2)
        c.tick(0, {'PLC_CajaEnLectura': 1}); c.tick(1, {'PLC_CajaEnLectura': 1})
        self.assertEqual(c.tick(2, {'PLC_CajaEnLectura': 1})['RB_ResBlanco'], 1)
        c.tick(2, {'PLC_ResultadoRecibido': 1}); c.tick(3, {})
        self.assertEqual((c.fase, c.rb['RB_FueraDeZona']), ('espera_caja', 1))
        c = PP.CeldaPlc(lambda: (None, None, 'nada'), lambda p: None, lambda: None, imprimir=lambda *_: None, t_lectura=5, estable_s=0.)
        c.tick(0, {'PLC_CajaEnLectura': 1})
        self.assertEqual(c.tick(6, {'PLC_CajaEnLectura': 1})['RB_ResNoSeguro'], 1)

    def test_retiro_fallido_deja_falla_y_emergencia_no_empieza(self):
        c = self._celda([('negro', (531., 96., 2.7), 'negro')] * 3, retiro='fallo')
        c.tick(0, {'PLC_CajaEnLectura': 1}); c.tick(1, {'PLC_CajaEnLectura': 1}); c.tick(1.5, {'PLC_CajaEnLectura': 1})
        c.tick(2, {'PLC_ResultadoRecibido': 1}); c.tick(3, {}); c.tick(3.5, {}); rb = c.tick(4, {})
        self.assertEqual((c.fase, rb['RB_Listo']), ('falla', 0))
        c = self._celda([])
        rb = c.tick(0, {'PLC_Emergencia': 1, 'PLC_CajaEnLectura': 1})
        self.assertEqual((c.fase, rb['RB_Listo']), ('emergencia', 0))


    def test_retiro_completo_al_soltar_y_la_siguiente_espera_la_vuelta(self):
        estado = {'r': None}
        c = PP.CeldaPlc(lambda: ('negro', (531., 96., 2.7), 'negro'), lambda p: estado.update(r='corriendo'), lambda: estado['r'],
                        imprimir=lambda *_: None, estable_s=0.)
        c.tick(0, {'PLC_CajaEnLectura': 1}); c.tick(1, {'PLC_CajaEnLectura': 1}); c.tick(2, {'PLC_CajaEnLectura': 1})
        c.tick(3, {'PLC_ResultadoRecibido': 1}); c.tick(4, {}); c.tick(4.5, {})
        self.assertEqual(c.fase, 'retiro')
        estado['r'] = 'soltada'
        rb = c.tick(30, {})
        self.assertEqual((c.fase, rb['RB_RetiroCompleto'], rb['RB_FueraDeZona']), ('volviendo', 1, 1))
        c.tick(31, {'PLC_CajaEnLectura': 1})
        self.assertEqual(c.fase, 'volviendo')                     # la siguiente caja espera a que el brazo llegue al reposo
        estado['r'] = ('ok', 'x')
        c.tick(50, {'PLC_CajaEnLectura': 1})
        self.assertEqual(c.fase, 'espera_caja')
        c.tick(51, {'PLC_CajaEnLectura': 1})
        self.assertEqual(c.fase, 'lectura')

    def test_negra_sin_pose_no_se_declara_insegura(self):
        """15/12 (mesa): la pose tardó más de 10 s, se contestó «no seguro» y el PLC empujó la negra."""
        dato = {'v': ('negro', None, 'negro: midiendo la pose')}
        lanzadas = []
        c = PP.CeldaPlc(lambda: dato['v'], lanzadas.append, lambda: 'corriendo', imprimir=lambda *_: None)
        for k in range(20):
            rb = c.tick(k * .1, {'PLC_CajaEnLectura': 1})
        self.assertEqual((rb['RB_ResNegro'], rb['RB_ResNoSeguro']), (1, 0))
        c.tick(2.5, {'PLC_ResultadoRecibido': 1}); c.tick(2.7, {})
        rb = c.tick(15, {})
        self.assertEqual((c.fase, rb['RB_FueraDeZona'], rb['RB_RetiroCompleto'], lanzadas), ('midiendo', 0, 0, []))
        dato['v'] = ('negro', (531., 96., 2.7), 'negro')
        c.tick(16, {})
        self.assertEqual((c.fase, lanzadas), ('retiro', [(531., 96., 2.7)]))

    def test_negra_que_nunca_da_pose_es_falla_y_parpadeo_sigue_negra(self):
        c = PP.CeldaPlc(lambda: ('negro', None, 'n'), lambda p: self.fail('no debe moverse'), lambda: None, imprimir=lambda *_: None, estable_s=0.)
        c.tick(0, {'PLC_CajaEnLectura': 1}); c.tick(1, {'PLC_CajaEnLectura': 1}); c.tick(2, {'PLC_CajaEnLectura': 1})
        c.tick(3, {'PLC_ResultadoRecibido': 1}); c.tick(4, {}); rb = c.tick(40, {})
        self.assertEqual((c.fase, rb['RB_Listo'], rb['RB_RetiroCompleto']), ('falla', 0, 0))
        serie = iter([('negro', None, 'n'), ('negro', None, 'n'), (None, None, 'parcial')] * 60)
        c = PP.CeldaPlc(lambda: next(serie), lambda p: None, lambda: None, imprimir=lambda *_: None)
        for k in range(110):
            rb = c.tick(k * .1, {'PLC_CajaEnLectura': 1})
        self.assertEqual((rb['RB_ResNegro'], rb['RB_ResNoSeguro']), (1, 0))

    def test_negra_mas_baja_se_avisa_y_no_da_pose(self):
        import io
        import json
        from unittest.mock import patch
        d = {'decision': 'negro', 'clase': 'negro', 'robusta': {'confirmada': True, 'motivos': []}, 'agarre': {'cabe': False, 'veredicto': 'x'},
             'pose': {'x': 537., 'y': 110., 'yaw': 1., 'dims': [44.1, 40.1, 90.]}}
        with patch.object(PP.urllib.request, 'urlopen', lambda *a, **k: io.BytesIO(json.dumps(d).encode())):
            res, pose, texto = PP.color_vision()
        self.assertEqual((res, pose), ('negro', None))
        self.assertIn('MÁS BAJA', texto)

    def test_decision_estable_robot_no_listo_y_modo_ciclico(self):
        avisos = []
        lecturas = iter([('blanco', None, 'b'), ('negro', (1., 2., 3.), 'n')] + [('negro', (1., 2., 3.), 'n')] * 10)
        c = PP.CeldaPlc(lambda: next(lecturas), lambda p: None, lambda: None, imprimir=avisos.append, estable_s=1.5)
        c.tick(0, {'PLC_CajaEnLectura': 1})
        c.tick(0.1, {'PLC_CajaEnLectura': 1}); c.tick(0.2, {'PLC_CajaEnLectura': 1})     # blanco suelto: cambia a negro
        self.assertEqual(c.fase, 'lectura')
        c.tick(1.0, {'PLC_CajaEnLectura': 1})
        self.assertEqual(c.fase, 'lectura')                       # negro aún no lleva 1,5 s
        self.assertEqual(c.tick(1.8, {'PLC_CajaEnLectura': 1})['RB_ResNegro'], 1)
        r = PP.CeldaPlc(lambda: (None, None, ''), lambda p: None, lambda: None, imprimir=avisos.append,
                        robot_listo=lambda: (False, 'RAPID corre otra rutina'))
        self.assertEqual(r.tick(0, {'PLC_CajaEnLectura': 1})['RB_Listo'], 0)
        self.assertEqual(r.fase, 'espera_caja')                   # sin robot listo no empieza la lectura
        r.tick(1, {'PLC_ModoCiclico': 1})
        self.assertTrue(any('MODO CÍCLICO' in a for a in avisos))


@unittest.skipIf(SESION is None, 'sin la sesión de la visión')
class DePuntaAPunta(unittest.TestCase):
    """PLC simulado por TCP (cliente) ↔ puente (servidor) ↔ cola con el robot simulado. Caja 1 negra, caja 2 blanca."""

    def test_dos_cajas(self):
        with tempfile.TemporaryDirectory() as d:
            for n in ('perfil.yaml', 'cinta_base.yaml', 'camara_robot.yaml', 'recuadro_cw.yaml'):
                shutil.copy(SESION / n, d)
            carpeta, parar = Path(d), threading.Event()
            logica = LogicaPlc(t_robot=15., t_retiro=300., max_cajas=2)

            def color():
                if logica.caja == 1:
                    return 'negro', (531., 96., 2.7), 'negro'
                return 'blanco', None, 'blanco'
            robot = M.Simulado([0.] * 6)
            threading.Thread(target=lambda: M.bucle(robot, carpeta, 168., entrada=M.automatica), daemon=True).start()
            res = {}
            # puerto libre
            s = socket.socket(); s.bind(('127.0.0.1', 0)); puerto = s.getsockname()[1]; s.close()
            hilo = threading.Thread(target=lambda: res.update(c=PP.correr(carpeta, carpeta / 'perfil.yaml', parar=parar.is_set,
                                                                          imprimir=lambda *_: None, color=color, puerto=puerto,
                                                                          host='127.0.0.1')), daemon=True)
            hilo.start()
            time.sleep(0.5)
            cli = socket.create_connection(('127.0.0.1', puerto))
            cli.setblocking(False)
            rb, vida, buf, t0 = {}, False, b'', time.monotonic()
            while logica.cajas_hechas < 2 and time.monotonic() - t0 < 400:
                plc = logica.tick(time.monotonic() - t0, rb)
                vida = not vida
                cli.sendall(TramaPlc(plc, vida, 0).pack())
                try:
                    buf += cli.recv(4096)
                except BlockingIOError:
                    pass
                while len(buf) >= 4:
                    rb, buf = TramaRobot.unpack(buf[:4]).senales, buf[4:]
                time.sleep(0.1)
            parar.set(); cli.close(); hilo.join(5)
            self.assertEqual(logica.historial, ['negro', 'blanco'], logica.log)
            self.assertEqual(logica.fallas, 0, logica.log)
            self.assertEqual(res['c'].contadores['retiros'], 1)
            self.assertEqual([round(v, 3) for v in robot.q], [0., 0., 0., 70., -25., -60.])     # 15/12: vuelve a la espera (muñeca lista)


if __name__ == '__main__':
    unittest.main()
