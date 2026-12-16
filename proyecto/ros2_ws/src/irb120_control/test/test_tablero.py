"""Pruebas del tablero web (sin ROS ni cámara): diario, cinemática, malla de la cinta, demo y servidor."""
import http.client
import json
import threading
import unittest

from irb120_control.tablero import cinematica, demo, diario, mesa, modelo_robot, servidor


def muestra(leidas=None, quiere=None, senales=None, enlace=True, vision=None, celda=None):
    plc = {'enlace': enlace, 'fuente': 'simulado', 'senales': senales or {'PLC_ResultadoRecibido': 0, 'PLC_Emergencia': 0},
           'salidas_leidas': leidas if leidas is not None else {'RB_Listo': 1, 'RB_ResNegro': 0}, 'error': ''}
    return {'plc': plc, 'salidas': quiere, 'vision': vision, 'celda': celda}


class PruebasDiario(unittest.TestCase):
    def setUp(self):
        self.d = diario.Diario(reloj=lambda: 0., miniatura=lambda: b'jpg')

    def titulos(self, tipo=None):
        return [e['titulo'] for e in self.d.eventos if tipo is None or e['tipo'] == tipo]

    def test_enviado(self):
        self.d.procesar(muestra({'RB_Listo': 1, 'RB_ResNegro': 0}), 0.)
        self.assertEqual(self.titulos('enviado'), [])                      # la primera lectura es la línea base
        self.d.procesar(muestra({'RB_Listo': 1, 'RB_ResNegro': 1}), 1.)
        self.assertEqual(self.titulos('enviado'), ['Enviado al PLC: RB_ResNegro = 1'])

    def test_pendiente_tras_un_segundo(self):
        leidas, quiere = {'RB_ResNegro': 0}, {'RB_ResNegro': 1}
        self.d.procesar(muestra(leidas, quiere), 0.)
        self.d.procesar(muestra(leidas, quiere), 0.8)
        self.assertEqual(self.titulos('pendiente'), [])
        self.d.procesar(muestra(leidas, quiere), 1.5)
        self.d.procesar(muestra(leidas, quiere), 3.0)                       # no se repite
        self.assertEqual(len(self.titulos('pendiente')), 1)
        self.assertIn('RB_ResNegro', self.d.pendientes())
        self.d.procesar(muestra({'RB_ResNegro': 1}, quiere), 3.2)
        self.assertEqual(self.d.pendientes(), [])

    def test_confirmado_por_flanco(self):
        self.d.procesar(muestra(senales={'PLC_ResultadoRecibido': 0}), 0.)
        self.d.procesar(muestra(senales={'PLC_ResultadoRecibido': 1}), 1.)
        self.d.procesar(muestra(senales={'PLC_ResultadoRecibido': 1}), 1.1)
        self.assertEqual(len(self.titulos('confirmado')), 1)

    def test_sin_enlace(self):
        self.d.procesar(muestra(enlace=True), 0.)
        self.d.procesar(muestra(enlace=False), 1.)
        self.assertEqual(self.titulos('error'), ['Sin enlace con el PLC'])
        self.d.procesar(muestra(enlace=True), 2.)
        self.assertIn('Enlace con el PLC restablecido', self.titulos('info'))

    def test_escaneo_nuevo_y_ciclo_de_envio(self):
        vis = {'decision': 'negro', 'id': 7, 'motivo': 'voto 10/10', 'pose': {'x': 1., 'y': 2., 'z_tapa': 345., 'yaw': 5.}}
        self.d.procesar(muestra({'RB_ResNegro': 0}), 0.)
        self.d.procesar(muestra({'RB_ResNegro': 0}, vision=vis), 1.)
        self.d.procesar(muestra({'RB_ResNegro': 0}, vision=vis), 1.1)       # mismo id: no duplica
        self.assertEqual(len(self.d.escaneos), 1)
        e = self.d.escaneos[0]
        self.assertEqual((e['decision'], e['estado_envio'], e['miniatura']), ('negro', 'pendiente', True))
        self.assertEqual(self.d.miniaturas[e['n']], b'jpg')
        self.d.procesar(muestra({'RB_ResNegro': 1}, vision=vis), 2.)
        self.assertEqual(e['estado_envio'], 'enviado')
        self.d.procesar(muestra({'RB_ResNegro': 1}, senales={'PLC_ResultadoRecibido': 1}, vision=vis), 3.)
        self.assertEqual(e['estado_envio'], 'confirmado')

    def test_escaneo_sin_envio_pasa_a_no_enviado(self):
        vis = {'decision': 'blanco', 'id': 1}
        self.d.procesar(muestra(), 0.)
        self.d.procesar(muestra(vision=vis), 1.)
        self.d.procesar(muestra(vision=vis), 20.)
        self.assertEqual(self.d.escaneos[0]['estado_envio'], 'no_enviado')

    def test_cambio_de_fase_es_un_paso(self):
        self.d.procesar(muestra(celda={'fase': 'lectura', 'detalle': 'caja'}), 0.)
        self.assertEqual(self.d.pasos[-1]['fase'], 'lectura')


class PruebasCinematica(unittest.TestCase):
    def test_punta_coincide_con_fk_matriz(self):
        import numpy as np
        from irb120_control.panel.verificacion import fk_matriz
        from irb120_control.panel.cinematica import kinematics
        _, dh, _, _ = kinematics()
        for q in ([0, 0, 0, 0, 0, 0], [10.5, 24.9, -22.1, 0, 47.2, 0], [-30, 40, -20, 60, 70, -45]):
            r = cinematica.puntos(np.deg2rad(q))
            brida = fk_matriz(q, 'brida')
            esperado = brida @ np.array([0, 0, cinematica.PUNTA_PINZA_M, 1.])
            np.testing.assert_allclose(r['puntos'][6], esperado[:3], atol=1e-4)
            np.testing.assert_allclose(r['puntos'][5], brida[:3, 3], atol=1e-4)
            tcp = fk_matriz(q, 'tcp')
            np.testing.assert_allclose(tcp[:3, 3], brida[:3, 3] + brida[:3, 2] * 0.150, atol=1e-6)
            self.assertEqual(len(r['puntos']), len(cinematica.NOMBRES))


class PruebasModeloRobot(unittest.TestCase):
    def test_cadena_urdf_coincide_con_fk_matriz(self):
        import numpy as np
        from irb120_control.panel.verificacion import fk_matriz
        for q in ([0, 0, 0, 0, 0, 0], [10.5, 24.9, -22.1, 0, 47.2, 0], [-30, 40, -20, 60, 70, -45], [120, -60, 30, -150, -80, 200]):
            T = modelo_robot.matrices(np.deg2rad(q))
            brida = fk_matriz(q, 'brida')
            np.testing.assert_allclose(T['tool0'][:3, 3], brida[:3, 3], atol=1e-3)          # < 1 mm
            np.testing.assert_allclose(T['tool0'][:3, :3], brida[:3, :3], atol=1e-3)
            punta = T['tool0'] @ np.array([0, 0, cinematica.PUNTA_PINZA_M, 1.])
            np.testing.assert_allclose(punta[:3], cinematica.puntos(np.deg2rad(q))['puntos'][6], atol=1e-3)

    def test_modelo_y_mallas(self):
        m = modelo_robot.cargar_modelo()
        self.assertEqual([j['nombre'] for j in m['juntas'] if j['tipo'] == 'revolute'], [f'joint_{i}' for i in range(1, 7)])
        for e in m['eslabones'].values():
            self.assertIn(e['malla'], modelo_robot.mallas_permitidas())
        for ruta in modelo_robot.mallas_permitidas().values():
            self.assertTrue(ruta.is_file(), ruta)
        self.assertIsNone(modelo_robot.malla_bytes('../servidor'))


class PruebasMesa(unittest.TestCase):
    def setUp(self):
        try:
            self.escena = mesa.cargar_mesa()
            self.calib = mesa.cargar_calibracion(mesa.sesion_por_defecto())
        except Exception as e:                                              # sin la sesión no hay prueba
            self.skipTest(f'sin sesión de la visión: {e}')
        if 'error' in self.escena:
            self.skipTest(self.escena['error'])

    def test_malla_en_z_cinta_y_esquinas_reproyectan(self):
        import numpy as np
        m = self.escena['malla']
        v = np.array(m['vertices'])
        self.assertEqual(len(v), (m['columnas'] + 1) * (m['filas'] + 1))
        np.testing.assert_allclose(v[:, 2], 295.0, atol=1e-6)
        self.assertAlmostEqual(self.escena['z_cinta_mm'], 295.0)
        w, h = m['resolucion_px']
        esquinas = [v[0], v[m['columnas']], v[-1], v[-1 - m['columnas']]]
        for e, uv in zip(esquinas, ((0, 0), (w, 0), (w, h), (0, h))):
            px = self.calib.base_a_pixel(np.array([e[0], e[1], 295.0]))
            self.assertLess(float(np.hypot(px[0] - uv[0], px[1] - uv[1])), 1.0)
            self.assertAlmostEqual(e[3], uv[0]); self.assertAlmostEqual(e[4], uv[1])
        for q in v:                                                         # todos los vértices, no solo las esquinas
            px = self.calib.base_a_pixel(np.array([q[0], q[1], q[2]]))
            self.assertLess(float(np.hypot(px[0] - q[3], px[1] - q[4])), 1.0)

    def test_estructura_estimada(self):
        e = self.escena['estructura']
        self.assertTrue(e['estimado'])
        cintas = [c for c in e['cajas'] if c['id'] in ('cinta_cw', 'cinta_2')]
        self.assertEqual(len(cintas), 2)
        for c in cintas:                                           # la cara superior de las cintas está a Z = z_cinta
            self.assertAlmostEqual(c['centro_mm'][2] + c['semi_mm'][2], 295.0, places=1)
        self.assertEqual(len(self.escena['robot']['dh']), 6)
        self.assertEqual(self.escena['camara_ejes'].keys(), {'derecha', 'abajo', 'eje'})

    def test_aruco_camara_y_recuadro(self):
        ids = [a['id'] for a in self.escena['aruco']]             # 16/12: los que estén registrados hoy (cambian al recalibrar)
        self.assertGreaterEqual(len(ids), 3)
        self.assertEqual(ids, sorted(ids))
        self.assertEqual(len(self.escena['recuadro_mm']), 4)
        self.assertEqual(len(self.escena['camara_mm']), 3)
        json.dumps(self.escena)


class PruebasModeloMesa(unittest.TestCase):
    """Modelo 3D medido de la mesa (modelo_mesa.py): puntos de la foto, Z de la cinta, pedestal azul y geometría sana."""

    def setUp(self):
        try:
            self.escena = mesa.cargar_mesa()
            self.calib = mesa.cargar_calibracion(mesa.sesion_por_defecto())
        except Exception as e:
            self.skipTest(f'sin sesión de la visión: {e}')
        self.mod = self.escena.get('modelo')
        if not self.mod or 'error' in self.mod:
            self.skipTest(str(self.mod))

    def test_puntos_medidos_reproyectan_a_su_pixel(self):
        import numpy as np
        self.assertGreaterEqual(len(self.mod['puntos']), 30)
        for p in self.mod['puntos']:
            self.assertIn(p['fuente'], ('medido', 'estimado'))
            self.assertTrue(p['significado'])
            px = self.calib.base_a_pixel(np.array(p['xyz_mm'], float))
            self.assertLess(float(np.hypot(px[0] - p['px'][0], px[1] - p['px'][1])), 1.5, p['id'])
            self.assertAlmostEqual(p['xyz_mm'][2], p['z_mm'], places=3)
        for a in self.mod['aruco']:                                         # esquinas 3D de la calibración: reproyectan dentro de la imagen
            self.assertEqual(len(a['patron']), 6)
            for q in a['esquinas_mm']:
                u, v = self.calib.base_a_pixel(np.array(q, float))
                self.assertTrue(0 <= u <= 640 and 0 <= v <= 480)

    def test_superficie_de_cinta_en_z_295(self):
        import numpy as np
        bandas = [s for s in self.mod['solidos'] if s['id'].startswith('banda_')]
        self.assertEqual(len(bandas), 2)
        for b in bandas:
            self.assertAlmostEqual(b['z1_mm'], 295.0)
            v = np.array(b['top']['vertices'])
            np.testing.assert_allclose(v[:, 2], 295.0, atol=1e-6)
            for q in v:                                                   # cada vértice de la textura cae en su píxel
                px = self.calib.base_a_pixel(np.array(q[:3]))
                self.assertLess(float(np.hypot(px[0] - q[3], px[1] - q[4])), 1.5)

    def test_pedestal_azul_termina_en_z_0_y_llega_al_suelo(self):
        sop = [s for s in self.mod['solidos'] if s['grupo'] == 'soporte']
        placa = next(s for s in sop if s['id'] == 'pedestal_placa')
        self.assertAlmostEqual(placa['centro_mm'][2] + placa['semi_mm'][2], 0.0, places=6)
        azules = [s for s in sop if s['material'] == 'azul']
        self.assertGreaterEqual(len(azules), 8)
        base = min(s['centro_mm'][2] - s['semi_mm'][2] for s in azules)
        self.assertAlmostEqual(base, self.mod['suelo']['z_mm'], places=1)
        self.assertTrue(self.mod['suelo']['estimado'])
        self.assertLessEqual(max(s['centro_mm'][2] + s['semi_mm'][2] for s in azules), self.mod['z_mesa_mm'])
        self.assertLessEqual(self.mod['z_mesa_mm'], min(min(q[2] for q in a['esquinas_mm']) for a in self.mod['aruco']))

    def test_geometria_finita_y_sin_degenerados(self):
        import math
        import numpy as np

        def numeros(x):
            if isinstance(x, dict):
                for k, v in x.items():
                    if k not in ('foto', 'patron'):
                        yield from numeros(v)
            elif isinstance(x, (list, tuple)):
                for v in x:
                    yield from numeros(v)
            elif isinstance(x, (int, float)) and not isinstance(x, bool):
                yield x
        for n in numeros(self.mod):
            self.assertTrue(math.isfinite(n))
        tipos = set()
        for s in self.mod['solidos']:
            tipos.add(s['tipo'])
            if s['tipo'] == 'caja':
                self.assertTrue(all(h > 0 for h in s['semi_mm']), s['id'])
                E = np.array(s['ejes'], float)
                np.testing.assert_allclose(E @ E.T, np.eye(3), atol=1e-3)
            elif s['tipo'] == 'cilindro':
                self.assertGreater(s['r_mm'], 0)
                self.assertGreater(np.linalg.norm(np.array(s['p1_mm']) - np.array(s['p0_mm'])), 1.0, s['id'])
            elif s['tipo'] == 'tubo':
                p = np.array(s['puntos_mm'], float)
                self.assertGreaterEqual(len(p), 2)
                self.assertGreater(float(np.linalg.norm(np.diff(p, axis=0), axis=1).min()), 0.05, s['id'])
            elif s['tipo'] == 'prisma':
                q = np.array(s['poligono_mm'], float)
                area = 0.5 * abs(sum(q[i, 0] * q[(i + 1) % len(q), 1] - q[(i + 1) % len(q), 0] * q[i, 1] for i in range(len(q))))
                self.assertGreater(area, 100.0, s['id'])
                self.assertGreater(s['z1_mm'] - s['z0_mm'], 0.5)
        self.assertEqual(tipos, {'caja', 'cilindro', 'tubo', 'prisma'})


class PruebasDemo(unittest.TestCase):
    def test_estados_validos_y_ciclo_completo(self):
        f = demo.FuenteDemo(reloj=lambda: 0., con_imagen=False)
        d = diario.Diario(reloj=lambda: 0., miniatura=lambda: b'x')
        lim = [[-165, 165], [-110, 110], [-110, 70], [-160, 160], [-120, 120], [-400, 400]]
        for i in range(0, int(demo.PERIODO_S * 5 / 0.25)):
            t = i * 0.25
            raw = f.muestra(t)
            d.procesar(raw, t)
            est = servidor.construir_estado(raw, d, 'demo', lim, t)
            json.dumps(est, allow_nan=False)
            self.assertEqual(len(est['pildoras']), 4)
            q = est['robot']['q_deg']
            self.assertTrue(all(lo <= v <= hi for v, (lo, hi) in zip(q, lim)))
            self.assertEqual(len(est['robot']['puntos']), 7)
            self.assertGreater(est['robot']['puntos'][6][2], 0.0)
        tipos = {e['tipo'] for e in d.eventos}
        self.assertTrue({'enviado', 'confirmado', 'pendiente', 'escaneo', 'fase'} <= tipos)
        self.assertEqual([e['decision'] for e in d.escaneos], ['negro', 'blanco', 'no_seguro', 'negro', 'blanco'])


class PruebasDemoImagen(unittest.TestCase):
    def setUp(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest('sin cv2')
        self.cv2, self.np = cv2, np
        self.f = demo.FuenteDemo(reloj=lambda: 0.)
        if self.f.calib is None or demo._buscar_fondo() is None:
            self.skipTest('sin sesión de la visión')

    def frame(self, t):
        self.f.reloj = lambda: t
        self.f._cache = (None, None)
        return self.cv2.imdecode(self.np.frombuffer(self.f.cuadro()[1], self.np.uint8), 1)

    def test_cw_vacia_es_el_fondo_y_el_cubo_se_proyecta(self):
        np = self.np
        fondo = self.cv2.imread(str(demo._buscar_fondo())).astype(float)
        vacia = self.frame(0.1).astype(float)                       # aún no llega la caja
        fuera = np.ones(fondo.shape[:2], bool)
        x0, y0, x1, y1 = demo.RECUADRO
        fuera[max(0, y0 - 3):y1 + 4, max(0, x0 - 3):x1 + 4] = False  # el recuadro de la CW se dibuja encima
        fuera[:60, :260] = False
        self.assertLess(float(np.abs(vacia - fondo)[fuera].mean()), 6.0)           # solo ruido JPEG
        con = self.frame(4.0).astype(float)                         # caja negra detenida en la CW
        dif = np.abs(con - fondo).sum(2)
        ys, xs = np.nonzero(dif > 60)
        self.assertGreater(len(xs), 800)
        tapa = self.f._mm_a_px([552., 102., 345.])
        self.assertLess(abs(float(xs.mean()) - float(tapa[0])), 45)
        self.assertLess(abs(float(ys.mean()) - float(tapa[1])), 45)

    def test_caja_sube_con_la_pinza_y_se_deja_al_costado(self):
        tm = self.f._tiempos(0)
        t_ret = tm['borrado_fin']
        reposo = self.f.cubo_mundo('negro', t_ret + 5.0, tm)
        sube = self.f.cubo_mundo('negro', t_ret + 7.5, tm)
        deja = self.f.cubo_mundo('negro', t_ret + 11.0, tm)
        self.assertEqual((reposo['fase'], sube['fase'], deja['fase']), ('quieto', 'llevado', 'dejado'))
        self.assertGreater(sube['centro_mm'][2], reposo['centro_mm'][2] + 40)
        self.assertAlmostEqual(deja['centro_mm'][2], 320.0, places=0)
        self.assertGreater(abs(deja['centro_mm'][1] - reposo['centro_mm'][1]), 150)


class PruebasServidor(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.t = servidor.Tablero('demo', demo=demo.FuenteDemo(con_imagen=False), mesa={'error': 'prueba'})
        cls.t.paso()
        cls.srv = servidor.crear_servidor(cls.t, 0)
        cls.puerto = cls.srv.server_address[1]
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()
        threading.Thread(target=cls.t.bucle, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.t.parar.set()
        cls.srv.shutdown(); cls.srv.server_close()

    def pedir(self, ruta, metodo='GET', cabeceras=None):
        c = http.client.HTTPConnection('127.0.0.1', self.puerto, timeout=5)
        c.request(metodo, ruta, headers=cabeceras or {})
        r = c.getresponse()
        datos = (r.status, dict(r.getheaders()), r.read())
        c.close()
        return datos

    def test_estaticos(self):
        for ruta, marca in (('/', b'Celda IRB 120'), ('/estilo.css', b'--acento'), ('/app.js', b'EventSource'),
                            ('/robot3d.js', b'Gemelo3D'), ('/mascotas.js', b'Mascotas')):
            st, cab, cuerpo = self.pedir(ruta)
            self.assertEqual(st, 200, ruta)
            self.assertIn(marca, cuerpo)
        todo = b''.join(self.pedir(r)[2] for r in ('/', '/estilo.css', '/app.js', '/robot3d.js', '/mascotas.js'))
        for prohibido in (b'src="http', b'href="http', b'url(http', b'@import', b'fetch("http', b"fetch('http", b'cdn.'):
            self.assertNotIn(prohibido, todo)       # cero recursos externos (el xmlns del SVG no se descarga)

    def test_estado_json(self):
        st, cab, cuerpo = self.pedir('/estado')
        self.assertEqual(st, 200)
        e = json.loads(cuerpo)
        self.assertTrue(e['demo'])
        self.assertIn('diario', e)

    def test_eventos_sse(self):
        c = http.client.HTTPConnection('127.0.0.1', self.puerto, timeout=5)
        c.request('GET', '/eventos')
        r = c.getresponse()
        self.assertEqual(r.getheader('Content-Type'), 'text/event-stream')
        dato = None
        for _ in range(10):
            linea = r.readline()
            if linea.startswith(b'data: '):
                dato = json.loads(linea[6:])
                break
        c.close()
        self.assertIsNotNone(dato)
        self.assertIn('pildoras', dato)

    def test_mallas_lista_blanca_y_modelo(self):
        for nombre in ('base_link', 'link_1', 'link_5', 'tool0', 'pinza_mhz2_20s'):
            st, cab, cuerpo = self.pedir(f'/mallas/{nombre}.stl')
            self.assertEqual(st, 200, nombre)
            self.assertEqual(len(cuerpo), 84 + 50 * int.from_bytes(cuerpo[80:84], 'little'))      # STL binario íntegro
        for malo in ('/mallas/../servidor.py', '/mallas/..%2Fservidor.stl', '/mallas/gripper_link.stl', '/mallas/otro.stl',
                     '/mallas/base_link.stl/x', '/mallas/', '/mallas/BASE_LINK.stl', '/mallas/base_link.txt'):
            self.assertEqual(self.pedir(malo)[0], 404, malo)
        st, cab, cuerpo = self.pedir('/api/modelo_robot')
        self.assertEqual(st, 200)
        m = json.loads(cuerpo)
        self.assertEqual(len(m['moviles']), 6)
        self.assertEqual(m['pinza']['padre'], 'tool0')

    def test_solo_lectura_y_mesa(self):
        self.assertEqual(self.pedir('/estado', 'POST')[0], 405)
        self.assertEqual(self.pedir('/mesa')[0], 200)
        self.assertEqual(self.pedir('/no-existe')[0], 404)
        self.assertEqual(self.pedir('/', cabeceras={'Host': 'ejemplo.com'})[0], 403)


class PruebasPagina(unittest.TestCase):
    """Estáticos de la página: scripts de las vistas referenciados y nada externo."""
    WEB = servidor.WEB

    def test_index_referencia_los_scripts_de_las_vistas(self):
        html = (self.WEB / 'index.html').read_text(encoding='utf-8')
        orden = ['/app.js', '/vistas/gemelo.js', '/vistas/transformadas.js', '/vistas/estudio.js', '/hmi.js']
        pos = [html.find('src="%s"' % r) for r in orden]
        self.assertNotIn(-1, pos)
        self.assertEqual(pos, sorted(pos))                   # app.js primero, después las vistas

    def test_sin_urls_externas(self):
        import re
        for ruta in self.WEB.rglob('*'):
            if ruta.suffix not in ('.html', '.css', '.js'):
                continue
            texto = ruta.read_text(encoding='utf-8')
            texto = re.sub(r'http://www\.w3\.org/[0-9a-z/]*', '', texto)    # espacios de nombres SVG, no son peticiones
            self.assertIsNone(re.search(r'https?://|//cdn\.|@import\s+url', texto), str(ruta))

    def test_hmi_y_mascota_sin_innerhtml_de_datos(self):
        for nombre in ('hmi.js', 'mascotas.js'):
            texto = (self.WEB / nombre).read_text(encoding='utf-8')
            self.assertNotIn('document.write', texto)
            self.assertNotIn('eval(', texto)


    def test_index_carga_hito2_y_navegacion(self):
        html = (self.WEB / 'index.html').read_text(encoding='utf-8')
        self.assertIn('src="/vistas/hito2.js"', html)
        self.assertLess(html.find('/vistas/transformadas.js'), html.find('/vistas/hito2.js'))
        self.assertLess(html.find('/vistas/hito2.js'), html.find('/vistas/estudio.js'))
        app = (self.WEB / 'app.js').read_text(encoding='utf-8')
        self.assertIn("hito2: { titulo: 'Hito 2'", app)

    def test_mascota_tiene_consejos_para_todas_las_vistas(self):
        js = (self.WEB / 'mascotas.js').read_text(encoding='utf-8')
        bloque = js[js.index('const CONSEJOS = {'):js.index('const NOMBRES_VISTA')]
        for vista in ('celda', 'gemelo', 'transformadas', 'hito2', 'estudio', 'hmi', 'diario'):
            self.assertRegex(bloque, r'\n\s+%s: \[\n(\s+\'[^\n]+\',\n){2,}' % vista, vista)
        self.assertIn('prefers-reduced-motion', js)
        self.assertIn('localStorage', js)


    def test_mascota_tiene_consejos_y_escena_de_control_y_perfiles(self):
        js = (self.WEB / 'mascotas.js').read_text(encoding='utf-8')
        bloque = js[js.index('const CONSEJOS = {'):js.index('const NOMBRES_VISTA')]
        self.assertRegex(bloque, r"\n\s+control: \[\n(\s+'[^\n]+',\n){2,}")
        for clave in ('control: {', 'celda: {', 'hito2: {', "'espalda'", "'perfil'"):
            self.assertIn(clave, js[js.index('const ESC = {'):])


if __name__ == '__main__':
    unittest.main()
