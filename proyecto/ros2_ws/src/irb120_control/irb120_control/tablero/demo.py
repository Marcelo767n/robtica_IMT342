"""Datos sintéticos del tablero (--demo): un ciclo creíble de la celda sin ROS, sin cámara y sin robot.

Es una función pura del tiempo (`muestra(t)`): llegan cajas (negra, blanca, no segura, negra, blanca), la visión
decide, la celda envía el resultado al PLC (una vez con retraso, para ver «pendiente»), el PLC confirma y el robot
retira la caja negra moviendo los ejes con la pinza (aproximar, bajar, cerrar, subir, dejar, abrir, volver).
La imagen base es la CW VACÍA de la sesión (fondo_cw.png, solo se lee); sobre ella solo se dibuja el cubo simulado
(con sombra), proyectado con la calibración real (cinta_base.yaml) en su pose de base_link, y su contorno/pose
como los dibuja la visión real (vista_cw.anotar). Sin cubo, la imagen es exactamente el fondo más el recuadro.
"""
import math
import pathlib
import time

PERIODO_S = 26.0
CAJAS = ('negro', 'blanco', 'no_seguro', 'negro', 'blanco')
RETRASO_ENVIO_S = (0.35, 0.35, 3.4, 0.35, 0.35)          # la tercera caja se queda «pendiente» ~3 s
ESPERA_CONFIRMACION_S = 1.5
# Posturas (grados) calculadas con la IK del proyecto para el TCP sobre la banda y el depósito.
# La cinta está a Z = 295 mm: el agarre es sobre el cubo de la cámara (≈ 552, 102 mm) con la herramienta inclinada 40°.
Q_REPOSO = (0.0, 2.3, -10.5, 0.0, 98.2, 0.0)
Q_APROX = (10.5, 24.9, -22.1, 0.0, 47.2, 0.0)
Q_AGARRE = (10.5, 24.4, -3.7, 0.0, 29.4, 0.0)
Q_DEPOSITO = (-26.6, -1.1, 16.0, 0.0, 35.1, 0.0)
# Segmentos del retiro (segundos relativos al inicio del retiro): (inicio, fin, desde, hasta)
TRAMOS = ((1.5, 3.5, Q_REPOSO, Q_APROX), (3.5, 5.0, Q_APROX, Q_AGARRE), (6.2, 7.7, Q_AGARRE, Q_APROX),
          (7.7, 10.0, Q_APROX, Q_DEPOSITO), (10.0, 12.0, Q_DEPOSITO, Q_REPOSO))
T_CIERRA, T_ABRE, T_FIN_RETIRO = 5.0, 10.0, 12.0
RECUADRO = (290, 200, 500, 395)                           # x0, y0, x1, y1 en píxeles
CENTRO_PX = (395, 298)


def _suave(u):
    u = min(1., max(0., u))
    return u * u * (3. - 2. * u)


def _mezcla(a, b, u):
    return [x + (y - x) * u for x, y in zip(a, b)]


LADO_MM = 50.0
Z_CINTA_MM = 295.0
INICIO_PX = (700.0, 298.0)                                # la caja entra por el borde derecho de la imagen
T_ENTRA, T_DETIENE = 0.4, 2.2                             # llega deslizando y se frena en la CW
T_SALE, T_FUERA = 20.5, 22.8                              # las cajas que no se retiran siguen por la cinta
CAIDA_MM_S2 = 9810.0 / 2.0
# BGR de la tapa y de las dos orientaciones de caras laterales
COLORES_CUBO = {'negro': ((52, 52, 55), (38, 38, 40), (26, 26, 28)), 'blanco': ((240, 240, 236), (214, 214, 210), (186, 186, 182)),
                'no_seguro': ((72, 112, 152), (56, 90, 124), (42, 68, 96))}
TEXTO_VISION = {'negro': ((20, 20, 20), (255, 255, 255)), 'blanco': ((255, 255, 255), (20, 20, 20)), 'no_seguro': ((0, 140, 255), (0, 0, 0)),
                'parcial': ((0, 220, 255), (0, 0, 0)), 'nada': ((170, 170, 170), (0, 0, 0))}


def _buscar_fondo():
    """fondo_cw.png (CW vacía) de la sesión; si no existe, referencia_camara.png. Solo se leen."""
    carpeta = pathlib.Path('salidas/vision/sesion_cw')
    raices = []
    try:
        from irb120_conexion.rutas import PROJECT
        raices.append(pathlib.Path(PROJECT))
    except ImportError:
        pass
    raices.append(pathlib.Path.home() / 'Documentos/robtica_IMT342/proyecto')
    for nombre in ('fondo_cw.png', 'referencia_camara.png'):
        for r in raices:
            if (r / carpeta / nombre).is_file():
                return r / carpeta / nombre
    return None


def _buscar_referencia():                                  # nombre anterior
    return _buscar_fondo()


def _ease_salida(u):
    u = min(1., max(0., u))
    return 1. - (1. - u) ** 3


class FuenteDemo:
    """Misma interfaz que las fuentes reales: `muestra()` y `cuadro()`."""

    def __init__(self, reloj=time.time, con_imagen=True, calib=None):
        if calib is None:
            try:
                from irb120_control.tablero import mesa as _mesa
                calib = _mesa.cargar_calibracion(_mesa.sesion_por_defecto())
            except Exception:
                calib = None
        self.reloj, self.t0, self.calib = reloj, reloj(), calib
        self._tips = {}
        self._log_visto = {}
        self._registro = []
        self._fase_previa = None
        self._cache = (None, None)
        self._numero = 0
        self._base = None
        self.con_imagen = con_imagen
        try:
            import cv2
            import numpy as np
            self._cv2, self._np = cv2, np
        except ImportError:
            self._cv2 = self._np = None

    # ---------- escenario ----------
    def _tiempos(self, k):
        dly = RETRASO_ENVIO_S[k % len(CAJAS)]
        tw = 5.5
        ts = tw + dly
        tc = ts + 0.6
        return {'lectura': 2.0, 'decision': 4.5, 'quiere': tw, 'envia': ts, 'confirma': tc, 'borrado_fin': tc + 1.0}

    def escenario(self, t):
        """(ciclo n, color, segundos dentro del ciclo)."""
        rel = max(0., t - self.t0)
        n = int(rel // PERIODO_S)
        return n, CAJAS[n % len(CAJAS)], rel - n * PERIODO_S

    def _q(self, color, s, t_retiro):
        if color != 'negro' or s < t_retiro:
            return list(Q_REPOSO)
        r = s - t_retiro
        if r >= T_FIN_RETIRO:
            return list(Q_REPOSO)
        q = list(Q_REPOSO)
        for a, b, d, h in TRAMOS:
            if r >= a:
                q = _mezcla(d, h, _suave((r - a) / (b - a))) if r < b else list(h)
        return q

    def _contadores(self, n):
        c = {'negras': 0, 'blancas': 0, 'no_seguras': 0, 'retiros': 0}
        for i in range(n):
            col = CAJAS[i % len(CAJAS)]
            c[{'negro': 'negras', 'blanco': 'blancas', 'no_seguro': 'no_seguras'}[col]] += 1
            c['retiros'] += col == 'negro'
        return c

    def muestra(self, t=None):
        t = self.reloj() if t is None else t
        n, color, s = self.escenario(t)
        tm = self._tiempos(n)
        senal = {'negro': 'RB_ResNegro', 'blanco': 'RB_ResBlanco', 'no_seguro': 'RB_ResNoSeguro'}[color]
        negro = color == 'negro'
        t_ret = tm['borrado_fin']
        fin_ret = t_ret + T_FIN_RETIRO
        ret_activo = negro and t_ret <= s < fin_ret
        retiro_listo = negro and s >= fin_ret
        # --- fase de la celda
        if s < tm['lectura']:
            fase = 'espera_caja'
        elif s < tm['quiere']:
            fase = 'lectura'
        elif s < tm['confirma']:
            fase = 'resultado'
        elif s < tm['borrado_fin']:
            fase = 'borrado'
        elif ret_activo:
            fase = 'retiro'
        else:
            fase = 'espera_caja'
        caja_en_lectura = int(tm['lectura'] <= s < tm['borrado_fin'])
        quiere_res = int(tm['quiere'] <= s < tm['confirma'] + 0.2)
        envia_res = int(tm['envia'] <= s < tm['confirma'] + 0.55)
        recibido = int(tm['confirma'] <= s < tm['confirma'] + 1.0)
        pinza_pedida = int(ret_activo and T_CIERRA <= s - t_ret < T_ABRE)
        pinza_leida = int(ret_activo and T_CIERRA + 0.4 <= s - t_ret < T_ABRE + 0.4)
        quiere = {'RB_Listo': 1, 'RB_ResNegro': 0, 'RB_ResBlanco': 0, 'RB_ResNoSeguro': 0,
                  'RB_RetiroCompleto': int(retiro_listo), 'RB_FueraDeZona': 0}
        enviadas = dict(quiere)
        quiere[senal] = quiere_res
        enviadas[senal] = envia_res
        fases_cod = {'espera_caja': 1, 'lectura': 2, 'resultado': 3, 'borrado': 4, 'retiro': 5}
        quiere_total = dict(quiere, Pinza=pinza_pedida, fase_codigo=fases_cod[fase])
        enviadas['Pinza'] = pinza_leida
        enviadas['fase_codigo'] = fases_cod[fase]
        pinza_ro = {'pedida': pinza_pedida, 'leida': pinza_leida, 'ok': pinza_pedida == pinza_leida, 'error': '',
                    'simulada': True, 'configurada': False}
        espera_conf = bool(ret_activo and s - t_ret < ESPERA_CONFIRMACION_S)
        contadores = self._contadores(n)
        if s >= tm['quiere']:
            clave = {'negro': 'negras', 'blanco': 'blancas', 'no_seguro': 'no_seguras'}[color]
            contadores[clave] += 1
        if retiro_listo:
            contadores['retiros'] += 1
        celda = {'fase': fase, 'detalle': self._detalle(fase, color, espera_conf), 'habilitada': True, 'listo': True,
                 'motivos_no_listo': [], 'fuera_de_zona': False, 'plc': {}, 'rb': dict(quiere), 'pinza': pinza_ro,
                 'robot': {'conectado': False, 'modo': 'auto (demo)', 'motores': 'on', 'rapid': 'running',
                           'ocupado': ret_activo and not espera_conf, 'trayectoria': None},
                 'ultimo_resultado': color if s >= tm['quiere'] else (CAJAS[(n - 1) % len(CAJAS)] if n else None),
                 'ciclico': False, 'contadores': contadores, 'falla': None, 'enlace': True,
                 'espera_confirmacion': espera_conf, 'objetivo_retiro': None, 'fuente_color': 'demo'}
        plc = {'t': t, 'enlace': True, 'fuente': 'demo', 'etapa_plc': {'espera_caja': 1, 'lectura': 2, 'resultado': 3}.get(fase, 4),
               'senales': {'PLC_CajaEnLectura': caja_en_lectura, 'PLC_ModoCiclico': 0, 'PLC_ResultadoRecibido': recibido,
                           'PLC_Emergencia': 0}, 'salidas_leidas': enviadas, 'error': ''}
        q = self._q(color, s, t_ret)
        q_obj = self._q(color, min(s + 0.6, fin_ret + 1), t_ret)
        movimiento = ret_activo and not espera_conf and any(abs(a - b) > 0.05 for a, b in zip(q, q_obj))
        panel = {'motores': 'on', 'rapid': 'running', 'servidor_activo': True, 'velocidad_pct': 60, 'ocupado': movimiento,
                 'faltas': [], 'listo': True, 'progreso': round(min(1., max(0., (s - t_ret) / T_FIN_RETIRO)), 2) if ret_activo else None,
                 'trayectoria': 'retiro de caja negra' if ret_activo else None}
        vision = self._vision(n, color, s, tm, t)
        self._registrar(t, fase, celda['detalle'], n)
        return {'t': t, 'demo': True, 'celda': celda, 'plc': plc, 'salidas': quiere_total, 'pinza': pinza_ro,
                'color': {'id': n + 1, 'resultado': color, 'confianza': 0.97 if color != 'no_seguro' else 0.41,
                          'fuente': 'demo', 'sesion': 'demo'} if s >= tm['decision'] else None,
                'medido': [math.radians(v) for v in q], 'objetivo': [math.radians(v) for v in q_obj], 'panel': panel,
                'registro': list(self._registro[-40:]), 'vision': vision,
                'edad': {k: 0.1 for k in ('celda', 'plc', 'salidas', 'pinza', 'color', 'panel', 'medido', 'objetivo')},
                'ros': {'activo': True, 'motivo': 'demostración'}}

    @staticmethod
    def _detalle(fase, color, espera_conf):
        if fase == 'retiro':
            return 'espera confirmación del operador' if espera_conf else 'retirando la caja negra con la pinza'
        return {'espera_caja': 'esperando la siguiente caja', 'lectura': 'caja en lectura',
                'resultado': f'resultado «{color.replace("_", " ")}» enviado al PLC',
                'borrado': 'PLC_ResultadoRecibido = 1: resultado borrado'}[fase]

    def _registrar(self, t, fase, detalle, n):
        if fase != self._fase_previa:
            self._fase_previa = fase
            self._registro.append({'t': t, 'nivel': 'info', 'nodo': 'irb120_celda_robot', 'msg': f'{fase}: {detalle}'})
            self._registro = self._registro[-80:]

    # ---------- cubo simulado (mundo, base_link, mm) ----------
    def _mm_a_px(self, xyz):
        np = self._np
        xyz = np.asarray(xyz, float)
        if self.calib is not None:
            return np.asarray(self.calib.base_a_pixel(xyz))
        return np.stack([CENTRO_PX[0] + (xyz[..., 0] - 552.) * 2., CENTRO_PX[1] + (xyz[..., 1] - 102.) * 2.], -1)

    def _px_a_mm(self, px, z_mm):
        if self.calib is not None:
            return [float(v) for v in self.calib.pixel_a_base(px, z_mm)]
        return [552. + (px[0] - CENTRO_PX[0]) * .5, 102. + (px[1] - CENTRO_PX[1]) * .5]

    def _camara_mm(self):
        return self._np.asarray(self.calib.camara_mm if self.calib is not None else (552., 102., 850.), float)

    def _punta_mm(self, q_deg):
        """Punta de la pinza (mm) con el DH del proyecto; None si no se puede calcular."""
        clave = tuple(round(v, 2) for v in q_deg)
        if clave not in self._tips:
            try:
                from irb120_control.tablero import cinematica
                p = cinematica.puntos([math.radians(v) for v in q_deg])['puntos'][6]
                self._tips[clave] = [v * 1000. for v in p]
                if len(self._tips) > 400:
                    self._tips.pop(next(iter(self._tips)))
            except Exception:
                self._tips[clave] = None
        return self._tips[clave]

    def _reposo(self, color, s):
        """Cubo sobre la cinta: (px, py, ángulo de la imagen, fase, avance 0..1) o None. Llega frenando y, si no se retira, sale."""
        if s < T_ENTRA:
            return None
        u = _ease_salida((s - T_ENTRA) / (T_DETIENE - T_ENTRA))
        px = INICIO_PX[0] + (CENTRO_PX[0] - INICIO_PX[0]) * u
        py = CENTRO_PX[1] + 3 * math.sin(s) * (1. - u)
        ang, fase = 14.0 + (1. - u) * 25, ('llega' if u < 1 else 'quieto')
        if color != 'negro' and s >= T_SALE:
            w = (s - T_SALE) / (T_FUERA - T_SALE)
            if w >= 1:
                return None
            px, fase = px - w * w * (CENTRO_PX[0] + 60), 'sale'
        return px, py, ang, fase, u

    def cubo_mundo(self, color, s, tm):
        """Cubo simulado como objeto del mundo: {'centro_mm', 'yaw_deg', 'fase', 'px', 'u'} o None si no hay caja.
        Fases: llega, quieto, sale (sobre la cinta, la ve la cámara), llevado (en la pinza), cae y dejado (en el costado)."""
        t_ret = tm['borrado_fin']
        rel = s - t_ret
        z_tapa = Z_CINTA_MM + LADO_MM
        r = self._reposo(color, min(s, t_ret + 6.2) if color == 'negro' else s)
        if r is None:
            return None
        px, py, ang, fase, u = r
        x, y = self._px_a_mm((px, py), z_tapa)
        centro, yaw = [x, y, Z_CINTA_MM + LADO_MM / 2], -ang
        if color == 'negro' and rel >= 6.2:
            p_ag, p_dep = self._punta_mm(Q_AGARRE), self._punta_mm(Q_DEPOSITO)
            if p_ag is None or p_dep is None:
                return None
            if rel < T_ABRE:
                q = self._q(color, s, t_ret)
                p = self._punta_mm(q)
                centro, fase = [c + (a - b) for c, a, b in zip(centro, p, p_ag)], 'llevado'
            else:
                dep = [c + (a - b) for c, a, b in zip(centro, p_dep, p_ag)]
                dep[2] = max(centro[2], dep[2] - CAIDA_MM_S2 * (rel - T_ABRE) ** 2)
                centro, fase = dep, ('cae' if dep[2] > centro[2] + 0.1 else 'dejado')
            return {'centro_mm': centro, 'yaw_deg': yaw, 'fase': fase, 'px': None, 'u': 1.}
        return {'centro_mm': centro, 'yaw_deg': yaw, 'fase': fase, 'px': (px, py), 'u': u}

    # ---------- visión sintética ----------
    def _vision(self, n, color, s, tm, t):
        cubo = self.cubo_mundo(color, s, tm)
        visible = cubo is not None and cubo['fase'] in ('llega', 'quieto', 'sale')
        u = cubo['u'] if cubo else 0.
        decidido = visible and s >= tm['decision'] and cubo['fase'] != 'sale'
        pose = None
        if visible:
            z_tapa = Z_CINTA_MM + LADO_MM
            x, y = cubo['centro_mm'][:2]
            pose = {'nombre': 'caja', 'x': round(x, 1), 'y': round(y, 1), 'z': z_tapa - LADO_MM / 2, 'z_tapa': z_tapa,
                    'yaw': round(cubo['yaw_deg'], 1), 'modulo': 90, 'dims': [LADO_MM] * 3, 'iou': 0.93, 'estimado': False,
                    'hipotesis': 'tapa visible'}
        motivos = [] if decidido and u >= 1 else (['esperando que la caja se detenga'] if visible else ['CW vacía'])
        guiado = None
        if pose is not None:
            giro = round(math.degrees(math.atan2(pose['y'], pose['x'])), 1)
            guiado = {'veredicto': 'ALCANZABLE', 'inclinacion': 40.0, 'alcanzable': True,
                      'aprox': [pose['x'], pose['y'], Z_CINTA_MM + 125.0, 0.0, 140.0, giro],
                      'agarre': [pose['x'], pose['y'], Z_CINTA_MM + 30.0, 0.0, 140.0, giro]}
        return {'activo': True, 'decision': color if decidido else None, 'id': n + 1 if decidido else None,
                'clase': (color if visible else 'nada'), 'detenido': visible and u >= 1,
                'motivo': (f'voto 10/10 cuadros: {color.replace("_", " ")}' if color != 'no_seguro'
                           else 'voto dividido 5/10: no seguro') if decidido else ('midiendo' if visible else 'sin objeto'),
                'pose': pose, 'agarre': guiado,
                'motivos': motivos, 'listo': decidido, 'fps': round(30 + 0.8 * math.sin(t), 1), 'ms': round(11 + math.sin(t * 2), 1),
                'area_px': int(6200 + 80 * math.sin(t)) if visible else 0, 'aruco': {'vistos': 4, 'estado': 'ok'},
                'camara_movida': False, 'mensaje': 'demostración'}

    # ---------- imagen ----------
    def cuadro(self):
        """(número, JPEG | None, edad_s) a ~10 cuadros/s."""
        if not self.con_imagen or self._cv2 is None:
            return 0, None, None
        t = self.reloj()
        paso = int(t * 10)
        if self._cache[0] != paso:
            self._numero += 1
            self._cache = (paso, self._dibujar(t))
        return self._numero, self._cache[1], 0.05

    def _fondo(self):
        """La CW vacía (fondo_cw.png de la sesión o, si falta, referencia_camara.png); sin ninguna, una cuadrícula gris."""
        if self._base is None:
            cv2, np = self._cv2, self._np
            ruta = _buscar_fondo()
            img = cv2.imread(str(ruta)) if ruta else None
            self.fondo_ruta = str(ruta) if img is not None else None
            if img is None:
                img = np.full((480, 640, 3), (92, 98, 104), np.uint8)
                for x in range(0, 640, 40):
                    cv2.line(img, (x, 0), (x, 480), (84, 90, 96), 1)
                for y in range(0, 480, 40):
                    cv2.line(img, (0, y), (640, y), (84, 90, 96), 1)
            self._base = img
        return self._base

    @staticmethod
    def _vertices_cubo(centro, yaw_deg):
        a = math.radians(yaw_deg)
        c, s, h = math.cos(a), math.sin(a), LADO_MM / 2.
        base = [(centro[0] + c * dx - s * dy, centro[1] + s * dx + c * dy) for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h))]
        return [[x, y, centro[2] - h] for x, y in base] + [[x, y, centro[2] + h] for x, y in base]

    def _pintar_cubo(self, img, cubo, color):
        """Sombra y caras visibles del cubo (de la más lejana a la más cercana) con la calibración de la sesión."""
        cv2, np = self._cv2, self._np
        V = np.array(self._vertices_cubo(cubo['centro_mm'], cubo['yaw_deg']))
        P = self._mm_a_px(V)
        # sombra plana sobre el plano de la cinta (luz fija, como la del gemelo)
        h = np.maximum(V[:, 2] - Z_CINTA_MM, 0.)
        S = np.stack([V[:, 0] + 0.55 * h, V[:, 1] + 0.43 * h, np.full(len(V), Z_CINTA_MM)], -1)
        pts = np.rint(np.concatenate([self._mm_a_px(S), P[:4]])).astype(np.int32)
        sombra = img.copy()
        cv2.fillConvexPoly(sombra, cv2.convexHull(pts), (0, 0, 0), cv2.LINE_AA)
        cv2.addWeighted(sombra, 0.38, img, 0.62, 0, img)
        cam, cen = self._camara_mm(), V.mean(0)
        tapa, lado_a, lado_b = COLORES_CUBO[color]
        caras = []
        for k, cara in enumerate(((4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))):
            q = V[list(cara)]
            nrm = np.cross(q[1] - q[0], q[2] - q[0])
            if nrm @ (q.mean(0) - cen) < 0:
                nrm = -nrm
            if nrm @ (cam - q.mean(0)) > 0:
                caras.append((float(np.linalg.norm(cam - q.mean(0))), k, cara))
        for _, k, cara in sorted(caras, reverse=True):
            poli = np.rint(P[list(cara)]).astype(np.int32)
            cv2.fillConvexPoly(img, poli, tapa if k == 0 else (lado_a if k % 2 else lado_b), cv2.LINE_AA)
            cv2.polylines(img, [poli], True, tuple(int(c * .7) for c in (tapa if k == 0 else lado_a)), 1, cv2.LINE_AA)
        return V, P

    def _anotar(self, img, cubo, color, decidido):
        """Lo que dibuja `vista_cw.anotar`: recuadro, contorno verde, rectángulo mínimo magenta, cruz roja, cuboide y clase."""
        cv2, np = self._cv2, self._np
        x0, y0, x1, y1 = RECUADRO
        cv2.polylines(img, [np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], np.int32)], True, (200, 120, 0), 2)
        visto = cubo is not None and cubo['fase'] in ('llega', 'quieto', 'sale')
        if visto:
            V = np.array(self._vertices_cubo(cubo['centro_mm'], cubo['yaw_deg']))
            P = self._mm_a_px(V)
            contorno = cv2.convexHull(np.rint(P).astype(np.int32))
            cv2.drawContours(img, [contorno], -1, (0, 255, 0), 1)
            rect = cv2.minAreaRect(contorno)
            cv2.drawContours(img, [np.rint(cv2.boxPoints(rect)).astype(np.int32)], -1, (255, 0, 255), 1)
            m = cv2.moments(contorno)
            if m['m00'] > 0:
                cv2.drawMarker(img, (int(round(m['m10'] / m['m00'])), int(round(m['m01'] / m['m00']))), (0, 0, 255), cv2.MARKER_CROSS, 14, 2)
            if cubo['fase'] == 'quieto':                       # pose medida: base amarilla, tapa cian, verticales verdes
                p = np.rint(P).astype(np.int32)
                for i, j in ((0, 1), (1, 2), (2, 3), (3, 0)):
                    cv2.line(img, tuple(p[i]), tuple(p[j]), (0, 200, 255), 1, cv2.LINE_AA)
                    cv2.line(img, tuple(p[i + 4]), tuple(p[j + 4]), (255, 255, 0), 2, cv2.LINE_AA)
                    cv2.line(img, tuple(p[i]), tuple(p[i + 4]), (0, 255, 0), 1, cv2.LINE_AA)
        clase = color if (visto and decidido) else ('parcial' if visto else 'nada')
        fg, bg = TEXTO_VISION[clase]
        cv2.putText(img, clase.upper().replace('_', ' '), (10, 43), cv2.FONT_HERSHEY_SIMPLEX, 1.2, bg, 6, cv2.LINE_AA)
        cv2.putText(img, clase.upper().replace('_', ' '), (10, 43), cv2.FONT_HERSHEY_SIMPLEX, 1.2, fg, 2, cv2.LINE_AA)

    def _dibujar(self, t):
        cv2 = self._cv2
        n, color, s = self.escenario(t)
        tm = self._tiempos(n)
        img = self._fondo().copy()
        cubo = self.cubo_mundo(color, s, tm)
        if cubo is not None:
            self._pintar_cubo(img, cubo, color)
        self._anotar(img, cubo, color, s >= tm['decision'])
        ok, datos = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 82])
        return datos.tobytes() if ok else None
