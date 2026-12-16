"""Presentación en UN comando (15/12): `./brazo.sh presentacion`. Corre como hilo dentro de la cola AUTOMÁTICA.

1. Cámara: si se ven >= 3 ArUco registrados, se ubica sola (segundos) y recuadro y fondo la siguen. Si no, calibración con el
   robot en versión RÁPIDA (21 posturas, ~1,5 min; la CW debe estar vacía: el operador lo declaró al escribir AUTO).
2. Vista CW en segundo plano (http://127.0.0.1:8091) y fondo nuevo de la CW vacía.
3. Ciclo automático (ciclo_demo): cada caja confirmada → verificación → bajar → agarrar → recipiente → soltar → reposo.
   Cualquier rechazo, «no llegó», fallo de pinza o de visión DETIENE el ciclo (no reintenta solo).
"""
import atexit
import subprocess
import time
import urllib.request
from pathlib import Path

from irb120_vision import ciclo_demo
from irb120_vision import mover_cola as M

SELECTOR_MIN_PLC = 50     # 15/12: con el selector al 30 % el retiro tardó 107 s; T_Retiro del PLC, máximo 99,999 s (ideal: 100 %)
AQUI = Path(__file__).resolve()
BRAZO = next((p / 'brazo.sh' for p in AQUI.parents if (p / 'brazo.sh').is_file()), None)
URL = 'http://127.0.0.1:8091'


def _vista_lista(espera_s=25.):
    t0 = time.time()
    while time.time() - t0 < espera_s:
        try:
            with urllib.request.urlopen(URL + '/estado', timeout=1):
                return True
        except Exception:
            time.sleep(0.5)
    return False


CAMARA_QUIETA_PX = 1.5


def camara_movida_px(base, cuadros):
    """Cuánto se corrieron en la imagen los ArUco registrados respecto de donde los pone la calibración guardada (mediana, px), o None si se
    ven menos de 2. Es la comprobación de arranque: si la cámara no se movió no hay nada que calibrar."""
    import cv2
    import numpy as np
    from irb120_vision import aruco_cw as A
    from irb120_vision.calib_robot import base_a_pixel, cargar_camara
    try:
        cam, reg = cargar_camara(Path(base) / 'camara_robot.yaml'), A.cargar_marcadores(Path(base) / A.NOMBRE_MARCADORES)
    except (OSError, ValueError, KeyError, TypeError):
        return None
    esq, ids, _ = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)).detectMarkers(
        np.median(np.asarray(cuadros), axis=0).astype(np.uint8))
    if ids is None:
        return None
    d = [np.linalg.norm(base_a_pixel(cam, np.asarray(reg[int(i)], float)) - e.reshape(4, 2), axis=1).mean()
         for i, e in zip(ids.ravel(), esq) if int(i) in reg]
    return float(np.max(d)) if len(d) >= 2 else None


def ubicar_camara(perfil, base, imprimir=print, con_robot=False):
    """→ 'aruco' | 'robot' | None. ArUco primero; si no, calibración rápida con el robot (necesita la cola en marcha).
    15/12 22:30: `con_robot` (panel: «Calibración completa con el brazo») salta los ArUco y calibra con el brazo."""
    from irb120_vision import aruco_cw as A
    from irb120_vision import inicio_vision as I
    from irb120_vision import recalibrar_camara as R
    from irb120_vision.camara import CamaraV4L2
    from irb120_vision.perfil import cargar
    perfil_d, _ = cargar(perfil)
    disp = perfil_d['captura'].get('dispositivo', '/dev/video0')
    if not Path(disp).exists():
        imprimir(f'[presentación] CÁMARA NO CONECTADA ({disp}): conéctala y vuelve a lanzar.')
        return None
    registrados = ()
    if (base / A.NOMBRE_MARCADORES).is_file():
        try:
            registrados = tuple(A.cargar_marcadores(base / A.NOMBRE_MARCADORES))
        except ValueError:
            pass
    cam = CamaraV4L2(perfil_d['captura'])
    try:
        for _ in range(5):
            cam.siguiente()
        cuadros = [cam.siguiente().copy() for _ in range(10)]
    finally:
        cam.cerrar()
    rev = I.revisar_aruco(cuadros, registrados)
    imprimir(f'[presentación] ArUco vistos {sorted(rev["vistos"])}, registrados a la vista {rev["registrados_vistos"]}')
    movida = None if con_robot else camara_movida_px(base, cuadros)
    if movida is not None and movida <= CAMARA_QUIETA_PX:
        imprimir(f'[presentación] la cámara NO se movió (ArUco a {movida:.1f} px de su sitio): sirve la calibración guardada, no se calibra ✔')
        return 'igual'
    if con_robot:
        imprimir('[presentación] calibración COMPLETA con el brazo (pedida desde el panel)')
    elif len(rev['registrados_vistos']) >= 3:
        cal_antes = base / 'cinta_base.yaml'
        copia = base / 'cinta_base_antes_presentacion.yaml'
        copia.write_bytes(cal_antes.read_bytes())
        r = subprocess.run([str(BRAZO), 'vision', 'aruco', 'recalibrar', '--perfil', str(perfil), '--escribir'],
                           capture_output=True, text=True)
        if r.returncode == 0:
            R.seguir_camara(base, copia, time.strftime('%Y%m%d_%H%M%S'), imprimir)
            imprimir('[presentación] cámara ubicada con los ArUco ✔')
            return 'aruco'
        imprimir('[presentación] los ArUco no bastaron: ' + (r.stdout + r.stderr).strip().splitlines()[-1])
    if not con_robot:
        # 16/12 (usuario: «la calibración me lleva mucho tiempo»): nunca se lanza sola la de 4 minutos
        imprimir('[presentación] la cámara se movió y no se ven 3 ArUco registrados: despeja o vuelve a apuntar la cámara y lanza otra vez '
                 '(o pide la calibración con el brazo, ~2 min, con --calibrar-robot).')
        return None
    imprimir('[presentación] calibración COMPLETA con el robot (~4 min; la CW tiene que estar vacía)...')
    # 16/12 00:35: siempre la COMPLETA. La rápida (9 puntos útiles, todos a Z 380–480) deja la focal fija y, con la cámara movida,
    # se equivocaba ~40 mm al bajar a la cinta (Z 295): recuadro corrido, caja «no seguro» y agarres desviados.
    rc = R.main(['--perfil', str(perfil), '--sin-confirmar', '--sin-comprobar-vacia'], imprimir=imprimir)
    if rc != 0:
        imprimir('[presentación] la calibración con el robot FALLÓ: no se sigue (revisa calib_robot_resultado.png).')
        return None
    # 16/12 00:37: la calibración deja la «vuelta al reposo» en la cola y termina sin esperarla: el fondo se tomaba con la pinza
    # todavía en el cuadro. Leer el brazo pasa por la cola DETRÁS de esa vuelta, así que espera a que termine.
    ciclo_demo.leer_brazo(base)
    imprimir('[presentación] cámara calibrada con el robot ✔')
    return 'robot'


def arrancar_vista(perfil, base, imprimir=print):
    log = open(base / 'presentacion_vision.log', 'w')
    proc = subprocess.Popen([str(BRAZO), 'vision', 'cw', '--perfil', str(perfil)], stdout=log, stderr=subprocess.STDOUT)
    atexit.register(proc.terminate)
    if not _vista_lista():
        imprimir('[presentación] la vista CW no arrancó (ver presentacion_vision.log).')
        return None
    subprocess.Popen(['xdg-open', URL], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return proc


OSCURO_L = 42.          # como cw.L_negro_max: una caja negra
OSCURO_FRAC_MAX = 0.10  # fracción oscura del recuadro: vacía mide 3,6 % (bordes y sombras); una caja de 50 mm, ~20 %


def oscuro_en_cw(img, carpeta):
    """Fracción oscura (L < OSCURO_L) dentro del recuadro de la CW, o None si no se puede medir."""
    import cv2
    import numpy as np
    import yaml
    try:
        poli = np.array(yaml.safe_load(open(Path(carpeta) / 'recuadro_cw.yaml', encoding='utf-8'))['poligono_px'], np.int32)
    except Exception:
        return None
    if img is None:
        return None
    m = np.zeros(img.shape[:2], np.uint8)
    cv2.fillPoly(m, [poli.reshape(-1, 2)], 1)
    L = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)[..., 0].astype(float) * 100. / 255.
    return float((L[m.astype(bool)] < OSCURO_L).mean())


def esperar_cw_vacia(carpeta, imprimir=print, foto=None, parar=lambda: False, espera_s=1., max_s=300.):
    """15/12 22:00: el fondo se tomó con la caja negra rechazada aún en la CW → la caja pasó a ser «fondo» y la siguiente salía
    «no seguro». Antes de tomar el fondo se espera a que no haya nada oscuro en la CW. → True si está vacía."""
    foto = foto or ciclo_demo.foto_vista
    avisado, t0 = False, time.monotonic()
    while not parar() and time.monotonic() - t0 < max_s:
        f = oscuro_en_cw(foto(), carpeta)
        if f is None or f <= OSCURO_FRAC_MAX:
            return True
        if not avisado:
            imprimir(f'[presentación] HAY ALGO EN LA CW ({100 * f:.0f} % oscuro, ¿una caja?): sácala; el fondo se toma cuando quede vacía.')
            avisado = True
        time.sleep(espera_s)
    return False


def tomar_fondo(imprimir=print, intentos=30, espera_s=0.5, carpeta=None, parar=lambda: False):
    """Fondo de la CW vacía. 16/12: la vista contesta «Aún no hay cuadro» los primeros segundos: reintentar hasta que guarde.
    → True si quedó guardado."""
    texto = ''
    if carpeta is not None and not esperar_cw_vacia(carpeta, imprimir, parar=parar):
        imprimir('[presentación] la CW no quedó vacía: NO se toma el fondo (se sigue con el anterior).')
        return False
    for _ in range(intentos):
        req = urllib.request.Request(URL + '/fondo_cw', method='POST')
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                texto = r.read().decode().strip()
        except Exception as exc:
            texto = str(exc)
        if 'guardado' in texto.lower():
            imprimir('[presentación] ' + texto)
            return True
        time.sleep(espera_s)
    imprimir(f'[presentación] NO se pudo tomar el fondo ({texto}): se sigue con el anterior; si la caja sale «no seguro», '
             'botón «Fondo: CW vacía» con la CW vacía.')
    return False


def orquestar(carpeta, perfil, *, parar=lambda: False, imprimir=print, simulado=False, pose_fija=None, plc=False, pinza_vacia=False,
              calibrar_robot=False, ajuste_agarre=False):
    perfil, base = Path(perfil), Path(carpeta)
    motivo = ciclo_demo.revisar_inicio(base, parar=parar)      # 15/12: antes que nada (la calibración rápida también mueve el brazo)
    if motivo:
        imprimir(f'[presentación] NO EMPIEZA: {motivo}')
        return 'fallo'
    imprimir('[presentación] brazo en el reposo ✔')
    sel = M.selector_robot()
    if plc and sel is not None and sel < SELECTOR_MIN_PLC:
        imprimir(f'[presentación] NO EMPIEZA: el selector de velocidad del FlexPendant está al {sel} %: el retiro no entra en los 100 s '
                 f'que espera el PLC. Súbelo al 100 % (mínimo {SELECTOR_MIN_PLC} %) y vuelve a lanzar.')
        return 'fallo'
    if ciclo_demo.pinza_cerrada(base):
        if not pinza_vacia:
            imprimir('[presentación] NO EMPIEZA: la pinza está CERRADA. Si está vacía, vuelve a lanzar con --pinza-vacia (la abre sola).')
            return 'fallo'
        ident = f'abrir{time.strftime("%H%M%S")}'
        ciclo_demo._escribir(base, [{'id': ident, 'pinza': {'senal': 'DO7', 'valor': 0}, 'nota': 'abrir la pinza VACÍA al empezar'}])
        ok, fila = ciclo_demo.esperar(base, [ident], parar=parar)
        if not ok:
            imprimir(f'[presentación] NO EMPIEZA: la pinza no abrió ({fila and fila.get("motivo")})')
            return 'fallo'
        imprimir('[presentación] pinza abierta ✔')
    if simulado:
        imprimir('[presentación] ENSAYO: sin cámara; caja fija.')
        leer = lambda: (tuple(pose_fija or (531., 96., 2.7)), 'pose fija (ensayo)')
    else:
        if ubicar_camara(perfil, base, imprimir, con_robot=calibrar_robot) is None or arrancar_vista(perfil, base, imprimir) is None:
            return 'sin_camara'
        tomar_fondo(imprimir, carpeta=base, parar=parar)
        leer = ciclo_demo.pose_vision
        if ajuste_agarre:
            # 15/12 23:00: calibración de la herramienta con flechas (una vez por sesión), antes de las cajas
            from irb120_vision import ajuste_agarre as AJ
            r = AJ.sesion(base, perfil, imprimir=imprimir, parar=parar)     # su propia lectura: acepta una medida dudosa (en alto)
            if r != 'ok':
                imprimir('[presentación] el ajuste de la herramienta no terminó: no se sigue.')
                return r
            # 16/12: con o sin PLC, la caja del ajuste se saca (no se agarra apenas termina el ajuste)
            imprimir('[presentación] saca la caja del ajuste de la CW' + (': el PLC traerá las siguientes.' if plc else
                                                                       '; luego pon las cajas una por una.'))
            esperar_cw_vacia(base, imprimir, parar=parar, max_s=600.)
    if plc:
        # 16/12: el PLC avisa «caja detenida», la cámara decide el color y, si es negra, el robot la retira
        from irb120_vision import puente_plc
        color = puente_plc.color_vision
        if simulado:
            import threading
            t0 = time.monotonic()
            def color():                                   # ensayo: negra / blanca alternadas cada 30 s (estable dentro de una caja)
                return ('negro', tuple(pose_fija or (531., 96., 2.7)), 'negro (ensayo)') if int((time.monotonic() - t0) // 30) % 2 == 0 \
                    else ('blanco', None, 'blanco (ensayo)')
            threading.Thread(target=puente_plc.plc_simulado, kwargs={'parar': parar, 'imprimir': imprimir, 'puerto': 2001},
                             daemon=True).start()
        imprimir('[presentación] LISTO con PLC: el PLC detiene la caja y el robot actúa. Ctrl-C para terminar (robot: Stop).')
        # 16/12: el ENSAYO escucha solo dentro de la laptop: el PLC real (192.168.125.30) no debe conectarse a un ensayo
        puente_plc.correr(base, perfil, parar=parar, imprimir=imprimir, color=color, host='127.0.0.1' if simulado else '0.0.0.0',
                          puerto=2001 if simulado else 2000)
        return 'parado'
    imprimir('[presentación] LISTO: pon cajas en la CW. Ctrl-C para terminar (el robot se detiene con Stop).')
    return ciclo_demo.ciclo(base, perfil, leer=leer, parar=parar, imprimir=imprimir, automatico=True)
