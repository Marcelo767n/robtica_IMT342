"""Banco de ensayo del puesto CW con imágenes locales y cámara V4L2."""
import argparse
import datetime
import json
import math
import os
import sys
import tempfile
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import yaml

from .fotometria import medir
from .lectura import Lectura
from .perfil import cargar, leer_imagen


ETIQUETAS_EVALUABLES = ('negro', 'blanco', 'no_seguro')
ETIQUETAS_ESCENA = ('vacia', 'mano', 'cable', 'dos_objetos', 'parcial', 'sombra', 'reflejo',
                    'otro_objeto', 'movimiento_negro', 'movimiento_blanco')
MAX_CUADROS_RAFAGA = 400  # Los cuadros viven en memoria hasta el final de la ráfaga.


def detector(perfil, base):
    from .segmentacion_onnx import crear_segmentador
    p = perfil['segmentacion']
    referencia = leer_imagen(base, p['referencia_cinta'])
    return crear_segmentador(referencia, p, base)


def guardar_png(ruta, imagen):
    ok, datos = cv2.imencode('.png', imagen)
    if not ok:
        raise ValueError('No se pudo codificar la imagen')
    with ruta.open('xb') as f:
        f.write(datos.tobytes())


def cuadros_pedidos(args, fps):
    segundos = getattr(args, 'segundos', None)
    cuadros = getattr(args, 'cuadros', None)
    if segundos is not None:
        if cuadros is not None:
            raise ValueError('Usa --cuadros o --segundos, no ambos')
        if not math.isfinite(segundos) or segundos <= 0:
            raise ValueError('--segundos debe ser positivo')
        cuadros = math.ceil(segundos * fps)
    elif cuadros is None:
        cuadros = 15
    if cuadros < 1:
        raise ValueError('Se necesita al menos un cuadro')
    if args.orden == 'capturar' and cuadros > MAX_CUADROS_RAFAGA:
        raise ValueError(f'Una ráfaga admite como máximo {MAX_CUADROS_RAFAGA} cuadros '
                         f'(se pidieron {cuadros}); reduce --segundos o --cuadros')
    return cuadros


def escribir_tiempos(ruta, tiempos):
    lineas = ['indice,t_monotonic_s,dt_ms']
    for i, t in enumerate(tiempos):
        dt = '' if i == 0 else f'{(t - tiempos[i - 1]) * 1000:.3f}'
        lineas.append(f'{i},{t:.6f},{dt}')
    ruta.write_text('\n'.join(lineas) + '\n', encoding='utf-8')


DISPARO_CUADROS_SEGUIDOS = 3
DISPARO_DESCARTE = 8


class DetectorDisparo:
    """Detecta un objeto sobre la cinta vacía; evalúa a media resolución (más liviano en espera).

    Se recorta la ROI, se reduce a la mitad con INTER_AREA, se desenfoca 5x5 y se compara en Lab
    con la referencia preprocesada una sola vez. Como el área baja a 1/4, el umbral también.
    """

    def __init__(self, perfil, base, area_px):
        seg = perfil['segmentacion']
        self.referencia = leer_imagen(base, seg['referencia_cinta'])
        ancho, alto = perfil['captura']['resolucion_px']
        if self.referencia.shape[:2] != (alto, ancho):
            raise ValueError(f"La referencia de cinta mide {self.referencia.shape[1]}x{self.referencia.shape[0]} "
                             f"y la captura {ancho}x{alto}; regenera la referencia con `fondo`")
        x0, y0, x1, y1 = seg.get('roi_xyxy_relativa', (0, 0, 1, 1))
        self.roi = np.s_[int(y0 * alto):int(y1 * alto), int(x0 * ancho):int(x1 * ancho)]
        if self.referencia[self.roi].size == 0:
            raise ValueError('La ROI del perfil queda vacía')
        self.umbral = float(seg.get('diferencia_min', 18))
        self.area_min = area_px / 4  # evaluación a media resolución
        self.nucleo = np.ones((5, 5), np.uint8)
        self.forma = (alto, ancho)
        self.ref_lab = self._lab(self.referencia)

    def _lab(self, bgr):
        parte = bgr[self.roi]
        parte = cv2.resize(parte, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
        parte = cv2.GaussianBlur(parte, (5, 5), 0)
        return cv2.cvtColor(parte, cv2.COLOR_BGR2LAB).astype(np.float32)

    def hay_objeto(self, bgr):
        if bgr.shape[:2] != self.forma:
            raise ValueError('La cámara entrega una resolución distinta a la del perfil')
        dif = np.linalg.norm(self._lab(bgr) - self.ref_lab, axis=2)
        mascara = (dif >= self.umbral).astype(np.uint8)
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, self.nucleo)
        n, _, stats, _ = cv2.connectedComponentsWithStats(mascara, connectivity=8)
        return n > 1 and stats[1:, cv2.CC_STAT_AREA].max() >= self.area_min


def esperar_disparo(cam, detector_d, previo_s, fps, espera_max_s, maximo):
    """Lee la cámara hasta ver el objeto en 3 cuadros seguidos; devuelve (cuadros, tiempos, t_disparo)."""
    previos = deque(maxlen=max(1, min(maximo, math.ceil(previo_s * fps))))
    inicio = time.monotonic()
    seguidos = 0
    print(f'Esperando objeto (máx. {espera_max_s:g} s)…', flush=True)
    while True:
        imagen = cam.siguiente()
        t = time.monotonic()
        previos.append((imagen, t))
        seguidos = seguidos + 1 if detector_d.hay_objeto(imagen) else 0
        if seguidos >= DISPARO_CUADROS_SEGUIDOS:
            print(f'Disparo en t={t - inicio:.2f} s', flush=True)
            return [c for c, _ in previos], [x for _, x in previos], t
        if t - inicio >= espera_max_s:
            raise RuntimeError(f'No apareció ningún objeto en {espera_max_s:g} s; no se guardó nada')


def recibir_camara(args):
    from .camara import CamaraV4L2
    perfil, base = cargar(args.perfil)
    if perfil['captura']['origen'] != 'v4l2':
        raise ValueError('El perfil debe seleccionar una cámara v4l2')
    fondo = args.orden == 'fondo'
    destino = (base / perfil['segmentacion']['referencia_cinta']) if fondo else Path(args.salida)
    if destino.exists():
        raise ValueError(f'Ya existe {destino}. Elige otra captura o perfil.')
    fps_pedido = perfil['captura']['fps']
    cuadros_n = cuadros_pedidos(args, fps_pedido)
    disparo = bool(getattr(args, 'disparo', False))
    detector_d = None
    if disparo:
        previo_s = getattr(args, 'previo_s', 1.0)
        espera_max_s = getattr(args, 'espera_max_s', 60.0)
        area_px = getattr(args, 'disparo_area_px', 1500)
        if not math.isfinite(previo_s) or previo_s < 0:
            raise ValueError('--previo-s no puede ser negativo')
        if not math.isfinite(espera_max_s) or espera_max_s <= 0:
            raise ValueError('--espera-max-s debe ser positivo')
        if area_px <= 0:
            raise ValueError('--disparo-area-px debe ser positivo')
        detector_d = DetectorDisparo(perfil, base, area_px)
    destino.parent.mkdir(parents=True, exist_ok=True)
    cam = CamaraV4L2(perfil['captura'])
    # Publicar la ráfaga completa evita usar una captura interrumpida como evidencia.
    with tempfile.TemporaryDirectory(dir=destino.parent) as tmp:
        sesion = Path(tmp) / 'lectura'
        sesion.mkdir()
        try:
            for _ in range(DISPARO_DESCARTE):
                cam.siguiente()
            # Sin disco en el bucle: los cuadros se escriben al final para no bajar los fps.
            cuadros = []
            tiempos = []
            t_disparo = None
            if disparo:
                cuadros, tiempos, t_disparo = esperar_disparo(cam, detector_d, previo_s, fps_pedido,
                                                              espera_max_s, cuadros_n)
                cuadros_previos = len(cuadros)
            while len(cuadros) < cuadros_n:
                cuadros.append(cam.siguiente())
                tiempos.append(time.monotonic())
            efectivos = dict(getattr(cam, 'efectivos', {}) or {})
        finally:
            cam.cerrar()
        if fondo:
            temporal = sesion / 'referencia.png'
            guardar_png(temporal, np.median(cuadros, axis=0).astype(np.uint8))
            os.link(temporal, destino)
        else:
            for i, imagen in enumerate(cuadros):
                guardar_png(sesion / f'{i:03}.png', imagen)
            escribir_tiempos(sesion / 'tiempos.csv', tiempos)
            dts = np.diff(tiempos) if len(tiempos) > 1 else np.array([])
            fps_medido = float(1 / dts.mean()) if dts.size else None
            dt_max = float(dts.max() * 1000) if dts.size else None
            nota = getattr(args, 'nota', None)
            (sesion / 'etiqueta.txt').write_text(args.etiqueta + '\n', encoding='utf-8')
            if nota:
                (sesion / 'nota.txt').write_text(nota + '\n', encoding='utf-8')
            alto, ancho = cuadros[0].shape[:2]
            meta = {'perfil': str(Path(args.perfil).expanduser().resolve()),
                    'controles_efectivos': {k: float(v) for k, v in efectivos.items()},
                    'resolucion_px': [ancho, alto], 'fps_pedido': fps_pedido,
                    'fps_medido': fps_medido, 'dt_max_ms': dt_max, 'cuadros': len(cuadros),
                    'etiqueta': args.etiqueta, 'nota': nota or '',
                    'disparo': disparo,
                    'fecha_hora': datetime.datetime.now().astimezone().isoformat(timespec='seconds')}
            if disparo:
                meta.update({'t_disparo_s': t_disparo - tiempos[0], 'cuadros_previos': cuadros_previos,
                             'disparo_area_px': area_px, 'espera_max_s': espera_max_s})
            (sesion / 'meta.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2) + '\n',
                                              encoding='utf-8')
            sesion.rename(destino)
            if fps_medido is not None:
                print(f'{len(cuadros)} cuadros; fps medidos (media) {fps_medido:.1f}; dt máximo {dt_max:.1f} ms')
    print(destino)


def sondear(args):
    """Lee propiedades OpenCV; la compatibilidad y unidades dependen del driver."""
    destino = Path(args.fotograma).expanduser() if args.fotograma else None
    if destino is not None:
        if not destino.parent.is_dir():
            raise ValueError(f'No existe la carpeta de salida {destino.parent}')
        if destino.exists():
            raise ValueError(f'Ya existe {destino}; elige otro nombre')
        if destino.suffix.lower() != '.png':
            raise ValueError('El fotograma debe tener extensión .png')
    dispositivo = int(args.dispositivo) if args.dispositivo.isdecimal() else args.dispositivo
    camara = cv2.VideoCapture(dispositivo, cv2.CAP_V4L2)
    try:
        if not camara.isOpened():
            raise RuntimeError(f'No se pudo abrir {args.dispositivo}')
        propiedades = {
            'ancho_px': cv2.CAP_PROP_FRAME_WIDTH,
            'alto_px': cv2.CAP_PROP_FRAME_HEIGHT,
            'fps': cv2.CAP_PROP_FPS,
            'exposicion': cv2.CAP_PROP_EXPOSURE,
            'modo_exposicion': cv2.CAP_PROP_AUTO_EXPOSURE,
            'ganancia': cv2.CAP_PROP_GAIN,
            'balance_blancos': cv2.CAP_PROP_WB_TEMPERATURE,
            'balance_blancos_automatico': cv2.CAP_PROP_AUTO_WB,
        }
        valores = {nombre: camara.get(propiedad) for nombre, propiedad in propiedades.items()}
        if destino is not None:
            ok, imagen = camara.read()
            if not ok or imagen is None:
                raise RuntimeError('No se pudo leer el fotograma')
            guardar_png(destino, imagen)
        print(json.dumps({'dispositivo': args.dispositivo, 'propiedades_opencv': valores,
                          'aviso': 'Unidades y soporte dependen del driver; 0 puede significar no disponible.',
                          'fotograma': str(destino) if destino else None}, ensure_ascii=False, indent=2))
    finally:
        camara.release()


def cuadros_en(directorio):
    directorio = Path(directorio)
    if not directorio.is_dir():
        raise ValueError(f'Falta el directorio {directorio}')
    cuadros = sorted(directorio.glob('*.png'))
    if not cuadros:
        raise ValueError(f'No hay fotogramas PNG en {directorio}')
    return cuadros


def preparar_proyeccion(args):
    from .objetivo import ProyeccionTapa

    calibracion = getattr(args, 'calibracion', None)
    z_mm = getattr(args, 'z_tapa_mm', None)
    medidas_mm = getattr(args, 'tapa_mm', None)
    if calibracion is None and z_mm is None and medidas_mm is None:
        return None
    if calibracion is None or z_mm is None or medidas_mm is None:
        raise ValueError('La posición en Base requiere --calibracion, --z-tapa-mm y --tapa-mm juntos')
    return ProyeccionTapa(calibracion, z_mm, medidas_mm, args.tolerancia_mm)


def posicion_lectura(motor, resultado, proyeccion):
    from .objetivo import comprobar_estabilidad

    posicion = dict(centro_px=None, sello_cuadro_s=None, posicion_base=None,
                    motivo_posicion='lectura_no_segura')
    if resultado['resultado'] == 'no_seguro':
        return posicion
    _, centro, sello = motor.muestras_tapa[-1]
    posicion.update(centro_px=centro.tolist(), sello_cuadro_s=sello, motivo_posicion='sin_calibracion')
    if proyeccion is not None:
        try:
            mediciones = [proyeccion.medir(mascara) for mascara, _, _ in motor.muestras_tapa]
            comprobar_estabilidad(mediciones)
        except (ValueError, cv2.error) as exc:
            posicion.update(motivo_posicion='geometria_rechazada', error_posicion=str(exc))
        else:
            posicion.update(posicion_base=mediciones[-1], motivo_posicion='ok')
    return posicion


def ajustar(args):
    perfil, base = cargar(args.perfil)
    salida = Path(args.salida).resolve()
    if salida.parent != base:
        raise ValueError('Guarda el perfil ajustado junto al original para conservar las rutas relativas')
    seg = detector(perfil, base)
    niveles = {}
    # Cada parada aporta un solo valor para evitar que una ráfaga larga pese más.
    for etiqueta, directorios in [('negro', args.negras), ('blanco', args.blancas)]:
        niveles[etiqueta] = []
        for d in directorios:
            marca = Path(d) / 'etiqueta.txt'
            if marca.exists() and marca.read_text().strip() != etiqueta:
                raise ValueError(f'La etiqueta de {d} ("{marca.read_text().strip()}") no coincide con {etiqueta}; '
                                 f'ajustar solo admite negro o blanco')
            valores = []
            for ruta in cuadros_en(d):
                frame = leer_imagen(ruta.parent, ruta.name)
                parte = seg.segmentar(frame)
                if parte.mascara is not None:
                    m = medir(frame, parte.mascara, {**perfil['fotometria'], 'negro_L_max': 30., 'blanco_L_min': 70.})
                    if m.motivo in ('ok','color_ambiguo') and m.l_mediana is not None:
                        valores.append(m.l_mediana)
            if len(valores) < perfil['lectura']['votos_minimos']:
                raise ValueError(f'Pocas muestras válidas en {d}. Comprueba máscara, encuadre e iluminación.')
            niveles[etiqueta].append(float(np.median(valores)))
    oscuro, claro = max(niveles['negro']), min(niveles['blanco'])
    intervalo = claro - oscuro
    if intervalo < 10:
        raise ValueError('Separación menor a 10 L*. Revisa la captura y la dispersión de las paradas.')
    perfil['fotometria']['negro_L_max'] = round(oscuro + intervalo * .20, 2)
    perfil['fotometria']['blanco_L_min'] = round(claro - intervalo * .20, 2)
    with salida.open('x', encoding='utf-8') as f:
        yaml.safe_dump(perfil, f, allow_unicode=True, sort_keys=False)
    print(json.dumps({'L_por_parada': niveles, 'perfil': str(salida)}, ensure_ascii=False))


def lectura_del_perfil(perfil, base):
    from .objetivo import localizador_del_perfil

    return Lectura(detector(perfil, base), perfil, localizador_del_perfil(perfil, base),
                   guardar_posicion=True)


def ensayar(args):
    perfil, base = cargar(args.perfil)
    proyeccion = preparar_proyeccion(args)
    motor = lectura_del_perfil(perfil, base)
    if args.rafaga:
        lista = {i: cuadros_en(d) for i,d in enumerate(args.rafaga, 1)}
        esperados = {}
        for i,d in enumerate(args.rafaga, 1):
            et = Path(d) / 'etiqueta.txt'
            if not et.is_file():
                raise ValueError(f'Falta etiqueta.txt en {d}')
            etiqueta = et.read_text(encoding='utf-8').strip()
            if etiqueta not in ETIQUETAS_EVALUABLES:
                raise ValueError(f'La etiqueta de {d} es "{etiqueta}"; ensayar solo admite '
                                 f'{", ".join(ETIQUETAS_EVALUABLES)} (las demás son para el conjunto de datos)')
            esperados[i] = etiqueta
    else:
        if perfil['captura']['origen'] != 'reproduccion':
            raise ValueError('Indica --rafaga para ensayar un perfil de la mesa')
        lista = perfil['captura']['secuencias']
        esperados = perfil.get('esperados', {})
    if not lista or set(lista) != set(esperados) or any(v not in ('negro', 'blanco', 'no_seguro') for v in esperados.values()):
        raise ValueError('Cada parada debe tener una etiqueta esperada válida')
    aciertos = 0
    rechazos_geometria = 0
    inicio = time.perf_counter()
    directorio = Path(args.evidencia) if args.evidencia else None
    if directorio:
        directorio.mkdir(parents=True, exist_ok=False)
    for ident, rutas in lista.items():
        motor.solicitar(ident, 0, sello_min=0)
        ultimo_motivo = 'sin_imagen'
        for n, ruta in enumerate(rutas, 1):
            img = leer_imagen(base, str(Path(ruta).resolve()) if args.rafaga else ruta)
            t = n/perfil['captura']['fps']
            motor.agregar(img, t, t)
            ultimo_motivo = motor.motivo
            if motor.consultar(t):
                break
        resultado = motor.consultar(perfil['lectura']['plazo_local_s']+1)
        esperado = esperados.get(ident)
        aciertos += resultado['resultado'] == esperado
        posicion = posicion_lectura(motor, resultado, proyeccion)
        rechazos_geometria += posicion['motivo_posicion'] == 'geometria_rechazada'
        fila = dict(resultado, motivo=motor.motivo, ultimo_cuadro=ultimo_motivo, esperado=esperado,
                    **posicion)
        print(json.dumps(fila, ensure_ascii=False))
        if directorio:
            # Foto anotada del último cuadro; la decisión agrega toda la ventana.
            vista = img.copy()
            segmento = motor.segmentador.segmentar(img)
            if segmento.mascara is not None:
                contornos, _ = cv2.findContours(segmento.mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(vista, contornos, -1, (20,215,120), 2)
            if 'centroide_px' in resultado:
                centro = tuple(round(v) for v in resultado['centroide_px'])
                cv2.drawMarker(vista, centro, (0, 150, 240), cv2.MARKER_CROSS, 16, 2)
            cv2.putText(vista, f"{ident} {resultado['resultado']}", (8,23),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, (0,150,240), 2)
            guardar_png(directorio / f'{ident:03}.png', vista)
            with (directorio / 'resultados.jsonl').open('a', encoding='utf-8') as f:
                f.write(json.dumps(fila, ensure_ascii=False)+'\n')
    print(f'{aciertos}/{len(esperados)} etiquetas coinciden. Tiempo de procesamiento offline: {time.perf_counter()-inicio:.3f} s.')
    if rechazos_geometria:
        print(f'{rechazos_geometria} lecturas con geometría rechazada.')
    return 0 if aciertos == len(esperados) and not rechazos_geometria else 1


def probar_camara(args):
    """Una lectura aislada de cámara, sin ROS y sin controlar la celda."""
    from .camara import CamaraV4L2
    perfil, base = cargar(args.perfil)
    if perfil['captura']['origen'] != 'v4l2':
        raise ValueError('probar-camara requiere un perfil v4l2')
    proyeccion = preparar_proyeccion(args)
    motor = lectura_del_perfil(perfil, base)
    evidencia = Path(args.evidencia).expanduser()
    evidencia.mkdir(parents=False, exist_ok=False)
    camara = None
    imagen = None
    resultado = None
    ultimo_motivo = 'sin_cuadros'
    error = None
    inicio = time.monotonic()
    motor.solicitar(1, inicio, sello_min=inicio)
    try:
        camara = CamaraV4L2(perfil['captura'])
        while resultado is None:
            ahora = time.monotonic()
            resultado = motor.consultar(ahora)
            if resultado is not None:
                break
            imagen = camara.siguiente()
            ahora = time.monotonic()
            # Una lectura que vuelve fuera de plazo jamás aporta un voto.
            if ahora - inicio >= perfil['lectura']['plazo_local_s']:
                resultado = motor.consultar(ahora)
                break
            motor.agregar(imagen, ahora, ahora)
            ultimo_motivo = motor.motivo
            terminado = time.monotonic()
            if terminado - inicio >= perfil['lectura']['plazo_local_s']:
                resultado = {'id': 1, 'resultado': 'no_seguro', 'confianza': 0., 'fuente': 'camara'}
                motor.motivo = 'plazo_vencido'
                break
            resultado = motor.consultar(terminado)
    except (RuntimeError, ValueError, OSError, cv2.error) as exc:
        error = str(exc)
        ultimo_motivo = motor.motivo
        motor.motivo = 'fallo_camara_o_procesamiento'
        resultado = {'id': 1, 'resultado': 'no_seguro', 'confianza': 0., 'fuente': 'camara'}
    finally:
        if camara is not None:
            camara.cerrar()
    posicion = posicion_lectura(motor, resultado, proyeccion)
    latencia = time.monotonic() - inicio
    if imagen is not None:
        guardar_png(evidencia / 'fotograma.png', imagen)
        parte = motor.segmentador.segmentar(imagen)
        if parte.mascara is not None:
            guardar_png(evidencia / 'mascara.png', parte.mascara)
            medicion = medir(imagen, parte.mascara, perfil['fotometria'])
            if medicion.mascara_util is not None:
                guardar_png(evidencia / 'mascara_util.png', medicion.mascara_util)
    fila = dict(resultado, motivo=motor.motivo, ultimo_motivo=ultimo_motivo,
                latencia_s=round(latencia, 6), esperado=args.etiqueta, error=error, **posicion)
    with (evidencia / 'resultados.jsonl').open('x', encoding='utf-8') as archivo:
        archivo.write(json.dumps(fila, ensure_ascii=False) + '\n')
    print(json.dumps(fila, ensure_ascii=False))
    if error or posicion['motivo_posicion'] == 'geometria_rechazada':
        return 1
    return int(args.etiqueta is not None and resultado['resultado'] != args.etiqueta)


def argumentos_posicion(parser, *, requeridos=False):
    parser.add_argument('--calibracion', type=Path, required=requeridos, help='YAML de cámara a Base')
    parser.add_argument('--z-tapa-mm', type=float, required=requeridos, help='Altura de la tapa en Base')
    parser.add_argument('--tapa-mm', type=float, nargs=2, required=requeridos, metavar=('LARGO', 'ANCHO'))
    parser.add_argument('--tolerancia-mm', type=float, default=8., help='Tolerancia en los lados de la tapa')


def main(argv=None):
    argumentos = sys.argv[1:] if argv is None else list(argv)
    if argumentos[:1] == ['calibrar']:
        from .banco_calibracion import main as calibrar
        return calibrar(argumentos[1:])

    if argumentos[:1] == ['escena']:
        from .escena import main as mostrar_escena
        return mostrar_escena(argumentos[1:])

    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(required=True, dest='orden')
    sub.add_parser('escena', help='Escena de la mesa y la cámara en RViz')
    sub.add_parser('calibrar', help='Calibración óptica y cámara–base del ABB')
    soporte = sub.add_parser('montaje', help='Estimar altura mínima de montaje cenital')
    soporte.add_argument('--zona-mm', type=float, nargs=2, required=True, metavar=('ANCHO', 'ALTO'))
    soporte.add_argument('--margen-mm', type=float, default=0.)
    soporte.add_argument('--alto-caja-mm', type=float)
    optica = soporte.add_mutually_exclusive_group(required=True)
    optica.add_argument('--fov-grados', type=float, nargs=2, metavar=('HORIZONTAL', 'VERTICAL'))
    optica.add_argument('--intrinsecos', type=Path)
    objetivo = sub.add_parser('objetivo', help='Medir una tapa desde una imagen y comprobar IK offline')
    origen = objetivo.add_mutually_exclusive_group(required=True)
    origen.add_argument('--imagen', type=Path)
    origen.add_argument('--directo', action='store_true')
    objetivo.add_argument('--buzon-simulado', action='store_true')
    objetivo.add_argument('--perfil', type=Path, required=True)
    argumentos_posicion(objetivo, requeridos=True)
    objetivo.add_argument('--rpy-grados', type=float, nargs=3)
    objetivo.add_argument('--desfase-z-mm', type=float)
    objetivo.add_argument('--referencia-grados', type=float, nargs=6)
    prueba = sub.add_parser('probar-camara', help='Una lectura local sin ROS ni robot')
    prueba.add_argument('--perfil', required=True, type=Path)
    prueba.add_argument('--evidencia', required=True)
    prueba.add_argument('--etiqueta', choices=('negro', 'blanco', 'no_seguro'))
    argumentos_posicion(prueba)
    seguimiento = sub.add_parser('seguir', help='Seguir una caja y comprobar el TCP en el banco local')
    seguimiento.add_argument('--perfil', type=Path, required=True)
    fuente = seguimiento.add_mutually_exclusive_group(required=True)
    fuente.add_argument('--directo', action='store_true')
    fuente.add_argument('--rafaga', type=Path, help='Carpeta de PNG en orden de captura')
    fuente.add_argument('--video', type=Path)
    seguimiento.add_argument('--vista', action='store_true', help='Mostrar la máscara y las referencias del TCP')
    seguimiento.add_argument('--evidencia', type=Path, help='Directorio nuevo para JSONL e imagen final')
    seguimiento.add_argument('--max-cuadros', type=int)
    seguimiento.add_argument('--salto-max-px', type=float, default=40., help='Salto máximo entre cuadros asociados')
    seguimiento.add_argument('--desfase-tcp-mm', type=float, nargs=3, metavar=('DX', 'DY', 'DZ'))
    seguimiento.add_argument('--rpy-tcp-grados', type=float, nargs=3, metavar=('ROLL', 'PITCH', 'YAW'))
    seguimiento.add_argument('--yaw-relativo-caja-grados', type=float, help='Desfase respecto al eje largo de la tapa')
    seguimiento.add_argument('--tcp-medido-mm', type=float, nargs=3, metavar=('X', 'Y', 'Z'))
    seguimiento.add_argument('--rpy-tcp-medido-grados', type=float, nargs=3, metavar=('ROLL', 'PITCH', 'YAW'))
    seguimiento.add_argument('--limite-alineacion-mm', type=float, help='Error máximo entre TCP objetivo y medido')
    argumentos_posicion(seguimiento)
    vista_enc = sub.add_parser('encuadre', help='Ajustar altura, encuadre y luz de la cámara en vivo')
    vista_enc.add_argument('--perfil', type=Path, required=True)
    vista_enc.add_argument('--guardar', type=Path, help='Directorio de capturas (por defecto proyecto/salidas/vision/encuadre)')
    vista_enc.add_argument('--exposicion', type=int, help='Reemplaza la exposición del perfil (0-255)')
    vista_enc.add_argument('--ganancia', type=int, help='Reemplaza la ganancia del perfil (0-63)')
    vista_enc.add_argument('--puerto', type=int, default=8090, help='Puerto local de la vista web (127.0.0.1)')
    vista_cw = sub.add_parser('cw', help='Vista en vivo del detector CW negro/blanco (recuadro, área, voto)')
    vista_cw.add_argument('--perfil', type=Path, required=True)
    vista_cw.add_argument('--puerto', type=int, default=8091, help='Puerto local de la vista web (127.0.0.1)')
    vista_cw.add_argument('--video', type=Path, help='Video .avi en lugar de la cámara (en bucle)')
    vista_cw.add_argument('--rafaga', type=Path, help='Carpeta de PNG en lugar de la cámara (en bucle)')
    vista_cw.add_argument('--balance', type=float, nargs=3, metavar=('B', 'G', 'R'), help='Balance BGR para --video/--rafaga (1 1 1 si ya está balanceado)')
    vista_cw.add_argument('--calibracion', type=Path, help='cinta_base.yaml (por defecto el que esté junto al perfil): activa la pose en base_link')
    vista_cw.add_argument('--rviz', action='store_true', help='publica caja, celda e imagen para RViz (necesita ROS; brazo.sh lo carga)')
    vista_cw.add_argument('--dominio', type=int, help='dominio ROS con --rviz (por defecto 121 = simulado; 120 = robot real, exige calibración medida)')
    vista_cw.add_argument('--simulado', action='store_true', help='sesión simulada: relaja los bloqueos de calibración provisional y cámara sin verificar')
    vista_cw.add_argument('--sin-autocalib', action='store_true', help='no recalibrar sola con los ArUco registrados cuando la cámara se mueve')
    demo = sub.add_parser('demo', help='Reproduce una toma del dataset con calibración provisional de demostración (simulado)')
    demo.add_argument('--toma', default='mov_negro_02', help='carpeta de la toma dentro del dataset (por defecto mov_negro_02)')
    demo.add_argument('--dataset', type=Path, help='carpeta del dataset (por defecto salidas/vision/dataset_2026-12-09)')
    demo.add_argument('--puerto', type=int, default=8091, help='Puerto local de la vista web (127.0.0.1)')
    demo.add_argument('--rviz', action='store_true', help='publica caja, celda e imagen para RViz')
    demo.add_argument('--dominio', type=int, help='dominio ROS (por defecto 121; el 120 no se permite en la demo)')
    cinta = sub.add_parser('calibrar-cinta', help='Calibración plana píxel → base_link sobre la cinta (puntos o provisional)')
    cinta.add_argument('--perfil', type=Path, required=True)
    cinta.add_argument('--puntos', type=Path, help='CSV u,v,X,Y,uso (ajuste|reserva), p. ej. puntos_cinta.csv')
    cinta.add_argument('--z-cinta-mm', type=float, help='Z de la superficie de la cinta en base_link')
    cinta.add_argument('--altura-camara-mm', type=float, help='Z del centro óptico de la cámara en base_link')
    cinta.add_argument('--camara-xy-mm', type=float, nargs=2, metavar=('X', 'Y'), help='XY del centro óptico (si no, se supone sobre el centro de la imagen)')
    cinta.add_argument('--max-mm', type=float, default=5., help='Error máximo de reserva para aceptar la calibración (5)')
    cinta.add_argument('--provisional', type=Path, help='YAML con ancla_px, ancla_base_mm, mm_por_px, angulo_cinta_deg, z_cinta_mm, altura_camara_mm')
    cinta.add_argument('--salida', type=Path, help='Por defecto cinta_base.yaml junto al perfil')
    cinta.add_argument('--imagen', type=Path, help='Imagen de la cinta con la cámara fija: se guarda como referencia_camara.png')
    robot = sub.add_parser('calibrar-robot', help='Calibración cámara ↔ base_link usando una marca de color movida por el robot')
    acc = robot.add_subparsers(dest='accion', required=True)
    for nombre, ayuda in (('capturar', 'Vigila toques_robot.csv y detecta la marca en cada fila cal* (usa la cámara)'),
                          ('redetectar', 'Repite la detección desde calib_robot/*.png (sin cámara ni robot)'),
                          ('resolver', 'Ajusta la cámara, valida con reserva y escribe cinta_base.yaml si se acepta')):
        p = acc.add_parser(nombre, help=ayuda)
        p.add_argument('--perfil', type=Path, required=True)
        p.add_argument('--marcador-mm', type=float, default=0., help='Desplazamiento de la marca respecto de las puntas, a lo largo del eje Z de la herramienta (0)')
        if nombre != 'resolver':
            p.add_argument('--color', default='rojo', choices=('rojo', 'verde', 'azul', 'naranja', 'puntas'), help='Color de la marca (rojo) o «puntas»: las dos puntas azules de la pinza inclinada, sin marca pegada')
            p.add_argument('--hsv', type=float, nargs=6, metavar=('H1', 'S1', 'V1', 'H2', 'S2', 'V2'), help='Rango HSV de OpenCV propio (H 0-179; H1 > H2 da la vuelta)')
            p.add_argument('--area-min', type=int, default=30, help='Área mínima del blob en px (30)')
            p.add_argument('--area-max', type=int, default=6000, help='Área máxima del blob en px (6000)')
            p.add_argument('--max-dist-px', type=float, default=40., help='Distancia máxima a la predicción del ajuste provisional (40)')
        if nombre == 'capturar':
            p.add_argument('--puntos', type=int, help='Terminar tras N puntos (si no, hasta Ctrl-C)')
            p.add_argument('--incluir-existentes', action='store_true', help='Procesar también las filas cal* que ya estaban en el CSV')
        if nombre == 'resolver':
            p.add_argument('--z-cinta-mm', type=float, required=True, help='Z de la superficie de la cinta en base_link')
            p.add_argument('--max-mm', type=float, default=5., help='Error máximo de reserva para aceptar (5)')
            p.add_argument('--reserva-cada', type=int, default=4, help='Una de cada N filas es reserva si ninguna etiqueta termina en r (4)')
            p.add_argument('--salida', type=Path, help='Por defecto cinta_base.yaml junto al perfil (camara_robot.yaml va a su lado)')
    aru = sub.add_parser('aruco', help='Recalibración rápida de la cámara con marcadores ArUco fijos (ids 0-5, 50 mm)')
    acc_a = aru.add_subparsers(dest='accion', required=True)
    for nombre, ayuda in (('registrar', 'Mide las esquinas 3D de los marcadores con la calibración del robot vigente (una vez)'),
                          ('recalibrar', 'Recalcula la pose de la cámara movida desde los marcadores registrados')):
        p = acc_a.add_parser(nombre, help=ayuda)
        p.add_argument('--perfil', type=Path, required=True)
        p.add_argument('--cuadros', type=int, default=10, help='Cuadros a capturar de la cámara (10)')
        p.add_argument('--imagen', type=Path, action='append', help='PNG en vez de la cámara (repetible)')
        if nombre == 'registrar':
            p.add_argument('--altura', action='append', metavar='ID=Z', help='Altura conocida (mm) de un marcador, p. ej. 3=295 (repetible): mejora el XY')
        if nombre == 'recalibrar':
            p.add_argument('--z-cinta-mm', type=float, help='Z de la cinta (por defecto la de camara_robot.yaml)')
            p.add_argument('--max-mm', type=float, default=5., help='Error máximo de reserva para aceptar (5)')
            p.add_argument('--escribir', action='store_true', help='Sobrescribir cinta_base.yaml, camara_robot.yaml y referencia_camara.png (con copia con fecha)')
    evaluar = sub.add_parser('evaluar', help='Evaluar el detector móvil sobre tomas grabadas (sin cámara)')
    evaluar.add_argument('--perfil', type=Path, required=True)
    evaluar.add_argument('--dataset', type=Path, required=True)
    evaluar.add_argument('--conjunto', choices=('ajuste', 'reservado', 'todo'), required=True)
    evaluar.add_argument('--salida', type=Path, required=True, help='Directorio nuevo')
    evaluar.add_argument('--cada', type=int, default=1, help='Procesar 1 de cada N cuadros (1)')
    estadist = sub.add_parser('estadisticas', help='Distribuciones y umbrales propuestos (solo conjunto de ajuste)')
    estadist.add_argument('--perfil', type=Path, required=True)
    estadist.add_argument('--dataset', type=Path, required=True)
    estadist.add_argument('--salida', type=Path, required=True, help='Archivo JSON nuevo')
    estadist.add_argument('--cada', type=int, default=1, help='Procesar 1 de cada N cuadros (1)')
    sonda = sub.add_parser('sondear', help='Consultar controles y opcionalmente guardar un PNG')
    sonda.add_argument('--dispositivo', required=True)
    sonda.add_argument('--fotograma', help='Ruta nueva PNG en carpeta existente')
    for orden in ('fondo','capturar','ajustar','ensayar'):
        p = sub.add_parser(orden)
        p.add_argument('--perfil', required=True, type=Path)
        if orden == 'fondo':
            p.add_argument('--cuadros', type=int, default=15)
        if orden == 'capturar':
            tam = p.add_mutually_exclusive_group()
            tam.add_argument('--cuadros', type=int, help='Cuadros de la ráfaga (15 si no se indica duración)')
            tam.add_argument('--segundos', type=float,
                             help=f'Duración de la ráfaga; cuadros = ceil(S*fps del perfil), máx. {MAX_CUADROS_RAFAGA}')
            p.add_argument('--disparo', action='store_true',
                           help='Esperar a que aparezca un objeto sobre la cinta antes de capturar')
            p.add_argument('--previo-s', type=float, default=1.0,
                           help='Segundos de cuadros previos al disparo que se conservan (1.0)')
            p.add_argument('--disparo-area-px', type=int, default=1500,
                           help='Área mínima (px, resolución completa) del objeto para disparar (1500)')
            p.add_argument('--espera-max-s', type=float, default=60.0,
                           help='Tiempo máximo de espera del disparo (60 s)')
            p.add_argument('--salida', required=True)
            p.add_argument('--etiqueta', required=True, choices=ETIQUETAS_EVALUABLES + ETIQUETAS_ESCENA)
            p.add_argument('--nota', help='Texto libre (forma, posición de parada, alto en mm...) para nota.txt')
        if orden == 'ajustar':
            p.add_argument('--negras', nargs='+', required=True)
            p.add_argument('--blancas', nargs='+', required=True)
            p.add_argument('--salida', required=True)
        if orden == 'ensayar':
            p.add_argument('--rafaga', nargs='+')
            p.add_argument('--evidencia', help='directorio nuevo con resultados por parada')
            argumentos_posicion(p)
    args = parser.parse_args(argumentos)
    try:
        if args.orden == 'montaje':
            from .objetivo import montaje
            montaje(args)
            return 0
        if args.orden == 'objetivo':
            from .objetivo import objetivo as medir_objetivo
            return medir_objetivo(args)
        if args.orden == 'probar-camara':
            return probar_camara(args)
        if args.orden == 'seguir':
            from .seguimiento import seguir
            return seguir(args)
        if args.orden == 'encuadre':
            from .encuadre import encuadre
            return encuadre(args)
        if args.orden == 'calibrar-cinta':
            from .cinta_base import calibrar_cinta
            return calibrar_cinta(args)
        if args.orden == 'calibrar-robot':
            from .calib_robot import calibrar_robot
            return calibrar_robot(args)
        if args.orden == 'aruco':
            from .aruco_cw import aruco
            return aruco(args)
        if args.orden == 'cw':
            from .vista_cw import vista_cw
            return vista_cw(args)
        if args.orden == 'demo':
            from .vista_cw import demo as reproducir
            return reproducir(args)
        if args.orden == 'evaluar':
            from .evaluador import evaluar as evaluar_conjunto
            return evaluar_conjunto(args)
        if args.orden == 'estadisticas':
            from .evaluador import estadisticas
            return estadisticas(args)
        if args.orden == 'sondear':
            sondear(args)
            return 0
        if args.orden == 'ensayar':
            return ensayar(args)
        if args.orden == 'ajustar':
            ajustar(args)
        else:
            recibir_camara(args)
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, cv2.error, yaml.YAMLError) as exc:
        parser.exit(2, f'Banco CW: {exc}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
