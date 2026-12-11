"""Parámetros de la celda PROFINET (`config/celda_profinet.yaml`, sección `celda_profinet:`). Sin ROS.
Se mezcla en profundidad sobre los valores por defecto; si falta el archivo, valen los de aquí."""
import copy
from pathlib import Path

import yaml

from irb120_control.celda_profinet.zona import cajas_validas

YAML = Path(__file__).resolve().parents[2] / 'config/celda_profinet.yaml'

DEFECTO = {
    'tick_hz': 10, 'habilitar_al_inicio': False,
    'io': {'modo': 'tcp', 'host': '0.0.0.0', 'puerto': 2000, 'periodo_envio_s': .1, 'vigencia_s': 1.,
           'salidas_caducan_s': 3.},
    'pinza': {'senal': None, 'host': '192.168.125.1', 'usuario': 'Default User', 'red': 'DeviceNet',
              'dispositivo': 'd651', 'timeout_s': .5, 'valor_cerrar': 1},
    'tiempos': {'t_lectura_max_s': 10., 't_ack_max_s': 15., 'edad_medida_max_s': 1., 'edad_estado_max_s': 2.,
                'edad_enlace_max_s': 1.5, 'retiro_retardo_s': .6, 't_paso_max_s': 120., 't_pinza_s': 2.,
                'edad_pinza_max_s': 2., 't_confirmar_max_s': 45.},
    'zona': {'pendiente_medir': True, 'margen_m': .05, 'cajas': []},
    'posturas': {'fuera_de_zona': [0., 0., 0., 0., 30., 0.], 'dejar': None},   # null = PENDIENTE
    'lectura': [], 'retiro': [], 'retiro_confirmar': True,
    'vision_retiro': {'paso_z_mm': 20., 'salto_max_deg': 25., 'edad_max_s': 1.},
    'color': {'fuente': 'manual',
              'simulado': {'secuencia': ['negro', 'blanco', 'no_seguro', 'blanco'], 'semilla': 1, 'retardo_s': 1.},
              'camara': {'dispositivo': 0, 'roi': [.4, .4, .6, .6], 'umbral_negro': 60., 'umbral_blanco': 190.,
                         'saturacion_max': 80., 'confianza_min': .5, 'fotogramas': 5,
                         'plazo_s': 4., 'lecturas_minimas': 5, 'edad_max_s': .5}},
}


def mezclar(base, extra):
    salida = copy.deepcopy(base)
    for clave, valor in (extra or {}).items():
        if isinstance(valor, dict) and isinstance(salida.get(clave), dict):
            salida[clave] = mezclar(salida[clave], valor)
        else:
            salida[clave] = copy.deepcopy(valor)
    return salida


def _leer(path):
    if not path.is_file():
        return {}
    try:
        return (yaml.safe_load(path.read_text(encoding='utf-8')) or {}).get('celda_profinet') or {}
    except (yaml.YAMLError, AttributeError, OSError) as exc:
        raise ValueError(f'No se pudo leer {path}: {exc}') from exc


def cargar(ruta=None):
    """Parámetros validados: defecto ← config/celda_profinet.yaml ← `ruta` (opcional, p. ej. la demo).
    ValueError con texto claro si algo no vale."""
    cfg = mezclar(DEFECTO, _leer(YAML))
    if ruta:
        cfg = mezclar(cfg, _leer(Path(ruta)))
    cfg['zona']['cajas'] = cajas_validas(cfg['zona']['cajas'])
    for nombre, q in cfg['posturas'].items():
        if q is None:           # null = PENDIENTE (p. ej. «dejar»): bloquea el paso que la use
            continue
        if not (isinstance(q, list) and len(q) == 6):
            raise ValueError(f'postura «{nombre}»: se esperan 6 ángulos o null (PENDIENTE)')
    if cfg['io']['modo'] not in ('tcp', 'simulado'):
        raise ValueError("io.modo debe ser 'tcp' o 'simulado'")
    if cfg['color']['fuente'] not in ('manual', 'simulado', 'camara'):
        raise ValueError('color.fuente debe ser manual, simulado o camara')
    cam, vr = cfg['color']['camara'], cfg['vision_retiro']
    if not (0 < float(cam['plazo_s']) < float(cfg['tiempos']['t_lectura_max_s'])):
        raise ValueError('color.camara.plazo_s debe ser positivo y menor que tiempos.t_lectura_max_s')
    if type(cam['lecturas_minimas']) is not int or cam['lecturas_minimas'] < 1:
        raise ValueError('color.camara.lecturas_minimas debe ser un entero >= 1')
    if not isinstance(cfg['retiro_confirmar'], bool):
        raise ValueError('retiro_confirmar debe ser true o false')
    if cfg['pinza']['valor_cerrar'] not in (0, 1):
        raise ValueError('pinza.valor_cerrar debe ser 0 o 1')
    for n in ('paso_z_mm', 'salto_max_deg', 'edad_max_s'):
        if not float(vr[n]) > 0:
            raise ValueError(f'vision_retiro.{n} debe ser positivo')
    return cfg
