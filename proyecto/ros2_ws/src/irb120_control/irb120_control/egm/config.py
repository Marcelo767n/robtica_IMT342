"""Parámetros del modo EGM (`config/egm.yaml`, sección `egm:`). Sin ROS."""
import copy
from pathlib import Path

import yaml

YAML = Path(__file__).resolve().parents[2] / 'config/egm.yaml'

DEFECTO = {
    'puerto': 6510, 'ip_escucha': '0.0.0.0', 'ip_controlador': '192.168.125.1', 'simulado': False,
    'velocidad_pct': 10., 'velocidad_tope_pct': 30., 'vel_max_deg_s': 200., 'acc_max_deg_s2': 1000.,
    'margen_limites_deg': 10., 'altura_min_mm': 479., 'salto_max_deg': 40., 'error_seguimiento_max_deg': 15.,
    'objetivo_vigencia_s': .3, 'enlace_vigencia_s': .5, 'iniciar_retenido': True, 'dispositivo': 'ROB_1',
    'estado_hz': 10., 'medido_hz': 50., 'periodo_s': .004,
}


def cargar(ruta=None, simulado=None):
    """defecto ← config/egm.yaml ← `ruta`. `simulado=True` fuerza loopback (127.0.0.1)."""
    cfg = copy.deepcopy(DEFECTO)
    for path in (YAML, Path(ruta) if ruta else None):
        if path is None or not path.is_file():
            continue
        try:
            cfg.update((yaml.safe_load(path.read_text(encoding='utf-8')) or {}).get('egm') or {})
        except (yaml.YAMLError, AttributeError, OSError) as exc:
            raise ValueError(f'No se pudo leer {path}: {exc}') from exc
    if simulado is not None:
        cfg['simulado'] = bool(simulado)
    if cfg['simulado']:
        cfg['ip_escucha'] = cfg['ip_controlador'] = '127.0.0.1'
    if not 1024 <= int(cfg['puerto']) <= 65535:
        raise ValueError('puerto fuera de 1024..65535')
    if not 0 < cfg['velocidad_pct'] <= cfg['velocidad_tope_pct'] <= 100:
        raise ValueError('velocidad_pct debe estar entre 0 y velocidad_tope_pct (≤ 100)')
    if cfg['margen_limites_deg'] < 10:
        raise ValueError('margen_limites_deg no puede ser menor que 10° (regla del proyecto)')
    return cfg
