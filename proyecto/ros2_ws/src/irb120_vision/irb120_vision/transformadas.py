"""Cadena de transformaciones homogéneas cámara → base → caja → TCP → cinemática inversa (todo en mm y base_link).

Notación: ᴬT_B lleva coordenadas del marco B al marco A (p_A = ᴬT_B · p_B).

1. Cámara (calibración extrínseca «eye-to-hand», hecha con el propio robot: las puntas de la pinza en ~27 posturas
   conocidas por la FK y vistas por la cámara → solvePnP; o recalculada con los ArUco registrados):
       ᶜT_b = [R | t]   (de camara_robot.yaml: rvec, tvec)        ᵇT_c = (ᶜT_b)⁻¹  = [Rᵀ | −Rᵀ t]
   Intrínseca K (focal f y centro óptico); sin distorsión (k1 no mejoró el ajuste).
2. Píxel → base: el centroide (u, v) de la tapa da un rayo d_c = K⁻¹ [u, v, 1]ᵀ; en la base sale del centro óptico
   C = ᵇT_c[:3, 3] con dirección d_b = Rᵀ d_c, y se corta con el plano de la tapa Z = z_cinta + alto de la caja.
3. Caja: ᵇT_k = Trans(x, y, z_tapa − alto/2) · Rz(yaw)   (yaw por el ajuste del contorno, módulo 90° en un cubo).
4. Agarre: ᵇT_tcp sale de la pose de agarre (x, y, z, roll, pitch, yaw del TCP de 150 mm) que calcula pose_caja
   (pinza inclinada alrededor de la línea de los dedos, desfase de los dedos). ᵏT_tcp = (ᵇT_k)⁻¹ · ᵇT_tcp es el
   agarre visto desde la caja: no depende de dónde esté la caja (solo del giro elegido entre los equivalentes).
5. IK: q = IK(ᵇT_tcp) con la IK de producción del panel (Pieper, 8 ramas, rama más cercana a la postura de referencia);
   se comprueba con la FK: ‖FK(q) − ᵇT_tcp‖.

    brazo vision transformadas --perfil P [--imagen PNG] [--salida transformadas.md]
"""
import argparse
import math
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml


# --- Matrices ------------------------------------------------------------------

def homogenea(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.asarray(R, float), np.asarray(t, float).reshape(3)
    return T


def inversa(T):
    R, t = T[:3, :3], T[:3, 3]
    return homogenea(R.T, -R.T @ t)


def T_cam_base(cam):
    """ᶜT_b: de base_link (mm) al marco óptico de la cámara (x a la derecha, y hacia abajo, z hacia la escena)."""
    return homogenea(cam.R, np.asarray(cam.tvec, float).reshape(3))


def T_base_cam(cam):
    """ᵇT_c: pose de la cámara en base_link (su columna de traslación es el centro óptico)."""
    return inversa(T_cam_base(cam))


def Rz(yaw_deg):
    a = math.radians(yaw_deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.]])


def T_desde_pose(pose6):
    """[x, y, z mm, roll, pitch, yaw °] (convención del panel, R = Rz·Ry·Rx) → 4×4 en mm."""
    from .pose_caja import _rpy_a_R
    return homogenea(_rpy_a_R(*pose6[3:]), pose6[:3])


# --- Píxel → base ------------------------------------------------------------------

def rayo_base(cam, uv):
    """(origen C, dirección unitaria) del rayo del píxel en base_link."""
    Tbc = T_base_cam(cam)
    d_c = np.linalg.inv(cam.K) @ np.array([uv[0], uv[1], 1.])
    d_b = Tbc[:3, :3] @ d_c
    return Tbc[:3, 3], d_b / np.linalg.norm(d_b)


def punto_en_plano(cam, uv, z_mm):
    C, d = rayo_base(cam, uv)
    if abs(d[2]) < 1e-9:
        raise ValueError('el rayo es paralelo al plano')
    s = (z_mm - C[2]) / d[2]
    return C + s * d


def proyectar(cam, p_base):
    """p_base (mm) → píxel con ᶜT_b y K (sin distorsión)."""
    p_c = T_cam_base(cam) @ np.r_[np.asarray(p_base, float), 1.]
    uvw = cam.K @ p_c[:3]
    return uvw[:2] / uvw[2]


# --- Cadena completa --------------------------------------------------------------

def T_base_caja(x, y, z_tapa, alto, yaw_deg):
    return homogenea(Rz(yaw_deg), [x, y, z_tapa - alto / 2.])


def cadena(cam, uv_tapa, z_tapa, alto, yaw_deg, cfg_agarre, q_ref, pose_caja=None):
    """Recorre la cadena desde el centroide (u, v) de la tapa hasta q. Devuelve un dict con todo lo intermedio.

    `pose_caja` (PoseCaja) opcional: si se da, el agarre se calcula con ella (como el pipeline); si no, con el punto
    calculado aquí por el rayo."""
    from irb120_control.celda_profinet.retiro_vision import ik_panel
    from irb120_control.panel.verificacion import fk_matriz
    from .pose_caja import PoseCaja, objetivo_agarre, crear_resolver_ik
    C, d = rayo_base(cam, uv_tapa)
    p = punto_en_plano(cam, uv_tapa, z_tapa)
    if pose_caja is None:
        pose_caja = PoseCaja('caja', (alto, alto, alto), (float(p[0]), float(p[1]), z_tapa - alto), z_tapa, yaw_deg, 90, 1., False, 'cadena')
    Tbk = T_base_caja(pose_caja.centro_base_mm[0], pose_caja.centro_base_mm[1], z_tapa, alto, pose_caja.yaw_deg)
    ag = objetivo_agarre(pose_caja, cfg_agarre, crear_resolver_ik(q_ref))
    Tbt = T_desde_pose(ag.pose_agarre)
    q, motivo = ik_panel(list(ag.pose_agarre), list(q_ref))
    fk = None if q is None else fk_matriz(q, 'tcp')
    err_pos = err_ang = None
    if fk is not None:
        fk_mm = homogenea(fk[:3, :3], fk[:3, 3] * 1000.)
        err_pos = float(np.linalg.norm(fk_mm[:3, 3] - Tbt[:3, 3]))
        err_ang = float(math.degrees(math.acos(max(-1., min(1., (np.trace(fk_mm[:3, :3].T @ Tbt[:3, :3]) - 1) / 2)))))
    return {'uv': tuple(map(float, uv_tapa)), 'T_cam_base': T_cam_base(cam), 'T_base_cam': T_base_cam(cam),
            'rayo': (C, d), 'p_tapa': p, 'reproyeccion_px': float(np.linalg.norm(proyectar(cam, p) - np.asarray(uv_tapa))),
            'T_base_caja': Tbk, 'agarre': ag, 'T_base_tcp': Tbt, 'T_caja_tcp': inversa(Tbk) @ Tbt,
            'q': q, 'motivo_ik': motivo, 'error_fk_mm': err_pos, 'error_fk_deg': err_ang}


def consistencia_homografia(cam, calib, z_mm, rejilla=((150, 600, 50), (150, 450, 50))):
    """Diferencia máxima (mm) entre la homografía de cinta_base.yaml (con su paralaje) y la cadena de matrices."""
    peor = 0.
    for u in range(*rejilla[0]):
        for v in range(*rejilla[1]):
            a = np.asarray(calib.pixel_a_base((u, v), z_mm))[:2]
            b = punto_en_plano(cam, (u, v), z_mm)[:2]
            peor = max(peor, float(np.linalg.norm(a - b)))
    return peor


# --- Texto para el informe --------------------------------------------------------

def fmt(T, dec=3):
    return '\n'.join('    [' + '  '.join(f'{v:{10}.{dec}f}' for v in fila) + ' ]' for fila in np.asarray(T))


def latex(T, dec=3):
    filas = [' & '.join(f'{v:.{dec}f}' for v in fila) for fila in np.asarray(T)]
    return '\\begin{bmatrix}\n' + ' \\\\\n'.join(filas) + '\n\\end{bmatrix}'


def informe(cam, calib, c):
    Tcb, Tbc, ag = c['T_cam_base'], c['T_base_cam'], c['agarre']
    L = [f'# Cadena de transformaciones cámara → base → caja → TCP ({datetime.now():%Y-%m-%d %H:%M})', '',
         f'Cámara: f = {cam.K[0, 0]:.1f} px, centro óptico de imagen ({cam.K[0, 2]:.0f}, {cam.K[1, 2]:.0f}) px, '
         f'rms de la calibración {cam.rms_px:.2f} px.', '',
         '## ᶜT_b (base → cámara), mm', '```', fmt(Tcb), '```',
         '## ᵇT_c (pose de la cámara en la base), mm', '```', fmt(Tbc), '```',
         f'Centro óptico en la base: ({Tbc[0, 3]:.1f}, {Tbc[1, 3]:.1f}, {Tbc[2, 3]:.1f}) mm.', '',
         '## Píxel → base',
         f'Centroide de la tapa en la imagen: (u, v) = ({c["uv"][0]:.1f}, {c["uv"][1]:.1f}) px.',
         f'Rayo: C = ({c["rayo"][0][0]:.1f}, {c["rayo"][0][1]:.1f}, {c["rayo"][0][2]:.1f}), d = '
         f'({c["rayo"][1][0]:.4f}, {c["rayo"][1][1]:.4f}, {c["rayo"][1][2]:.4f}).',
         f'Corte con la tapa: p = ({c["p_tapa"][0]:.1f}, {c["p_tapa"][1]:.1f}, {c["p_tapa"][2]:.1f}) mm '
         f'(reproyección {c["reproyeccion_px"]:.3f} px).', '',
         '## ᵇT_k (caja en la base), mm', '```', fmt(c['T_base_caja']), '```',
         '## ᵇT_tcp (TCP de agarre en la base), mm',
         f'Pose de agarre: {", ".join(f"{v:.1f}" for v in ag.pose_agarre)} (x, y, z mm; roll, pitch, yaw °), '
         f'pinza inclinada {ag.inclinacion_deg:.0f}°.', '```', fmt(c['T_base_tcp']), '```',
         '## ᵏT_tcp (agarre visto desde la caja), mm', '```', fmt(c['T_caja_tcp']), '```', '',
         '## Cinemática inversa']
    if c['q'] is None:
        L.append(f'Sin solución: {c["motivo_ik"]}')
    else:
        L += [f'q = [{", ".join(f"{v:.2f}" for v in c["q"])}] °',
              f'Comprobación FK(q) vs ᵇT_tcp: {c["error_fk_mm"]:.4f} mm y {c["error_fk_deg"]:.4f}°.']
    if calib is not None:
        L += ['', f'Consistencia con la homografía de cinta_base.yaml: máx {consistencia_homografia(cam, calib, calib.z_cinta_mm):.3f} mm '
                  f'en la cinta y {consistencia_homografia(cam, calib, calib.z_cinta_mm + 50):.3f} mm a +50 mm.']
    L += ['', '## LaTeX', '```latex', '{}^{c}T_{b} = ' + latex(Tcb), '{}^{b}T_{tcp} = ' + latex(c['T_base_tcp']), '```']
    return '\n'.join(L)


def main(argv=None):
    from .calib_robot import cargar_camara, _balance, _preparar
    from .cinta_base import CalibracionCinta
    from .detector_cw import DetectorCW, ParametrosCW
    from .pose_caja import ConfigAgarre, cajas_desde_perfil, estimar_pose
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--perfil', type=Path, required=True)
    ap.add_argument('--imagen', type=Path, help='foto CRUDA con una caja en el recuadro (por defecto referencia_camara.png)')
    ap.add_argument('--salida', type=Path, help='informe Markdown (por defecto transformadas.md junto al perfil)')
    a = ap.parse_args(argv)
    base = a.perfil.resolve().parent
    perfil = yaml.safe_load(a.perfil.read_text(encoding='utf-8'))
    cam = cargar_camara(base / 'camara_robot.yaml')
    calib = CalibracionCinta.cargar(base / 'cinta_base.yaml')
    rec = yaml.safe_load((base / 'recuadro_cw.yaml').read_text(encoding='utf-8'))
    params = ParametrosCW.desde_perfil(perfil, rec['poligono_px']).con(
        **{k: rec[k] for k in ('area_min_px', 'area_max_px') if k in rec})
    img = cv2.imread(str(a.imagen or base / 'referencia_camara.png'))
    if img is None:
        raise SystemExit('no se pudo leer la imagen')
    res = DetectorCW(params).procesar(img)
    if res.clase not in ('negro', 'blanco'):
        raise SystemExit(f'no hay caja clara en el recuadro ({res.clase}/{res.motivo})')
    pose = estimar_pose(res, calib, cajas_desde_perfil(perfil))
    if pose is None:
        raise SystemExit('no se pudo estimar la pose de la caja')
    alto = pose.dims_mm[2]
    # centroide de la TAPA en la imagen: el centro 3D de la tapa proyectado (el contorno incluye caras laterales)
    uv = proyectar(cam, [pose.centro_base_mm[0], pose.centro_base_mm[1], pose.z_tapa_mm])
    cfg = ConfigAgarre.desde_perfil(perfil)
    c = cadena(cam, uv, pose.z_tapa_mm, alto, pose.yaw_deg, cfg, cfg.referencia_grados, pose_caja=pose)
    texto = informe(cam, calib, c)
    salida = a.salida or base / 'transformadas.md'
    salida.write_text(texto + '\n', encoding='utf-8')
    print(texto)
    print(f'\nInforme guardado en {salida}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
