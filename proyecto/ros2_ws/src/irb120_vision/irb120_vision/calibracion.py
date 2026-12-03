"""Calibración eye-to-hand: T_base_camara lleva coordenadas cámara a base, en metros."""
import cv2
import numpy as np


def _array(valor, forma=None):
    try:
        a = np.asarray(valor, dtype=np.float64)
    except (ValueError, TypeError) as exc:
        raise ValueError('dato numérico inválido') from exc
    if (forma is not None and a.shape != forma) or not np.isfinite(a).all():
        raise ValueError('dimensiones o valores inválidos')
    return a


def validar_intrinsecos(K, dist):
    k = _array(K, (3, 3))
    d = _array(dist).reshape(-1)
    if len(d) not in (4, 5, 8, 12, 14) or k[0,0] <= 0 or k[1,1] <= 0 or not np.allclose(k[2], [0,0,1], atol=1e-9) or abs(k[0,1]) > 1e-9 or abs(k[1,0]) > 1e-9:
        raise ValueError('intrínsecos o distorsión inválidos')
    return k, d


def validar_transformacion(T_base_camara):
    t = _array(T_base_camara, (4,4))
    r = t[:3,:3]
    if not np.allclose(t[3], [0,0,0,1], atol=1e-8) or not np.allclose(r.T@r, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(r), 1, atol=1e-6):
        raise ValueError('transformación rígida inválida')
    return t


def transformar_punto(T_base_camara, punto_camara):
    t = validar_transformacion(T_base_camara)
    p = _array(punto_camara, (3,))
    return t[:3,:3] @ p + t[:3,3]


def _puntos(valor, dim, minimo):
    p = _array(valor)
    if p.ndim != 2 or p.shape[1] != dim or len(p) < minimo:
        raise ValueError('correspondencias insuficientes')
    return np.ascontiguousarray(p)


def ajustar_rigida(puntos_camara, puntos_base):
    c, b = _puntos(puntos_camara, 3, 3), _puntos(puntos_base, 3, 3)
    if c.shape != b.shape:
        raise ValueError('número de correspondencias distinto')
    cm, bm = c.mean(axis=0), b.mean(axis=0)
    cc, bb = c-cm, b-bm
    if np.linalg.matrix_rank(cc, tol=1e-8) < 2 or np.linalg.matrix_rank(bb, tol=1e-8) < 2:
        raise ValueError('puntos colineales o coincidentes')
    u, _, vt = np.linalg.svd(cc.T @ bb)
    v = vt.T
    if np.linalg.det(v @ u.T) < 0 and np.linalg.matrix_rank(cc, tol=1e-8) == 3 and np.linalg.matrix_rank(bb, tol=1e-8) == 3:
        raise ValueError('correspondencias implican una reflexión')
    r = v @ np.diag([1.,1.,np.linalg.det(v @ u.T)]) @ u.T
    t = np.eye(4)
    t[:3,:3] = r
    t[:3,3] = bm-r@cm
    error = np.sqrt(np.mean(np.sum((c @ r.T + t[:3,3]-b)**2, axis=1)))
    return t, float(error)


def ajustar_pnp(puntos_base, pixeles, K, dist, max_error_px=2., ambiguedad_px=.2):
    b, uv = _puntos(puntos_base, 3, 4), _puntos(pixeles, 2, 4)
    k, d = validar_intrinsecos(K, dist)
    if len(b) != len(uv) or not np.isfinite(max_error_px) or max_error_px <= 0 or not np.isfinite(ambiguedad_px) or ambiguedad_px < 0:
        raise ValueError('parámetros PnP inválidos')
    if len(np.unique(b, axis=0)) != len(b) or len(np.unique(uv, axis=0)) != len(uv):
        raise ValueError('correspondencias repetidas')
    centro = b.mean(axis=0)
    _, valores, vt = np.linalg.svd(b-centro, full_matrices=False)
    if valores[1] < max(1e-8, valores[0]*1e-5):
        raise ValueError('geometría colineal')
    planar = valores[2] < max(1e-8, valores[0]*1e-5)
    try:
        if planar:
            # Lleva el plano arbitrario a z=0 para cumplir el contrato IPPE.
            e1, e2 = vt[0], vt[1]
            e3 = np.cross(e1, e2)
            rbp = np.column_stack((e1,e2,e3))
            plano = (b-centro) @ rbp
            plano[:,2] = 0.
            n, rvecs, tvecs, _ = cv2.solvePnPGeneric(plano, uv, k, d, flags=cv2.SOLVEPNP_IPPE)
            candidatos = []
            for rv, tv in zip(rvecs, tvecs):
                rcp = cv2.Rodrigues(rv)[0]
                rcb = rcp @ rbp.T
                tcb = tv.reshape(3)-rcb @ centro
                candidatos.append((rcb,tcb))
        else:
            _, rvecs, tvecs, _ = cv2.solvePnPGeneric(b, uv, k, d, flags=cv2.SOLVEPNP_SQPNP)
            candidatos = [(cv2.Rodrigues(rv)[0], tv.reshape(3)) for rv, tv in zip(rvecs, tvecs)]
    except cv2.error as exc:
        raise ValueError('no se pudo resolver PnP') from exc
    validos = []
    for r, t in candidatos:
        if np.any((b @ r.T + t)[:,2] <= 1e-9):
            continue
        proy = cv2.projectPoints(b, cv2.Rodrigues(r)[0], t, k, d)[0].reshape(-1,2)
        error = float(np.sqrt(np.mean(np.sum((proy-uv)**2,axis=1))))
        if np.isfinite(error): validos.append((error,r,t))
    validos.sort(key=lambda v:v[0])
    if not validos or validos[0][0] > max_error_px:
        raise ValueError('PnP sin solución válida dentro del error')
    if len(validos) > 1 and validos[1][0] <= max_error_px and validos[1][0] - validos[0][0] <= ambiguedad_px:
        raise ValueError('soluciones PnP ambiguas')
    error, r, t = validos[0]
    T = np.eye(4)
    T[:3,:3] = r.T
    T[:3,3] = -r.T @ t
    return validar_transformacion(T), error


def pixel_a_plano(pixel, K, dist, T_base_camara, z_base_m):
    uv = _array(pixel, (2,))
    k, d = validar_intrinsecos(K,dist)
    t = validar_transformacion(T_base_camara)
    if not np.isfinite(z_base_m): raise ValueError('altura inválida')
    normalizado = cv2.undistortPoints(uv.reshape(1,1,2),k,d).reshape(2)
    if not np.isfinite(normalizado).all():
        raise ValueError('corrección de distorsión inválida')
    rayo = t[:3,:3] @ np.array([*normalizado,1.])
    if abs(rayo[2]) < 1e-10: raise ValueError('rayo paralelo al plano')
    escala = (z_base_m-t[2,3])/rayo[2]
    if escala <= 0: raise ValueError('plano detrás de la cámara')
    return t[:3,3] + escala*rayo
