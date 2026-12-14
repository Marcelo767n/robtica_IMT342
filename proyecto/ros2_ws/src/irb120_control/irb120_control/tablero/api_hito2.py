"""API del Hito 2 del tablero (SOLO LECTURA, cálculos puros con caché; nada mueve el robot).

Reutiliza el código presentado y probado en hito2/irb120 (dh, pieper, jacobian, lspb, dynamics, dynamics_1r) y los bloques
LaTeX de estudio/matematica.py. Ángulos de entrada en grados, longitudes en mm, salida JSON.

  GET /api/hito2/info                                  constantes: DH, límites, alcance, umbrales, referencias
  GET /api/hito2/fk?q=J1,..,J6                         tabla DH, A_i, ⁰T_i, ⁰T_6, ⁰T_TCP, pose (X,Y,Z, RPY) y marcos 3D
  GET /api/hito2/ik?x=&y=&z=&r=&p=&yw=[&ref=q]         o  ?q=J1,..,J6  (pose = FK de esa postura): Pieper, 8 ramas, elegida
  GET /api/hito2/jacobiano?q=..                        J(q), det, σ1..σ6, σ_min, κ, direcciones débiles, J numérico
  GET /api/hito2/barrido?eje=3[&eje2=5]&q=..[&n=181]   σ_min, κ y det al barrer un eje (y mapa σ_min con un segundo eje)
  GET /api/hito2/lspb?q0=..&qf=..&vel=30               perfil LSPB sincronizado, fases y check_trajectory
  GET /api/hito2/dinamica?q=..&qd=..&qdd=..            M, C q̇, G, τ por término y comparación con el modelo 1R
  GET /api/hito2/latex?grupo=cinematica|jacobiano|lspb|dinamica&q=..[&i=N]   bloques LaTeX (JSON) o PNG del bloque N

Si falta q se usa la postura medida del tablero y, si no hay, todos los ejes en 0°.
"""
import json
import math
from urllib.parse import parse_qs, urlparse

import numpy as np

from irb120_control.tablero import api_analisis as A
from irb120_control.tablero.api_analisis import CACHE, ErrorApi, limpio, numero, vec6

SIGMA_AVISO, SIGMA_BLOQUEO = 0.04, 0.02            # σ_min (las mismas bandas que el planificador del proyecto)
KAPPA_AVISO, KAPPA_BLOQUEO = 150.0, 500.0          # número de condición κ = σ_max/σ_min
REFERENCIAS = ('Bahani et al. (2023), Tabla I: parámetros DH clásicos del IRB 120',
               'Truc y Lam (2020), ec. 18: masas, centros de masa e inercias por eslabón',
               'ABB, Product specification IRB 120: rangos y velocidades por eje',
               'Pieper (1968): desacople de posición y orientación con muñeca esférica')


def _h2():
    from irb120_control.analisis.modelo import hito2
    return hito2()


def _r(v, d=4):
    return round(float(v), d)


def _mm(T):
    """4×4 con la traslación en mm (la rotación no cambia)."""
    T = np.array(T, dtype=float)
    T[:3, 3] *= 1000.0
    return T


def _q_o_medida(p, estado, clave='q', nombre=None):
    q = vec6(p.get(clave), None, nombre or clave)
    if q is not None:
        return q, 'ingresada'
    q = A.q_medida(estado)
    return (q, 'medida') if q else ([0.0] * 6, 'cero')


def _clave_q(q, d=3):
    return tuple(round(float(v), d) for v in q)


def _wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


# ------------------------------------------------------------------ información general

def info():
    h = _h2()
    dh = h['dh']
    pi_ = h['pieper']
    tabla = [{'i': i, 'a_mm': p.a_m * 1000, 'alpha_deg': math.degrees(p.alpha_rad), 'd_mm': p.d_m * 1000,
              'offset_deg': math.degrees(p.theta_offset_rad)} for i, p in enumerate(dh.DH_PARAMETERS, 1)]
    return {'dh': tabla, 'limites_deg': dh.JOINT_LIMITS_DEG.tolist(), 'vmax_deg_s': dh.MAX_SPEED_DEG_S.tolist(),
            'tcp_mm': dh.TCP_Z_M * 1000, 'alcance_mm': [pi_.REACH_MIN_M * 1000, pi_.REACH_MAX_M * 1000],
            'L2_mm': pi_.L2 * 1000, 'L3_mm': pi_.L3 * 1000, 'delta_deg': math.degrees(pi_.DELTA), 'd1_mm': pi_.D1 * 1000,
            'd6_mm': pi_.D6 * 1000, 'a3_mm': pi_.A3 * 1000, 'd4_mm': pi_.D4 * 1000,
            'sigma': {'aviso': SIGMA_AVISO, 'bloqueo': SIGMA_BLOQUEO}, 'kappa': {'aviso': KAPPA_AVISO, 'bloqueo': KAPPA_BLOQUEO},
            'referencias': list(REFERENCIAS), 'home_deg': [0.0] * 6}


# ------------------------------------------------------------------ 1) cinemática directa

def _marcos(dh, q_rad):
    """Orígenes (mm) de los marcos 0..6 y del TCP, y ejes z de los marcos 0..5 (eje de cada junta), base_link."""
    T = np.eye(4)
    puntos, ejes = [[0.0, 0.0, 0.0]], [{'origen': [0.0, 0.0, 0.0], 'z': [0.0, 0.0, 1.0]}]
    for ang, par in zip(q_rad, dh.DH_PARAMETERS):
        T = T @ dh.dh_transform(float(ang), par)
        puntos.append((T[:3, 3] * 1000).tolist())
        ejes.append({'origen': (T[:3, 3] * 1000).tolist(), 'z': T[:3, 2].tolist()})
    puntos.append(((T @ np.array([0.0, 0.0, dh.TCP_Z_M, 1.0]))[:3] * 1000).tolist())
    return puntos, ejes[:6]


def _pose(h, T_m):
    """(x,y,z mm, roll,pitch,yaw °) de una pose cuya traslación está en metros."""
    roll, pitch, yaw = h['transforms'].matrix_to_rpy_deg(T_m[:3, :3])
    return {'x': _r(T_m[0, 3] * 1000), 'y': _r(T_m[1, 3] * 1000), 'z': _r(T_m[2, 3] * 1000),
            'roll': _r(roll), 'pitch': _r(pitch), 'yaw': _r(yaw), 'convencion': 'R = Rz(yaw) · Ry(pitch) · Rx(roll)'}


def fk(q):
    h = _h2()
    dh = h['dh']
    qr = np.deg2rad(np.asarray(q, float))
    tabla, A_i, T0i, T = [], [], [], np.eye(4)
    lim = dh.JOINT_LIMITS_DEG
    for i, (par, qi) in enumerate(zip(dh.DH_PARAMETERS, q), 1):
        off = math.degrees(par.theta_offset_rad)
        Ai = dh.dh_transform(float(qr[i - 1]), par)
        T = T @ Ai
        tabla.append({'i': i, 'a_mm': par.a_m * 1000, 'alpha_deg': math.degrees(par.alpha_rad), 'd_mm': par.d_m * 1000,
                      'offset_deg': off, 'theta_deg': float(qi) + off, 'q_deg': float(qi),
                      'limite_deg': lim[i - 1].tolist(), 'dentro': bool(lim[i - 1][0] - 1e-9 <= qi <= lim[i - 1][1] + 1e-9)})
        A_i.append(_mm(Ai))
        T0i.append(_mm(T))
    T06, Ttcp = dh.forward_kinematics(qr), dh.forward_kinematics_tcp(qr)
    puntos, ejes = _marcos(dh, qr)
    return {'q_deg': list(q), 'dh': tabla, 'A': A_i, 'T0i': T0i, 'T06': _mm(T06), 'T6_tcp': _mm(dh.tcp_transform()), 'T_tcp': _mm(Ttcp),
            'pose': _pose(h, Ttcp), 'pose_brida': _pose(h, T06), 'marcos_mm': puntos, 'ejes': ejes,
            'dentro_limites': all(f['dentro'] for f in tabla)}


# ------------------------------------------------------------------ 2) cinemática inversa (Pieper)

NOMBRE_RAMA = {('frente', 'arriba', 'q5+'): 1, ('frente', 'arriba', 'q5-'): 2, ('frente', 'abajo', 'q5+'): 3, ('frente', 'abajo', 'q5-'): 4,
               ('atras', 'arriba', 'q5+'): 5, ('atras', 'arriba', 'q5-'): 6, ('atras', 'abajo', 'q5+'): 7, ('atras', 'abajo', 'q5-'): 8}


def _deg(v):
    return None if v is None else [math.degrees(float(a)) for a in v]


def ik(T_tcp, ref_deg, objetivo=None):
    """Pieper paso a paso para una pose del TCP (4×4 en metros) con la postura de referencia ref_deg."""
    h = _h2()
    dh, pi_, jac, tr = h['dh'], h['pieper'], h['jacobian'], h['transforms']
    ref = np.deg2rad(np.asarray(ref_deg, float))
    rep = pi_.analyze_pose(T_tcp, ref)
    dec = pi_.rank_candidates(rep, ref)
    cands = rep.candidates
    centro = rep.wrist_center
    T0 = rep.target_tool0
    z6 = T0[:3, 2]
    x, y, z = centro
    radial = math.hypot(x, y)
    altura = z - pi_.D1

    # Paso 3 y 4: por cada brazo (frente/atrás) y codo (arriba/abajo); la muñeca (paso 5) viene de R36.
    brazos = []
    for k, arm in enumerate(pi_.ARM_BRANCHES):
        c_ar = cands[k * 4:(k + 1) * 4]
        signed = radial if arm == 'frente' else -radial
        s2 = signed * signed + altura * altura
        coseno = (s2 - pi_.L2 ** 2 - pi_.L3 ** 2) / (2 * pi_.L2 * pi_.L3)
        q1 = math.degrees(math.atan2(y, x)) + (0.0 if arm == 'frente' else 180.0)
        codos = []
        for e, elbow in enumerate(pi_.ELBOW_BRANCHES):
            cc = c_ar[e * 2]
            ent = {'codo': elbow, 'real': bool(cc.real), 'q2_deg': None, 'q3_deg': None, 'R36': None, 'munecas': []}
            if cc.real:
                q1r, q2r, q3r = cc.q_raw[:3]
                R36 = pi_._rotation_0_3(q1r, q2r, q3r).T @ T0[:3, :3]
                ent.update({'q2_deg': math.degrees(q2r), 'q3_deg': math.degrees(q3r), 'R36': R36.tolist(),
                            'sin_beta': float(math.hypot(R36[0, 2], R36[1, 2]))})
                for w in range(2):
                    cw = c_ar[e * 2 + w]
                    ent['munecas'].append({'muneca': cw.wrist, 'rama': cw.branch, 'q4_deg': math.degrees(cw.q_raw[3]),
                                           'q5_deg': math.degrees(cw.q_raw[4]), 'q6_deg': math.degrees(cw.q_raw[5]),
                                           'singular': bool(cw.singular_wrist)})
            codos.append(ent)
        brazos.append({'brazo': arm, 'q1_deg': _wrap180(q1), 'radial_mm': signed * 1000, 'altura_mm': altura * 1000,
                       's_mm': math.sqrt(s2) * 1000, 'cos_codo': float(coseno), 'real': abs(coseno) <= 1 + 1e-12, 'codos': codos})

    filas = []
    for c, d, chk in zip(cands, dec, rep.checks):
        q_ok = c.q if c.q is not None else c.q_raw
        puntos = _marcos(dh, np.asarray(q_ok))[0] if q_ok is not None else None
        filas.append({'rama': c.branch, 'brazo': c.arm, 'codo': c.elbow, 'muneca': c.wrist, 'real': bool(c.real),
                      'en_limites': bool(c.within_limits), 'fuera_de_limites': list(c.out_of_limits),
                      'q_deg': _deg(c.q), 'q_crudo_deg': _deg(c.q_raw), 'cos_codo': c.cos_elbow,
                      'e_p_mm': None if chk is None else chk.position_error_m * 1000,
                      'e_R_deg': None if chk is None else math.degrees(chk.rotation_error_rad),
                      'aceptada': bool(rep.accepted(c)), 'muneca_singular': bool(c.singular_wrist),
                      'sigma_min': None if not d.admissible else d.sigma_min, 'margen_deg': None if not d.admissible else d.limit_margin_deg,
                      'costo': None if not d.admissible else d.weighted_cost, 'tf_s': None if not d.admissible else d.lspb_tf,
                      'estado': d.status, 'puesto': d.rank, 'elegida': d.rank == 1, 'marcos_mm': puntos})
    sel = next((f for f in filas if f['elegida']), None)
    vivas = [f for f in filas if f['aceptada']]
    motivo = None
    if sel:
        otras = [f for f in vivas if f is not sel]
        if not otras:
            motivo = 'Es la única rama admisible: real, dentro de los límites y verificada por FK.'
        else:
            seg = min(otras, key=lambda f: f['costo'])
            motivo = (f"De {len(vivas)} ramas admisibles, la {sel['rama']} ({sel['brazo']}, codo {sel['codo']}, {sel['muneca']}) tiene el menor "
                      f"desplazamiento ponderado ‖W(q − q_ref)‖ = {sel['costo']:.3f} rad (la siguiente, la {seg['rama']}, {seg['costo']:.3f}); "
                      f"σ_min = {sel['sigma_min']:.3f} y margen a los topes {sel['margen_deg']:.1f}°.")
            if 'relajado' in (sel['estado'] or ''):
                motivo += ' Se relajó un filtro (' + sel['estado'].split('(')[-1].rstrip(')') + ') porque ninguna pasaba todos.'
    return {
        'objetivo': objetivo, 'T_tcp': _mm(T_tcp), 'T_tool0': _mm(T0), 'z6': z6.tolist(), 'ref_deg': list(ref_deg),
        'centro_muneca_mm': (centro * 1000).tolist(), 'p_tcp_mm': (T_tcp[:3, 3] * 1000).tolist(), 'p_tool0_mm': (T0[:3, 3] * 1000).tolist(),
        'distancia_hombro_muneca_mm': rep.shoulder_to_wrist_m * 1000, 'alcance_mm': [pi_.REACH_MIN_M * 1000, pi_.REACH_MAX_M * 1000],
        'constantes_mm': {'d1': pi_.D1 * 1000, 'L2': pi_.L2 * 1000, 'L3': pi_.L3 * 1000, 'd6': pi_.D6 * 1000, 'tcp': dh.TCP_Z_M * 1000},
        'delta_deg': math.degrees(pi_.DELTA), 'radial_muneca_mm': radial * 1000, 'brazos': brazos, 'ramas': filas,
        'elegida': None if sel is None else sel['rama'], 'motivo_elegida': motivo,
        'criterio': {'pesos': pi_.DEFAULT_WEIGHTS.tolist(), 'sigma_min': 1e-2, 'margen_deg': 5.0,
                     'texto': 'Filtros en orden: admisible (real, en límites, FK < 1 µm) → σ_min ≥ 0,01 → margen ≥ 5° a los topes; '
                              'entre las que pasan, menor ‖W(q − q_ref)‖ con W = diag(1, 1, 1, ½, ½, ½); desempate por mayor σ_min.'},
        'alcanzable': bool(rep.reachable), 'geometricamente_alcanzable': bool(rep.geometrically_reachable), 'veredicto': rep.verdict,
        'marcos_referencia_mm': _marcos(dh, ref)[0], 'tcp_pose_rpy': _pose(h, T_tcp),
        'pasos': [
            {'n': 1, 'titulo': 'De TCP a brida', 'texto': 'p_tool0 = p_TCP − 150 mm · z_TCP; la orientación no cambia.'},
            {'n': 2, 'titulo': 'Centro de muñeca', 'texto': 'p_wc = p_tool0 − d6 · z6 con d6 = 72 mm: el punto donde se cortan los ejes 4, 5 y 6 depende solo de q1, q2, q3.'},
            {'n': 3, 'titulo': 'θ1 (2 ramas)', 'texto': 'q1 = atan2(y_wc, x_wc) (brazo al frente) o + 180° (brazo atrás, con radio negativo).'},
            {'n': 4, 'titulo': 'θ2, θ3 (codo arriba / abajo)', 'texto': 'En el plano vertical del brazo, la ley de cosenos da cos(·) = (s² − L2² − L3²)/(2 L2 L3) con s la distancia hombro–muñeca; |cos| ≤ 1 decide si existe.'},
            {'n': 5, 'titulo': 'θ4, θ5, θ6 (muñeca)', 'texto': 'R³₆ = ⁰R₃ᵀ · R_objetivo = Rz(q4) Ry(−q5) Rz(q6+π): descomposición de Euler ZYZ con dos soluciones (q5 > 0 o q5 < 0).'}]}


def _pose_objetivo(h, p):
    vals = [numero(p.get(k), None, -5000, 5000, k) for k in ('x', 'y', 'z')]
    ang = [numero(p.get(k), 0.0, -3600, 3600, k) for k in ('r', 'p', 'yw')]
    if any(v is None for v in vals):
        raise ErrorApi('faltan x, y, z (mm) de la pose objetivo (o q= para usar la FK de una postura).')
    T = h['transforms'].pose_from_xyz_rpy_deg(vals[0] / 1000, vals[1] / 1000, vals[2] / 1000, *ang)
    return T, {'x': vals[0], 'y': vals[1], 'z': vals[2], 'roll': ang[0], 'pitch': ang[1], 'yaw': ang[2]}


def ik_peticion(p, estado):
    h = _h2()
    if p.get('q'):
        q = vec6(p.get('q'), None, 'q')
        T = h['dh'].forward_kinematics_tcp(np.deg2rad(q))
        ref = vec6(p.get('ref'), q, 'ref')
        objetivo = {**_pose(h, T), 'desde_q': q}
    else:
        T, objetivo = _pose_objetivo(h, p)
        ref = vec6(p.get('ref'), None, 'ref') or A.q_medida(estado) or [0.0] * 6
    clave = ('h2ik', tuple(round(float(v), 4) for v in T.ravel()), _clave_q(ref))
    return CACHE.obtener(clave, lambda: ik(T, ref, objetivo))


# ------------------------------------------------------------------ 3) Jacobiano

def _estado_banda(v, aviso, bloqueo, invertido=False):
    if invertido:                                  # κ: menor es mejor
        return 'ok' if v < aviso else ('aviso' if v < bloqueo else 'falla')
    return 'ok' if v >= aviso else ('aviso' if v >= bloqueo else 'falla')


def jacobiano(q):
    h = _h2()
    jac, dh = h['jacobian'], h['dh']
    qr = np.deg2rad(np.asarray(q, float))
    J = jac.geometric_jacobian(qr)
    Jn = jac.numerical_jacobian(qr)
    u, sig, vt = np.linalg.svd(J)
    smin = float(sig[-1])
    kappa = None if smin <= 0 else float(sig[0] / smin)
    rk = jac.rank_analysis(J)
    sm, u_min, v_min = jac.weakest_directions(J)
    est_s = _estado_banda(smin, SIGMA_AVISO, SIGMA_BLOQUEO)
    est_k = 'falla' if kappa is None else _estado_banda(kappa, KAPPA_AVISO, KAPPA_BLOQUEO, True)
    peor = 'falla' if 'falla' in (est_s, est_k) else ('aviso' if 'aviso' in (est_s, est_k) else 'ok')
    det = float(np.linalg.det(J))
    det_brazo = jac.arm_position_determinant(qr)
    frames = jac.joint_frames(qr)
    tcp = (frames[6] @ np.array([0.0, 0.0, dh.TCP_Z_M, 1.0]))[:3]
    cols = [{'junta': i + 1, 'z': frames[i][:3, 2].tolist(), 'origen_mm': (frames[i][:3, 3] * 1000).tolist(),
             'lineal': J[:3, i].tolist(), 'angular': J[3:, i].tolist()} for i in range(6)]
    nombres = ['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz']
    idx_u = int(np.argmax(np.abs(u_min)))
    return {'q_deg': list(q), 'J': J, 'J_num': Jn, 'dif_max': float(np.max(np.abs(J - Jn))), 'det': det, 'sigma': sig,
            'sigma_min': smin, 'sigma_max': float(sig[0]), 'kappa': kappa, 'estado_sigma': est_s, 'estado_kappa': est_k, 'estado': peor,
            'rango': rk.rank, 'singular': bool(rk.is_singular), 'tol_rango': rk.tolerance,
            'u_min': u_min, 'v_min': v_min, 'amplificacion': None if smin <= 0 else 1.0 / smin,
            'u_min_dominante': nombres[idx_u], 'nombres_twist': nombres,
            'det_brazo': det_brazo, 'sin_q5': math.sin(qr[4]), 'det_producto': abs(det_brazo * math.sin(qr[4])), 'abs_det': abs(det),
            'columnas': cols, 'tcp_mm': (tcp * 1000).tolist(),
            'bandas': {'sigma': [SIGMA_AVISO, SIGMA_BLOQUEO], 'kappa': [KAPPA_AVISO, KAPPA_BLOQUEO]}}


def barrido(q, eje, eje2=None, n=181):
    h = _h2()
    jac, dh = h['jacobian'], h['dh']
    lim = np.deg2rad(dh.JOINT_LIMITS_DEG)
    base = np.deg2rad(np.asarray(q, float))
    ks = eje - 1
    xs = np.linspace(lim[ks, 0], lim[ks, 1], n)
    smin, kap, det, sig = [], [], [], []
    for v in xs:
        qq = base.copy()
        qq[ks] = v
        J = jac.geometric_jacobian(qq)
        s = np.linalg.svd(J, compute_uv=False)
        smin.append(float(s[-1]))
        kap.append(None if s[-1] < 1e-12 else float(s[0] / s[-1]))
        det.append(float(np.linalg.det(J)))
        sig.append(s.tolist())
    # intervalos (en grados) con σ_min por debajo del aviso / del bloqueo
    def tramos(umbral):
        out, ini = [], None
        for v, s in zip(xs, smin):
            if s < umbral and ini is None:
                ini = v
            if s >= umbral and ini is not None:
                out.append([math.degrees(ini), math.degrees(v)])
                ini = None
        if ini is not None:
            out.append([math.degrees(ini), math.degrees(xs[-1])])
        return out
    res = {'eje': eje, 'q_deg': list(q), 'x_deg': np.rad2deg(xs), 'sigma_min': smin, 'kappa': kap, 'det': det, 'sigma': sig,
           'actual_deg': float(q[ks]), 'tramos_aviso': tramos(SIGMA_AVISO), 'tramos_bloqueo': tramos(SIGMA_BLOQUEO),
           'bandas': {'sigma': [SIGMA_AVISO, SIGMA_BLOQUEO], 'kappa': [KAPPA_AVISO, KAPPA_BLOQUEO]}}
    if eje2 and eje2 != eje:
        k2 = eje2 - 1
        m = 41
        a, b = np.linspace(lim[ks, 0], lim[ks, 1], m), np.linspace(lim[k2, 0], lim[k2, 1], m)
        Z = np.zeros((m, m))
        for i, vb in enumerate(b):
            for j, va in enumerate(a):
                qq = base.copy()
                qq[ks], qq[k2] = va, vb
                Z[i, j] = np.linalg.svd(jac.geometric_jacobian(qq), compute_uv=False)[-1]
        res['mapa'] = {'ejes': [eje, eje2], 'x_deg': np.rad2deg(a), 'y_deg': np.rad2deg(b), 'z': Z, 'actual_deg': [float(q[ks]), float(q[k2])]}
    return res


# ------------------------------------------------------------------ 4) LSPB

def lspb(q0, qf, vel_pct, muestras=240):
    h = _h2()
    ls, dh = h['lspb'], h['dh']
    q0r, qfr = np.deg2rad(np.asarray(q0, float)), np.deg2rad(np.asarray(qf, float))
    vmax, amax = ls.default_limits(float(vel_pct) / 100.0)
    tr = ls.plan_lspb(q0r, qfr, vmax, amax)
    chk = ls.check_trajectory(tr, vmax, amax)
    sin_mov = bool(np.max(np.abs(qfr - q0r)) == 0.0)
    tf, tb = float(tr.tf), float(tr.tb)
    ts = np.unique(np.concatenate([np.linspace(0.0, tf, muestras), [tb, tf - tb]]))
    q, qd, qdd = tr.sample_many(ts)
    d = np.abs(tr.displacement)
    V, a = tr.cruise_velocity, tr.blend_acceleration
    K, Dv = float(np.max(d / amax)), float(np.max(d / vmax))
    ratios_v, ratios_a = np.abs(V) / vmax, np.abs(a) / amax
    dom = int(np.argmax(np.maximum(d / vmax, d / amax)))
    ejes = [{'eje': i + 1, 'q0_deg': float(q0[i]), 'qf_deg': float(qf[i]), 'dq_deg': float(qf[i] - q0[i]),
             'V_deg_s': float(np.rad2deg(V[i])), 'a_deg_s2': float(np.rad2deg(a[i])), 'vmax_deg_s': float(np.rad2deg(vmax[i])),
             'amax_deg_s2': float(np.rad2deg(amax[i])), 'uso_v': float(ratios_v[i]), 'uso_a': float(ratios_a[i]),
             'dentro_limites_q': bool(dh.JOINT_LIMITS_DEG[i][0] <= qf[i] <= dh.JOINT_LIMITS_DEG[i][1])} for i in range(6)]
    return {'q0_deg': list(q0), 'qf_deg': list(qf), 'vel_pct': float(vel_pct), 'sin_movimiento': sin_mov, 'tb': tb, 'tf': tf, 't_crucero': tf - 2 * tb,
            'K': K, 'Dv': Dv, 'eje_dominante': dom + 1, 'regimen': 'velocidad' if abs((tf - tb) - Dv) < 1e-6 else 'aceleración',
            'ejes': ejes, 't': ts, 'q_deg': np.rad2deg(q), 'qd_deg_s': np.rad2deg(qd), 'qdd_deg_s2': np.rad2deg(qdd),
            'limites': {'vmax_deg_s': np.rad2deg(vmax), 'amax_deg_s2': np.rad2deg(amax), 'rampa_s': 0.25,
                        'texto': 'vmax = factor · velocidad máxima ABB por eje; amax = vmax / 0,25 s (supuesto de diseño declarado).'},
            'check': {'error_q_inicial': chk.start_position_error, 'error_q_final': chk.end_position_error, 'v_inicial': chk.start_velocity,
                      'v_final': chk.end_velocity, 'salto_q': chk.position_jump, 'salto_v': chk.velocity_jump,
                      'margen_v': float(np.rad2deg(chk.velocity_margin)), 'margen_a': float(np.rad2deg(chk.acceleration_margin)), 'paso': bool(chk.passed)}}


# ------------------------------------------------------------------ 5) dinámica

def dinamica(q, qd, qdd):
    h = _h2()
    dy, d1r = h['dynamics'], h['dynamics_1r']
    qr, qdr, qddr = (np.deg2rad(np.asarray(v, float)) for v in (q, qd, qdd))
    M = dy.mass_matrix(qr)
    C = dy.coriolis_vector(qr, qdr)
    G = dy.gravity_vector(qr)
    iner = M @ qddr
    tau = iner + C + G
    tau_ref = dy.inverse_dynamics(qr, qdr, qddr)
    eig = np.linalg.eigvalsh(M)
    # modelo 1R del hombro con las juntas 3-6 congeladas en la postura q
    m1 = d1r.shoulder_model(qr)
    ti, tg, tt = m1.torque_components(qr[1], qddr[1])
    e2 = np.zeros(6)
    e2[1] = qddr[1]
    tau2_solo_q2 = float(dy.inverse_dynamics(qr, np.zeros(6), e2)[1])
    lim = np.deg2rad(_h2()['dh'].JOINT_LIMITS_DEG[1])
    xs = np.linspace(lim[0], lim[1], 61)
    g_full, g_1r = [], []
    for v in xs:
        qq = qr.copy()
        qq[1] = v
        g_full.append(float(dy.gravity_vector(qq)[1]))
        g_1r.append(float(m1.torque_components(v, 0.0)[1]))
    eslabones = [{'eslabon': i + 1, 'masa_kg': l.mass_kg, 'com_m': list(l.com_m), 'inercia_diag': np.diag(l.inertia_kg_m2).tolist()}
                 for i, l in enumerate(dy.LINKS)]
    return {'q_deg': list(q), 'qd_deg_s': list(qd), 'qdd_deg_s2': list(qdd), 'M': M, 'coriolis': C, 'gravedad': G, 'inercia': iner, 'tau': tau,
            'tau_inverse_dynamics': tau_ref, 'M_simetrica': bool(np.allclose(M, M.T)), 'autovalores_M': eig, 'M_def_positiva': bool(eig[0] > 0),
            'pinza_kg': dy.GRIPPER_MASS_KG, 'eslabones': eslabones, 'g': dy.GRAVITY_M_S2,
            'modelo_1r': {'masa_kg': m1.mass_kg, 'lc_m': m1.lc_m, 'Ic_kg_m2': m1.inertia_com_kg_m2, 'J_kg_m2': m1.inertia_kg_m2, 'phi0_deg': math.degrees(m1.phi0_rad),
                          'theta_deg': math.degrees(float(m1.pendulum_angle(qr[1]))), 'tau_inercia': float(ti), 'tau_gravedad': float(tg), 'tau_total': float(tt),
                          'tau_max_gravedad': m1.max_gravity_torque, 'tau2_completo': float(tau[1]), 'tau2_completo_solo_q2': tau2_solo_q2,
                          'g2_completo': float(G[1]), 'dif_total': float(tt) - tau2_solo_q2,
                          'curva_q2_deg': np.rad2deg(xs), 'curva_g_completo': g_full, 'curva_g_1r': g_1r,
                          'ecuacion': 'τ = J θ̈ + m g l_c sin θ,  J = I_c + m l_c²,  θ = q2 + φ0'}}


# ------------------------------------------------------------------ LaTeX

def _latex_res(grupo, p, estado):
    if grupo not in A.GRUPOS:
        raise ErrorApi('grupo debe ser ' + ', '.join(A.GRUPOS))
    p2 = dict(p)
    if not p2.get('q') and p2.get('q0'):
        p2['q'] = p2['q0']
    q, _ = _q_o_medida(p2, estado)
    return A.matematica(grupo, q, A._extra_matematica(grupo, q, p2)), q


# ------------------------------------------------------------------ enrutado

def _json(obj):
    return A._json(obj)


def _json_cache(clave, fn):
    return _json(CACHE.obtener(clave, fn))


def responder(tablero, url):
    """(código, cuerpo bytes, tipo) de GET /api/hito2/...; nunca lanza."""
    u = urlparse(url)
    p = {k: v[0] for k, v in parse_qs(u.query).items()}
    ruta = u.path.rstrip('/')
    estado = A.estado_de(tablero)
    try:
        if ruta == '/api/hito2/info':
            return _json_cache(('h2info',), info)
        if ruta == '/api/hito2/fk':
            q, origen = _q_o_medida(p, estado)
            d = CACHE.obtener(('h2fk', _clave_q(q, 4)), lambda: fk(q))
            return _json({**d, 'origen_q': origen})
        if ruta == '/api/hito2/ik':
            return _json(ik_peticion(p, estado))
        if ruta == '/api/hito2/jacobiano':
            q, origen = _q_o_medida(p, estado)
            d = CACHE.obtener(('h2jac', _clave_q(q, 4)), lambda: jacobiano(q))
            return _json({**d, 'origen_q': origen})
        if ruta == '/api/hito2/barrido':
            q, origen = _q_o_medida(p, estado)
            eje = int(numero(p.get('eje'), 3, 1, 6, 'eje'))
            eje2 = int(numero(p.get('eje2'), 0, 0, 6, 'eje2'))
            n = int(numero(p.get('n'), 181, 21, 721, 'n'))
            d = CACHE.obtener(('h2bar', _clave_q(q, 2), eje, eje2, n), lambda: barrido(q, eje, eje2 or None, n))
            return _json({**d, 'origen_q': origen})
        if ruta == '/api/hito2/lspb':
            q0, origen = _q_o_medida(p, estado, 'q0')
            qf = vec6(p.get('qf'), None, 'qf') or [v + d for v, d in zip(q0, (30.0, -25.0, 20.0, 40.0, 25.0, -45.0))]
            vel = numero(p.get('vel'), 30.0, 1.0, 100.0, 'vel')
            d = CACHE.obtener(('h2lspb', _clave_q(q0), _clave_q(qf), round(vel, 2)), lambda: lspb(q0, qf, vel))
            return _json({**d, 'origen_q': origen})
        if ruta == '/api/hito2/dinamica':
            q, origen = _q_o_medida(p, estado)
            qd = vec6(p.get('qd'), [0.0] * 6, 'qd')
            qdd = vec6(p.get('qdd'), [0.0] * 6, 'qdd')
            d = CACHE.obtener(('h2din', _clave_q(q), _clave_q(qd), _clave_q(qdd)), lambda: dinamica(q, qd, qdd))
            return _json({**d, 'origen_q': origen})
        if ruta == '/api/hito2/latex':
            grupo = p.get('grupo', 'cinematica')
            res, q = _latex_res(grupo, p, estado)
            if p.get('i') in (None, ''):
                return _json({'grupo': grupo, 'q': q, 'latex_real': res.get('latex_real'),
                              'bloques': [{'i': i, 'titulo': b['titulo'], 'explicacion': b['explicacion']} for i, b in enumerate(res['bloques'])]})
            try:
                latex = res['bloques'][int(p['i'])]['latex']
            except (ValueError, IndexError):
                raise ErrorApi('bloque inexistente', 404)
            return 200, A.png_latex(latex, p.get('oscuro') in ('1', 'true')), 'image/png'
        raise ErrorApi('ruta /api/hito2 desconocida', 404)
    except ErrorApi as e:
        return e.codigo, json.dumps({'error': str(e)}, ensure_ascii=False).encode('utf-8'), 'application/json'
    except ValueError as e:
        return 400, json.dumps({'error': str(e)}, ensure_ascii=False).encode('utf-8'), 'application/json'
    except ImportError as e:
        return 503, json.dumps({'error': f'falta un módulo en este Python: {e}'}, ensure_ascii=False).encode('utf-8'), 'application/json'
    except Exception as e:                                  # un cálculo raro no debe tumbar el tablero
        return 500, json.dumps({'error': f'{type(e).__name__}: {e}'}, ensure_ascii=False).encode('utf-8'), 'application/json'
