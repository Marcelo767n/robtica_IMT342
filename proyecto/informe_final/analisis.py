#!/usr/bin/env python3
"""Cálculos y figuras del informe final, a partir de datos/ (ver extraer_datos.py) y de la cinemática propia de hito2/irb120.

Escribe figuras/*.pdf y datos/valores.tex. Uso: python3 analisis.py (numpy, matplotlib, pyyaml)."""
import csv
import sys
from collections import Counter, defaultdict
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker
import numpy as np
import yaml

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI.parent / 'hito2'))
from irb120 import dh, dynamics, jacobian, lspb, pieper     # noqa: E402

PUNTA = 0.168          # brida → puntas de los dedos (CAD)
SES = AQUI.parent / 'salidas' / 'vision' / 'sesion_cw'
AZUL, NARANJA, VERDE, GRIS = '#1f5a94', '#c8642b', '#3c8c5a', '#6b6b6b'
plt.rcParams.update({'font.family': 'serif', 'font.serif': ['STIXGeneral', 'DejaVu Serif'], 'mathtext.fontset': 'stix', 'font.size': 8,
                     'axes.spines.top': False, 'axes.spines.right': False, 'axes.linewidth': .6, 'lines.linewidth': 1.1,
                     'axes.grid': True, 'grid.color': '#e4e4e4', 'grid.linewidth': .5, 'legend.frameon': False, 'legend.fontsize': 7})
V = {}
COMA = matplotlib.ticker.FuncFormatter(lambda v, _: f'{v:g}'.replace('.', ','))


def coma(x, n):
    return f'{x:.{n}f}'.replace('.', '{,}')


def leer(nombre):
    with open(AQUI / 'datos' / nombre, newline='') as f:
        return list(csv.DictReader(f))


def fk(q_deg, largo=PUNTA):
    return dh.forward_kinematics(np.deg2rad(q_deg)) @ dh.tcp_transform(largo)


def jac(q_deg):
    """Jacobiano geométrico en las puntas de los dedos."""
    q = np.deg2rad(q_deg)
    J = jacobian.geometric_jacobian(q, 'wrist').copy()
    marcos = jacobian.joint_frames(q)
    p = fk(q_deg)[:3, 3]
    for i in range(6):
        z, o = marcos[i][:3, 2], marcos[i][:3, 3]
        J[:3, i], J[3:, i] = np.cross(z, p - o), z
    return J


def margen(q_deg):
    L = dh.JOINT_LIMITS_DEG
    return float(min((np.asarray(q_deg) - L[:, 0]).min(), (L[:, 1] - np.asarray(q_deg)).min()))


# ------------------------------------------------------------------ 1. llegada de las órdenes reales
def llegada():
    f = leer('ordenes.csv')
    obj = np.array([[float(r[f'obj{i}']) for i in range(1, 7)] for r in f])
    q = np.array([[float(r[f'q{i}']) for i in range(1, 7)] for r in f])
    e = np.abs(q - obj).max(1)
    d = np.array([np.linalg.norm(fk(a)[:3, 3] - fk(b)[:3, 3]) * 1000 for a, b in zip(q, obj)])
    V.update(NOrd=len(f), NReg=len({r['registro'] for r in f}), EqMed=coma(np.median(e), 3), EqPc=coma(np.percentile(e, 95), 3), EqMax=coma(e.max(), 3),
             EtMed=coma(np.median(d), 3), EtPc=coma(np.percentile(d, 95), 2), EtMax=coma(d.max(), 2))
    # ida y vuelta de la IK propia sobre los mismos objetivos
    ep, eq, sin = [], [], 0
    for a in obj:
        T = dh.forward_kinematics(np.deg2rad(a))
        c = [x for x in pieper.enumerate_candidates(T, np.deg2rad(a)) if x.within_limits]
        if not c:
            sin += 1
            continue
        m = min(c, key=lambda x: np.abs(np.array(x.q) - np.deg2rad(a)).max())
        eq.append(np.abs(np.rad2deg(m.q) - a).max())
        ep.append(max(np.linalg.norm(dh.forward_kinematics(x.q)[:3, 3] - T[:3, 3]) for x in c))
    V['PctMm'] = coma((d < ET).mean() * 100, 1)
    sing = np.abs(obj[:, 4]) < 1e-3
    print('IK sobre objetivos reales: sin rama', sin, 'ep máx', max(ep), 'eq máx (q5≠0)', max(x for x, s in zip(eq, sing) if not s), 'singulares', sing.sum())
    V.update(IkEp=f'{max(ep):.1e}'.replace('.', '{,}').replace('e-', r'\times10^{-').replace('{-0', '{-') + '}')
    fig, ax = plt.subplots(1, 2, figsize=(3.45, 1.65))
    for a, x, et, u in ((ax[0], e, 'error articular máx. [°]', EJ), (ax[1], d, 'error en las puntas [mm]', ET)):
        s = np.sort(x)
        a.plot(np.maximum(s, 1e-4), np.arange(1, len(s) + 1) / len(s) * 100, color=AZUL)
        a.set_xscale('log')
        a.axvline(u, color=NARANJA, lw=.9, ls='--')
        a.set_xlabel(et)
        a.set_ylim(0, 101)
        a.set_xlim(1e-3, 2)
    ax[0].set_ylabel('órdenes acumuladas [%]')
    ax[1].set_yticklabels([])
    ax[0].text(EJ * .85, 8, '0,5°', rotation=90, color=NARANJA, fontsize=7, ha='right')
    ax[1].text(ET * .85, 8, '1,5 mm', rotation=90, color=NARANJA, fontsize=7, ha='right')
    fig.tight_layout(pad=.3, w_pad=.8)
    fig.savefig(AQUI / 'figuras' / 'llegada.pdf')


EJ, ET = .5, 1.5


# ------------------------------------------------------------------ 2. ciclo real: ruta, manipulabilidad, límites, gravedad
ETAPAS = [('aprox', 'aproximar'), ('apartar', 'apartar'), ('bajar', 'bajar'), ('agarrar', 'cerrar y alzar'), ('recipiente', 'llevar'), ('salir', 'salir'), ('volver', 'volver')]
COL = dict(zip([e for e, _ in ETAPAS], ['#7a9cc0', '#c8642b', '#d9a441', '#8c4a7d', '#1f5a94', '#3c8c5a', '#9a9a9a']))


def ciclo():
    f = leer('ciclo_2026-12-16_0350.csv')
    Q = np.array([[float(r[f'q{i}']) for i in range(1, 7)] for r in f])
    et = [r['etapa'] for r in f]
    P = np.array([fk(q)[:3, 3] * 1000 for q in Q])
    fig = plt.figure(figsize=(3.45, 2.75))
    ax = fig.add_subplot(projection='3d', computed_zorder=False)
    for e, n in ETAPAS:
        i = [k for k, x in enumerate(et) if x == e]
        if i:
            i = [max(i[0] - 1, 0)] + i
            ax.plot(*P[i].T, color=COL[e], label=n, lw=1.5)
    for p, t, dxy in ((P[0], 'reposo', (-40, -70, 35)), (P[np.argmin(np.where(np.array(et) == 'recipiente', P[:, 2], 9e9))], 'recipiente', (-10, 0, -70)),
                      (P[np.argmin(np.where(np.array(et) == 'bajar', P[:, 2], 9e9))], 'agarre', (10, -150, -70))):
        ax.scatter(*p, color='k', s=9, zorder=5)
        ax.text(*(p + np.array(dxy)), t, fontsize=7)
    ax.scatter(0, 0, 0, marker='s', color=GRIS, s=18)
    ax.text(20, 10, 10, 'base', fontsize=7, color=GRIS)
    ax.set(xlabel='$x$ [mm]', ylabel='$y$ [mm]', zlabel='$z$ [mm]', zlim=(0, 700), xlim=(0, 600), ylim=(-520, 200))
    ax.set_box_aspect((600, 720, 600), zoom=.95)
    ax.view_init(24, -38)
    ax.tick_params(labelsize=6, pad=-2)
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.labelpad = -6
        a.pane.set_facecolor('#fafafa')
    ax.legend(loc='upper center', bbox_to_anchor=(.53, 1.0), ncol=4, fontsize=6.3, handlelength=1.1, columnspacing=.8)
    fig.subplots_adjust(.0, .05, .93, 1.0)
    fig.savefig(AQUI / 'figuras' / 'ruta_real.pdf')

    s = [np.linalg.svd(jac(q), compute_uv=False)[-1] for q in Q]
    m = [margen(q) for q in Q]
    g = np.array([dynamics.gravity_vector(np.deg2rad(q)) for q in Q])
    x = np.linspace(0, 100, len(Q))
    fig, ax = plt.subplots(3, 1, figsize=(3.45, 2.95), sharex=True)
    for a in ax:
        ini = 0
        for k in range(1, len(et) + 1):
            if k == len(et) or et[k] != et[ini]:
                a.axvspan(x[ini], x[min(k, len(x) - 1)], color=COL[et[ini]], alpha=.16, lw=0)
                ini = k
    ax[0].plot(x, s, color=AZUL)
    ax[0].axhline(.02, color=NARANJA, ls='--', lw=.9)
    ax[0].text(50, .024, 'umbral 0,02', color=NARANJA, fontsize=7, ha='center')
    ax[0].set_ylabel(r'$\sigma_{\min}(J)$')
    ax[0].set_ylim(0, max(s) * 1.1)
    ax[1].plot(x, m, color=AZUL)
    ax[1].axhline(10, color=NARANJA, ls='--', lw=.9)
    ax[1].text(50, 14, 'umbral 10°', color=NARANJA, fontsize=7, ha='center')
    ax[1].set_ylabel('margen [°]')
    ax[1].set_ylim(0, max(m) * 1.1)
    ax[2].plot(x, g[:, 1], color=AZUL, label=r'$g_2$ (hombro)')
    ax[2].plot(x, g[:, 2], color=VERDE, label=r'$g_3$ (codo)')
    ax[2].set_ylabel(r'$g(\mathbf{q})$ [N m]')
    ax[2].set_ylim(-15.5, -3.5)
    ax[2].legend(ncol=2, loc='upper center', bbox_to_anchor=(.5, 1.1))
    for a in ax:
        a.yaxis.set_major_formatter(COMA)
    ax[2].set_xlabel('avance del ciclo [% de las lecturas]')
    ax[2].set_xlim(0, 100)
    cen, ini = [], 0
    for k in range(1, len(et) + 1):
        if k == len(et) or et[k] != et[ini]:
            cen.append(((x[ini] + x[min(k, len(x) - 1)]) / 2, et[ini]))
            ini = k
    for c, e in cen:
        ax[0].text(c, ax[0].get_ylim()[1] * 1.04, dict(ETAPAS)[e].replace('cerrar y alzar', 'cerrar'), fontsize=5.8, ha='center', color=GRIS)
    fig.align_ylabels(ax)
    fig.tight_layout(pad=.3, h_pad=.5)
    fig.savefig(AQUI / 'figuras' / 'ciclo_indices.pdf')
    mueve = np.array([i for i, q in enumerate(Q) if np.abs(q).max() > 5])
    s = np.array(s)
    V.update(SigReposo=coma(s[0], 4), SigMin=coma(s[mueve].min(), 3), SigMax=coma(s.max(), 3), MarMin=coma(min(m), 0), GMax=coma(np.abs(g[:, 1]).max(), 1), GtMax=coma(np.abs(g[:, 2]).max(), 1),
             QcMin=coma(np.abs(Q[mueve, 4]).min(), 1))
    # σ_min en las etapas con la caja
    tr = [i for i, e in enumerate(et) if e in ('apartar', 'bajar', 'agarrar', 'recipiente')]
    V['SigCaja'] = coma(s[tr].min(), 3)
    ords = {}
    for r in f:
        ords[r['orden']] = np.array([float(r[f'obj{i}']) for i in range(1, 7)])
    L = [np.zeros(6)] + [np.deg2rad(v) for v in ords.values()]
    vm, am = lspb.default_limits(.25)
    tf = sum(lspb.plan_lspb(a, b, vm, am).tf for a, b in zip(L[:-1], L[1:]) if np.abs(a - b).max() > 1e-4)
    V.update(NOrdCiclo=len(ords), TLspb=coma(tf, 0))
    # ramas de Pieper en la postura real del agarre
    qa = next(v for k, v in ords.items() if next(r for r in f if r['orden'] == k)['etapa'] == 'agarrar')
    qa = [ords[r['orden']] for r in f if r['etapa'] == 'bajar'][-1]
    T = dh.forward_kinematics(np.deg2rad(qa))
    c = pieper.enumerate_candidates(T, np.deg2rad(qa))
    with open(AQUI / 'datos' / 'tabla_ramas.tex', 'w') as s_:
        for x in c:
            q = np.rad2deg(x.q if x.q else x.q_raw) if x.real else [np.nan] * 6
            est = ('usada' if x.q and np.abs(q - qa).max() < .05 else 'admisible') if x.within_limits else ('no real' if not x.real else 'límite J' + ','.join(map(str, x.out_of_limits)))
            fila = ' & '.join([str(x.branch), *(('$' + coma(v, 1) + '$') if np.isfinite(v) else '--' for v in q), est])
            s_.write((r'\rowcolor{blue!8} ' if est == 'usada' else '') + fila + r'\\' + '\n')
    p = fk(qa)[:3, 3] * 1000
    V.update(NReales=sum(x.real for x in c), NAdm=sum(x.within_limits for x in c), PAgarre=f'({coma(p[0], 1)};\\ {coma(p[1], 1)};\\ {coma(p[2], 1)})',
             SigAgarre=coma(np.linalg.svd(jac(qa), compute_uv=False)[-1], 3))


# ------------------------------------------------------------------ 3. alcance según la inclinación de la pinza
def alcance():
    S, i = np.array([0, 0, .290]), np.linspace(0, 90, 181)
    xy = np.array([.53, .142])
    r = xy / np.linalg.norm(xy)

    def D(g, z):
        n = np.array([np.sin(np.deg2rad(g)) * r[0], np.sin(np.deg2rad(g)) * r[1], -np.cos(np.deg2rad(g))])
        return np.linalg.norm(np.array([*xy, z]) - (PUNTA + .072) * n - S) * 1000
    fig, a = plt.subplots(figsize=(3.45, 1.75))
    for z, c, t in ((.455, AZUL, '60 mm sobre la tapa'), (.348, VERDE, 'en el agarre')):
        a.plot(i, [D(g, z) for g in i], color=c, label=t)
    a.axhline(pieper.REACH_MAX_M * 1000, color=NARANJA, ls='--', lw=.9)
    a.text(72, pieper.REACH_MAX_M * 1000 + 8, r'alcance $L_2+L_3=580$ mm', color=NARANJA, fontsize=7, ha='right')
    a.axvline(75, color=GRIS, lw=.8, ls=':')
    a.text(76, 650, 'usada:\n75°', fontsize=7, color=GRIS)
    a.set(xlabel='inclinación de la pinza desde la vertical [°]', ylabel=r'$D$ [mm]', xlim=(0, 90))
    a.legend(loc='lower left')
    fig.tight_layout(pad=.3)
    fig.savefig(AQUI / 'figuras' / 'alcance.pdf')
    lim = next(g for g in i if D(g, .455) <= pieper.REACH_MAX_M * 1000)
    V.update(DVert=coma(D(0, .455), 0), DVertAg=coma(D(0, .348), 0), DC=coma(D(75, .455), 0), RMax=coma(pieper.REACH_MAX_M * 1000, 0), IncMin=coma(lim, 0))


# ------------------------------------------------------------------ 4. homografía propia DLT + SVD frente a la de la celda
def dlt(uv, xy):
    """Homografía píxel → plano por DLT normalizado: A h = 0, h = último vector singular derecho."""
    def norma(p):
        c = p.mean(0)
        k = np.sqrt(2) / np.linalg.norm(p - c, axis=1).mean()
        return np.array([[k, 0, -k * c[0]], [0, k, -k * c[1]], [0, 0, 1]])
    Tu, Tx = norma(uv), norma(xy)
    h = lambda T, p: (T @ np.c_[p, np.ones(len(p))].T).T
    A = []
    for (u, v, _), (x, y, _) in zip(h(Tu, uv), h(Tx, xy)):
        A += [[-u, -v, -1, 0, 0, 0, u * x, v * x, x], [0, 0, 0, -u, -v, -1, u * y, v * y, y]]
    s = np.linalg.svd(np.array(A))
    H = np.linalg.inv(Tx) @ s[2][-1].reshape(3, 3) @ Tu
    return H / H[2, 2]


def homografia():
    cam = yaml.safe_load((SES / 'camara_robot.yaml').read_text())
    cal = yaml.safe_load((SES / 'cinta_base.yaml').read_text())
    K, rv, t, k1 = np.array(cam['K']), np.array(cam['rvec'], float).ravel(), np.array(cam['tvec'], float).ravel(), np.ravel(cam['dist'])[0]
    th = np.linalg.norm(rv)
    k = rv / th
    W = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + np.sin(th) * W + (1 - np.cos(th)) * W @ W
    xy = np.array([[x, y] for x in np.linspace(478, 652, 8) for y in np.linspace(90, 165, 6)])
    c = (R @ np.c_[xy, np.full(len(xy), cal['z_cinta_mm'])].T).T + t
    n = c[:, :2] / c[:, 2:]
    n = n * (1 + k1 * (n ** 2).sum(1))[:, None]
    uv = n * K[0, 0] + K[:2, 2]
    H = dlt(uv, xy)
    ap = lambda H, p: (lambda q: q[:, :2] / q[:, 2:])((H @ np.c_[p, np.ones(len(p))].T).T)
    d_modelo = np.linalg.norm(ap(H, uv) - xy, axis=1)
    d_celda = np.linalg.norm(ap(H, uv) - ap(np.array(cal['H']), uv), axis=1)
    e = cal['errores']
    V.update(DltModelo=coma(d_modelo.max(), 2), DltCelda=coma(d_celda.max(), 2), Foc=coma(K[0, 0], 1), Kuno=coma(k1, 3), RmsCam=coma(cam['rms_px'], 2),
             AjMed=coma(e['ajuste_mm_medio'], 2), AjMax=coma(e['ajuste_mm_max'], 2), ReMed=coma(e['reserva_mm_medio'], 2), ReMax=coma(e['reserva_mm_max'], 2))
    print('DLT', d_modelo.max(), d_celda.max(), '|RtR-I|', np.abs(R.T @ R - np.eye(3)).max())


# ------------------------------------------------------------------ 5. cajas y tiempos
def cajas():
    f = leer('cajas.csv')
    n = [r for r in f if r['color'] == 'negro']
    ok = [r for r in n if r['desenlace'] == 'en el recipiente']
    t = [int(r['soltada_s']) for r in ok]
    c = [float(r['centrado_mm']) for r in n if r['centrado_mm']]
    print(Counter(r['color'] for r in f), [(r['registro'], r['desenlace'][:60]) for r in n])
    V.update(NNegras=len(n), NOk=len(ok), TMin=min(t), TMax=max(t), NCent=len(c), CentMax=coma(max(c), 2), NBlancas=sum(r['color'] == 'blanco' for r in f),
             NNoSeg=sum(r['color'] == 'no_seguro' for r in f))
    s = defaultdict(list)
    for r in leer('etapas.csv'):
        s[r['velocidad'], r['etapa']].append(float(r['segundos']))
    filas = [('aprox', 'Aproximar (60 mm sobre la tapa)'), ('centrado', 'Centrar con la cámara'), ('apartar', 'Apartar del pistón'), ('bajar', 'Bajar al agarre'), ('agarrar', 'Cerrar y alzar'),
             ('recipiente', 'Llevar al recipiente'), ('soltar', 'Soltar'), ('salir', 'Salir del recipiente'), ('volver', 'Volver al reposo')]
    tot = [0, 0]
    with open(AQUI / 'datos' / 'tabla_tiempos.tex', 'w') as o:
        for k, n_ in filas:
            a, b = s.get(('15/30/5', k)), s.get(('30/70/10', k))
            tot[0] += np.mean(a) if a else 0
            tot[1] += np.mean(b) if b else 0
            o.write(f"{n_} & {coma(np.mean(a), 1) if a else '--'} & {coma(np.mean(b), 0) if b else '--'}\\\\\n")
        o.write(f"\\midrule Total en movimiento y fotos & {coma(tot[0], 1)} & {coma(tot[1], 0)}\\\\\n")
    V.update(TLento=coma(tot[0], 0), TRapido=coma(tot[1], 0))


# ------------------------------------------------------------------ 6. LSPB del movimiento de prueba (Hito 2)
def perfil():
    qf = np.deg2rad([14.04, 22.67, -15.70, 0., 83.03, 14.04])
    vm, am = lspb.default_limits(.25)
    tr = lspb.plan_lspb(np.zeros(6), qf, vm, am)
    tb, tf = tr.tb, tr.tf
    t = np.linspace(0, tf, 600)
    fig, ax = plt.subplots(1, 3, figsize=(3.45, 1.55))
    for j, col in ((4, AZUL), (1, NARANJA), (2, VERDE)):
        D = np.rad2deg(qf[j])
        v = D / (tf - tb)
        a = v / tb
        dd = np.where(t < tb, a, np.where(t > tf - tb, -a, 0))
        d = np.where(t < tb, a * t, np.where(t > tf - tb, a * (tf - t), v))
        q = np.where(t < tb, a * t ** 2 / 2, np.where(t > tf - tb, D - a * (tf - t) ** 2 / 2, v * (t - tb / 2)))
        for k, y in enumerate((q, d, dd)):
            ax[k].plot(t, y, color=col, label=f'$q_{j + 1}$')
    for k, n in enumerate((r'$q$ [°]', r'$\dot q$ [°/s]', r'$\ddot q$ [°/s²]')):
        ax[k].set_title(n, fontsize=8, pad=3)
        ax[k].set(xlim=(0, tf), xticks=[0, .5, 1])
        ax[k].set_xlabel('$t$ [s]', labelpad=1)
        ax[k].xaxis.set_major_formatter(COMA)
        ax[k].tick_params(labelsize=7, pad=1.5)
        for z in ((0, tb), (tf - tb, tf)):
            ax[k].axvspan(*z, color='#1f5a94', alpha=.09, lw=0)
    ax[0].legend(loc='upper left', handlelength=1, borderpad=0)
    fig.tight_layout(pad=.3, w_pad=.5)
    fig.savefig(AQUI / 'figuras' / 'lspb.pdf')
    print('LSPB tf', tf, 'tb', tb)


if __name__ == '__main__':
    (AQUI / 'figuras').mkdir(exist_ok=True)
    for f in (llegada, ciclo, alcance, homografia, cajas, perfil):
        f()
    with open(AQUI / 'datos' / 'valores.tex', 'w') as s:
        s.write('% Generado por analisis.py: no editar a mano\n')
        for k, v in V.items():
            s.write(f'\\newcommand{{\\{k}}}{{{v}}}\n')
    print((AQUI / 'datos' / 'valores.tex').read_text())
