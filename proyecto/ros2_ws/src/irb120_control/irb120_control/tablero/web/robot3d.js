/* Gemelo digital 3D en canvas 2D propio (sin librerías). Metros en base_link; la escena fija llega en mm por /mesa.

   Render: todo lo sólido son mallas de caras planas (robot IRB 120 con su pinza SMC MHZ2-20S, mesa, bastidor, cintas, soporte
   y cámara, cubo). Cada cara visible se ordena por profundidad (algoritmo del pintor POR CARA, no por objeto), se ilumina con
   Lambert (una luz fija + luz ambiente) y se pinta con trazo del mismo color para cerrar costuras. La imagen de la cámara se
   proyecta sobre la cinta (malla de mesa.py) en una capa auxiliar que se reutiliza mientras no cambie la vista ni la imagen.

   Los eslabones usan el DH del proyecto (mesa.robot.dh, Hito 2) encadenado en el navegador a partir de los ángulos q_deg.
   Estado que lee `fijar(est)`: est.robot {q_deg, pinza{leida|pedida}, puntos, plan?}, est.camara {pose, decision, agarre}.
   `robot.plan` (opcional): lista de puntos [x, y, z] del plan de retiro (en mm si algún valor pasa de 5, si no en m). */
(function () {
  'use strict';
  const rad = (g) => g * Math.PI / 180;
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = (a) => { const n = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
  const mm = (p) => [p[0] / 1000, p[1] / 1000, p[2] / 1000];
  const LUZ = norm([-0.45, -0.35, 0.82]);            // hacia la luz (fija en el mundo)
  const COLOR_DECISION = { negro: '#2a2a2c', blanco: '#f1efe7', no_seguro: '#a8743a' };
  const ID3 = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const DH0 = [[0.290, 0, -Math.PI / 2, 0], [0, 0.270, 0, -Math.PI / 2], [0, 0.070, -Math.PI / 2, 0], [0.302, 0, Math.PI / 2, 0],
    [0, 0, -Math.PI / 2, 0], [0.072, 0, 0, Math.PI]];
  const PUNTA0 = 0.168;
  // colores de los eslabones: gris claro ABB, juntas gris oscuro, pinza plateada con puntas azules
  const C = { claro: '#e6e6e3', osc: '#4d4f54', med: '#8b8d92', plata: '#c4c8ce', negro: '#2b2d31', dedo: '#3b3e44', azul: '#1f6fe0' };

  function hex(c) { const n = parseInt(c.slice(1), 16); return [n >> 16 & 255, n >> 8 & 255, n & 255]; }
  function sombrear(c, k, a) {
    const [r, g, b] = hex(c);
    const f = (v) => Math.max(0, Math.min(255, Math.round(v * k)));
    return a === undefined ? `rgb(${f(r)},${f(g)},${f(b)})` : `rgba(${f(r)},${f(g)},${f(b)},${a})`;
  }
  function variable(nombre, defecto) {
    const v = getComputedStyle(document.documentElement).getPropertyValue(nombre).trim();
    return /^#[0-9a-f]{6}$/i.test(v) ? v : defecto;
  }

  /* ---------- paleta con niveles de sombreado precalculados ---------- */
  const PAL = [], PAL_IDX = {};
  const NIV = 40;                                    // k/32 de brillo: 0..1.25
  function color(h) {
    if (PAL_IDX[h] === undefined) { PAL_IDX[h] = PAL.length; PAL.push({ rgb: hex(h), s: new Array(NIV + 1) }); }
    return PAL_IDX[h];
  }
  function tono(ci, k) {
    const p = PAL[ci];
    return p.s[k] || (p.s[k] = sombrear('#' + p.rgb.map((v) => v.toString(16).padStart(2, '0')).join(''), k / 32));
  }

  /* ---------- matrices 4x4 (fila mayor) ---------- */
  function mDH(q, p) {
    const th = q + p[3], ct = Math.cos(th), st = Math.sin(th), ca = Math.cos(p[2]), sa = Math.sin(p[2]);
    return [ct, -st * ca, st * sa, p[1] * ct, st, ct * ca, -ct * sa, p[1] * st, 0, sa, ca, p[0], 0, 0, 0, 1];
  }
  function mMul(a, b) {
    const o = new Array(16);
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) o[i * 4 + j] = a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] + a[i * 4 + 2] * b[8 + j] + a[i * 4 + 3] * b[12 + j];
    return o;
  }
  function mInv(m) {                                 // rígida
    const o = [m[0], m[4], m[8], 0, m[1], m[5], m[9], 0, m[2], m[6], m[10], 0, 0, 0, 0, 1];
    o[3] = -(o[0] * m[3] + o[1] * m[7] + o[2] * m[11]); o[7] = -(o[4] * m[3] + o[5] * m[7] + o[6] * m[11]); o[11] = -(o[8] * m[3] + o[9] * m[7] + o[10] * m[11]);
    return o;
  }
  const mTras = (x, y, z) => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
  function mPunto(m, p) { return [m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3], m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7], m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]]; }
  function mVec(m, p) { return [m[0] * p[0] + m[1] * p[1] + m[2] * p[2], m[4] * p[0] + m[5] * p[1] + m[6] * p[2], m[8] * p[0] + m[9] * p[1] + m[10] * p[2]]; }
  function marcos(q, dh) {
    let T = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]; const f = [];
    for (let i = 0; i < 6; i++) { T = mMul(T, mDH(q[i], dh[i])); f.push(T); }
    return f;
  }

  /* ---------- mallas ---------- */
  class Malla {
    constructor() { this.v = []; this.f = []; }
    cara(pts, col, n, borde) {
      const idx = pts.map((p) => { this.v.push(p[0], p[1], p[2]); return this.v.length / 3 - 1; });
      if (!n) {                                      // Newell
        n = [0, 0, 0];
        for (let i = 0; i < pts.length; i++) { const a = pts[i], b = pts[(i + 1) % pts.length]; n[0] += (a[1] - b[1]) * (a[2] + b[2]); n[1] += (a[2] - b[2]) * (a[0] + b[0]); n[2] += (a[0] - b[0]) * (a[1] + b[1]); }
        n = norm(n);
      }
      this.f.push({ v: idx, n, c: color(col), b: borde || null });
    }
    caja(c, ax, h, col, div, filtro, sinCara) {
      for (let a = 0; a < 3; a++) for (const s of [-1, 1]) {
        if (sinCara && sinCara(a, s)) continue;
        const b = (a + 1) % 3, w = (a + 2) % 3, nb = div ? Math.max(1, Math.ceil(2 * h[b] / div)) : 1, nw = div ? Math.max(1, Math.ceil(2 * h[w] / div)) : 1;
        const base = add(c, mul(ax[a], s * h[a])), n = mul(ax[a], s);
        for (let i = 0; i < nb; i++) for (let j = 0; j < nw; j++) {
          const p = (u, v) => add(base, add(mul(ax[b], -h[b] + 2 * h[b] * (i + u) / nb), mul(ax[w], -h[w] + 2 * h[w] * (j + v) / nw)));
          const cell = [p(0, 0), p(1, 0), p(1, 1), p(0, 1)];
          if (filtro && filtro(mul(cell.reduce((x, y) => add(x, y), [0, 0, 0]), 0.25), a, s, cell)) continue;
          this.cara(cell, col, n);
        }
      }
    }
    hex(v8, col) {                                   // ocho vértices con el orden de bits x(1) y(2) z(4)
      const cen = mul(v8.reduce((x, y) => add(x, y), [0, 0, 0]), 1 / 8);
      for (const q of [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]) {
        const pts = q.map((i) => v8[i]), cc = mul(pts.reduce((x, y) => add(x, y), [0, 0, 0]), 0.25);
        let n = norm(cross(sub(pts[1], pts[0]), sub(pts[2], pts[0])));
        if (dot(n, sub(cc, cen)) < 0) n = mul(n, -1);
        this.cara(pts, col, n);
      }
    }
    cil(p0, p1, r0, r1, col, seg, tapas) {
      const eje = norm(sub(p1, p0)), ref = Math.abs(eje[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
      const u = norm(cross(eje, ref)), w = cross(eje, u); seg = seg || 20;
      const A = [], B = [];
      for (let i = 0; i < seg; i++) {
        const t = 2 * Math.PI * i / seg, d = add(mul(u, Math.cos(t)), mul(w, Math.sin(t)));
        A.push(add(p0, mul(d, r0))); B.push(add(p1, mul(d, r1)));
      }
      for (let i = 0; i < seg; i++) {
        const j = (i + 1) % seg, t = 2 * Math.PI * (i + 0.5) / seg, d = add(mul(u, Math.cos(t)), mul(w, Math.sin(t)));
        const n = norm(add(d, mul(eje, (r0 - r1) / (Math.hypot(...sub(p1, p0)) || 1))));
        this.cara([A[i], A[j], B[j], B[i]], col, n);
      }
      if (tapas !== false) { this.cara(A.slice().reverse(), col, mul(eje, -1)); this.cara(B, col, eje); }
    }
    construir(inv) {                                 // → parte en las coordenadas locales del eslabón
      const nv = this.v.length / 3, v = new Float64Array(nv * 3);
      for (let i = 0; i < nv; i++) {
        const p = inv ? mPunto(inv, [this.v[i * 3], this.v[i * 3 + 1], this.v[i * 3 + 2]]) : [this.v[i * 3], this.v[i * 3 + 1], this.v[i * 3 + 2]];
        v[i * 3] = p[0]; v[i * 3 + 1] = p[1]; v[i * 3 + 2] = p[2];
      }
      const f = this.f.map((q) => ({ v: Int32Array.from(q.v), n: inv ? mVec(inv, q.n) : q.n, c: q.c, b: q.b }));
      return { nv, v, f };
    }
  }

  /* ---------- reserva de caras ordenables ---------- */
  class Reserva {
    constructor() { this.n = 0; this.cara = []; this.off = []; this.z = []; this.k = []; this.cb = []; }
    reiniciar() { this.n = 0; }
    cara_(f, off, z, k) { const i = this.n++; this.cara[i] = f; this.off[i] = off; this.z[i] = z; this.k[i] = k; this.cb[i] = null; }
    item(z, fn) { const i = this.n++; this.cara[i] = null; this.z[i] = z; this.cb[i] = fn; }
    pintar(ctx, buf) {
      const idx = new Array(this.n); for (let i = 0; i < this.n; i++) idx[i] = i;
      const z = this.z; idx.sort((a, b) => z[b] - z[a]);
      ctx.lineJoin = 'round'; ctx.lineWidth = 0.8;
      for (const i of idx) {
        const f = this.cara[i];
        if (!f) { this.cb[i](); continue; }
        const o = this.off[i], v = f.v, s = tono(f.c, this.k[i]);
        ctx.beginPath(); ctx.moveTo(buf[(o + v[0]) * 2], buf[(o + v[0]) * 2 + 1]);
        for (let j = 1; j < v.length; j++) ctx.lineTo(buf[(o + v[j]) * 2], buf[(o + v[j]) * 2 + 1]);
        ctx.closePath(); ctx.fillStyle = s; ctx.fill();
        ctx.strokeStyle = f.b ? f.b : s; ctx.stroke();
      }
    }
  }

  function casco(pts) {                              // envolvente convexa 2D (Andrew)
    const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    if (p.length < 3) return p;
    const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], up = [];
    for (const q of p) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
    for (let i = p.length - 1; i >= 0; i--) { const q = p[i]; while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], q) <= 0) up.pop(); up.push(q); }
    lo.pop(); up.pop(); return lo.concat(up);
  }
  function dentro(poli, x, y) {
    let r = false;
    for (let i = 0, j = poli.length - 1; i < poli.length; j = i++) {
      if ((poli[i][1] > y) !== (poli[j][1] > y) && x < (poli[j][0] - poli[i][0]) * (y - poli[i][1]) / (poli[j][1] - poli[i][1]) + poli[i][0]) r = !r;
    }
    return r;
  }

  /* ---------- el robot ---------- */
  function construirRobot(dh) {
    const T0 = marcos([0, 0, 0, 0, 0, 0], dh), inv = T0.map(mInv);
    const partes = {}, M = () => new Malla();
    let m = M();                                     // base fija (marco del mundo)
    m.caja([0, 0, 0.006], ID3, [0.095, 0.095, 0.006], C.osc, 0);
    m.cil([0, 0, 0.012], [0, 0, 0.108], 0.078, 0.072, C.claro, 28);
    m.cil([0, 0, 0.108], [0, 0, 0.122], 0.081, 0.081, C.osc, 28);
    m.caja([-0.072, 0, 0.06], ID3, [0.018, 0.04, 0.03], C.med, 0);
    partes.base = m.construir(null);
    m = M();                                         // J1: columna y hombro
    m.cil([0, 0, 0.122], [0, 0, 0.2], 0.07, 0.068, C.claro, 28);
    m.caja([0, 0, 0.206], ID3, [0.058, 0.064, 0.084], C.claro, 0);
    m.caja([-0.078, 0, 0.2], ID3, [0.024, 0.05, 0.062], C.claro, 0);
    m.cil([0, -0.072, 0.29], [0, 0.072, 0.29], 0.064, 0.064, C.claro, 28);
    m.cil([0, 0.072, 0.29], [0, 0.082, 0.29], 0.046, 0.046, C.osc, 24);
    m.cil([0, -0.072, 0.29], [0, -0.082, 0.29], 0.046, 0.046, C.osc, 24);
    partes.p1 = m.construir(inv[0]);
    m = M();                                         // J2: brazo superior y carcasa del codo
    const sec = (z) => { const k = (z - 0.29) / 0.27, hx = 0.05 - 0.01 * k, hy = 0.052 - 0.007 * k; return [hx, hy]; };
    const v8 = []; for (let i = 0; i < 8; i++) { const z = i & 4 ? 0.56 : 0.29, [hx, hy] = sec(z); v8.push([(i & 1 ? 1 : -1) * hx, (i & 2 ? 1 : -1) * hy, z]); }
    m.hex(v8, C.claro);
    m.caja([0.046, 0, 0.42], ID3, [0.012, 0.034, 0.08], C.claro, 0);
    m.cil([0, -0.054, 0.56], [0, 0.054, 0.56], 0.052, 0.052, C.claro, 28);
    m.cil([0, 0.054, 0.56], [0, 0.062, 0.56], 0.036, 0.036, C.osc, 24);
    m.cil([0, -0.054, 0.56], [0, -0.062, 0.56], 0.036, 0.036, C.osc, 24);
    partes.p2 = m.construir(inv[1]);
    m = M();                                         // J3: carcasa del antebrazo
    m.cil([0.004, 0, 0.56], [0.17, 0, 0.56], 0.05, 0.046, C.claro, 28);
    m.caja([0.09, 0, 0.605], ID3, [0.05, 0.03, 0.022], C.claro, 0);
    m.cil([0.17, 0, 0.56], [0.182, 0, 0.56], 0.05, 0.05, C.osc, 28);
    partes.p3 = m.construir(inv[2]);
    m = M();                                         // J4: antebrazo distal y horquilla de la muñeca
    m.cil([0.182, 0, 0.56], [0.336, 0, 0.56], 0.043, 0.034, C.claro, 28);
    m.caja([0.372, 0.047, 0.56], ID3, [0.038, 0.007, 0.038], C.osc, 0);
    m.caja([0.372, -0.047, 0.56], ID3, [0.038, 0.007, 0.038], C.osc, 0);
    m.caja([0.352, 0, 0.56], ID3, [0.016, 0.042, 0.034], C.med, 0);
    partes.p4 = m.construir(inv[3]);
    m = M();                                         // J5: muñeca
    m.cil([0.372, -0.04, 0.56], [0.372, 0.04, 0.56], 0.04, 0.04, C.claro, 28);
    m.cil([0.372, 0, 0.56], [0.42, 0, 0.56], 0.036, 0.03, C.claro, 24);
    partes.p5 = m.construir(inv[4]);
    m = M();                                         // J6: brida (en coordenadas de la herramienta, z hacia afuera)
    m.cil([0, 0, -0.026], [0, 0, -0.004], 0.03, 0.03, C.claro, 24);
    m.cil([0, 0, -0.004], [0, 0, 0.004], 0.034, 0.034, C.osc, 24);
    m.cil([0, 0, 0.004], [0, 0, 0.012], 0.031, 0.031, C.negro, 24);
    m.caja([0, 0, 0.039], ID3, [0.027, 0.0185, 0.027], C.plata, 0);              // cuerpo MHZ2-20S
    m.caja([0, 0, 0.0675], ID3, [0.026, 0.0175, 0.0025], C.negro, 0);
    m.cil([0.0, 0.0185, 0.03], [0.0, 0.027, 0.03], 0.0045, 0.0045, C.azul, 10);   // racor de aire
    partes.p6 = m.construir(null);
    m = M();                                         // un dedo (se instancia dos veces, desplazado en x de la herramienta)
    m.caja([0, 0, 0.111], ID3, [0.006, 0.0125, 0.0425], C.dedo, 0);
    m.caja([0, 0, 0.1605], ID3, [0.0065, 0.0135, 0.0075], C.azul, 0);            // punta azul de 15 mm
    partes.dedo = m.construir(null);
    return partes;
  }

  /* ================================================================ */
  class Gemelo {
    constructor(canvas) {
      this.cv = canvas; this.ctx = canvas.getContext('2d');
      this.capa = document.createElement('canvas'); this.cctx = this.capa.getContext('2d');          // imagen de la cámara proyectada
      this.cap2 = document.createElement('canvas'); this.c2ctx = this.cap2.getContext('2d');          // sombras y recuadro sobre la cinta
      this.vista0 = { yaw: rad(-62), pitch: rad(28), dist: 2.4, objetivo: [0.5, 0.05, 0.35], roll: 0 };
      this.vista = this._copia(this.vista0); this.auto = true; this.anim = null;
      this.capas = { camara: true, frustum: true, aruco: true, estela: true, mesa: true, rotulos: true, cubo: true, agarre: true };
      this.dh = DH0; this.partes = construirRobot(this.dh);
      this.mesa = null; this.tex = null; this.estatico = null; this.camaraCaja = null;
      this.q = null; this.qObj = null; this.pinza = 0; this.pinzaObj = 0; this.cerrada = false;
      this.cubo = null; this.agarre = null; this.estela = []; this.plan = null; this.marcos = null; this.tras = 0;
      this.t0 = performance.now(); this.colores = null; this.cuadros = 0; this.sucio = true; this.capaSucia = true;
      this.activo = true; this.fps = 0; this.msCuadro = 0; this.arrastrando = false;
      this.pool0 = new Reserva(); this.pool1 = new Reserva(); this.buf = new Float32Array(2 * 24000); this.sc = new Float64Array(3 * 6000);
      this._clave = ''; this._eventos(); this._ajustar();
      if (window.ResizeObserver) new ResizeObserver(() => this._ajustar()).observe(canvas);
      this._bucle();
    }
    _copia(v) { return Object.assign({}, v, { objetivo: v.objetivo.slice() }); }

    /* ---------- datos ---------- */
    fijarMesa(m) {
      if (!m || m.error) { this.mesa = null; this.estatico = null; this.sucio = this.capaSucia = true; return; }
      const v = m.malla.vertices;
      this.mesa = {
        cols: m.malla.columnas, filas: m.malla.filas, res: m.malla.resolucion_px,
        vert: v.map((q) => ({ p: mm(q), u: q[3], v: q[4] })),
        huella: m.huella_mm.map(mm), recuadro: (m.recuadro_mm || []).map(mm), camara: mm(m.camara_mm),
        aruco: (m.aruco || []).map((a) => ({ id: a.id, c: a.esquinas_mm.map(mm) })), zCinta: m.z_cinta_mm / 1000,
        cubo: (m.cubo_mm || 50) / 1000, ejes: m.camara_ejes || null, est: m.estructura || null,
      };
      if (m.robot && m.robot.dh && m.robot.dh.length === 6) { this.dh = m.robot.dh; this.partes = construirRobot(this.dh); }
      this._construirEstatico(); this.auto = true; this.restablecer(true);
      this.sucio = this.capaSucia = true;
    }
    fijarTextura(img) { this.tex = img; this.capaSucia = this.sucio = true; }
    _construirEstatico() {
      const m = this.mesa, ex = m.est, E = { cajas0: [], cajas1: [], cil: [], camara: null, cintas: [], interes: [] };
      this.estatico = E;
      if (ex) {
        for (const c of ex.cajas) {
          const ejes = c.ejes.map((e) => norm([e[0], e[1], e[2]])), h = c.semi_mm.map((s) => s / 1000), cen = mm(c.centro_mm);
          const mal = new Malla(), polHuella = m.huella.map((q) => [q[0], q[1]]);
          if (c.cinta) {                             // la cara superior se omite donde la tapa la imagen de la cámara
                        mal.caja(cen, ejes, h, c.color, 0.05, (cc, a, s, cell) => a === 2 && s === 1 && cell.every((p) => dentro(polHuella, p[0], p[1])), null);
            E.cintas.push({ id: c.id, nombre: c.nombre, centro: cen, h, ejes });
          } else mal.caja(cen, ejes, h, c.color, c.id === 'mesa' ? 0.2 : 0);
          (c.id === 'mesa' ? E.cajas0 : E.cajas1).push({ parte: mal.construir(null), borde: sombrear(c.color, 0.55) });
        }
        for (const c of ex.cilindros) { const mal = new Malla(); mal.cil(mm(c.p0_mm), mm(c.p1_mm), c.r_mm / 1000, c.r_mm / 1000, c.color, 16); E.cil.push(mal.construir(null)); }
      }
      if (m.ejes) {                                  // cuerpo de la cámara con la orientación real (derecha, abajo, eje óptico)
        const r = norm(m.ejes.derecha), d = norm(m.ejes.abajo), z = norm(m.ejes.eje), mal = new Malla();
        mal.caja(add(m.camara, mul(z, -0.012)), [r, d, z], [0.034, 0.024, 0.03], C.negro, 0);
        mal.cil(add(m.camara, mul(z, 0.016)), add(m.camara, mul(z, 0.046)), 0.016, 0.014, C.osc, 20);
        mal.cil(add(m.camara, mul(z, 0.046)), add(m.camara, mul(z, 0.05)), 0.011, 0.011, '#10243e', 20);
        E.camara = mal.construir(null);
      }
      const pts = [[0, 0, 0], [0.55, 0, 0.75], [0, 0.2, 0.2], m.camara.slice(), [m.camara[0], m.camara[1] + 0.11, 0]];
      for (const q of m.huella) pts.push(q.slice());
      for (const c of E.cintas) for (const sx of [-1, 1]) for (const sy of [-1, 1]) pts.push(add(c.centro, add(mul(c.ejes[0], sx * c.h[0]), mul(c.ejes[1], sy * c.h[1]))));
      E.interes = pts;
    }
    fijar(est) {
      const r = est.robot || {};
      if (r.q_deg && r.q_deg.length === 6) {
        this.qObj = r.q_deg.map(rad); if (!this.q) { this.q = this.qObj.slice(); this._recalcular(); }
      }
      const pz = r.pinza;
      this.pinzaObj = pz && (pz.leida === 1 || (pz.leida == null && pz.pedida === 1)) ? 1 : 0;
      const plan = r.plan;
      this.plan = Array.isArray(plan) && plan.length > 1 ? plan.map((p) => (Math.max(Math.abs(p[0]), Math.abs(p[1]), Math.abs(p[2])) > 5 ? mm(p) : p.slice())) : null;
      const c = est.camara, pose = c && c.pose, ahora = performance.now() / 1000;
      if (pose) {
        const lado = this.mesa ? this.mesa.cubo : 0.05;
        const x = pose.x / 1000, y = pose.y / 1000, z = (pose.z_tapa - lado * 500) / 1000;
        if (!this.cubo || this.cubo.estado !== 'cinta') this.cubo = { x, y, z, yaw: rad(pose.yaw || 0), dec: c.decision || null, estado: 'cinta', vx: 0, vy: 0, vz: 0, t: ahora, ver: ahora, off: null, pos: [x, y, z] };
        const k = this.cubo; k.x = x; k.y = y; k.z = z; k.yaw = rad(pose.yaw || 0); k.dec = c.decision || null; k.ver = ahora;
      } else if (this.cubo && this.cubo.estado === 'cinta' && ahora - this.cubo.ver > 0.9 && !this.cerrada) this.cubo = null;
      const ag = c && c.agarre;
      this.agarre = ag && ag.agarre && ag.agarre.length >= 6 ? { ag: ag.agarre, ap: ag.aprox } : null;
      this.sucio = true;
    }
    _recalcular() { this.marcos = marcos(this.q, this.dh); }
    punta() { const T = this.marcos; return T ? mPunto(T[5], [0, 0, PUNTA0]) : null; }
    /* Estado visible para el panel de la vista: valores ya suavizados, en mm y grados. */
    lectura() {
      const T = this.marcos, r = { q: this.q ? this.q.map((v) => v * 180 / Math.PI) : null, pinza: this.pinza, cerrada: this.cerrada, cubo: null, punta: null };
      if (T) {
        const p = this.punta(), ez = mVec(T[5], [0, 0, 1]);
        r.punta = p.map((v) => v * 1000); r.inclinacion = Math.acos(Math.max(-1, Math.min(1, -ez[2]))) * 180 / Math.PI; r.eje = ez;
      }
      const k = this.cubo;
      if (k) {
        const c = k.pos || [k.x, k.y, k.z];
        r.cubo = { x: c[0] * 1000, y: c[1] * 1000, z: c[2] * 1000, dec: k.dec, estado: k.estado, yaw: k.yaw * 180 / Math.PI };
        if (r.punta) r.dist = Math.hypot(c[0] * 1000 - r.punta[0], c[1] * 1000 - r.punta[1], c[2] * 1000 - r.punta[2]);
      }
      return r;
    }

    /* ---------- interacción y vistas ---------- */
    _eventos() {
      const cv = this.cv; let arr = null;
      cv.style.touchAction = 'none';
      cv.addEventListener('contextmenu', (e) => e.preventDefault());
      cv.addEventListener('pointerdown', (e) => { arr = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey }; this.arrastrando = true; this.anim = null; this.auto = false; cv.setPointerCapture(e.pointerId); });
      cv.addEventListener('pointermove', (e) => {
        if (!arr) return;
        const dx = e.clientX - arr.x, dy = e.clientY - arr.y, v = this.vista;
        if (arr.pan) {
          const k = v.dist * 0.0016; v.objetivo = add(v.objetivo, add(mul(this.der, -dx * k), mul(this.arr, dy * k)));
        } else {
          if (v.roll) v.roll *= 0.8;
          v.yaw -= dx * 0.008; v.pitch = Math.max(rad(-8), Math.min(rad(89), v.pitch + dy * 0.006));
        }
        arr.x = e.clientX; arr.y = e.clientY; this.sucio = true;
      });
      const fin = () => { arr = null; this.arrastrando = false; this.capaSucia = this.sucio = true; };
      cv.addEventListener('pointerup', fin); cv.addEventListener('pointercancel', fin);
      cv.addEventListener('wheel', (e) => {
        e.preventDefault(); this.auto = false;
        this.vista.dist = Math.max(0.4, Math.min(6, this.vista.dist * Math.exp(e.deltaY * 0.0012))); this.sucio = true;
      }, { passive: false });
      cv.addEventListener('dblclick', () => this.restablecer());
    }
    _fov() { return this.vista.fov || rad(35); }
    /* Distancia y centro con los que robot, cintas y cámara caben enteros en el lienzo. */
    _encuadrar(yaw, pitch) {
      const pts = (this.estatico && this.estatico.interes) || [[0, 0, 0], [0.6, 0, 0.8], [0.8, 0.3, 0.3]];
      const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
      for (const p of pts) for (let i = 0; i < 3; i++) { lo[i] = Math.min(lo[i], p[i]); hi[i] = Math.max(hi[i], p[i]); }
      const obj = mul(add(lo, hi), 0.5), guarda = this.vista;
      let a = 0.5, b = 8;
      for (let it = 0; it < 18; it++) {
        const d = (a + b) / 2; this.vista = { yaw, pitch, dist: d, objetivo: obj, roll: 0 }; this._preparar();
        let ok = true;
        for (const p of pts) { const q = this.P(p); if (q.z < 0.05 || Math.abs(q.x - this.w / 2) > this.w * 0.46 || Math.abs(q.y - this.h / 2) > this.h * 0.43) { ok = false; break; } }
        if (ok) b = d; else a = d;
      }
      this.vista = guarda; this._preparar();
      return { yaw, pitch, dist: b * 1.02, objetivo: obj, roll: 0 };
    }
    _destino(nombre) {
      if (nombre === 'camara' && this.mesa && this.mesa.ejes) {
        const m = this.mesa, fw = norm(m.ejes.eje), cam = m.camara, t = (m.zCinta - cam[2]) / (fw[2] || -1);
        const objetivo = add(cam, mul(fw, t)), dir = mul(fw, -1);
        const yaw = Math.atan2(dir[1], dir[0]), pitch = Math.asin(Math.max(-1, Math.min(1, dir[2])));
        const der0 = norm(cross(fw, [0, 0, 1])), arr0 = cross(der0, fw), R = norm(m.ejes.derecha);
        const roll = Math.atan2(dot(R, arr0), dot(R, der0));
        return { yaw, pitch: Math.min(rad(89.5), pitch), dist: Math.max(0.3, t), objetivo, roll, fov: 2 * Math.atan(240 / (m.k || 740)) };
      }
      const P = { iso: [rad(-62), rad(28)], frente: [rad(0), rad(12)], arriba: [rad(-90), rad(89)] }[nombre] || [rad(-62), rad(28)];
      return this._encuadrar(P[0], P[1]);
    }
    preset(nombre, instantaneo) {
      const d = this._destino(nombre); this.presetActual = nombre; this.auto = nombre === 'iso';
      if (nombre !== 'camara') d.fov = rad(35);
      if (instantaneo) { this.vista = d; this.anim = null; } else this.anim = { t: 0, dur: 0.7, de: this._copia(this.vista), a: d };
      this.vista.fov = this.vista.fov || rad(35); this.sucio = this.capaSucia = true;
    }
    restablecer(instantaneo) { this.preset('iso', instantaneo || !this.w); }
    _animar(dt) {
      const an = this.anim; if (!an) return;
      an.t += dt; const u = Math.min(1, an.t / an.dur), s = u * u * (3 - 2 * u), A = an.de, B = an.a;
      let dy = B.yaw - A.yaw; dy = Math.atan2(Math.sin(dy), Math.cos(dy));
      this.vista = { yaw: A.yaw + dy * s, pitch: A.pitch + (B.pitch - A.pitch) * s, dist: A.dist + (B.dist - A.dist) * s, roll: (A.roll || 0) + ((B.roll || 0) - (A.roll || 0)) * s,
        objetivo: add(A.objetivo, mul(sub(B.objetivo, A.objetivo), s)), fov: (A.fov || rad(35)) + ((B.fov || rad(35)) - (A.fov || rad(35))) * s };
      if (u >= 1) this.anim = null; this.sucio = true; this.capaSucia = true;
    }
    _ajustar() {
      const d = window.devicePixelRatio || 1, r = this.cv.getBoundingClientRect();
      if (r.width < 4 || r.height < 4) return;
      this.w = Math.max(50, r.width); this.h = Math.max(50, r.height); this.dpr = d;
      for (const c of [this.cv, this.capa, this.cap2]) { c.width = Math.round(this.w * d); c.height = Math.round(this.h * d); }
      if (this.auto) this.preset(this.presetActual || 'iso', true);
      this.sucio = this.capaSucia = true;
    }
    pausar(si) { this.activo = !si; if (!si) { this.sucio = this.capaSucia = true; this._bucle(); } }

    /* ---------- cámara virtual ---------- */
    _preparar() {
      const v = this.vista, cp = Math.cos(v.pitch);
      this.pos = add(v.objetivo, mul([cp * Math.cos(v.yaw), cp * Math.sin(v.yaw), Math.sin(v.pitch)], v.dist));
      this.fw = norm(sub(v.objetivo, this.pos));
      const d0 = norm(cross(this.fw, [0, 0, 1])), a0 = cross(d0, this.fw), cr = Math.cos(v.roll || 0), sr = Math.sin(v.roll || 0);
      this.der = add(mul(d0, cr), mul(a0, sr)); this.arr = add(mul(a0, cr), mul(d0, -sr));
      this.f = (this.h * 0.5) / Math.tan(this._fov() / 2);
    }
    P(p) {
      const q0 = p[0] - this.pos[0], q1 = p[1] - this.pos[1], q2 = p[2] - this.pos[2];
      const z = q0 * this.fw[0] + q1 * this.fw[1] + q2 * this.fw[2] || 1e-6, s = this.f / z;
      return { x: this.w / 2 + (q0 * this.der[0] + q1 * this.der[1] + q2 * this.der[2]) * s, y: this.h / 2 - (q0 * this.arr[0] + q1 * this.arr[1] + q2 * this.arr[2]) * s, z, s };
    }

    /* ---------- instancias de mallas en una reserva ---------- */
    _poner(pool, parte, M, bias, borde) {
      const nv = parte.nv, v = parte.v, buf = this.buf, off = this._off, sc = this.sc;
      if (off + nv > buf.length / 2 || nv * 3 > sc.length) return;
      const pos = this.pos, fw = this.fw, der = this.der, arr = this.arr, f = this.f, hw = this.w / 2, hh = this.h / 2;
      for (let i = 0; i < nv; i++) {
        const x = v[i * 3], y = v[i * 3 + 1], z = v[i * 3 + 2];
        const wx = M[0] * x + M[1] * y + M[2] * z + M[3], wy = M[4] * x + M[5] * y + M[6] * z + M[7], wz = M[8] * x + M[9] * y + M[10] * z + M[11];
        sc[i * 3] = wx; sc[i * 3 + 1] = wy; sc[i * 3 + 2] = wz;
        const dx = wx - pos[0], dy = wy - pos[1], dz = wz - pos[2], zc = dx * fw[0] + dy * fw[1] + dz * fw[2], s = f / (zc || 1e-6);
        buf[(off + i) * 2] = hw + (dx * der[0] + dy * der[1] + dz * der[2]) * s; buf[(off + i) * 2 + 1] = hh - (dx * arr[0] + dy * arr[1] + dz * arr[2]) * s;
        sc[nv * 3 + i] = zc;
      }
      if (nv * 4 > sc.length) { this._off = off + nv; return; }
      for (const c of parte.f) {
        const n = c.n, nx = M[0] * n[0] + M[1] * n[1] + M[2] * n[2], ny = M[4] * n[0] + M[5] * n[1] + M[6] * n[2], nz = M[8] * n[0] + M[9] * n[1] + M[10] * n[2];
        const v0 = c.v[0];
        if (nx * (pos[0] - sc[v0 * 3]) + ny * (pos[1] - sc[v0 * 3 + 1]) + nz * (pos[2] - sc[v0 * 3 + 2]) <= 0) continue;
        let zs = 0, minz = 1e9;
        for (let j = 0; j < c.v.length; j++) { const z = sc[nv * 3 + c.v[j]]; zs += z; if (z < minz) minz = z; }
        if (minz < 0.05) continue;
        let k = 0.34 + 0.66 * Math.max(0, nx * LUZ[0] + ny * LUZ[1] + nz * LUZ[2]) + 0.12 * nz;
        k = Math.max(0.12, Math.min(1.2, k));
        pool.cara_(c, off, zs / c.v.length + (bias || 0), Math.round(k * 32));
      }
      this._off = off + nv;
    }
    /* casco de las sombras de una parte proyectado al plano z = zp con la luz fija */
    _sombraPuntos(parte, M, zp, salida) {
      const v = parte.v; let bajo = false;
      for (let i = 0; i < parte.nv; i += 1) {
        const x = v[i * 3], y = v[i * 3 + 1], z = v[i * 3 + 2];
        const wz = M[8] * x + M[9] * y + M[10] * z + M[11];
        if (wz < zp - 0.0005) { bajo = true; continue; }
        const wx = M[0] * x + M[1] * y + M[2] * z + M[3], wy = M[4] * x + M[5] * y + M[6] * z + M[7], t = (wz - zp) / LUZ[2];
        salida.push([wx - LUZ[0] * t, wy - LUZ[1] * t]);
      }
      return bajo;
    }

    /* ---------- elementos 2D ---------- */
    _poli(pts, relleno, trazo, ancho, ctx) {
      const c = ctx || this.ctx; c.beginPath();
      pts.forEach((p, i) => (i ? c.lineTo(p.x, p.y) : c.moveTo(p.x, p.y))); c.closePath();
      if (relleno) { c.fillStyle = relleno; c.fill(); }
      if (trazo) { c.strokeStyle = trazo; c.lineWidth = ancho || 1; c.lineJoin = 'round'; c.stroke(); }
    }
    _texto(txt, p, dx, dy, o) {
      const c = this.ctx, q = this.P(p); o = o || {};
      c.font = `600 ${o.px || 11}px ${this.fuente}`; c.textAlign = o.alinear || 'left'; c.textBaseline = 'middle';
      c.lineWidth = 3.5; c.strokeStyle = this.colores.halo; c.lineJoin = 'round';
      c.strokeText(txt, q.x + dx, q.y + dy); c.fillStyle = o.color || this.colores.tinta; c.fillText(txt, q.x + dx, q.y + dy);
    }
    _colores() {
      const fondo = variable('--sup', '#FAF9F5'), oscuro = hex(fondo).reduce((a, b) => a + b) < 300;
      this.colores = { acento: variable('--acento', '#D97757'), tinta: variable('--tinta', '#141413'), texto2: variable('--texto2', '#6B6A65'),
        borde: variable('--borde', '#E5E2D9'), halo: oscuro ? 'rgba(31,30,29,.85)' : 'rgba(250,249,245,.88)', oscuro };
      this.fuente = getComputedStyle(document.body).fontFamily || 'sans-serif';
    }
    _suelo() {
      const c = this.ctx, col = this.colores, zs = -0.8;
      c.lineWidth = 1; c.strokeStyle = col.borde; c.globalAlpha = 0.5;
      c.beginPath();
      for (let i = -6; i <= 16; i++) { const a = this.P([i / 10, -1.0, zs]), b = this.P([i / 10, 1.2, zs]); c.moveTo(a.x, a.y); c.lineTo(b.x, b.y); }
      for (let j = -10; j <= 12; j++) { const a = this.P([-0.6, j / 10, zs]), b = this.P([1.6, j / 10, zs]); c.moveTo(a.x, a.y); c.lineTo(b.x, b.y); }
      c.stroke(); c.globalAlpha = 1;
    }
    _ejesBase() {
      const c = this.ctx, o = this.P([0, 0, 0.0]);
      for (const [d, k, n] of [[[0.2, 0, 0], '#c4503f', 'X'], [[0, 0.2, 0], '#5B8A4E', 'Y'], [[0, 0, 0.2], '#4a78b0', 'Z']]) {
        const b = this.P(d); c.strokeStyle = k; c.lineWidth = 2; c.beginPath(); c.moveTo(o.x, o.y); c.lineTo(b.x, b.y); c.stroke();
        if (this.capas.rotulos) this._texto(n, d, 0, -7, { color: k, px: 10 });
      }
    }
    _poligonoSombra(ctx, grupos, zp, proy) {
      ctx.beginPath();
      for (const g of grupos) {
        const h = casco(g); if (h.length < 3) continue;
        const pts = h.map((q) => proy([q[0], q[1], zp]));
        let a = 0; for (let i = 0; i < pts.length; i++) { const p = pts[i], q = pts[(i + 1) % pts.length]; a += p.x * q.y - q.x * p.y; }
        if (a < 0) pts.reverse();
        pts.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y))); ctx.closePath();
      }
    }

    /* ---------- imagen proyectada sobre la cinta ---------- */
    _renderCapa() {
      const m = this.mesa, c = this.cctx, img = this.tex, d = this.dpr;
      c.setTransform(d, 0, 0, d, 0, 0); c.clearRect(0, 0, this.w, this.h);
      const listo = img && img.complete && img.naturalWidth > 0;
      const sx = listo ? img.naturalWidth / m.res[0] : 1, sy = listo ? img.naturalHeight / m.res[1] : 1;
      const W = m.cols + 1, Q = m.vert.map((v) => this.P(v.p));
      const pc = this.arrastrando && m.cols % 2 === 0 ? 2 : 1, pf = this.arrastrando && m.filas % 3 === 0 ? 3 : 1;
      for (let j = 0; j < m.filas; j += pf) for (let i = 0; i < m.cols; i += pc) {
        const a = j * W + i, b = a + pc, e = a + pf * W, g = e + pc;
        for (const t of [[a, b, e], [b, g, e]]) this._triangulo(c, img, listo, m, Q, t, sx, sy);
      }
      this.capaSucia = false;
    }
    _triangulo(c, img, listo, m, Q, t, sx, sy) {
      const [a, b, d] = t, x0 = Q[a].x, y0 = Q[a].y, x1 = Q[b].x, y1 = Q[b].y, x2 = Q[d].x, y2 = Q[d].y;
      const gx = (x0 + x1 + x2) / 3, gy = (y0 + y1 + y2) / 3;
      const ex = (x, y) => { const dx = x - gx, dy = y - gy, L = Math.hypot(dx, dy) || 1; return [x + dx / L * 0.8, y + dy / L * 0.8]; };
      const p0 = ex(x0, y0), p1 = ex(x1, y1), p2 = ex(x2, y2);
      c.save(); c.beginPath(); c.moveTo(p0[0], p0[1]); c.lineTo(p1[0], p1[1]); c.lineTo(p2[0], p2[1]); c.closePath();
      if (!listo) { c.fillStyle = 'rgba(128,126,116,0.45)'; c.fill(); c.restore(); return; }
      c.clip();
      const u0 = m.vert[a].u * sx, v0 = m.vert[a].v * sy, u1 = m.vert[b].u * sx, v1 = m.vert[b].v * sy, u2 = m.vert[d].u * sx, v2 = m.vert[d].v * sy;
      const den = (u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0);
      if (Math.abs(den) > 1e-9) {
        const A = ((x1 - x0) * (v2 - v0) - (x2 - x0) * (v1 - v0)) / den, Cc = ((x2 - x0) * (u1 - u0) - (x1 - x0) * (u2 - u0)) / den;
        const B = ((y1 - y0) * (v2 - v0) - (y2 - y0) * (v1 - v0)) / den, D = ((y2 - y0) * (u1 - u0) - (y1 - y0) * (u2 - u0)) / den;
        c.transform(A, B, Cc, D, x0 - A * u0 - Cc * v0, y0 - B * u0 - D * v0); c.drawImage(img, 0, 0);
      }
      c.restore();
    }
    /* capa de sombras y recuadro sobre la cinta; se rehace cada cuadro (es barata) */
    _renderSombras(grupos) {
      const m = this.mesa, c = this.c2ctx, d = this.dpr;
      c.setTransform(d, 0, 0, d, 0, 0); c.clearRect(0, 0, this.w, this.h);
      if (grupos.length) {
        this._poligonoSombra(c, grupos, m.zCinta + 0.0005, (p) => this.P(p));
        c.fillStyle = 'rgba(0,0,0,0.34)'; c.fill('nonzero');
      }
      this._poli(m.huella.map((h) => this.P(h)), null, this.colores.texto2, 1.2, c);
      if (m.recuadro.length) this._poli(m.recuadro.map((h) => this.P(h)), sombrear(this.colores.acento, 1, 0.14), this.colores.acento, 2.2, c);
    }
    _celdasPlano(pool) {
      const m = this.mesa, W = m.cols + 1, Q = m.vert.map((v) => this.P(v.p)), dp = this.dpr, ctx = this.ctx;
      for (let j = 0; j < m.filas; j++) for (let i = 0; i < m.cols; i++) {
        const a = j * W + i, b = a + 1, e = a + W, g = e + 1, pts = [Q[a], Q[b], Q[g], Q[e]];
        let z = 0; for (const k of [a, b, g, e]) z += this.P(m.vert[k].p).z; z = z / 4 - 0.045;
        pool.item(z, () => {
          let x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
          for (const p of pts) { x0 = Math.min(x0, p.x); y0 = Math.min(y0, p.y); x1 = Math.max(x1, p.x); y1 = Math.max(y1, p.y); }
          x0 = Math.max(0, Math.floor(x0) - 1); y0 = Math.max(0, Math.floor(y0) - 1); x1 = Math.min(this.w, Math.ceil(x1) + 1); y1 = Math.min(this.h, Math.ceil(y1) + 1);
          if (x1 <= x0 || y1 <= y0) return;
          ctx.save(); ctx.beginPath(); ctx.moveTo(pts[0].x, pts[0].y); for (let k = 1; k < 4; k++) ctx.lineTo(pts[k].x, pts[k].y); ctx.closePath(); ctx.clip();
          ctx.drawImage(this.capa, x0 * dp, y0 * dp, (x1 - x0) * dp, (y1 - y0) * dp, x0, y0, x1 - x0, y1 - y0);
          ctx.drawImage(this.cap2, x0 * dp, y0 * dp, (x1 - x0) * dp, (y1 - y0) * dp, x0, y0, x1 - x0, y1 - y0);
          ctx.restore();
        });
      }
    }

    /* ---------- escena ---------- */
    _escena() {
      const p0 = this.pool0, p1 = this.pool1, E = this.estatico, m = this.mesa, grupos0 = [], grupos1 = [];
      p0.reiniciar(); p1.reiniciar(); this._off = 0;
      const I = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
      if (E && this.capas.mesa) {
        for (const o of E.cajas0) this._poner(p0, o.parte, I, 0);
        for (const o of E.cajas1) this._poner(p1, o.parte, I, 0);
        for (const o of E.cil) this._poner(p1, o, I, 0);
      }
      if (E && E.camara && this.capas.camara) this._poner(p1, E.camara, I, -0.01);
      const T = this.marcos, P = this.partes;
      if (T) {
        this._poner(p1, P.base, I, 0);
        const marcosParte = [P.p1, P.p2, P.p3, P.p4, P.p5];
        marcosParte.forEach((pt, i) => this._poner(p1, pt, T[i], 0));
        this._poner(p1, P.p6, T[5], 0);
        const xi = 0.036 - 0.011 * this.pinza, xc = xi + 0.006;
        const Ma = mMul(T[5], mTras(xc, 0, 0)), Mb = mMul(T[5], mTras(-xc, 0, 0));
        this._poner(p1, P.dedo, Ma, 0); this._poner(p1, P.dedo, Mb, 0);
        const sp = [], sz = this.mesa ? m.zCinta : 0.295, sb = [];
        for (const [pt, M] of [[P.base, I], [P.p1, T[0]], [P.p2, T[1]], [P.p3, T[2]], [P.p4, T[3]], [P.p5, T[4]], [P.p6, T[5]], [P.dedo, Ma], [P.dedo, Mb]]) {
          const a = []; this._sombraPuntos(pt, M, 0, a); grupos0.push(a);
          if (m) { const b = []; this._sombraPuntos(pt, M, sz, b); if (b.length) sb.push(b); }
        }
        void sp; this._sombrasCinta = sb;
      } else this._sombrasCinta = [];
      this._cuboEscena(p1, grupos0);
      if (m) this._celdasPlano(p1);
      this._grupos0 = grupos0;
      this._itemsExtra(p1);
    }
    _cuboEscena(pool, grupos0) {
      const q = this.cubo; if (!q || !this.capas.cubo) return;
      const h = (this.mesa ? this.mesa.cubo : 0.05) / 2, cs = Math.cos(q.yaw), sn = Math.sin(q.yaw), c = q.pos;
      const M = [cs, -sn, 0, c[0], sn, cs, 0, c[1], 0, 0, 1, c[2], 0, 0, 0, 1];
      if (!this._cuboMalla || this._cuboMalla.h !== h || this._cuboMalla.dec !== q.dec) {
        const mal = new Malla(); mal.caja([0, 0, 0], ID3, [h, h, h], COLOR_DECISION[q.dec] || '#8f8c82', 0);
        this._cuboMalla = { h, dec: q.dec, parte: mal.construir(null) };
        for (const f of this._cuboMalla.parte.f) f.b = this.colores ? sombrear(this.colores.acento, 1, 0.9) : null;
      }
      this._poner(pool, this._cuboMalla.parte, M, -0.02);
      const a = []; this._sombraPuntos(this._cuboMalla.parte, M, 0, a); grupos0.push(a);
      if (this.mesa) { const b = []; this._sombraPuntos(this._cuboMalla.parte, M, this.mesa.zCinta, b); if (b.length) this._sombrasCinta.push(b); }
    }
    _itemsExtra(pool) {
      const m = this.mesa, c = this.ctx; if (!m) return;
      const cen = mul(m.huella.reduce((s, q) => add(s, q), [0, 0, 0]), 0.25);
      if (this.capas.frustum) {
        pool.item(this.P(mul(add(m.camara, cen), 0.5)).z, () => {
          const a = this.P(m.camara), q = m.huella.map((h) => this.P(h)), k = this.colores.acento;
          for (let i = 0; i < 4; i++) this._poli([a, q[i], q[(i + 1) % 4]], sombrear(k, 1, 0.07));
          c.strokeStyle = sombrear(k, 1, 0.6); c.lineWidth = 1; c.setLineDash([5, 4]);
          for (const p of q) { c.beginPath(); c.moveTo(a.x, a.y); c.lineTo(p.x, p.y); c.stroke(); }
          c.setLineDash([]);
        });
      }
      if (this.capas.aruco) for (const a of m.aruco) {
        const cc = mul(a.c.reduce((s, q) => add(s, q), [0, 0, 0]), 0.25);
        pool.item(this.P(cc).z - 0.02, () => {
          const ext = a.c.map((q) => this.P(q)), ci = this.P(cc);
          this._poli(ext, '#f6f5ef', '#141413', 1);
          const k = 0.72, inn = ext.map((q) => ({ x: ci.x + (q.x - ci.x) * k, y: ci.y + (q.y - ci.y) * k }));
          this._poli(inn, '#141413');
          const k2 = 0.34, mid = ext.map((q) => ({ x: ci.x + (q.x - ci.x) * k2, y: ci.y + (q.y - ci.y) * k2 }));
          this._poli(mid, '#f6f5ef');
          c.fillStyle = '#141413'; c.font = `700 ${Math.max(7, Math.min(13, 0.02 * ci.s))}px ${this.fuente}`;
          c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(String(a.id), ci.x, ci.y);
        });
      }
    }
    _estelaYAgarre() {
      const c = this.ctx, col = this.colores.acento;
      if (this.capas.estela && this.estela.length > 1) {
        c.lineCap = 'round'; c.lineJoin = 'round';
        const n = this.estela.length;
        for (let i = 1; i < n; i++) {
          const a = this.P(this.estela[i - 1]), b = this.P(this.estela[i]);
          c.strokeStyle = sombrear(col, 1, 0.12 + 0.75 * i / n); c.lineWidth = 1 + 2 * i / n;
          c.beginPath(); c.moveTo(a.x, a.y); c.lineTo(b.x, b.y); c.stroke();
        }
      }
      if (this.capas.estela && this.plan) {
        c.strokeStyle = '#5B8A4E'; c.lineWidth = 2; c.setLineDash([6, 4]); c.beginPath();
        this.plan.forEach((p, i) => { const q = this.P(p); if (i) c.lineTo(q.x, q.y); else c.moveTo(q.x, q.y); }); c.stroke(); c.setLineDash([]);
      }
      const g = this.agarre; if (!g || !this.capas.agarre) return;
      const triada = (pose, nombre, lleno) => {
        const r = rad(pose[3]), p = rad(pose[4]), y = rad(pose[5]), cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
        const R = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]];
        const O = mm(pose), o = this.P(O);
        [['#c4503f', 0], ['#5B8A4E', 1], ['#4a78b0', 2]].forEach(([k, i]) => {
          const e = this.P(add(O, mul([R[0][i], R[1][i], R[2][i]], i === 2 ? 0.09 : 0.05)));
          c.strokeStyle = k; c.lineWidth = i === 2 ? 3 : 2; c.beginPath(); c.moveTo(o.x, o.y); c.lineTo(e.x, e.y); c.stroke();
        });
        c.beginPath(); c.arc(o.x, o.y, lleno ? 5 : 3.5, 0, 7); c.fillStyle = lleno ? col : 'rgba(0,0,0,0)'; c.fill(); c.strokeStyle = col; c.lineWidth = 1.6; c.stroke();
        if (this.capas.rotulos) this._texto(nombre, O, 8, 10, { px: 10, color: col });
      };
      if (g.ap && g.ap.length >= 6) {
        const a = this.P(mm(g.ap)), b = this.P(mm(g.ag)); c.strokeStyle = col; c.setLineDash([4, 3]); c.lineWidth = 1.5; c.beginPath(); c.moveTo(a.x, a.y); c.lineTo(b.x, b.y); c.stroke(); c.setLineDash([]);
        triada(g.ap, 'aprox.', false);
      }
      triada(g.ag, 'agarre', true);
    }
    _rotulos() {
      const m = this.mesa, col = this.colores, E = this.estatico; if (!this.capas.rotulos) return;
      this._texto('Robot IRB 120', [0, 0, 0.45], 70, -10, { color: col.tinta, px: 11 });
      if (this.marcos) this._texto('Pinza SMC MHZ2-20S', mPunto(this.marcos[5], [0, 0, 0.04]), 14, -2, { color: col.texto2, px: 10 });
      if (!m) return;
      if (E) for (const c of E.cintas) this._texto(c.nombre, add(c.centro, [0, 0, 0.05]), 0, -6, { color: col.texto2, alinear: 'center', px: 10 });
      if (m.recuadro.length) this._texto('CW', mul(m.recuadro.reduce((s, q) => add(s, q), [0, 0, 0]), 1 / m.recuadro.length), 0, 0, { color: col.acento, alinear: 'center', px: 12 });
      this._texto('Cámara', m.camara, 14, -4, { color: col.tinta });
      if (m.est) {
        this._texto('Mesa (estimado)', [1.0, -0.42, 0.01], 0, 0, { color: col.texto2, alinear: 'center', px: 10 });
        this._texto('Soporte (estimado)', [m.camara[0], m.camara[1] + 0.11, 0.35], 8, 0, { color: col.texto2, px: 10 });
      }
      if (this.capas.aruco) for (const a of m.aruco) this._texto('ArUco ' + a.id, mul(a.c.reduce((s, q) => add(s, q), [0, 0, 0]), 0.25), 0, -14, { alinear: 'center', px: 10, color: col.texto2 });
    }

    /* ---------- bucle ---------- */
    _bucle() {
      if (this._vivo) return; this._vivo = true;
      const paso = (t) => {
        if (!this.activo || document.hidden || !this.cv.isConnected || this.cv.offsetParent === null) { this._vivo = false; setTimeout(() => { if (this.activo) this._bucle(); }, 300); return; }
        requestAnimationFrame(paso); this._cuadro(t);
      };
      requestAnimationFrame(paso);
    }
    _cuadro(t) {
      if (!this.w) { this._ajustar(); if (!this.w) return; }
      const dt = Math.min(0.1, Math.max(0.001, (t - this.t0) / 1000)); this.t0 = t;
      this._animar(dt);
      if (this.q && this.qObj) {
        const k = 1 - Math.exp(-dt * 14); let mov = 0;
        for (let i = 0; i < 6; i++) { const d = this.qObj[i] - this.q[i]; this.q[i] += d * k; mov += Math.abs(d); }
        if (mov > 1e-5) { this._recalcular(); this.sucio = true; }
      }
      const dp = this.pinzaObj - this.pinza;
      if (Math.abs(dp) > 0.002) { this.pinza += dp * (1 - Math.exp(-dt * 9)); this.sucio = true; } else this.pinza = this.pinzaObj;
      this.cerrada = this.pinzaObj === 1;
      this._cuboDinamico(dt);
      if (this.marcos) {
        const p = this.punta(), u = this.estela[this.estela.length - 1];
        if (!u || Math.hypot(p[0] - u[0], p[1] - u[1], p[2] - u[2]) > 0.004) { this.estela.push(p); if (this.estela.length > 260) this.estela.shift(); this.sucio = true; }
      }
      if (!this.sucio && (this.cuadros++ % 45)) return;
      this.sucio = false;
      const t1 = performance.now(); this._pintar();
      const ms = performance.now() - t1; this.msCuadro += (ms - this.msCuadro) * 0.1; this.fps += (1000 / Math.max(1, t - (this._tp || t - 16)) - this.fps) * 0.1; this._tp = t;
    }
    _cuboDinamico(dt) {
      const k = this.cubo; if (!k) return;
      const ahora = performance.now() / 1000;
      if (!k.pos) k.pos = [k.x, k.y, k.z];
      const lado = this.mesa ? this.mesa.cubo : 0.05, reposo = (this.mesa ? this.mesa.zCinta : 0.295) + lado / 2;
      if (k.estado === 'cinta') {
        const kk = 1 - Math.exp(-dt * 14); let mov = 0;
        for (let i = 0; i < 3; i++) { const d = [k.x, k.y, k.z][i] - k.pos[i]; k.pos[i] += d * kk; mov += Math.abs(d); }
        if (mov > 1e-5) this.sucio = true;
        if (this.cerrada && this.marcos && ahora - k.ver > 0.05) {      // la visión ya no lo ve y la pinza se cerró encima: se lo lleva
          const T = this.marcos[5], p = this.punta();
          if (Math.hypot(k.pos[0] - p[0], k.pos[1] - p[1], k.pos[2] - p[2]) < 0.09) {
            const ti = mInv(T); k.off = mPunto(ti, k.pos); k.estado = 'llevado'; k.vz = 0;
          }
        }
      } else if (k.estado === 'llevado') {
        if (this.marcos) { const T = this.marcos[5]; k.pos = mPunto(T, k.off); }
        if (!this.cerrada && this.pinza < 0.6) { k.estado = 'cae'; k.vz = 0; k.t = ahora; }
        this.sucio = true;
      } else if (k.estado === 'cae') {
        k.vz += 9.81 * dt; k.pos[2] -= k.vz * dt;
        if (k.pos[2] <= reposo) { k.pos[2] = reposo; k.estado = 'dejado'; k.t = ahora; }
        this.sucio = true;
      } else if (k.estado === 'dejado') {
        if (ahora - k.t > 9) { this.cubo = null; this.sucio = true; }
      }
    }
    _pintar() {
      const c = this.ctx; if (!this.colores || this.cuadros % 90 === 0) this._colores();
      c.setTransform(this.dpr, 0, 0, this.dpr, 0, 0); c.clearRect(0, 0, this.w, this.h);
      const v = this.vista, clave = [v.yaw, v.pitch, v.dist, v.roll, v.fov, v.objetivo[0], v.objetivo[1], v.objetivo[2], this.w, this.h].join(',');
      this._preparar();
      if (clave !== this._clave) { this._clave = clave; this.capaSucia = true; }
      this._suelo();
      if (this.mesa && this.capaSucia && this.capas.camara) this._renderCapa();
      this._escena();
      if (this.mesa) this._renderSombras(this._sombrasCinta || []);
      this.pool0.pintar(c, this.buf);
      if (this.marcos && this._grupos0) {                // sombra sobre la mesa (z = 0)
        this._poligonoSombra(c, this._grupos0, 0.0004, (p) => this.P(p)); c.fillStyle = 'rgba(0,0,0,0.22)'; c.fill('nonzero');
      }
      this._ejesBase();
      if (this.mesa && this.capas.camara) this._celdasHabilitadas = true;
      this.pool1.pintar(c, this.buf);
      this._estelaYAgarre(); this._rotulos();
      if (!this.marcos) this._texto('Sin ángulos del robot todavía', this.vista.objetivo, 0, 0, { alinear: 'center', color: this.colores.texto2 });
    }
  }

  window.Gemelo3D = { crear: (cv) => new Gemelo(cv) };
})();
