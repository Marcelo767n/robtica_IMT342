/* Gemelo digital 3D en WebGL puro (sin librerías). Metros en base_link; la escena fija llega en mm por /mesa.

   El robot es el IRB 120 real: las mallas STL del proyecto (/mallas/*.stl, lista blanca del servidor) montadas con la
   cadena del URDF del Hito 1 (/api/modelo_robot: orígenes xyz/rpy y ejes) y la pinza SMC MHZ2-20S (también STL; dedos
   separados por mallas para abrirlos y cerrarlos, puntas azules). Sombreado por fragmento (luz direccional fija +
   hemisférica + brillo suave), z-buffer real y MSAA si el navegador lo da; sombras planas con stencil (se pintan una vez)
   y manchas suaves de contacto. La imagen de la cámara es una textura sobre la malla de la cinta (mesa.py). Rótulos,
   estela, objetivo de agarre y frustum van en una pasada 2D de píxeles (mismos matrices de cámara).

   API pública (la usa app.js y vistas/gemelo.js): Gemelo3D.crear(canvas, opciones) → { fijarMesa(m), fijarTextura(img),
   fijar(est), preset(nombre), restablecer(), lectura(), capas, pausar(b), _ajustar(), sucio, fps }.
   Estado que lee `fijar(est)`: est.robot {q_deg, pinza{leida|pedida}, plan?}, est.camara {pose, decision, agarre}.
   `robot.plan` (opcional): lista [x, y, z] del plan de retiro (mm si algún valor pasa de 5, si no m). */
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
  const PUNTA0 = 0.168;
  const COLOR_DECISION = { negro: '#2a2a2c', blanco: '#f1efe7', no_seguro: '#a8743a' };
  const FILL = norm([0.6, 0.45, 0.4]);              // relleno: del lado contrario a la luz clave
  const BLANCO = '#EDEDEA', GRIS = '#9A9A96', ALUMINIO = '#BDC0C4', AZUL = '#2F6FD8';

  function hex(c) { const n = parseInt(c.slice(1), 16); return [n >> 16 & 255, n >> 8 & 255, n & 255]; }
  const rgb1 = (c) => hex(c).map((v) => v / 255);
  function variable(nombre, defecto) {
    const v = getComputedStyle(document.documentElement).getPropertyValue(nombre).trim();
    return /^#[0-9a-f]{6}$/i.test(v) ? v : defecto;
  }

  /* ---------- matrices 4x4 (fila mayor) ---------- */
  const I4 = () => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  function mMul(a, b) {
    const o = new Array(16);
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) o[i * 4 + j] = a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] + a[i * 4 + 2] * b[8 + j] + a[i * 4 + 3] * b[12 + j];
    return o;
  }
  function mInv(m) {
    const o = [m[0], m[4], m[8], 0, m[1], m[5], m[9], 0, m[2], m[6], m[10], 0, 0, 0, 0, 1];
    o[3] = -(o[0] * m[3] + o[1] * m[7] + o[2] * m[11]); o[7] = -(o[4] * m[3] + o[5] * m[7] + o[6] * m[11]); o[11] = -(o[8] * m[3] + o[9] * m[7] + o[10] * m[11]);
    return o;
  }
  const mTras = (x, y, z) => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
  const mRotZ = (q) => { const c = Math.cos(q), s = Math.sin(q); return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]; };
  function mRPY(xyz, rpy) {
    const [r, p, y] = rpy, cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
    return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0], sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1], -sp, cp * sr, cp * cr, xyz[2], 0, 0, 0, 1];
  }
  const mPunto = (m, p) => [m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3], m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7], m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]];
  const mVec = (m, p) => [m[0] * p[0] + m[1] * p[1] + m[2] * p[2], m[4] * p[0] + m[5] * p[1] + m[6] * p[2], m[8] * p[0] + m[9] * p[1] + m[10] * p[2]];
  const glCol = (m) => new Float32Array([m[0], m[4], m[8], m[12], m[1], m[5], m[9], m[13], m[2], m[6], m[10], m[14], m[3], m[7], m[11], m[15]]);
  const glRot = (m) => new Float32Array([m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]);

  /* ---------- geometría: [x y z nx ny nz r g b] por vértice ---------- */
  function geomCaja(c, ax, h, color) {
    const out = [], col = typeof color === 'string' ? rgb1(color) : color;
    for (let a = 0; a < 3; a++) for (const s of [-1, 1]) {
      const b = (a + 1) % 3, w = (a + 2) % 3, n = mul(ax[a], s), base = add(c, mul(ax[a], s * h[a]));
      const q = (u, v) => add(base, add(mul(ax[b], u * h[b]), mul(ax[w], v * h[w])));
      const giro = dot(cross(sub(q(1, -1), q(-1, -1)), sub(q(1, 1), q(-1, -1))), n) < 0;      // sentido de giro coherente con la normal (ejes zurdos)
      const orden = giro ? [[-1, -1], [1, 1], [1, -1], [-1, -1], [-1, 1], [1, 1]] : [[-1, -1], [1, -1], [1, 1], [-1, -1], [1, 1], [-1, 1]];
      for (const [u, v] of orden) out.push(...q(u, v), ...n, ...col);
    }
    return new Float32Array(out);
  }
  function geomCil(p0, p1, r, color, seg) {
    const out = [], col = typeof color === 'string' ? rgb1(color) : color, eje = norm(sub(p1, p0)), ref = Math.abs(eje[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
    const u = norm(cross(eje, ref)), w = cross(eje, u); seg = seg || 20;
    const rim = (i, p) => { const t = 2 * Math.PI * i / seg; return add(p, mul(add(mul(u, Math.cos(t)), mul(w, Math.sin(t))), r)); };
    for (let i = 0; i < seg; i++) {
      const t = 2 * Math.PI * (i + 0.5) / seg, n = add(mul(u, Math.cos(t)), mul(w, Math.sin(t)));
      const a = rim(i, p0), b = rim(i + 1, p0), c = rim(i, p1), d = rim(i + 1, p1);
      for (const p of [a, b, d, a, d, c]) out.push(...p, ...n, ...col);
      for (const p of [p0, b, a]) out.push(...p, ...mul(eje, -1), ...col);
      for (const p of [p1, c, d]) out.push(...p, ...eje, ...col);
    }
    return new Float32Array(out);
  }

  /* ---------- STL binario: normales suaves con ángulo de pliegue y color por triángulo ---------- */
  function leerSTL(buf) {
    const dv = new DataView(buf), n = dv.getUint32(80, true), P = new Float32Array(n * 9);
    for (let i = 0; i < n; i++) { const o = 84 + i * 50 + 12; for (let k = 0; k < 9; k++) P[i * 9 + k] = dv.getFloat32(o + k * 4, true); }
    return { n, P };
  }
  function preparar(stl, colorTri, pliegue) {
    const { n, P } = stl, raw = new Float32Array(n * 3), un = new Float32Array(n * 3), mapa = new Map();
    const clave = (x, y, z) => ((Math.round(x * 1e5) + 80000) * 200003 + (Math.round(y * 1e5) + 80000)) * 200003 + (Math.round(z * 1e5) + 80000);
    for (let t = 0; t < n; t++) {
      const o = t * 9, ux = P[o + 3] - P[o], uy = P[o + 4] - P[o + 1], uz = P[o + 5] - P[o + 2], vx = P[o + 6] - P[o], vy = P[o + 7] - P[o + 1], vz = P[o + 8] - P[o + 2];
      const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx, l = Math.hypot(nx, ny, nz) || 1;
      raw[t * 3] = nx; raw[t * 3 + 1] = ny; raw[t * 3 + 2] = nz; un[t * 3] = nx / l; un[t * 3 + 1] = ny / l; un[t * 3 + 2] = nz / l;
      for (let c = 0; c < 3; c++) { const k = clave(P[o + c * 3], P[o + c * 3 + 1], P[o + c * 3 + 2]); let l2 = mapa.get(k); if (!l2) { l2 = []; mapa.set(k, l2); } l2.push(t); }
    }
    const N = new Float32Array(n * 9), Cc = new Float32Array(n * 9), cen = new Float32Array(n * 3), lim = Math.cos(rad(pliegue || 40));
    for (let t = 0; t < n; t++) {
      const o = t * 9, cx = (P[o] + P[o + 3] + P[o + 6]) / 3, cy = (P[o + 1] + P[o + 4] + P[o + 7]) / 3, cz = (P[o + 2] + P[o + 5] + P[o + 8]) / 3;
      cen[t * 3] = cx; cen[t * 3 + 1] = cy; cen[t * 3 + 2] = cz;
      for (let c = 0; c < 3; c++) {
        const lista = mapa.get(clave(P[o + c * 3], P[o + c * 3 + 1], P[o + c * 3 + 2]));
        let ax = 0, ay = 0, az = 0;
        for (const u of lista) if (un[t * 3] * un[u * 3] + un[t * 3 + 1] * un[u * 3 + 1] + un[t * 3 + 2] * un[u * 3 + 2] > lim) { ax += raw[u * 3]; ay += raw[u * 3 + 1]; az += raw[u * 3 + 2]; }
        const l = Math.hypot(ax, ay, az) || 1; N[o + c * 3] = ax / l; N[o + c * 3 + 1] = ay / l; N[o + c * 3 + 2] = az / l;
      }
      const col = colorTri([cx, cy, cz], [un[t * 3], un[t * 3 + 1], un[t * 3 + 2]]);
      for (let c = 0; c < 3; c++) { Cc[o + c * 3] = col[0]; Cc[o + c * 3 + 1] = col[1]; Cc[o + c * 3 + 2] = col[2]; }
    }
    return { n, P, N, C: Cc, cen };
  }
  function empaquetar(m, ok) {                       // triángulos que cumplen ok(t) → Float32Array entrelazado
    const idx = []; for (let t = 0; t < m.n; t++) if (!ok || ok(t, m.cen[t * 3], m.cen[t * 3 + 1], m.cen[t * 3 + 2])) idx.push(t);
    const out = new Float32Array(idx.length * 27);
    idx.forEach((t, i) => { for (let c = 0; c < 3; c++) { const o = i * 27 + c * 9, s = t * 9 + c * 3; out[o] = m.P[s]; out[o + 1] = m.P[s + 1]; out[o + 2] = m.P[s + 2]; out[o + 3] = m.N[s]; out[o + 4] = m.N[s + 1]; out[o + 5] = m.N[s + 2]; out[o + 6] = m.C[s]; out[o + 7] = m.C[s + 1]; out[o + 8] = m.C[s + 2]; } });
    return out;
  }

  /* ---------- shaders ---------- */
  /* Iluminación de estudio: luz clave cálida (fija en el mundo), relleno frío del lado contrario, contraluz suave que sigue a la cámara,
     ambiente hemisférico y un «entorno» de dos tonos para el brillo de los metales (uMetal). */
  const GLSL_LUZ = `uniform vec3 uL; uniform vec3 uL2; uniform vec3 uL3; uniform vec3 uEye; uniform float uSpec; uniform float uMetal; uniform float uBrillo;
    vec3 sombrear(vec3 alb, vec3 N, vec3 W) {
      vec3 V = normalize(uEye - W), H = normalize(uL + V);
      float d = max(dot(N, uL), 0.0), f = max(dot(N, uL2), 0.0), r = max(dot(N, uL3), 0.0), hemi = N.z * 0.5 + 0.5;
      vec3 amb = mix(vec3(0.52, 0.50, 0.50), vec3(0.90, 0.90, 0.92), hemi);
      vec3 col = alb * (amb * 0.52 + vec3(1.0, 0.97, 0.92) * d * 0.56 + vec3(0.78, 0.86, 1.0) * f * 0.22 + vec3(1.0, 0.98, 0.95) * r * 0.18);
      float s = pow(max(dot(N, H), 0.0), mix(34.0, 90.0, uMetal)) * uSpec * step(0.0, d);
      vec3 R = reflect(-V, N);
      vec3 env = mix(vec3(0.40, 0.38, 0.36), vec3(0.96, 0.97, 1.0), smoothstep(-0.25, 0.7, R.z));
      col = mix(col, alb * env * 1.05, uMetal * 0.5);
      float fr = pow(1.0 - max(dot(N, V), 0.0), 3.0);
      col += vec3(s) + env * fr * 0.05 * (0.4 + uMetal);
      return col * uBrillo;
    }`;
  const VS_MALLA = `attribute vec3 aP; attribute vec3 aN; attribute vec3 aC; uniform mat4 uVP; uniform mat4 uM; uniform mat3 uR; uniform vec3 uTint;
    varying vec3 vN; varying vec3 vC; varying vec3 vW;
    void main() { vec4 w = uM * vec4(aP, 1.0); vW = w.xyz; vN = uR * aN; vC = aC * uTint; gl_Position = uVP * w; }`;
  const FS_MALLA = `precision highp float; varying vec3 vN; varying vec3 vC; varying vec3 vW;` + GLSL_LUZ + `
    void main() { vec3 N = normalize(vN); if (!gl_FrontFacing) N = -N; gl_FragColor = vec4(sombrear(vC, N, vW), 1.0); }`;
  const VS_TEXL = `attribute vec3 aP; attribute vec3 aN; attribute vec2 aUV; uniform mat4 uVP; varying vec3 vN; varying vec3 vW; varying vec2 vUV;
    void main() { vN = aN; vW = aP; vUV = aUV; gl_Position = uVP * vec4(aP, 1.0); }`;
  const FS_TEXL = `precision highp float; varying vec3 vN; varying vec3 vW; varying vec2 vUV; uniform sampler2D uTex; uniform float uLuz;` + GLSL_LUZ + `
    void main() { vec3 alb = texture2D(uTex, vUV).rgb; vec3 N = normalize(vN); if (!gl_FrontFacing) N = -N;
      gl_FragColor = vec4(mix(alb, sombrear(alb, N, vW), uLuz), 1.0); }`;
  const VS_PLANO = `attribute vec3 aP; uniform mat4 uVP; uniform mat4 uM; uniform float uZp; uniform vec3 uL; uniform float uSombra; varying vec2 vUV; varying float vH;
    void main() { vec4 w = uM * vec4(aP, 1.0); vUV = aP.xy; vH = w.z - uZp;
      if (uSombra > 0.5) { float h = max(vH, 0.0); w.xy -= uL.xy / uL.z * h; w.z = uZp + 0.0007; }
      gl_Position = uVP * w; }`;
  const FS_PLANO = `precision highp float; varying vec2 vUV; varying float vH; uniform vec4 uColor; uniform float uBlob; uniform float uSombra;
    void main() { if (uSombra > 0.5 && vH < 0.0006) discard;
      float a = uColor.a; if (uBlob > 1.5) a *= 1.0 - smoothstep(0.28, 1.0, length(vUV)); else if (uBlob > 0.5) a *= 1.0 - smoothstep(0.0, 1.0, length(vUV));
      gl_FragColor = vec4(uColor.rgb, a); }`;
  const VS_OV = `attribute vec2 aP; attribute vec4 aC; attribute vec2 aUV; uniform vec2 uRes; varying vec4 vC; varying vec2 vUV;
    void main() { vC = aC; vUV = aUV; gl_Position = vec4(aP.x / uRes.x * 2.0 - 1.0, 1.0 - aP.y / uRes.y * 2.0, 0.0, 1.0); }`;
  const FS_OV = `precision highp float; varying vec4 vC; varying vec2 vUV; uniform sampler2D uTex; uniform float uUsa;
    void main() { vec4 c = vC; if (uUsa > 0.5) c *= texture2D(uTex, vUV); gl_FragColor = c; }`;

  /* ---------- geometría del modelo medido de la mesa (JSON de modelo_mesa.py, mm → m) ---------- */
  function emitTri(out, a, b, c, n, col) {
    const ns = Array.isArray(n[0]) ? n : [n, n, n], nm = add(add(ns[0], ns[1]), ns[2]);
    const w = dot(cross(sub(b, a), sub(c, a)), nm) < 0, t = w ? [a, c, b] : [a, b, c], k = w ? [0, 2, 1] : [0, 1, 2];
    for (let i = 0; i < 3; i++) out.push(t[i][0], t[i][1], t[i][2], ns[k[i]][0], ns[k[i]][1], ns[k[i]][2], col[0], col[1], col[2]);
  }
  function emitQuad(out, a, b, c, d, n, col) { emitTri(out, a, b, c, n, col); emitTri(out, a, c, d, n, col); }
  function cajaChaflan(out, c, ax, h, bb, col) {                     // caja con los 12 cantos achaflanados (6 caras, 12 tiras y 8 esquinas)
    bb = Math.min(bb, h[0] * 0.9, h[1] * 0.9, h[2] * 0.9);
    const q = (x) => add(c, add(mul(ax[0], x[0]), add(mul(ax[1], x[1]), mul(ax[2], x[2]))));
    for (let a = 0; a < 3; a++) for (const s of [-1, 1]) {
      const b = (a + 1) % 3, w = (a + 2) % 3, pt = (u, v) => { const x = [0, 0, 0]; x[a] = s * h[a]; x[b] = u * (h[b] - bb); x[w] = v * (h[w] - bb); return q(x); };
      emitQuad(out, pt(-1, -1), pt(1, -1), pt(1, 1), pt(-1, 1), mul(ax[a], s), col);
    }
    for (let a = 0; a < 3; a++) for (let b = a + 1; b < 3; b++) for (const s of [-1, 1]) for (const t of [-1, 1]) {
      const w = 3 - a - b, pt = (k, borde) => { const x = [0, 0, 0]; if (borde) { x[a] = s * h[a]; x[b] = t * (h[b] - bb); } else { x[a] = s * (h[a] - bb); x[b] = t * h[b]; } x[w] = k * (h[w] - bb); return q(x); };
      emitQuad(out, pt(-1, true), pt(1, true), pt(1, false), pt(-1, false), norm(add(mul(ax[a], s), mul(ax[b], t))), col);
    }
    for (const sa of [-1, 1]) for (const sb of [-1, 1]) for (const sw of [-1, 1]) {
      const A = q([sa * h[0], sb * (h[1] - bb), sw * (h[2] - bb)]), B = q([sa * (h[0] - bb), sb * h[1], sw * (h[2] - bb)]), C = q([sa * (h[0] - bb), sb * (h[1] - bb), sw * h[2]]);
      emitTri(out, A, B, C, norm(add(add(mul(ax[0], sa), mul(ax[1], sb)), mul(ax[2], sw))), col);
    }
  }
  function prismaGeom(out, poli, z0, z1, col, sinTapa) {                       // polígono convexo extruido; la tapa superior va aparte si lleva foto
    const cen = mul(poli.reduce((s, p) => add(s, p), [0, 0, 0]), 1 / poli.length);
    for (let i = 0; i < poli.length; i++) {
      const p = poli[i], q = poli[(i + 1) % poli.length];
      let n = norm([q[1] - p[1], -(q[0] - p[0]), 0]); if (dot(n, sub(mul(add(p, q), 0.5), cen)) < 0) n = mul(n, -1);
      emitQuad(out, [p[0], p[1], z0], [q[0], q[1], z0], [q[0], q[1], z1], [p[0], p[1], z1], n, col);
    }
    if (!sinTapa) for (let i = 1; i < poli.length - 1; i++) { emitTri(out, [poli[0][0], poli[0][1], z1], [poli[i][0], poli[i][1], z1], [poli[i + 1][0], poli[i + 1][1], z1], [0, 0, 1], col); }
    for (let i = 1; i < poli.length - 1; i++) { emitTri(out, [poli[0][0], poli[0][1], z0], [poli[i][0], poli[i][1], z0], [poli[i + 1][0], poli[i + 1][1], z0], [0, 0, -1], col); }
  }
  function tuboGeom(out, pts, r, col, cerrado, seg) {                 // tubo barrido con marco transportado en paralelo
    seg = seg || 10; const n = pts.length; if (n < 2) return;
    const T = pts.map((p, i) => { const a = pts[cerrado ? (i + n - 1) % n : Math.max(0, i - 1)], b = pts[cerrado ? (i + 1) % n : Math.min(n - 1, i + 1)]; return norm(sub(b, a)); });
    const ref = Math.abs(T[0][2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
    let N0 = norm(cross(T[0], ref)); const anillos = [];
    for (let i = 0; i < n; i++) {
      N0 = norm(sub(N0, mul(T[i], dot(N0, T[i])))); const B = cross(T[i], N0), an = [];
      for (let k = 0; k < seg; k++) { const t = 2 * Math.PI * k / seg, d = add(mul(N0, Math.cos(t)), mul(B, Math.sin(t))); an.push({ p: add(pts[i], mul(d, r)), n: d }); }
      anillos.push(an);
    }
    const m = cerrado ? n : n - 1;
    for (let i = 0; i < m; i++) {
      const A = anillos[i], Bn = anillos[(i + 1) % n];
      for (let k = 0; k < seg; k++) {
        const k2 = (k + 1) % seg;
        emitTri(out, A[k].p, A[k2].p, Bn[k2].p, [A[k].n, A[k2].n, Bn[k2].n], col); emitTri(out, A[k].p, Bn[k2].p, Bn[k].p, [A[k].n, Bn[k2].n, Bn[k].n], col);
      }
    }
    if (!cerrado) for (const [i, s] of [[0, -1], [n - 1, 1]]) for (let k = 0; k < seg; k++) emitTri(out, pts[i], anillos[i][k].p, anillos[i][(k + 1) % seg].p, mul(T[i], s), col);
  }

  function programa(gl, vs, fs, atributos) {
    const mk = (tipo, src) => { const s = gl.createShader(tipo); gl.shaderSource(s, src); gl.compileShader(s); if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s)); return s; };
    const p = gl.createProgram(); gl.attachShader(p, mk(gl.VERTEX_SHADER, vs)); gl.attachShader(p, mk(gl.FRAGMENT_SHADER, fs));
    atributos.forEach((a, i) => gl.bindAttribLocation(p, i, a)); gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    const u = {}; const n = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS);
    for (let i = 0; i < n; i++) { const info = gl.getActiveUniform(p, i); u[info.name] = gl.getUniformLocation(p, info.name); }
    return { p, u };
  }

  function casco(pts) {
    const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    if (p.length < 3) return p;
    const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], up = [];
    for (const q of p) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
    for (let i = p.length - 1; i >= 0; i--) { const q = p[i]; while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], q) <= 0) up.pop(); up.push(q); }
    lo.pop(); up.pop(); return lo.concat(up);
  }
  void casco;

  /* ================================================================ */
  class Gemelo {
    constructor(canvas, opciones) {
      this.cv = canvas; this.opciones = opciones || {}; (window.__gemelos = window.__gemelos || []).push(this);   // útil para depurar desde la consola
      this.vista0 = { yaw: rad(-62), pitch: rad(28), dist: 2.4, objetivo: [0.5, 0.05, 0.35], roll: 0 };
      this.vista = this._copia(this.vista0); this.auto = true; this.anim = null; this.presetActual = 'iso';
      this.capas = { mesa: true, soporte: true, proyeccion: false, frustum: true, aruco: true, cubo: true, agarre: true, estela: true, rotulos: true, camobj: true };
      this.vel = { yaw: 0, pitch: 0 }; this.zoomObj = null; this.modelo3 = null; this.fotoImg = null; this.fotoSrc = null; this.fotoNueva = false;
      this.mesa = null; this.tex = null; this.estatico = null; this.modelo = null; this.mensaje = 'Cargando el modelo del robot…';
      this.q = null; this.qObj = null; this.pinza = 0; this.pinzaObj = 0; this.cerrada = false; this.F = null; this.tool = null;
      this.cubo = null; this.agarre = null; this.estela = []; this.plan = null; this.texNueva = false;
      this.t0 = performance.now(); this.colores = null; this.cuadros = 0; this.sucio = true;
      this.activo = true; this.fps = 0; this.msCuadro = 0; this.arrastrando = false; this.w = 0; this.h = 0; this.dpr = 1;
      this.etiquetas = new Map(); this.ov = []; this._clave = '';
      // 14/12: probar varias configuraciones (Edge en Linux suele tener la aceleración desactivada) y, si no hay WebGL,
      // mostrar el aviso en HTML (antes se dibujaba con el propio WebGL y la vista quedaba en blanco)
      const opts = { antialias: true, stencil: true, alpha: false, preserveDrawingBuffer: false, powerPreference: 'high-performance' };
      for (const [tipo, o] of [['webgl', opts], ['webgl', { ...opts, antialias: false }], ['experimental-webgl', { stencil: true }], ['webgl', {}]]) {
        try { this.gl = canvas.getContext(tipo, o); } catch (e) { this.gl = null; }
        if (this.gl) break;
      }
      if (!this.gl) { this._aviso('El navegador no da WebGL, así que no se puede dibujar el gemelo 3D.',
        'En Edge o Chrome: Configuración → Sistema → activa «Usar aceleración de gráficos cuando esté disponible» y reinicia el navegador (o abre el tablero en Firefox). Revisa edge://gpu o chrome://gpu: «WebGL» debe decir «Hardware accelerated» o «Software only».'); return; }
      try { this._iniciarGL(); } catch (e) { console.error(e); this.gl = null; this._aviso('No se pudo iniciar WebGL: ' + e.message, 'Prueba a recargar la página o abrirla en otro navegador.'); return; }
      this._eventos(); this._ajustar();
      if (window.ResizeObserver) new ResizeObserver(() => this._ajustar()).observe(canvas);
      this._cargarModelo(); this._bucle();
    }
    _copia(v) { return Object.assign({}, v, { objetivo: v.objetivo.slice() }); }

    /* ---------- GL ---------- */
    _iniciarGL() {
      const gl = this.gl;
      this.pm = programa(gl, VS_MALLA, FS_MALLA, ['aP', 'aN', 'aC']);
      this.pp = programa(gl, VS_PLANO, FS_PLANO, ['aP']);
      this.ptl = programa(gl, VS_TEXL, FS_TEXL, ['aP', 'aN', 'aUV']);
      this.po = programa(gl, VS_OV, FS_OV, ['aP', 'aC', 'aUV']);
      this.bufOv = gl.createBuffer();
      this.quad = this._buffer(new Float32Array([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, -1, 0, 1, 1, 0, -1, 1, 0]));
      const textura = (px) => {
        const t = gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D, t);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 1, 1, 0, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(px));
        for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
        return t;
      };
      this.texCinta = textura([200, 195, 180, 255]);        // imagen en vivo de la cámara (capa opcional «proyección»)
      this.texFoto = textura([216, 201, 160, 255]);         // foto de la CW vacía con la que se texturiza la banda
      this.hayTex = false; this.hayFoto = false;
    }
    _buffer(datos) { const gl = this.gl, b = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, b); gl.bufferData(gl.ARRAY_BUFFER, datos, gl.STATIC_DRAW); return { b, n: datos.length }; }
    _malla(datos, extra) { const o = this._buffer(datos); o.n = datos.length / 9; return Object.assign(o, extra || {}); }

    async _cargarModelo() {
      try {
        const modelo = await (await fetch('/api/modelo_robot')).json();
        const pedir = async (n) => leerSTL(await (await fetch('/mallas/' + n + '.stl')).arrayBuffer());
        const nombres = [...new Set([...Object.values(modelo.eslabones).map((e) => e.malla), modelo.pinza.malla])];
        const stl = {}; await Promise.all(nombres.map(async (n) => { stl[n] = await pedir(n); }));
        const blanco = rgb1(BLANCO), gris = rgb1(GRIS), alu = rgb1(ALUMINIO), azul = rgb1(AZUL), oscuro = rgb1('#6A6C70');
        const partes = {};
        for (const [nombre, e] of Object.entries(modelo.eslabones)) {
          const clasif = nombre === 'base_link' || nombre === 'tool0' ? () => gris
            : (c, n) => (Math.abs(n[2]) > 0.93 ? gris : blanco);                       // tapas de junta en gris, carcasa blanca
          const pre = preparar(stl[e.malla], clasif, nombre === 'base_link' ? 35 : 42);
          partes[nombre] = this._malla(empaquetar(pre), { spec: 0.18, metal: 0.08 });
        }
        const pz = modelo.pinza, pinzaPre = preparar(stl[pz.malla], (c) => (c[2] > 0.146 && Math.abs(c[1]) > 0.02 ? azul : (c[2] < 0.008 ? oscuro : alu)), 45);
        const dedo = (s) => (t, x, y, z) => z >= 0.075 && Math.sign(y) === s;
        this.pinzaMallas = { cuerpo: this._malla(empaquetar(pinzaPre, (t, x, y, z) => z < 0.075), { spec: 0.4, metal: 0.55 }),
          dedoP: this._malla(empaquetar(pinzaPre, dedo(1)), { spec: 0.4, metal: 0.55 }), dedoN: this._malla(empaquetar(pinzaPre, dedo(-1)), { spec: 0.4, metal: 0.55 }) };
        this.modelo = modelo; this.partes = partes; this.mensaje = '';
        if (this.qObj) this._recalcular();
      } catch (e) { console.error(e); this.mensaje = 'Sin modelo del robot (' + e.message + ')'; }
      this.sucio = true;
    }
    _recalcular() {
      const m = this.modelo; if (!m || !this.q) return;
      const T = { [m.base]: I4() }, ang = {}; m.moviles.forEach((n, i) => { ang[n] = this.q[i]; });
      for (const j of m.juntas) {
        let A = mRPY(j.xyz, j.rpy); if (j.tipo === 'revolute') A = mMul(A, mRotZ(ang[j.nombre] || 0));
        T[j.hijo] = mMul(T[j.padre], A);
      }
      this.F = T; this.tool = T.tool0;
    }

    /* ---------- datos ---------- */
    fijarMesa(m) {
      if (!m || m.error) { this.mesa = null; this.estatico = null; this.modelo3 = null; this.sucio = true; return; }
      this.mesa = {
        huella: m.huella_mm.map(mm), recuadro: (m.recuadro_mm || []).map(mm), camara: mm(m.camara_mm),
        aruco: (m.aruco || []).map((a) => ({ id: a.id, c: a.esquinas_mm.map(mm) })), zCinta: m.z_cinta_mm / 1000,
        cubo: (m.cubo_mm || 50) / 1000, ejes: m.camara_ejes || null, fpx: m.camara_k ? m.camara_k[1][1] : 740, res: m.resolucion_px || [640, 480],
      };
      this.modelo3 = m.modelo && !m.modelo.error ? m.modelo : null;
      this.fotoSrc = this.modelo3 && this.modelo3.foto ? this.modelo3.foto : null;
      if (this.fotoSrc) { const im = new Image(); im.onload = () => { this.fotoImg = im; this.fotoNueva = true; this.sucio = true; }; im.src = this.fotoSrc; }
      if (this.gl) { this._construirEstatico(); this.auto = true; this.restablecer(true); }
      this.sucio = true;
    }
    fijarTextura(img) { this.tex = img; this.texNueva = true; this.sucio = true; }
    _construirEstatico() {
      const m = this.mesa, gl = this.gl, mod = this.modelo3;
      const E = { mallas: [], tops: [], camara: [], aruco: null, receptores: [], interes: [], pies: [], zSuelo: -0.65, zMesa: 0.118 };
      this.estatico = E;
      const hojas = [];                                           // polígonos receptores de sombra: [z, [[x,y]...], grupo, alfa, casters]
      if (mod) {
        E.zSuelo = mod.suelo.z_mm / 1000; E.zMesa = mod.z_mesa_mm / 1000;
        const acc = {}, res = mod.resolucion_px || [640, 480];
        for (const s of mod.solidos) {
          const Mt = mod.materiales[s.material] || { color: '#999999', spec: 0.1, metal: 0 }, col = rgb1(Mt.color);
          const clave = s.grupo + '|' + s.material, a = acc[clave] || (acc[clave] = { grupo: s.grupo, spec: Mt.spec, metal: Mt.metal, v: [] });
          if (s.tipo === 'caja') {
            const ax = s.ejes.map(norm), h = s.semi_mm.map((x) => x / 1000), c = mm(s.centro_mm);
            if (s.chaflan_mm > 0) cajaChaflan(a.v, c, ax, h, s.chaflan_mm / 1000, col); else for (const v of geomCaja(c, ax, h, col)) a.v.push(v);
            if (s.id === 'pedestal_placa') hojas.push([c[2] + h[2], [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([i, j]) => add(c, add(mul(ax[0], i * h[0]), mul(ax[1], j * h[1])))), 'soporte', 0.30, []]);
            if (/^(pedestal_pata|pata_mesa)/.test(s.id)) E.pies.push([c[0], c[1], E.zSuelo]);
          } else if (s.tipo === 'cilindro') {
            for (const v of geomCil(mm(s.p0_mm), mm(s.p1_mm), s.r_mm / 1000, col, s.r_mm > 8 ? 24 : 12)) a.v.push(v);
            if (/^pata_tripode/.test(s.id)) E.pies.push([s.p1_mm[0] / 1000, s.p1_mm[1] / 1000, E.zSuelo]);
          } else if (s.tipo === 'tubo') {
            tuboGeom(a.v, s.puntos_mm.map(mm), s.r_mm / 1000, col, s.cerrado, s.r_mm < 4 ? 8 : 12);
          } else if (s.tipo === 'prisma') {
            const poli = s.poligono_mm.map((p) => [p[0] / 1000, p[1] / 1000, 0]), z0 = s.z0_mm / 1000, z1 = s.z1_mm / 1000;
            prismaGeom(a.v, poli, z0, z1, col, !!s.top);
            if (s.top) {                                          // cara superior con la foto recortada a la banda: x y z nx ny nz u v
              const T = s.top, W = T.cols + 1, d = [];
              for (let j = 0; j < T.filas; j++) for (let i = 0; i < T.cols; i++) {
                const k0 = j * W + i;
                for (const k of [k0, k0 + 1, k0 + W + 1, k0, k0 + W + 1, k0 + W]) { const q = T.vertices[k]; d.push(q[0] / 1000, q[1] / 1000, q[2] / 1000, 0, 0, 1, q[3] / res[0], q[4] / res[1]); }
              }
              const b = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, b); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(d), gl.STATIC_DRAW);
              E.tops.push({ id: s.id, b, n: d.length / 8 });
              hojas.push([z1, poli, 'mesa', 0.2, ['mesa']]);
            } else if (s.id === 'mesa_cubierta') hojas.push([z1, poli, 'mesa', 0.2, ['mesa']]);
          }
        }
        for (const a of Object.values(acc)) E.mallas.push(this._malla(new Float32Array(a.v), { spec: a.spec, metal: a.metal, grupo: a.grupo }));
        const S = 3.5;
        E.receptores.push({ z: E.zSuelo, clip: [[-S, -S], [S + 1, -S], [S + 1, S], [-S, -S], [S + 1, S], [-S, S]].map((q) => [q[0], q[1], E.zSuelo]).flat(), grupo: 'suelo', alfa: 0.22, casters: ['mesa', 'soporte', 'camara'] });
        for (const [z, poli, grupo, alfa, casters] of hojas) {
          const tri = []; for (let i = 1; i < poli.length - 1; i++) for (const k of [0, i, i + 1]) tri.push(poli[k][0], poli[k][1], z);
          E.receptores.push({ z, clip: tri, grupo, alfa, casters });
        }
        E.aruco = (mod.aruco || []).map((a) => ({ id: a.id, c: a.esquinas_mm.map(mm), patron: a.patron }));
      } else E.aruco = (m.aruco || []).map((a) => ({ id: a.id, c: a.c, patron: null }));
      if (m.ejes) {
        const r = norm(m.ejes.derecha), d = norm(m.ejes.abajo), z = norm(m.ejes.eje);
        E.camara.push(this._malla(geomCaja(add(m.camara, mul(z, -0.012)), [r, d, z], [0.034, 0.024, 0.03], '#3B3D42'), { spec: 0.2, metal: 0.2 }));
        E.camara.push(this._malla(geomCil(add(m.camara, mul(z, 0.016)), add(m.camara, mul(z, 0.05)), 0.016, '#26282C', 20), { spec: 0.3, metal: 0.3 }));
      }
      const pts = [[-0.2, -0.2, 0], [-0.2, 0.2, 0.7], [0.2, 0.2, 0.7], [0.55, 0, 0.75], [0, 0.2, 0.2], m.camara.slice(), [0, 0, E.zSuelo + 0.05], [0.3, -0.3, 0]];
      for (const q of m.huella) pts.push(q.slice());
      if (mod) for (const c of Object.values(mod.cintas || {})) for (const q of c.esquinas_mm) pts.push(mm(q));
      E.interes = pts;
    }
    fijar(est) {
      const r = est.robot || {};
      if (r.q_deg && r.q_deg.length === 6) { this.qObj = r.q_deg.map(rad); if (!this.q) { this.q = this.qObj.slice(); this._recalcular(); } }
      const pz = r.pinza;
      this.pinzaObj = pz && (pz.leida === 1 || (pz.leida == null && pz.pedida === 1)) ? 1 : 0;
      const plan = r.plan;
      this.plan = Array.isArray(plan) && plan.length > 1 ? plan.map((p) => (Math.max(Math.abs(p[0]), Math.abs(p[1]), Math.abs(p[2])) > 5 ? mm(p) : p.slice())) : null;
      const c = est.camara, pose = c && c.pose, ahora = performance.now() / 1000;
      if (pose) {
        const lado = this.mesa ? this.mesa.cubo : 0.05;
        const x = pose.x / 1000, y = pose.y / 1000, z = (pose.z_tapa - lado * 500) / 1000;
        if (!this.cubo || this.cubo.estado !== 'cinta') this.cubo = { x, y, z, yaw: rad(pose.yaw || 0), dec: c.decision || null, estado: 'cinta', vz: 0, t: ahora, ver: ahora, off: null, pos: [x, y, z] };
        const k = this.cubo; k.x = x; k.y = y; k.z = z; k.yaw = rad(pose.yaw || 0); k.dec = c.decision || null; k.ver = ahora;
      } else if (this.cubo && this.cubo.estado === 'cinta' && ahora - this.cubo.ver > 0.9 && !this.cerrada) this.cubo = null;
      const ag = c && c.agarre;
      this.agarre = ag && ag.agarre && ag.agarre.length >= 6 ? { ag: ag.agarre, ap: ag.aprox } : null;
      this.sucio = true;
    }
    punta() { return this.tool ? mPunto(this.tool, [0, 0, PUNTA0]) : null; }
    /* Valores ya suavizados, en mm y grados, para el panel de la vista. */
    lectura() {
      const r = { q: this.q ? this.q.map((v) => v * 180 / Math.PI) : null, pinza: this.pinza, cerrada: this.cerrada, cubo: null, punta: null };
      if (this.tool) {
        const p = this.punta(), ez = mVec(this.tool, [0, 0, 1]);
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
      cv.addEventListener('pointerdown', (e) => {
        arr = { x: e.clientX, y: e.clientY, t: e.timeStamp, pan: e.button === 2 || e.shiftKey }; this.arrastrando = true; this.anim = null; this.auto = false; this.presetActual = null;
        this.vel.yaw = this.vel.pitch = 0; this.zoomObj = null; cv.setPointerCapture(e.pointerId);
      });
      cv.addEventListener('pointermove', (e) => {
        if (!arr) return;
        const dx = e.clientX - arr.x, dy = e.clientY - arr.y, v = this.vista, dtm = Math.max(4, e.timeStamp - arr.t) / 1000;
        if (arr.pan) { const k = v.dist * 0.0016; v.objetivo = add(v.objetivo, add(mul(this.der, -dx * k), mul(this.arr, dy * k))); }
        else {
          if (v.roll) v.roll *= 0.8; v.fov = v.fov || rad(35);
          const dyaw = -dx * 0.008, dp = dy * 0.006; v.yaw += dyaw; v.pitch = Math.max(rad(-8), Math.min(rad(89), v.pitch + dp));
          this.vel.yaw = 0.5 * this.vel.yaw + 0.5 * dyaw / dtm; this.vel.pitch = 0.5 * this.vel.pitch + 0.5 * dp / dtm; this._tVel = e.timeStamp;
        }
        arr.x = e.clientX; arr.y = e.clientY; arr.t = e.timeStamp; this.sucio = true;
      });
      const fin = (e) => { if (arr && e && e.timeStamp - (this._tVel || 0) > 90) this.vel.yaw = this.vel.pitch = 0; arr = null; this.arrastrando = false; this.sucio = true; };
      cv.addEventListener('pointerup', fin); cv.addEventListener('pointercancel', fin);
      cv.addEventListener('wheel', (e) => {
        e.preventDefault(); this.auto = false; this.presetActual = null; this.anim = null;
        const base = this.zoomObj != null ? this.zoomObj : this.vista.dist; this.zoomObj = Math.max(0.25, Math.min(8, base * Math.exp(e.deltaY * 0.0012))); this.sucio = true;
      }, { passive: false });
      cv.addEventListener('dblclick', () => this.restablecer());
    }
    _fov() { return this.vista.fov || rad(35); }
    _encuadrar(yaw, pitch) {
      const pts = (this.estatico && this.estatico.interes) || [[0, 0, 0], [0.6, 0, 0.8], [0.8, 0.3, 0.3]];
      const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
      for (const p of pts) for (let i = 0; i < 3; i++) { lo[i] = Math.min(lo[i], p[i]); hi[i] = Math.max(hi[i], p[i]); }
      const obj = mul(add(lo, hi), 0.5), guarda = this.vista; let a = 0.5, b = 8;
      for (let it = 0; it < 18; it++) {
        const d = (a + b) / 2; this.vista = { yaw, pitch, dist: d, objetivo: obj, roll: 0 }; this._preparar();
        let ok = true;
        for (const p of pts) { const q = this.P(p); if (q.z < 0.05 || Math.abs(q.x - this.w / 2) > this.w * 0.44 || Math.abs(q.y - this.h / 2) > this.h * 0.42) { ok = false; break; } }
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
        return { yaw, pitch: Math.min(rad(89.5), pitch), dist: Math.max(0.3, t), objetivo, roll: Math.atan2(dot(R, arr0), dot(R, der0)), fov: 2 * Math.atan(240 / (m.fpx || 740)) };
      }
      const P = { iso: [rad(-62), rad(28)], frente: [rad(0), rad(12)], arriba: [rad(-90), rad(89)] }[nombre] || [rad(-62), rad(28)];
      return this._encuadrar(P[0], P[1]);
    }
    preset(nombre, instantaneo) {
      const d = this._destino(nombre); this.presetActual = nombre; this.zoomObj = null; this.vel.yaw = this.vel.pitch = 0; this.auto = nombre === 'iso';
      if (nombre !== 'camara') d.fov = rad(35);
      if (instantaneo) { this.vista = d; this.anim = null; } else this.anim = { t: 0, dur: 0.7, de: this._copia(this.vista), a: d };
      this.vista.fov = this.vista.fov || rad(35); this.sucio = true;
    }
    restablecer(instantaneo) { this.preset('iso', instantaneo || !this.w); }
    _animar(dt) {
      const an = this.anim; if (!an) return;
      an.t += dt; const u = Math.min(1, an.t / an.dur), s = u * u * (3 - 2 * u), A = an.de, B = an.a;
      let dy = B.yaw - A.yaw; dy = Math.atan2(Math.sin(dy), Math.cos(dy));
      this.vista = { yaw: A.yaw + dy * s, pitch: A.pitch + (B.pitch - A.pitch) * s, dist: A.dist + (B.dist - A.dist) * s, roll: (A.roll || 0) + ((B.roll || 0) - (A.roll || 0)) * s,
        objetivo: add(A.objetivo, mul(sub(B.objetivo, A.objetivo), s)), fov: (A.fov || rad(35)) + ((B.fov || rad(35)) - (A.fov || rad(35))) * s };
      if (u >= 1) this.anim = null; this.sucio = true;
    }
    _ajustar() {
      const d = window.devicePixelRatio || 1, r = this.cv.getBoundingClientRect();
      if (r.width < 4 || r.height < 4) return;
      this.w = Math.max(50, r.width); this.h = Math.max(50, r.height); this.dpr = d;
      this.cv.width = Math.round(this.w * d); this.cv.height = Math.round(this.h * d);
      if (this.auto) this.preset(this.presetActual || 'iso', true);
      this.sucio = true;
    }
    pausar(si) { this.activo = !si; if (!si) { this.sucio = true; this._bucle(); } }

    /* ---------- cámara virtual (la misma para GL y para la pasada 2D) ---------- */
    _preparar() {
      const v = this.vista, cp = Math.cos(v.pitch);
      this.pos = add(v.objetivo, mul([cp * Math.cos(v.yaw), cp * Math.sin(v.yaw), Math.sin(v.pitch)], v.dist));
      this.fw = norm(sub(v.objetivo, this.pos));
      const d0 = norm(cross(this.fw, [0, 0, 1])), a0 = cross(d0, this.fw), cr = Math.cos(v.roll || 0), sr = Math.sin(v.roll || 0);
      this.der = add(mul(d0, cr), mul(a0, sr)); this.arr = add(mul(a0, cr), mul(d0, -sr));
      this.f = (this.h * 0.5) / Math.tan(this._fov() / 2);
      this.rim = norm([this.fw[0] * 0.8, this.fw[1] * 0.8, 0.5]);       // contraluz: detrás de lo que mira la cámara
    }
    P(p) {
      const q0 = p[0] - this.pos[0], q1 = p[1] - this.pos[1], q2 = p[2] - this.pos[2];
      const z = q0 * this.fw[0] + q1 * this.fw[1] + q2 * this.fw[2] || 1e-6, s = this.f / z;
      return { x: this.w / 2 + (q0 * this.der[0] + q1 * this.der[1] + q2 * this.der[2]) * s, y: this.h / 2 - (q0 * this.arr[0] + q1 * this.arr[1] + q2 * this.arr[2]) * s, z, s };
    }
    _matVP() {
      const { der, arr, fw, pos } = this, f = 1 / Math.tan(this._fov() / 2), a = this.w / this.h, n = 0.05, fa = 20;
      const V = [der[0], der[1], der[2], -dot(der, pos), arr[0], arr[1], arr[2], -dot(arr, pos), -fw[0], -fw[1], -fw[2], dot(fw, pos), 0, 0, 0, 1];
      const Pm = [f / a, 0, 0, 0, 0, f, 0, 0, 0, 0, (fa + n) / (n - fa), 2 * fa * n / (n - fa), 0, 0, -1, 0];
      return glCol(mMul(Pm, V));
    }

    /* ---------- dibujo de mallas ---------- */
    _luces(p) {
      const gl = this.gl; gl.uniform3fv(p.u.uL, LUZ); gl.uniform3fv(p.u.uL2, FILL); gl.uniform3fv(p.u.uL3, this.rim); gl.uniform3fv(p.u.uEye, this.pos); gl.uniform1f(p.u.uBrillo, this.col.brillo);
    }
    _usarMalla() {
      const gl = this.gl, p = this.pm; gl.useProgram(p.p);
      gl.uniformMatrix4fv(p.u.uVP, false, this.vp); this._luces(p);
      for (let i = 0; i < 3; i++) gl.enableVertexAttribArray(i);
    }
    _dibujarMalla(m, M, tint) {
      const gl = this.gl, p = this.pm;
      gl.bindBuffer(gl.ARRAY_BUFFER, m.b);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 36, 0); gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 36, 12); gl.vertexAttribPointer(2, 3, gl.FLOAT, false, 36, 24);
      gl.uniformMatrix4fv(p.u.uM, false, glCol(M)); gl.uniformMatrix3fv(p.u.uR, false, glRot(M));
      gl.uniform3fv(p.u.uTint, tint || [1, 1, 1]); gl.uniform1f(p.u.uSpec, m.spec || 0.1); gl.uniform1f(p.u.uMetal, m.metal || 0);
      gl.drawArrays(gl.TRIANGLES, 0, m.n);
    }
    _visible(x) { const c = this.capas; return x.grupo === 'mesa' ? c.mesa : x.grupo === 'soporte' ? c.soporte : x.grupo === 'camara' ? c.camobj : true; }
    _sombraMalla(m, M, zp) {                          // misma malla aplastada contra el plano z = zp
      const gl = this.gl, p = this.pp;
      gl.bindBuffer(gl.ARRAY_BUFFER, m.b); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 36, 0);
      gl.uniformMatrix4fv(p.u.uM, false, glCol(M)); gl.uniform1f(p.u.uZp, zp); gl.drawArrays(gl.TRIANGLES, 0, m.n);
    }
    _planoFlat(verts, color, opciones) {              // triángulos x y z sueltos con color plano
      const gl = this.gl, p = this.pp, o = opciones || {}, b = this._tmp || (this._tmp = gl.createBuffer());
      gl.bindBuffer(gl.ARRAY_BUFFER, b); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.DYNAMIC_DRAW);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);
      gl.uniformMatrix4fv(p.u.uM, false, glCol(o.M || I4())); gl.uniform4fv(p.u.uColor, color); gl.uniform1f(p.u.uBlob, o.blob ? 1 : 0); gl.uniform1f(p.u.uSombra, 0);
      gl.drawArrays(gl.TRIANGLES, 0, verts.length / 3);
    }
    _mancha(c, radio, alfa) {
      const M = [radio, 0, 0, c[0], 0, radio, 0, c[1], 0, 0, 1, c[2], 0, 0, 0, 1];
      this._planoFlat([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, -1, 0, 1, 1, 0, -1, 1, 0], [this.col.sombra[0], this.col.sombra[1], this.col.sombra[2], alfa], { M, blob: true });
    }

    /* ---------- pasada 2D ---------- */
    _ov(x, y, c, u, v) { this.ov.push(x, y, c[0], c[1], c[2], c[3], u || 0, v || 0); }
    _linea(a, b, ancho, c) {
      const dx = b.x - a.x, dy = b.y - a.y, L = Math.hypot(dx, dy) || 1, nx = -dy / L * ancho / 2, ny = dx / L * ancho / 2;
      this._ov(a.x + nx, a.y + ny, c); this._ov(a.x - nx, a.y - ny, c); this._ov(b.x + nx, b.y + ny, c);
      this._ov(b.x + nx, b.y + ny, c); this._ov(a.x - nx, a.y - ny, c); this._ov(b.x - nx, b.y - ny, c);
    }
    _lineaPunteada(a, b, ancho, c, on, off) {
      const L = Math.hypot(b.x - a.x, b.y - a.y); let s = 0;
      while (s < L) { const e = Math.min(L, s + on); this._linea({ x: a.x + (b.x - a.x) * s / L, y: a.y + (b.y - a.y) * s / L }, { x: a.x + (b.x - a.x) * e / L, y: a.y + (b.y - a.y) * e / L }, ancho, c); s += on + off; }
    }
    _poli(pts, c) { for (let i = 1; i < pts.length - 1; i++) { this._ov(pts[0].x, pts[0].y, c); this._ov(pts[i].x, pts[i].y, c); this._ov(pts[i + 1].x, pts[i + 1].y, c); } }
    _contorno(pts, ancho, c) { for (let i = 0; i < pts.length; i++) this._linea(pts[i], pts[(i + 1) % pts.length], ancho, c); }
    _disco(p, r, c) { const n = 14; for (let i = 0; i < n; i++) { const a = 2 * Math.PI * i / n, b = 2 * Math.PI * (i + 1) / n; this._ov(p.x, p.y, c); this._ov(p.x + Math.cos(a) * r, p.y + Math.sin(a) * r, c); this._ov(p.x + Math.cos(b) * r, p.y + Math.sin(b) * r, c); } }
    _vaciarOv() {
      if (!this.ov.length) return;
      const gl = this.gl, p = this.po; gl.useProgram(p.p); gl.uniform2f(p.u.uRes, this.w, this.h); gl.uniform1f(p.u.uUsa, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.bufOv); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(this.ov), gl.DYNAMIC_DRAW);
      gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 32, 0); gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 32, 8); gl.vertexAttribPointer(2, 2, gl.FLOAT, false, 32, 24);
      gl.enableVertexAttribArray(0); gl.enableVertexAttribArray(1); gl.enableVertexAttribArray(2); gl.disableVertexAttribArray(3 > 2 ? 3 : 2);
      gl.drawArrays(gl.TRIANGLES, 0, this.ov.length / 8); this.ov.length = 0;
    }
    _texto(txt, p3, dx, dy, o) {
      o = o || {}; const q = this.P(p3); if (q.z < 0.05) return;
      this._vaciarOv();
      const gl = this.gl, px = o.px || 11, col = o.color || this.col.tinta, dpr = Math.min(2, this.dpr), clave = txt + '|' + px + '|' + col + '|' + (o.negrita ? 1 : 0);
      let e = this.etiquetas.get(clave);
      if (!e) {
        const c = document.createElement('canvas'), x = c.getContext('2d'), fuente = `${o.negrita ? 700 : 600} ${px * dpr}px ${this.fuente}`;
        x.font = fuente; const ancho = Math.ceil(x.measureText(txt).width) + 8 * dpr, alto = Math.ceil(px * 1.5 * dpr);
        c.width = ancho; c.height = alto; x.font = fuente; x.textBaseline = 'middle'; x.lineJoin = 'round'; x.lineWidth = 3.2 * dpr; x.strokeStyle = this.col.halo; x.strokeText(txt, 4 * dpr, alto / 2); x.fillStyle = col; x.fillText(txt, 4 * dpr, alto / 2);
        const t = gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D, t); gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, c);
        for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
        e = { t, w: ancho / dpr, h: alto / dpr }; this.etiquetas.set(clave, e);
        if (this.etiquetas.size > 150) { const k = this.etiquetas.keys().next().value; gl.deleteTexture(this.etiquetas.get(k).t); this.etiquetas.delete(k); }
      }
      const x0 = q.x + dx - (o.alinear === 'center' ? e.w / 2 : 4), y0 = q.y + dy - e.h / 2, bl = [1, 1, 1, o.alfa === undefined ? 1 : o.alfa];
      gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, e.t);
      const p = this.po; gl.useProgram(p.p); gl.uniform2f(p.u.uRes, this.w, this.h); gl.uniform1f(p.u.uUsa, 1); gl.uniform1i(p.u.uTex, 0);
      const v = [x0, y0, ...bl, 0, 0, x0 + e.w, y0, ...bl, 1, 0, x0 + e.w, y0 + e.h, ...bl, 1, 1, x0, y0, ...bl, 0, 0, x0 + e.w, y0 + e.h, ...bl, 1, 1, x0, y0 + e.h, ...bl, 0, 1];
      gl.bindBuffer(gl.ARRAY_BUFFER, this.bufOv); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(v), gl.DYNAMIC_DRAW);
      gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 32, 0); gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 32, 8); gl.vertexAttribPointer(2, 2, gl.FLOAT, false, 32, 24);
      gl.drawArrays(gl.TRIANGLES, 0, 6); gl.uniform1f(p.u.uUsa, 0);
    }

    _colores() {
      const fondo = variable('--sup', '#FAF9F5'), oscuro = hex(fondo).reduce((a, b) => a + b) < 300, tinta = variable('--tinta', '#141413'), texto2 = variable('--texto2', '#6B6A65');
      this.col = { oscuro, acento: variable('--acento', '#D97757'), tinta, texto2, halo: oscuro ? 'rgba(38,38,36,0.85)' : 'rgba(245,244,238,0.9)',
        fondoA: oscuro ? '#2A2927' : '#F5F4EE', fondoB: oscuro ? '#201F1E' : '#EDEAE0', brillo: oscuro ? 0.82 : 1, sombra: oscuro ? [0, 0, 0] : [0.18, 0.15, 0.1],
        rejilla: oscuro ? [1, 1, 1, 0.05] : [0.08, 0.07, 0.05, 0.06], texto2c: hex(texto2).map((v) => v / 255), acentoC: hex(variable('--acento', '#D97757')).map((v) => v / 255) };
      this.fuente = getComputedStyle(document.body).fontFamily || 'sans-serif';
    }

    /* ---------- cuadro ---------- */
    _pintar() {
      const gl = this.gl, c = this.col, bg = (h) => rgb1(h);
      gl.viewport(0, 0, this.cv.width, this.cv.height); gl.disable(gl.DEPTH_TEST); gl.disable(gl.CULL_FACE); gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.clearColor(...bg(c.fondoA), 1); gl.clearDepth(1); gl.clearStencil(0); gl.depthMask(true); gl.stencilMask(255); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT | gl.STENCIL_BUFFER_BIT);
      const A = [...bg(c.fondoA), 1], B = [...bg(c.fondoB), 1];
      this._ov(0, 0, A); this._ov(this.w, 0, A); this._ov(this.w, this.h, B); this._ov(0, 0, A); this._ov(this.w, this.h, B); this._ov(0, this.h, B);
      this._vaciarOv();
      this._preparar(); this.vp = this._matVP();
      const E = this.estatico, m = this.mesa, I = I4();
      gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL);
      this._suelo();
      gl.disable(gl.BLEND);
      this._usarMalla();
      if (E) for (const x of E.mallas) if (this._visible(x)) this._dibujarMalla(x, I, [1, 1, 1]);
      if (E && E.camara.length && this.capas.camobj && m && Math.hypot(this.pos[0] - m.camara[0], this.pos[1] - m.camara[1], this.pos[2] - m.camara[2]) > 0.25) for (const x of E.camara) this._dibujarMalla(x, I, [1, 1, 1]);
      if (this.modelo && this.F) this._robot();
      if (this.cubo && this.capas.cubo) this._cuboMalla();
      this._tops();
      for (let i = 0; i < 3; i++) gl.disableVertexAttribArray(i);
      gl.enable(gl.BLEND); gl.depthMask(false);
      this._sombras();
      this._planos3d();
      gl.depthMask(true); gl.disable(gl.DEPTH_TEST);
      this._pasada2d();
      if (this.mensaje) { this._texto(this.mensaje, this.vista.objetivo, 0, 0, { alinear: 'center', color: c.texto2 }); }
      this._vaciarOv();
    }
    _suelo() {                                        // suelo infinito crema: disco enorme que se desvanece hacia el color del fondo
      const gl = this.gl, p = this.pp, E = this.estatico, z = E ? E.zSuelo : -0.65; gl.useProgram(p.p);
      gl.uniformMatrix4fv(p.u.uVP, false, this.vp); gl.uniform3fv(p.u.uL, LUZ); gl.enableVertexAttribArray(0);
      const k = this.col.oscuro ? [0.19, 0.18, 0.17] : [0.94, 0.92, 0.87], S = 7;
      this._planoFlat([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, -1, 0, 1, 1, 0, -1, 1, 0], [k[0], k[1], k[2], 1], { M: [S, 0, 0, 0.5, 0, S, 0, 0, 0, 0, 1, z, 0, 0, 0, 1], blob: 2 });
    }
    _robot() {
      const T = this.F, P = this.partes, M = this.modelo, pz = this.pinzaMallas;
      for (const [nombre, e] of Object.entries(M.eslabones)) if (P[nombre] && T[nombre]) this._dibujarMalla(P[nombre], T[nombre], [1, 1, 1]);
      const t = this.tool, d = 0.0035 * this.pinza;
      this._dibujarMalla(pz.cuerpo, t, [1, 1, 1]);
      this._dibujarMalla(pz.dedoP, mMul(t, mTras(0, -d, 0)), [1, 1, 1]); this._dibujarMalla(pz.dedoN, mMul(t, mTras(0, d, 0)), [1, 1, 1]);
    }
    _matCubo() {
      const q = this.cubo, cs = Math.cos(q.yaw), sn = Math.sin(q.yaw), c = q.pos;
      return [cs, -sn, 0, c[0], sn, cs, 0, c[1], 0, 0, 1, c[2], 0, 0, 0, 1];
    }
    _cuboMalla() {
      const q = this.cubo, h = (this.mesa ? this.mesa.cubo : 0.05) / 2;
      if (!this._cm || this._cm.h !== h || this._cm.dec !== q.dec) this._cm = { h, dec: q.dec, m: this._malla(geomCaja([0, 0, 0], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [h, h, h], COLOR_DECISION[q.dec] || '#8f8c82'), { spec: 0.08 }) };
      this._usarMalla(); this._dibujarMalla(this._cm.m, this._matCubo(), [1, 1, 1]);
    }
    _tops() {                                          // caras superiores de las bandas: foto de la CW vacía (o la cámara en vivo si se activa la proyección)
      const gl = this.gl, E = this.estatico, p = this.ptl; if (!E || !E.tops.length || !this.capas.mesa) return;
      if (this.texNueva && this.tex && this.tex.complete && this.tex.naturalWidth > 0) {
        gl.bindTexture(gl.TEXTURE_2D, this.texCinta); gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB, gl.RGB, gl.UNSIGNED_BYTE, this.tex); this.hayTex = true; this.texNueva = false;
      }
      if (this.fotoNueva && this.fotoImg) { gl.bindTexture(gl.TEXTURE_2D, this.texFoto); gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB, gl.RGB, gl.UNSIGNED_BYTE, this.fotoImg); this.hayFoto = true; this.fotoNueva = false; }
      const vivo = this.capas.proyeccion && this.hayTex;
      gl.useProgram(p.p); gl.uniformMatrix4fv(p.u.uVP, false, this.vp); this._luces(p); gl.uniform1f(p.u.uSpec, 0.03); gl.uniform1f(p.u.uMetal, 0);
      gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, vivo ? this.texCinta : this.texFoto); gl.uniform1i(p.u.uTex, 0); gl.uniform1f(p.u.uLuz, vivo ? 0 : (this.hayFoto ? 0.5 : 1));
      for (let i = 0; i < 3; i++) gl.enableVertexAttribArray(i);
      for (const t of E.tops) {
        gl.bindBuffer(gl.ARRAY_BUFFER, t.b);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 32, 0); gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 32, 12); gl.vertexAttribPointer(2, 2, gl.FLOAT, false, 32, 24);
        gl.drawArrays(gl.TRIANGLES, 0, t.n);
      }
    }
    _sombras() {
      const gl = this.gl, p = this.pp, E = this.estatico, m = this.mesa; gl.useProgram(p.p);
      gl.uniformMatrix4fv(p.u.uVP, false, this.vp); gl.uniform3fv(p.u.uL, LUZ); gl.enableVertexAttribArray(0);
      const lanzar = (zp, clip, tapas, alfa) => {
        if (!clip || !clip.length || !tapas.length) return;
        gl.enable(gl.STENCIL_TEST); gl.clear(gl.STENCIL_BUFFER_BIT);
        gl.colorMask(false, false, false, false); gl.disable(gl.DEPTH_TEST);
        gl.stencilFunc(gl.ALWAYS, 2, 255); gl.stencilOp(gl.KEEP, gl.KEEP, gl.REPLACE);
        this._planoFlat(clip, [0, 0, 0, 1]);
        gl.colorMask(true, true, true, true); gl.enable(gl.DEPTH_TEST);
        gl.stencilFunc(gl.EQUAL, 2, 255); gl.stencilOp(gl.KEEP, gl.KEEP, gl.INCR);
        gl.uniform4f(p.u.uColor, this.col.sombra[0], this.col.sombra[1], this.col.sombra[2], alfa * (this.col.oscuro ? 1.5 : 1)); gl.uniform1f(p.u.uBlob, 0); gl.uniform1f(p.u.uSombra, 1); gl.uniform1f(p.u.uZp, zp);
        for (const [malla, M] of tapas) this._sombraMalla(malla, M, zp);
        gl.uniform1f(p.u.uSombra, 0); gl.disable(gl.STENCIL_TEST);
      };
      const dinamicos = [];
      if (this.F && this.partes) {
        for (const [n, mal] of Object.entries(this.partes)) if (this.F[n]) dinamicos.push([mal, this.F[n]]);
        const t = this.tool, d = 0.0035 * this.pinza, pz = this.pinzaMallas;
        dinamicos.push([pz.cuerpo, t], [pz.dedoP, mMul(t, mTras(0, -d, 0))], [pz.dedoN, mMul(t, mTras(0, d, 0))]);
      }
      if (this.cubo && this.capas.cubo && this._cm) dinamicos.push([this._cm.m, this._matCubo()]);
      const I = I4();
      if (E) for (const r of E.receptores) {
        const vis = r.grupo === 'suelo' || (r.grupo === 'mesa' ? this.capas.mesa : this.capas.soporte); if (!vis) continue;
        const est = E.mallas.filter((x) => r.casters.includes(x.grupo) && this._visible(x)).map((x) => [x, I]);
        lanzar(r.z, r.clip, [...dinamicos, ...est], r.alfa);
      }
      gl.useProgram(p.p);
      // manchas suaves de contacto: pie del robot, patas y trípode sobre el suelo
      this._mancha([0, 0, 0.0008], 0.2, this.col.oscuro ? 0.5 : 0.3);
      if (E && E.pies.length) {
        for (const q of E.pies) this._mancha([q[0], q[1], q[2] + 0.0008], 0.085, this.col.oscuro ? 0.5 : 0.34);
        this._mancha([0.55, 0, E.zSuelo + 0.0006], 1.3, this.col.oscuro ? 0.26 : 0.13);
      }
      const k = this.cubo;
      if (k && this.capas.cubo && (k.estado === 'cinta' || k.estado === 'dejado') && m) this._mancha([k.pos[0], k.pos[1], m.zCinta + 0.0008], 0.05, 0.3);
    }
    _planos3d() {
      const m = this.mesa, gl = this.gl, p = this.pp, E = this.estatico; if (!m) return;
      gl.useProgram(p.p); gl.uniformMatrix4fv(p.u.uVP, false, this.vp); gl.enableVertexAttribArray(0);
      if (this.capas.proyeccion && m.recuadro.length === 4) {
        const r = m.recuadro, z = m.zCinta + 0.0012, a = this.col.acentoC;
        this._planoFlat([r[0], r[1], r[2], r[0], r[2], r[3]].flatMap((q) => [q[0], q[1], z]), [a[0], a[1], a[2], 0.16]);
      }
      if (this.capas.aruco && E && E.aruco) for (const a of E.aruco) {
        const c = a.c, cc = mul(c.reduce((s, q) => add(s, q), [0, 0, 0]), 0.25);
        let n = norm(cross(sub(c[1], c[0]), sub(c[3], c[0]))); if (n[2] < 0) n = mul(n, -1);
        const cap = (k, col, sal, esq) => { gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(-3 - k, -3 - k); this._planoFlat(esq.flatMap((q) => add(q, mul(n, sal))), col); };
        const hoja = c.map((q) => add(cc, mul(sub(q, cc), 1.2))), papel = rgb1('#F6F5EF'), negro = rgb1('#141413');
        cap(0, [papel[0], papel[1], papel[2], 1], 0.0004, [hoja[0], hoja[1], hoja[2], hoja[0], hoja[2], hoja[3]]);
        const P = (fu, fv) => add(c[0], add(mul(sub(c[1], c[0]), fu), mul(sub(c[3], c[0]), fv)));
        if (a.patron) {
          const tri = [];
          for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) if (!a.patron[i][j]) { const q = [P(j / 6, i / 6), P((j + 1) / 6, i / 6), P((j + 1) / 6, (i + 1) / 6), P(j / 6, (i + 1) / 6)]; tri.push(...q[0], ...q[1], ...q[2], ...q[0], ...q[2], ...q[3]); }
          gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(-4, -4); this._planoFlat(tri.map((v, i) => (i % 3 === 2 ? v + 0.0007 : v)), [negro[0], negro[1], negro[2], 1]);
        } else {
          const q = c.map((x) => add(cc, mul(sub(x, cc), 0.72))); cap(1, [negro[0], negro[1], negro[2], 1], 0.0004, [q[0], q[1], q[2], q[0], q[2], q[3]]);
        }
        gl.disable(gl.POLYGON_OFFSET_FILL);
      }
    }
    _pasada2d() {
      const m = this.mesa, c = this.col, ac = [...c.acentoC, 1], gris = [...c.texto2c, 0.55];
      if (m && this.capas.proyeccion) {
        this._contorno(m.huella.map((h) => this.P(h)), 1, [...c.texto2c, 0.4]);
        if (m.recuadro.length) this._contorno(m.recuadro.map((h) => this.P(h)), 2, ac);
      }
      if (m && this.capas.frustum) {
        const a = this.P(m.camara), q = m.huella.map((h) => this.P(h)); if (a.z > 0.1 && q.every((v) => v.z > 0.1)) for (let i = 0; i < 4; i++) { this._poli([a, q[i], q[(i + 1) % 4]], [...c.acentoC, 0.025]); this._lineaPunteada(a, q[i], 0.8, [...c.acentoC, 0.3], 5, 5); }
      }
      if (this.capas.estela && this.estela.length > 1) {
        const n = this.estela.length;
        for (let i = 1; i < n; i++) this._linea(this.P(this.estela[i - 1]), this.P(this.estela[i]), 1 + 2 * i / n, [...c.acentoC, 0.1 + 0.7 * i / n]);
      }
      if (this.capas.estela && this.plan) for (let i = 1; i < this.plan.length; i++) this._lineaPunteada(this.P(this.plan[i - 1]), this.P(this.plan[i]), 2, [0.36, 0.54, 0.31, 0.9], 6, 4);
      const g = this.agarre;
      if (g && this.capas.agarre) {
        const triada = (pose, nombre, lleno) => {
          const r = rad(pose[3]), p = rad(pose[4]), y = rad(pose[5]), cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
          const R = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]];
          const O = mm(pose), o = this.P(O);
          [[[0.77, 0.31, 0.25, 1], 0], [[0.36, 0.54, 0.31, 1], 1], [[0.29, 0.47, 0.69, 1], 2]].forEach(([k, i]) => this._linea(o, this.P(add(O, mul([R[0][i], R[1][i], R[2][i]], i === 2 ? 0.09 : 0.05))), i === 2 ? 3 : 2, k));
          this._disco(o, lleno ? 5 : 3.5, lleno ? ac : [...c.acentoC, 0.45]);
          return O;
        };
        if (g.ap && g.ap.length >= 6) { this._lineaPunteada(this.P(mm(g.ap)), this.P(mm(g.ag)), 1.5, ac, 4, 3); const O = triada(g.ap, 'aprox.', false); this._rotuloDiferido = [['aprox.', O]]; }
        const O = triada(g.ag, 'agarre', true); (this._rotuloDiferido = this._rotuloDiferido || []).push(['agarre', O]);
      }
      this._vaciarOv();
      if (this.capas.rotulos) this._rotulos();
      if (this._rotuloDiferido && this.capas.agarre && this.w >= 640) for (const [t, O] of this._rotuloDiferido) this._texto(t, O, 9, 10, { px: 10, color: this.col.acento });
      this._rotuloDiferido = null;
    }
    _rotulos() {
      const m = this.mesa, c = this.col, E = this.estatico;
      if (this.w < 640) {                              // miniatura: solo lo esencial, sin que los rótulos se pisen
        if (m && m.recuadro.length) this._texto('CW', mul(m.recuadro.reduce((s, q) => add(s, q), [0, 0, 0]), 1 / m.recuadro.length), 0, 0, { color: c.acento, alinear: 'center', px: 11, negrita: true });
        return;
      }
      this._texto('IRB 120', [0, 0, 0.42], 80, -6, { color: c.tinta, px: 11, negrita: true });
      if (!m) return;
      // 14/12: minimalista: solo IRB 120, CW y Cámara (cintas, pinza, mesa y ArUco se reconocen solos y se pisaban)
      if (m.recuadro.length) this._texto('CW', mul(m.recuadro.reduce((s, q) => add(s, q), [0, 0, 0]), 1 / m.recuadro.length), 0, 0, { color: c.acento, alinear: 'center', px: 12, negrita: true });
      this._texto('Cámara', m.camara, 14, -4, { color: c.tinta, px: 11 });
    }

    _aviso(titulo, detalle) {
      this.mensaje = titulo;
      const caja = this.cv.parentElement; if (!caja) return;
      const d = document.createElement('div');
      d.style.cssText = 'position:absolute;inset:0;display:grid;place-items:center;padding:24px;text-align:center;z-index:1;pointer-events:none';
      const t = document.createElement('div'); t.style.cssText = 'max-width:520px;font:15px/1.5 var(--sans,system-ui);color:var(--tinta,#141413)';
      const b = document.createElement('b'); b.textContent = titulo; const q = document.createElement('p'); q.textContent = detalle;
      q.style.cssText = 'color:var(--texto2,#6B6A65);margin-top:8px'; t.append(b, q); d.appendChild(t); caja.appendChild(d);
    }

    /* ---------- bucle ---------- */
    _bucle() {
      if (this._vivo || !this.gl) return; this._vivo = true;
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
      if (!this.arrastrando && !this.anim && (Math.abs(this.vel.yaw) > 0.02 || Math.abs(this.vel.pitch) > 0.02)) {      // inercia suave de la órbita
        const v = this.vista; v.yaw += this.vel.yaw * dt; v.pitch = Math.max(rad(-8), Math.min(rad(89), v.pitch + this.vel.pitch * dt));
        const f = Math.exp(-dt * 3.2); this.vel.yaw *= f; this.vel.pitch *= f; this.sucio = true;
      }
      if (this.zoomObj != null && !this.anim) {
        const d = this.zoomObj - this.vista.dist; this.vista.dist += d * (1 - Math.exp(-dt * 11)); this.sucio = true;
        if (Math.abs(d) < 0.0005) this.zoomObj = null;
      }
      if (this.q && this.qObj) {
        const k = 1 - Math.exp(-dt * 14); let mov = 0;
        for (let i = 0; i < 6; i++) { const d = this.qObj[i] - this.q[i]; this.q[i] += d * k; mov += Math.abs(d); }
        if (mov > 1e-5) { this._recalcular(); this.sucio = true; }
      }
      const dp = this.pinzaObj - this.pinza;
      if (Math.abs(dp) > 0.002) { this.pinza += dp * (1 - Math.exp(-dt * 9)); this.sucio = true; } else this.pinza = this.pinzaObj;
      this.cerrada = this.pinzaObj === 1;
      this._cuboDinamico(dt);
      if (this.tool) {
        const p = this.punta(), u = this.estela[this.estela.length - 1];
        if (!u || Math.hypot(p[0] - u[0], p[1] - u[1], p[2] - u[2]) > 0.004) { this.estela.push(p); if (this.estela.length > 260) this.estela.shift(); this.sucio = true; }
      }
      if (this.texNueva) this.sucio = true;
      if (!this.sucio && (this.cuadros++ % 45)) return;
      this.sucio = false;
      if (!this.col || this.cuadros % 90 === 0) this._colores();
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
        if (this.cerrada && this.tool && ahora - k.ver > 0.05) {          // la visión ya no lo ve y la pinza se cerró encima: se lo lleva
          const p = this.punta();
          if (Math.hypot(k.pos[0] - p[0], k.pos[1] - p[1], k.pos[2] - p[2]) < 0.09) { k.off = mPunto(mInv(this.tool), k.pos); k.estado = 'llevado'; k.vz = 0; }
        }
      } else if (k.estado === 'llevado') {
        if (this.tool) k.pos = mPunto(this.tool, k.off);
        if (!this.cerrada && this.pinza < 0.6) { k.estado = 'cae'; k.vz = 0; k.t = ahora; }
        this.sucio = true;
      } else if (k.estado === 'cae') {
        k.vz += 9.81 * dt; k.pos[2] -= k.vz * dt;
        if (k.pos[2] <= reposo) { k.pos[2] = reposo; k.estado = 'dejado'; k.t = ahora; }
        this.sucio = true;
      } else if (k.estado === 'dejado' && ahora - k.t > 9) { this.cubo = null; this.sucio = true; }
    }
  }

  window.Gemelo3D = { crear: (cv, opciones) => new Gemelo(cv, opciones) };
})();
