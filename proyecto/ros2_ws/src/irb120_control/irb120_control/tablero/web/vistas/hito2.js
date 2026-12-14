/* Vista «Hito 2 · Matemática del robot»: cinemática directa, inversa (Pieper), Jacobiano, LSPB y dinámica del IRB 120,
   con los números en vivo de hito2/irb120 (API /api/hito2/*) junto a las ecuaciones LaTeX del Estudio. Solo análisis:
   nada de aquí manda nada al robot. Sin librerías; todo dato se escribe con textContent. */
(function () {
  'use strict';
  function iniciar() {
    const G = window.TabGraficos, { el, svg, fmt, chip, tablaMatriz } = G;
    const COL = G.COLORES_EJE;
    const ICONO = '<svg viewBox="0 0 24 24" width="22" height="22" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"><path d="M4 20V9M4 9l5-4 6 4-3 5M12 14l8 6M15 9l4-2"/><circle cx="4" cy="20" r="1.4"/><circle cx="9" cy="5" r="1.2"/></svg>';
    const SECCIONES = [['fk', '1 · Cinemática directa'], ['ik', '2 · Cinemática inversa (Pieper)'], ['jac', '3 · Jacobiano'], ['lspb', '4 · Trayectoria LSPB'], ['din', '5 · Modelo dinámico']];
    const CSS = `
    .h2 .h2-lienzo { position: relative; height: 400px; border: 1px solid var(--borde); border-radius: 10px; background: var(--sup); overflow: hidden; }
    .h2 .h2-lienzo canvas { position: absolute; inset: 0; cursor: grab; touch-action: none; } .h2 .h2-lienzo canvas:active { cursor: grabbing; }
    .h2 .h2-pista { position: absolute; left: 10px; bottom: 8px; font-size: 11px; color: var(--texto2); pointer-events: none; }
    .h2 .h2-postura { display: grid; grid-template-columns: repeat(6, minmax(120px, 1fr)); gap: 6px 16px; margin: 8px 0; }
    .h2 .h2-eje { display: grid; grid-template-columns: 26px 1fr 64px; gap: 6px; align-items: center; font-size: 12.5px; }
    .h2 .h2-eje b { font-family: var(--serif); } .h2 .h2-eje input[type=range] { width: 100%; accent-color: var(--acento); }
    .h2 .h2-eje input[type=number] { width: 64px; padding: 3px 5px; font-family: var(--mono); font-size: 12px; text-align: right; }
    .h2 .h2-eje.fuera b { color: var(--error); }
    .h2 .h2-sec { display: none; } .h2 .h2-sec.on { display: block; }
    .h2 .h2-kv { display: grid; grid-template-columns: auto 1fr; gap: 3px 14px; font-size: 13px; margin: 6px 0; } .h2 .h2-kv span:nth-child(odd) { color: var(--texto2); } .h2 .h2-kv span:nth-child(even) { font-family: var(--mono); text-align: right; }
    .h2 .h2-paso { display: grid; grid-template-columns: 28px 1fr; gap: 4px 12px; padding: 10px 0; border-top: 1px solid var(--borde); }
    .h2 .h2-paso > i { font: 600 13px var(--serif); font-style: normal; width: 24px; height: 24px; border-radius: 50%; border: 1px solid var(--acento); color: var(--acento-h); display: grid; place-items: center; }
    .h2 .h2-paso h4 { color: var(--tinta); margin: 1px 0 3px; } .h2 .h2-paso p { margin: 2px 0; color: var(--texto2); line-height: 1.5; max-width: 90ch; } .h2 .h2-paso .num { font-family: var(--mono); color: var(--tinta); font-size: 12.5px; margin: 2px 0; }
    .h2 .fila-poco td { opacity: .5; } .h2 .fila-ok td:first-child { box-shadow: inset 3px 0 0 var(--ok); } .h2 .fila-eleg td:first-child { box-shadow: inset 3px 0 0 var(--acento); }
    .h2 .eq-intro { font-family: var(--serif); font-size: 15px; line-height: 1.6; margin: 4px 0 8px; }
    .h2 .campos { display: flex; gap: 8px 12px; flex-wrap: wrap; align-items: end; margin: 8px 0; } .h2 .campos label { display: grid; gap: 2px; font-size: 11.5px; color: var(--texto2); }
    .h2 .campos input[type=number] { width: 84px; font-family: var(--mono); } .h2 .seis { display: grid; grid-template-columns: repeat(6, 70px); gap: 6px; } .h2 .seis input { width: 70px !important; }
    .h2 canvas.mapa { width: 100%; max-width: 520px; aspect-ratio: 1; border: 1px solid var(--borde); border-radius: 8px; }
    .h2 .grande { font: 600 26px var(--serif); } .h2 .barra-sig { display: grid; grid-template-columns: 30px 1fr 70px; gap: 8px; align-items: center; font-size: 12.5px; margin: 3px 0; }
    .h2 .barra-sig div { height: 8px; border-radius: 4px; background: var(--borde); position: relative; } .h2 .barra-sig div i { position: absolute; inset: 0 auto 0 0; border-radius: 4px; background: var(--acento); }
    .h2 .refs { font-size: 11.5px; color: var(--texto2); margin-top: 22px; border-top: 1px solid var(--borde); padding-top: 8px; }
    .h2 .refs li { margin: 2px 0; }
    `;
    const S = {
      q: [15, 30, -25, 20, 50, -30], medida: false, tUlt: 0, info: null, sec: 'fk', sucio: {}, fkSel: 0,
      ik: { modo: 'q', x: 400, y: 100, z: 350, r: 0, p: 180, yw: 0, sel: null, fuera: true, datos: null },
      jac: { eje: 5, eje2: 3 }, lspb: { qf: [45, -20, 15, 60, 25, -60], vel: 30 }, din: { qd: [0, 0, 0, 0, 0, 0], qdd: [0, 30, 0, 0, 0, 0] },
    };
    const ref = {}, tok = {}, timers = {}, refrescos = [];
    const qs = (v) => v.map((a) => +(+a).toFixed(2)).join(',');
    const prog = (k, fn, ms) => { clearTimeout(timers[k]); timers[k] = setTimeout(fn, ms); };
    async function api(ruta) {
      const r = await fetch('/api/hito2/' + ruta, { cache: 'no-store' });
      const j = await r.json().catch(() => ({}));
      if (!r.ok) throw new Error(j.error || ('HTTP ' + r.status));
      return j;
    }
    const f1 = (v, d = 1) => fmt(v, d);
    const exp = (v) => (v === null || v === undefined || !isFinite(v) ? '—' : Number(v).toExponential(2).replace('.', ','));
    const num = (v, op = {}) => { const i = el('input', { type: 'number', value: v, step: op.step ?? 1, min: op.min, max: op.max, 'aria-label': op.et || null, class: 'mono' }); i.addEventListener('change', () => op.on && op.on(parseFloat(i.value))); return i; };
    function tabla(cab, filas, op = {}) {
      return el('table', { class: 'tg-tabla' }, el('thead', {}, el('tr', {}, cab.map((h) => el('th', { class: h.startsWith('#') ? 'n' : '', texto: h.replace(/^#/, '') })))),
        el('tbody', {}, filas.map((f, i) => { const tr = el('tr', { class: (op.clase && op.clase(i)) || '' }, f.map((c, k) => el('td', { class: cab[k].startsWith('#') ? 'n' : '' }, c))); if (op.click) { tr.classList.add('click'); tr.addEventListener('click', () => op.click(i)); } return tr; })));
    }
    const poner = (n, ...h) => n.replaceChildren(...h.flat().filter(Boolean));
    const tarjeta = (titulo, ...hijos) => el('div', { class: 'tg-tarjeta', style: 'margin-top:14px' }, titulo ? el('h3', { style: 'margin-bottom:8px', texto: titulo }) : null, ...hijos);
    const tex = (t) => el('p', { class: 'tg-suave', style: 'max-width:90ch;line-height:1.55;margin:4px 0 8px', texto: t });
    const kv = (pares) => el('div', { class: 'h2-kv' }, pares.flatMap(([a, b]) => [el('span', { texto: a }), el('span', { texto: b })]));
    const mat3 = (R, dec = 4) => tablaMatriz(R, { dec, homogenea: false });

    /* ---------- imágenes LaTeX (bloques del Estudio) ---------- */
    function imagen(url, alt) {
      const caja = el('div', { class: 'tg-img', style: 'margin:6px 0' });
      const img = el('img', { alt, loading: 'lazy', src: url + '&oscuro=' + (G.oscuro() ? 1 : 0) });
      img.addEventListener('error', () => img.replaceWith(el('span', { class: 'tg-suave', texto: 'La imagen LaTeX no está disponible (falta matplotlib en el servidor).' })));
      caja.append(img); return caja;
    }
    const urlL = (grupo, i, extra) => `/api/hito2/latex?grupo=${grupo}&i=${i}&${extra}`;
    /* Ecuaciones con los números actuales: se piden al abrir y se renuevan (si siguen abiertas) cuando cambian los datos. */
    function latexVivo(grupo, bloques, extra) {
      const det = el('details', { style: 'margin-top:8px' }, el('summary', { style: 'cursor:pointer;color:var(--texto2)', texto: 'Ecuaciones en LaTeX con los números actuales' }));
      const cuerpo = el('div'); det.append(cuerpo);
      const pintar = () => { cuerpo.replaceChildren(...bloques.flatMap(([i, t]) => [el('h4', { style: 'margin-top:8px', texto: t }), imagen(urlL(grupo, i, extra()), t)])); };
      det.addEventListener('toggle', () => { if (det.open) pintar(); });
      refrescos.push(() => { if (det.open) pintar(); });
      return det;
    }

    /* ---------- gráfica lineal con bandas verticales/horizontales (SVG) ---------- */
    function grafico(op) {
      const caja = el('div', { class: 'tg-grafica' });
      const lienzo = svg('svg', { role: 'img', 'aria-label': op.titulo });
      const leyenda = el('div', { class: 'leyenda' }, op.series.map((s) => el('span', {}, el('i', { style: 'background:' + s.c }), s.n, ' ', el('b', { class: 'tg-num', 'data-v': s.n }))));
      caja.append(el('h4', { style: 'margin-bottom:2px', texto: op.titulo + (op.unidad ? ' · ' + op.unidad : '') }), lienzo, leyenda);
      const M = { i: 50, d: 12, s: 16, b: 24 }, alto = op.alto || 190;
      let ancho = 0, cur = null;
      const ys = op.series.flatMap((s) => s.y).filter((v) => v !== null && isFinite(v) && (!op.log || v > 0));
      let lo = Math.min(...ys, ...(op.hlineas || []).map((l) => l.y)), hi = Math.max(...ys, ...(op.hlineas || []).map((l) => l.y));
      if (!isFinite(lo)) { lo = 0; hi = 1; }
      if (op.log) { lo = Math.log10(Math.max(lo, 1e-6)); hi = Math.log10(Math.max(hi, 1e-6)); }
      if (hi - lo < 1e-9) hi = lo + 1;
      const pad = (hi - lo) * 0.07; lo -= pad; hi += pad;
      const X0 = op.x[0], X1 = op.x[op.x.length - 1];
      const X = (x) => M.i + (x - X0) / ((X1 - X0) || 1) * (ancho - M.i - M.d);
      const val = (v) => (op.log ? Math.log10(Math.max(v, 1e-6)) : v);
      const Y = (v) => M.s + (1 - (val(v) - lo) / (hi - lo)) * (alto - M.s - M.b);
      const COLB = (t) => `var(--${t}, ${({ ok: '#5B8A4E', aviso: '#C98A2E', falla: '#B5443A' })[t]})`;
      function dibujar() {
        ancho = Math.max(260, caja.clientWidth || 520);
        lienzo.setAttribute('viewBox', `0 0 ${ancho} ${alto}`); lienzo.setAttribute('height', alto); lienzo.replaceChildren();
        for (const b of op.hbandas || []) lienzo.append(svg('rect', { x: M.i, y: Math.min(Y(b.y0), Y(b.y1)), width: ancho - M.i - M.d, height: Math.abs(Y(b.y1) - Y(b.y0)), fill: COLB(b.tipo), opacity: .13 }));
        for (const b of op.vbandas || []) {
          lienzo.append(svg('rect', { x: X(b.x0), y: M.s, width: Math.max(0, X(b.x1) - X(b.x0)), height: alto - M.s - M.b, fill: b.c, opacity: b.o ?? .1 }));
          if (b.et) lienzo.append(svg('text', { x: (X(b.x0) + X(b.x1)) / 2, y: M.s - 4, 'text-anchor': 'middle', 'font-size': 10.5, fill: 'var(--texto2)', texto: b.et }));
        }
        const ticks = [];
        if (op.log) { for (let e = Math.ceil(lo); e <= Math.floor(hi); e++) ticks.push([Math.pow(10, e), '10' + String(e).replace('-', '⁻').replace(/\d/g, (c) => '⁰¹²³⁴⁵⁶⁷⁸⁹'[c])]); } else {
          const r = (hi - lo) / 4, p = Math.pow(10, Math.floor(Math.log10(r))), f = r / p, paso = (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * p;
          for (let v = Math.ceil(lo / paso) * paso; v <= hi; v += paso) ticks.push([v, fmt(Math.abs(v) < paso * 1e-6 ? 0 : v, paso < 1 ? 2 : paso < 10 ? 1 : 0)]);
        }
        for (const [v, et] of ticks) lienzo.append(svg('line', { x1: M.i, x2: ancho - M.d, y1: Y(v), y2: Y(v), stroke: 'var(--borde)' }),
          svg('text', { x: M.i - 6, y: Y(v) + 4, 'text-anchor': 'end', 'font-size': 10.5, fill: 'var(--texto2)', 'font-family': 'var(--mono)', texto: et }));
        for (const l of op.hlineas || []) lienzo.append(svg('line', { x1: M.i, x2: ancho - M.d, y1: Y(l.y), y2: Y(l.y), stroke: COLB(l.tipo), 'stroke-dasharray': '4 3' }));
        const nt = Math.max(2, Math.min(8, Math.floor((ancho - M.i) / 80)));
        for (let k = 0; k <= nt; k++) { const x = X0 + (X1 - X0) * k / nt; lienzo.append(svg('text', { x: X(x), y: alto - 7, 'text-anchor': k === 0 ? 'start' : k === nt ? 'end' : 'middle', 'font-size': 10.5, fill: 'var(--texto2)', 'font-family': 'var(--mono)', texto: fmt(x, op.xdec ?? 1) + (k === nt && op.xunidad ? ' ' + op.xunidad : '') })); }
        if (op.vlinea !== undefined && op.vlinea !== null) lienzo.append(svg('line', { x1: X(op.vlinea), x2: X(op.vlinea), y1: M.s, y2: alto - M.b, stroke: 'var(--acento)', 'stroke-width': 1.4 }));
        for (const s of op.series) {
          let d = '', pen = false;
          s.y.forEach((v, i) => { if (v === null || !isFinite(v) || (op.log && v <= 0)) { pen = false; return; } d += (pen ? 'L' : 'M') + X(op.x[i]).toFixed(1) + ' ' + Y(v).toFixed(1); pen = true; });
          lienzo.append(svg('path', { d, fill: 'none', stroke: s.c, 'stroke-width': 1.7, 'stroke-linejoin': 'round', 'stroke-dasharray': s.dash || null }));
        }
        lienzo.append(svg('line', { class: 'cur', y1: M.s, y2: alto - M.b, stroke: 'var(--tinta)', opacity: 0 })); if (cur !== null) mover(cur);
      }
      function mover(x) {
        cur = x; const l = lienzo.querySelector('.cur'); if (!l) return;
        if (x === null) { l.setAttribute('opacity', 0); leyenda.querySelectorAll('[data-v]').forEach((b) => { b.textContent = ''; }); return; }
        let i = 0, a = 0, b = op.x.length - 1; while (a < b) { const m = (a + b) >> 1; if (op.x[m] < x) a = m + 1; else b = m; } i = a; if (i > 0 && Math.abs(op.x[i - 1] - x) < Math.abs(op.x[i] - x)) i--;
        l.setAttribute('x1', X(op.x[i])); l.setAttribute('x2', X(op.x[i])); l.setAttribute('opacity', .5);
        for (const s of op.series) { const e = [...leyenda.querySelectorAll('[data-v]')].find((n) => n.dataset.v === s.n); if (e) e.textContent = op.log ? exp(s.y[i]) : fmt(s.y[i], op.dec ?? 2); }
        leyenda.dataset.x = op.x[i];
      }
      lienzo.addEventListener('pointermove', (e) => { const r = lienzo.getBoundingClientRect(), px = (e.clientX - r.left) * ancho / r.width; mover(X0 + Math.max(0, Math.min(1, (px - M.i) / (ancho - M.i - M.d))) * (X1 - X0)); });
      lienzo.addEventListener('pointerleave', () => mover(null));
      const ro = new ResizeObserver(() => { if (caja.clientWidth && Math.abs(caja.clientWidth - ancho) > 1) dibujar(); }); ro.observe(caja);
      requestAnimationFrame(dibujar);
      return caja;
    }

    /* ---------- esquema de alambre 3D propio (canvas 2D, proyección ortográfica, gira con el ratón) ---------- */
    function Alambre(cont) {
      const cv = el('canvas', { 'aria-label': 'Esquema 3D del robot' }); cont.append(cv, el('div', { class: 'h2-pista', texto: 'arrastra para girar · rueda para acercar · doble clic para restablecer' }));
      const ctx = cv.getContext('2d'); const C = [170, 0, 260];
      let yaw = -0.8, pitch = 0.45, zoom = 1, esc = null, W = 300, H = 300, dpr = 1;
      const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
      const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
      let B;
      function base() {
        const cp = Math.cos(pitch), sp = Math.sin(pitch), cy = Math.cos(yaw), sy = Math.sin(yaw);
        const f = [-cp * cy, -cp * sy, -sp], r = [-sy, cy, 0]; B = { f, r, u: cross(r, f), s: Math.min(W, H) / 880 * zoom };
      }
      const P = (p) => { const d = [p[0] - C[0], p[1] - C[1], p[2] - C[2]]; return [W / 2 + dot(d, B.r) * B.s, H / 2 + 30 - dot(d, B.u) * B.s, dot(d, B.f)]; };
      const css = (v, d) => getComputedStyle(document.documentElement).getPropertyValue(v).trim() || d;
      function linea(a, b, col, w, dash, alpha = 1) {
        const p = P(a), q = P(b); ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]); ctx.strokeStyle = col; ctx.globalAlpha = alpha; ctx.lineWidth = w; ctx.setLineDash(dash || []); ctx.stroke(); ctx.globalAlpha = 1; ctx.setLineDash([]);
      }
      function dib() {
        base(); ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, W, H); ctx.lineCap = 'round'; ctx.lineJoin = 'round';
        const borde = css('--borde-f', '#D6D2C6'), tinta = css('--tinta', '#141413'), t2 = css('--texto2', '#6B6A65'), ac = css('--acento', '#D97757');
        for (let x = -300; x <= 700; x += 100) linea([x, -400, 0], [x, 400, 0], borde, 1, null, .55);
        for (let y = -400; y <= 400; y += 100) linea([-300, y, 0], [700, y, 0], borde, 1, null, .55);
        ctx.beginPath(); for (let k = 0; k <= 32; k++) { const a = k / 32 * 2 * Math.PI, p = P([70 * Math.cos(a), 70 * Math.sin(a), 0]); k ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]); } ctx.fillStyle = t2; ctx.globalAlpha = .18; ctx.fill(); ctx.globalAlpha = 1;
        if (!esc) return;
        for (const r of esc.robots || []) {
          const pts = r.pts; if (!pts) continue; const col = r.col === 'ac' ? ac : r.col === 'ok' ? css('--ok', '#5B8A4E') : r.col === 'tinta' ? tinta : t2;
          for (let i = 1; i < pts.length; i++) {
            if (r.sel && r.sel === i) { linea(pts[i - 1], pts[i], ac, (r.w || 5) + 3, null, .35); }
            linea(pts[i - 1], pts[i], col, r.w || 5, r.dash, r.alpha ?? 1);
          }
          if (r.ejes) for (const e of r.ejes) linea(e.origen.map((v, k) => v - e.z[k] * 55), e.origen.map((v, k) => v + e.z[k] * 55), t2, 1, [3, 3], .6);
          if (r.puntos !== false) for (const i of [1, 2, 3, 4, 6]) { const p = P(pts[i]); ctx.beginPath(); ctx.arc(p[0], p[1], (r.w || 5) * .75, 0, 7); ctx.fillStyle = r.sel === i ? ac : css('--sup2', '#fff'); ctx.globalAlpha = r.alpha ?? 1; ctx.fill(); ctx.strokeStyle = col; ctx.lineWidth = 1.6; ctx.stroke(); ctx.globalAlpha = 1; }
          if (r.rotulos) { ctx.font = '600 11px ' + css('--sans', 'sans-serif'); ctx.fillStyle = t2; const nombres = { 1: 'J2', 2: 'J3', 3: '', 4: 'J5', 6: '' }; for (const i of [1, 2, 4]) { const p = P(pts[i]); ctx.fillText(nombres[i], p[0] + 8, p[1] - 8); } const p0 = P(pts[0]); ctx.fillText('J1', p0[0] + 10, p0[1] + 4); }
          if (r.etiqueta) { const p = P(pts[pts.length - 1]); ctx.font = '600 11px ' + css('--sans', 'sans-serif'); ctx.fillStyle = col; ctx.globalAlpha = r.alpha ?? 1; ctx.fillText(r.etiqueta, p[0] + 8, p[1] + 4); ctx.globalAlpha = 1; }
        }
        for (const T of esc.triadas || []) {
          const o = [T[0][3], T[1][3], T[2][3]];
          [['#D97757', 0], ['#5B8A4E', 1], ['#4F7CAC', 2]].forEach(([c, k]) => linea(o, [o[0] + T[0][k] * 90, o[1] + T[1][k] * 90, o[2] + T[2][k] * 90], c, 2.4));
          const p = P(o); ctx.beginPath(); ctx.arc(p[0], p[1], 4, 0, 7); ctx.fillStyle = tinta; ctx.fill();
        }
      }
      function ajustar() { const r = cont.getBoundingClientRect(); W = Math.max(200, r.width); H = Math.max(200, r.height); dpr = window.devicePixelRatio || 1; cv.width = W * dpr; cv.height = H * dpr; cv.style.width = W + 'px'; cv.style.height = H + 'px'; dib(); }
      let arr = null;
      cv.addEventListener('pointerdown', (e) => { arr = [e.clientX, e.clientY]; cv.setPointerCapture(e.pointerId); });
      cv.addEventListener('pointermove', (e) => { if (!arr) return; yaw -= (e.clientX - arr[0]) * 0.008; pitch = Math.max(-0.2, Math.min(1.5, pitch + (e.clientY - arr[1]) * 0.008)); arr = [e.clientX, e.clientY]; dib(); });
      cv.addEventListener('pointerup', () => { arr = null; });
      cv.addEventListener('wheel', (e) => { e.preventDefault(); zoom = Math.max(.5, Math.min(3, zoom * (e.deltaY < 0 ? 1.1 : 0.9))); dib(); }, { passive: false });
      cv.addEventListener('dblclick', () => { yaw = -0.8; pitch = 0.45; zoom = 1; dib(); });
      new ResizeObserver(ajustar).observe(cont); ajustar();
      return { fijar(e) { esc = e; dib(); }, redibujar: dib };
    }

    /* ---------- barra de postura compartida ---------- */
    function barraPostura() {
      const caja = el('div', { class: 'tg-tarjeta', style: 'margin-bottom:6px' });
      ref.sliders = []; const grid = el('div', { class: 'h2-postura' });
      for (let i = 0; i < 6; i++) {
        const r = el('input', { type: 'range', min: -180, max: 180, step: 0.5, value: S.q[i], 'aria-label': 'Ángulo J' + (i + 1) }), n = el('input', { type: 'number', step: 0.5, value: S.q[i], 'aria-label': 'J' + (i + 1) + ' grados' });
        const fila = el('div', { class: 'h2-eje' }, el('b', { texto: 'J' + (i + 1) }), r, n);
        const poner = (v) => { if (!isFinite(v)) return; S.q[i] = v; r.value = v; if (document.activeElement !== n) n.value = v; cambioQ(); };
        r.addEventListener('input', () => { S.medida = false; ref.medida.checked = false; poner(parseFloat(r.value)); });
        n.addEventListener('change', () => { S.medida = false; ref.medida.checked = false; poner(parseFloat(n.value)); });
        ref.sliders.push({ r, n, fila }); grid.append(fila);
      }
      ref.medida = el('input', { type: 'checkbox', id: 'h2-medida' });
      ref.medida.addEventListener('change', () => { S.medida = ref.medida.checked; if (S.medida) seguirMedida(Tablero_estado(), true); });
      const predef = (txt, q) => el('button', { class: 'tg-btn', type: 'button', texto: txt, onclick: () => { S.medida = false; ref.medida.checked = false; S.q = q.slice(); sincronizar(); cambioQ(); } });
      caja.append(el('div', { class: 'tg-fila', style: 'align-items:center;gap:10px' }, el('h4', { texto: 'Postura del robot (°)' }),
        el('label', { style: 'display:inline-flex;gap:6px;align-items:center;font-size:12.5px', for: 'h2-medida' }, ref.medida, 'usar postura medida (en vivo)'),
        predef('Casa 0°', [0, 0, 0, 0, 0, 0]), predef('Muñeca singular', [0, 30, -30, 0, 0, 0]), predef('Codo extendido', [0, 30, -77, 0, 50, 0]), predef('Ejemplo', [15, 30, -25, 20, 50, -30]),
        ref.estadoQ = el('span', { class: 'tg-suave', style: 'margin-left:auto' })), grid);
      return caja;
    }
    const Tablero_estado = () => (window.Tablero && window.Tablero.estado) || null;
    function sincronizar() {
      S.q.forEach((v, i) => { const { r, n, fila } = ref.sliders[i]; r.value = v; if (document.activeElement !== n) n.value = +(+v).toFixed(2); const l = S.info && S.info.limites_deg[i]; fila.classList.toggle('fuera', !!l && (v < l[0] - 1e-9 || v > l[1] + 1e-9)); });
      ref.estadoQ.textContent = S.medida ? 'sigue al robot' : 'a mano';
    }
    function seguirMedida(est, forzar) {
      const q = est && est.robot && est.robot.q_deg;
      if (!S.medida || !q || q.length !== 6) return;
      if ((forzar || q.some((v, i) => Math.abs(v - S.q[i]) > 0.1)) && (forzar || Date.now() - S.tUlt > 1200)) { S.tUlt = Date.now(); S.q = q.map((v) => Math.round(v * 100) / 100); sincronizar(); cambioQ(); }
    }
    function cambioQ() {
      sincronizar(); for (const k of Object.keys(SEC)) S.sucio[k] = true;
      prog('q', () => cargar(S.sec), 140);
    }
    function ponerLimites() {
      if (!S.info) return; S.info.limites_deg.forEach((l, i) => { const { r } = ref.sliders[i]; r.min = l[0]; r.max = l[1]; }); sincronizar();
    }
    const error = (sec, e) => { ref[sec + 'Err'].textContent = e ? 'No se pudo calcular: ' + e.message : ''; };
    const nuevo = (sec) => { tok[sec] = (tok[sec] || 0) + 1; return tok[sec]; };

    /* ============================ 1 · CINEMÁTICA DIRECTA ============================ */
    function montarFK(c) {
      ref.fkErr = el('p', { class: 'tg-error-texto', role: 'alert' });
      ref.fkLienzo = el('div', { class: 'h2-lienzo' }); ref.fkW = Alambre(ref.fkLienzo);
      ref.fkPose = el('div'); ref.fkDH = el('div'); ref.fkMat = el('div');
      c.append(ref.fkErr,
        tex('El robot se describe con cuatro parámetros por eslabón (DH clásico, Bahani et al. 2023): a, α, d y θ. Cada fila produce una matriz homogénea ⁱ⁻¹Aᵢ = Rz(θ) · Tz(d) · Tx(a) · Rx(α); el producto de las seis da la pose de la brida y, con la herramienta de 150 mm, la del TCP. Los ejes 2 y 6 llevan un desfase fijo (−90° y +180°) que se suma a q.'),
        el('div', { class: 'tg-fila' }, el('div', { class: 'tg-col', style: 'flex:1.3 1 420px' }, ref.fkLienzo), el('div', { class: 'tg-col', style: 'flex:1 1 320px' }, ref.fkPose)),
        tarjeta('Tabla Denavit-Hartenberg', el('div', { style: 'overflow:auto' }, ref.fkDH)),
        tarjeta('Matrices A₁ … A₆, ⁰T₆ y ⁰T_TCP (traslación en mm)', ref.fkMat),
        tarjeta('Ecuaciones', el('p', { class: 'eq-intro', texto: 'ⁱ⁻¹Aᵢ = Rz(θᵢ) Tz(dᵢ) Tx(aᵢ) Rx(αᵢ)      ⁰T_TCP = ⁰A₁ ⁰… ⁵A₆ · ⁶T_TCP' }),
          imagen(urlL('cinematica', 1, 'q=0,0,0,0,0,0'), 'Transformada DH general'),
          latexVivo('cinematica', [[0, 'Tabla DH con la postura actual'], [8, 'Cinemática directa hasta la brida'], [10, 'Pose del TCP']], () => 'q=' + qs(S.q))));
    }
    async function cargarFK() {
      const t = nuevo('fk');
      try { const d = await api('fk?q=' + qs(S.q)); if (t !== tok.fk) return; error('fk', null); pintarFK(d); } catch (e) { error('fk', e); }
    }
    function pintarFK(d) {
      S.fkDatos = d;
      ref.fkW.fijar({ robots: [{ pts: d.marcos_mm, col: 'ac', w: 6, ejes: d.ejes, rotulos: true, sel: S.fkSel ? S.fkSel : 0 }], triadas: [d.T_tcp] });
      const p = d.pose;
      ref.fkPose.replaceChildren(el('h3', { texto: 'Pose del TCP respecto a la base' }),
        kv([['X', f1(p.x, 2) + ' mm'], ['Y', f1(p.y, 2) + ' mm'], ['Z', f1(p.z, 2) + ' mm'], ['Roll (Rx)', f1(p.roll, 2) + ' °'], ['Pitch (Ry)', f1(p.pitch, 2) + ' °'], ['Yaw (Rz)', f1(p.yaw, 2) + ' °']]),
        el('p', { class: 'tg-suave', style: 'font-size:11.5px', texto: p.convencion }),
        el('div', { style: 'display:flex;gap:8px;flex-wrap:wrap' }, chip(d.dentro_limites ? 'ok' : 'falla', d.dentro_limites ? 'dentro de los límites articulares' : 'algún eje fuera de límites'),
          chip('inactivo', 'origen: ' + ({ medida: 'postura medida', ingresada: 'ingresada', cero: 'ceros' }[d.origen_q] || d.origen_q))),
        el('h4', { style: 'margin-top:12px', texto: 'Brida (tool0)' }), kv([['X · Y · Z', [d.pose_brida.x, d.pose_brida.y, d.pose_brida.z].map((v) => f1(v, 1)).join(' · ') + ' mm']]),
        el('p', { class: 'tg-suave', style: 'font-size:12px', texto: 'Pulsa una fila de la tabla DH para resaltar ese eslabón en el esquema.' }));
      ref.fkDH.replaceChildren(tabla(['i', '#a [mm]', '#α [°]', '#d [mm]', 'θᵢ = qᵢ + desfase', '#θᵢ [°]', 'Límites [°]', 'Estado'],
        d.dh.map((r) => [String(r.i), f1(r.a_mm, 0), f1(r.alpha_deg, 0), f1(r.d_mm, 0), 'q' + r.i + (r.offset_deg ? (r.offset_deg > 0 ? ' + ' : ' − ') + Math.abs(r.offset_deg) + '°' : ''), f1(r.theta_deg, 2),
          f1(r.limite_deg[0], 0) + ' … ' + f1(r.limite_deg[1], 0), chip(r.dentro ? 'ok' : 'falla', r.dentro ? 'ok' : 'fuera')]),
        { clase: (i) => (S.fkSel === i + 1 ? 'sel' : ''), click: (i) => { S.fkSel = S.fkSel === i + 1 ? 0 : i + 1; pintarFK(S.fkDatos); } }));
      const rej = el('div', { class: 'tg-rejilla' });
      const sup = ['⁰¹²³⁴⁵⁶'], sub = '₀₁₂₃₄₅₆';
      d.A.forEach((A, i) => rej.append(el('div', { class: 'tg-tarjeta' }, el('h3', { style: 'margin-bottom:6px', texto: '⁰¹²³⁴⁵'[i] + 'A' + sub[i + 1] }), el('div', { style: 'overflow:auto' }, tablaMatriz(A, { dec: 3 })),
        el('p', { class: 'tg-suave', style: 'font-size:11.5px;margin:4px 0 0', texto: 'acumulada ⁰T' + sub[i + 1] + ': posición (' + d.T0i[i].slice(0, 3).map((r) => f1(r[3], 1)).join(', ') + ') mm' }))));
      ref.fkMat.replaceChildren(rej, el('div', { class: 'tg-fila', style: 'margin-top:14px' },
        el('div', { class: 'tg-col' }, el('h3', { style: 'margin-bottom:6px', texto: '⁰T₆ · brida' }), el('div', { style: 'overflow:auto' }, tablaMatriz(d.T06, { dec: 3 }))),
        el('div', { class: 'tg-col' }, el('h3', { style: 'margin-bottom:6px', texto: '⁶T_TCP · herramienta fija' }), el('div', { style: 'overflow:auto' }, tablaMatriz(d.T6_tcp, { dec: 3 }))),
        el('div', { class: 'tg-col' }, el('h3', { style: 'margin-bottom:6px', texto: '⁰T_TCP = ⁰T₆ · ⁶T_TCP' }), el('div', { style: 'overflow:auto' }, tablaMatriz(d.T_tcp, { dec: 3 })))));
    }

    /* ============================ 2 · CINEMÁTICA INVERSA ============================ */
    function montarIK(c) {
      ref.ikErr = el('p', { class: 'tg-error-texto', role: 'alert' });
      const I = S.ik, camp = (k, et, st = 1) => { const i = num(I[k], { step: st, on: (v) => { if (isFinite(v)) I[k] = v; }, et }); ref['ik_' + k] = i; return el('label', {}, et, i); };
      const modo = el('select', { 'aria-label': 'Origen de la pose objetivo', onchange: () => { I.modo = modo.value; ref.ikCampos.style.opacity = I.modo === 'q' ? .45 : 1; } },
        el('option', { value: 'q', texto: 'Desde la FK de la postura actual' }), el('option', { value: 'pose', texto: 'Pose objetivo (X, Y, Z, RPY)' }));
      ref.ikCampos = el('div', { class: 'campos', style: 'margin:0;opacity:.45' }, camp('x', 'X [mm]'), camp('y', 'Y [mm]'), camp('z', 'Z [mm]'), camp('r', 'Roll [°]'), camp('p', 'Pitch [°]'), camp('yw', 'Yaw [°]'));
      const copiar = el('button', { class: 'tg-btn', type: 'button', texto: 'Copiar la FK actual a los campos', onclick: () => { const d = S.fkDatos; if (!d) return; const p = d.pose; Object.assign(I, { x: p.x, y: p.y, z: p.z, r: p.roll, p: p.pitch, yw: p.yaw }); for (const k of ['x', 'y', 'z', 'r', 'p', 'yw']) ref['ik_' + k].value = +I[k].toFixed(3); } });
      const ir = el('button', { class: 'tg-btn primario', type: 'button', texto: 'Resolver', onclick: () => { cargarIK(); } });
      ref.ikLienzo = el('div', { class: 'h2-lienzo' }); ref.ikW = Alambre(ref.ikLienzo);
      const fuera = el('input', { type: 'checkbox', checked: true }); fuera.addEventListener('change', () => { I.fuera = fuera.checked; if (I.datos) pintarIK(I.datos); });
      ref.ikRes = el('div'); ref.ikPasos = el('div'); ref.ikTabla = el('div');
      c.append(ref.ikErr,
        tex('Pieper desacopla la inversa porque el IRB 120 tiene muñeca esférica: los ejes 4, 5 y 6 se cortan en el centro de muñeca, cuya posición depende solo de q1, q2 y q3. Resulta 2 (brazo) × 2 (codo) × 2 (muñeca) = 8 ramas; cada una se verifica reinyectándola en la FK, y la elegida es la más cercana a la postura de referencia que no esté cerca de una singularidad ni de los topes.'),
        el('div', { class: 'tg-fila', style: 'align-items:end;gap:10px' }, el('label', { class: 'tg-suave', style: 'display:grid;gap:2px;font-size:11.5px' }, 'Pose objetivo', modo), ref.ikCampos, copiar, ir),
        el('p', { class: 'tg-suave', style: 'font-size:12px;margin:4px 0', texto: 'La postura de referencia q_ref (para elegir rama) es la de la barra superior. Orientación: R = Rz(yaw) Ry(pitch) Rx(roll); posición del TCP (150 mm) respecto a la base.' }),
        ref.ikRes,
        el('div', { class: 'tg-fila', style: 'margin-top:12px' }, el('div', { class: 'tg-col', style: 'flex:1.2 1 420px' }, ref.ikLienzo,
          el('label', { style: 'display:inline-flex;gap:6px;align-items:center;font-size:12px;margin-top:6px' }, fuera, 'mostrar ramas existentes pero fuera de límites (gris)'),
          el('p', { class: 'tg-suave', style: 'font-size:12px;margin:4px 0', texto: 'Coral: rama elegida · verde: otras ramas admisibles · gris discontinuo: existen pero violan un límite. Todas terminan en el mismo TCP.' })),
          el('div', { class: 'tg-col', style: 'flex:1 1 360px' }, ref.ikPasos)),
        tarjeta('Las 8 ramas de Pieper', el('p', { class: 'tg-suave', style: 'font-size:12px', texto: 'Pulsa una fila para explicarla paso a paso. e_p y e_R son el error de la FK al reinyectar la rama (criterio de aceptación: 1 µm y 1 µrad).' }), el('div', { style: 'overflow:auto' }, ref.ikTabla)),
        tarjeta('Ecuaciones', el('p', { class: 'eq-intro', texto: 'p_wc = p_TCP − (150 + d₆) · z   ·   cos q₃′ = (s² − L₂² − L₃²) / (2 L₂ L₃)   ·   ³R₆ = ⁰R₃ᵀ · R_obj = Rz(q₄) Ry(−q₅) Rz(q₆ + π)' }),
          tex('d₆ = 72 mm, L₂ = 270 mm, L₃ = √(d₄² + a₃²) = 310 mm, desfase δ = atan2(a₃, d₄) = 13,05°. Los bloques LaTeX de cinemática (FK) de la sección 1 se usan para comprobar cada rama.')));
    }
    async function cargarIK() {
      const t = nuevo('ik'), I = S.ik;
      let ruta;
      if (I.modo === 'q') ruta = 'ik?q=' + qs(S.q) + '&ref=' + qs(S.q);
      else ruta = `ik?x=${I.x}&y=${I.y}&z=${I.z}&r=${I.r}&p=${I.p}&yw=${I.yw}&ref=${qs(S.q)}`;
      try { const d = await api(ruta); if (t !== tok.ik) return; error('ik', null); I.datos = d; if (I.sel === null || !d.ramas[I.sel - 1] || !d.ramas[I.sel - 1].real) I.sel = d.elegida || (d.ramas.find((r) => r.real) || {}).rama || 1; pintarIK(d); } catch (e) { error('ik', e); }
    }
    function pintarIK(d) {
      const I = S.ik, sel = d.ramas[I.sel - 1];
      const o = d.objetivo || {};
      poner(ref.ikRes, el('div', { class: 'tg-fila', style: 'align-items:center;gap:10px' }, chip(d.alcanzable ? 'ok' : 'falla', d.alcanzable ? 'alcanzable' : 'no alcanzable'),
        el('span', { class: 'tg-num', texto: `Objetivo: X ${f1(d.p_tcp_mm[0], 1)} · Y ${f1(d.p_tcp_mm[1], 1)} · Z ${f1(d.p_tcp_mm[2], 1)} mm · RPY ${f1(d.tcp_pose_rpy.roll, 1)}°, ${f1(d.tcp_pose_rpy.pitch, 1)}°, ${f1(d.tcp_pose_rpy.yaw, 1)}°` }),
        d.elegida ? chip('ok', 'elegida: rama ' + d.elegida) : null),
        el('p', { class: 'tg-suave', style: 'margin:6px 0 0', texto: d.veredicto }),
        d.motivo_elegida ? el('p', { style: 'margin:4px 0 0;max-width:100ch', texto: 'Por qué la elegida: ' + d.motivo_elegida }) : null,
        el('p', { class: 'tg-suave', style: 'font-size:12px;margin:2px 0', texto: d.criterio.texto }));
      // esquema con las ramas fantasma
      const robots = [];
      for (const r of d.ramas) {
        if (!r.marcos_mm || !r.real) continue;
        if (r.elegida) continue;
        if (r.aceptada) robots.push({ pts: r.marcos_mm, col: 'ok', w: 3.2, alpha: .65, puntos: false, etiqueta: String(r.rama) });
        else if (I.fuera) robots.push({ pts: r.marcos_mm, col: 'g', w: 2, dash: [5, 4], alpha: .4, puntos: false });
      }
      const el_ = d.ramas.find((r) => r.elegida);
      if (el_) robots.push({ pts: el_.marcos_mm, col: 'ac', w: 6, etiqueta: String(el_.rama), rotulos: false });
      if (sel && sel.marcos_mm && !sel.elegida) robots.push({ pts: sel.marcos_mm, col: 'tinta', w: 4, alpha: .9, etiqueta: String(sel.rama) });
      ref.ikW.fijar({ robots, triadas: [d.T_tcp] });
      // tabla de ramas
      const q6 = (r) => { const q = r.q_deg || r.q_crudo_deg; return q ? q.map((v) => f1(v, 1)) : Array(6).fill('—'); };
      ref.ikTabla.replaceChildren(tabla(['#N°', 'Brazo', 'Codo', 'Muñeca', '#q1', '#q2', '#q3', '#q4', '#q5', '#q6', 'Existe', 'Límites', '#e_p [mm]', '#e_R [°]', '#σ_min', '#‖W Δq‖', 'Estado'],
        d.ramas.map((r) => [String(r.rama), r.brazo, r.codo, r.muneca, ...q6(r), chip(r.real ? 'ok' : 'falla', r.real ? 'sí' : '|cos|>1'),
          r.real ? chip(r.en_limites ? 'ok' : 'falla', r.en_limites ? 'ok' : 'J' + r.fuera_de_limites.join(',')) : '—', exp(r.e_p_mm), exp(r.e_R_deg), r.sigma_min === null ? '—' : f1(r.sigma_min, 3),
          r.costo === null ? '—' : f1(r.costo, 3), r.estado]),
        { clase: (i) => [d.ramas[i].elegida ? 'fila-eleg' : d.ramas[i].aceptada ? 'fila-ok' : 'fila-poco', I.sel === i + 1 ? 'sel' : ''].join(' '), click: (i) => { I.sel = i + 1; pintarIK(d); } }));
      pintarPasos(d, sel);
    }
    function pintarPasos(d, sel) {
      const c = ref.ikPasos, K = d.constantes_mm, ai = sel ? (sel.brazo === 'frente' ? 0 : 1) : 0, ei = sel ? (sel.codo === 'arriba' ? 0 : 1) : 0;
      const br = d.brazos[ai], cod = br.codos[ei], v3 = (v) => '(' + v.map((a) => f1(a, 2)).join(', ') + ')';
      const paso = (n, titulo, texto, ...nums) => el('div', { class: 'h2-paso' }, el('i', { texto: n }), el('div', {}, el('h4', { texto: titulo }), el('p', { texto }), ...nums.filter(Boolean).map((t) => (typeof t === 'string' ? el('p', { class: 'num', texto: t }) : t))));
      poner(c, el('h3', { texto: 'Algoritmo paso a paso' + (sel ? ' · rama ' + sel.rama + ' (' + sel.brazo + ', codo ' + sel.codo + ', ' + sel.muneca + ')' : '') }),
        paso(1, 'De TCP a brida', d.pasos[0].texto, 'p_TCP = ' + v3(d.p_tcp_mm) + ' mm', 'z = ' + v3(d.z6), 'p_tool0 = ' + v3(d.p_tool0_mm) + ' mm'),
        paso(2, 'Centro de muñeca', d.pasos[1].texto, 'p_wc = ' + v3(d.centro_muneca_mm) + ' mm',
          `s = distancia hombro–muñeca = ${f1(d.distancia_hombro_muneca_mm, 2)} mm  (alcance ${f1(d.alcance_mm[0], 1)} … ${f1(d.alcance_mm[1], 1)} mm)`),
        paso(3, 'θ1 · dos ramas', d.pasos[2].texto, `radio en planta = ${f1(d.radial_muneca_mm, 2)} mm`, `q1 (frente) = ${f1(d.brazos[0].q1_deg, 2)}°    q1 (atrás) = ${f1(d.brazos[1].q1_deg, 2)}°`),
        paso(4, 'θ2, θ3 · codo arriba / abajo', d.pasos[3].texto, `brazo ${br.brazo}: r = ${f1(br.radial_mm, 2)} mm, h = z − d₁ = ${f1(br.altura_mm, 2)} mm, s = ${f1(br.s_mm, 2)} mm`,
          `cos = ${f1(br.cos_codo, 4)}  → ${br.real ? 'existe' : 'no existe (|cos| > 1, fuera del espacio de trabajo)'}`,
          ...br.codos.map((e) => e.real ? `codo ${e.codo}: q2 = ${f1(e.q2_deg, 2)}°, q3 = ${f1(e.q3_deg, 2)}°` : `codo ${e.codo}: —`)),
        paso(5, 'θ4, θ5, θ6 · muñeca (q5 > 0 / q5 < 0)', d.pasos[4].texto,
          cod.real ? el('div', { style: 'overflow:auto;margin:4px 0' }, el('p', { class: 'num', texto: `³R₆ (brazo ${br.brazo}, codo ${cod.codo}), sen β = ${f1(cod.sin_beta, 4)}` }), mat3(cod.R36, 4)) : 'sin muñeca: el brazo no llega',
          ...cod.munecas.map((m) => `${m.muneca}: q4 = ${f1(m.q4_deg, 2)}°, q5 = ${f1(m.q5_deg, 2)}°, q6 = ${f1(m.q6_deg, 2)}°${m.singular ? '  (muñeca singular: q4 y q6 no son únicos)' : ''}  → rama ${m.rama}`)),
        sel && sel.real ? paso('✓', 'Verificación por FK', 'Se reinyecta la rama en la FK y se compara con la pose pedida.', `e_p = ${exp(sel.e_p_mm)} mm · e_R = ${exp(sel.e_R_deg)} ° · ${sel.estado}`) : null);
    }

    /* ============================ 3 · JACOBIANO ============================ */
    function montarJac(c) {
      ref.jacErr = el('p', { class: 'tg-error-texto', role: 'alert' }); ref.jacRes = el('div'); ref.jacBar = el('div');
      const eje = el('select', { 'aria-label': 'Eje a barrer', onchange: () => { S.jac.eje = +eje.value; prog('bar', cargarBarrido, 50); } }, [1, 2, 3, 4, 5, 6].map((i) => el('option', { value: i, texto: 'barrer J' + i, selected: i === S.jac.eje })));
      const eje2 = el('select', { 'aria-label': 'Segundo eje del mapa', onchange: () => { S.jac.eje2 = +eje2.value; prog('bar', cargarBarrido, 50); } }, [0, 1, 2, 3, 4, 5, 6].map((i) => el('option', { value: i, texto: i ? 'mapa con J' + i : 'sin mapa', selected: i === S.jac.eje2 })));
      ref.jacGraf = el('div'); ref.jacMapa = el('div'); ref.jacBarErr = el('p', { class: 'tg-error-texto' });
      c.append(ref.jacErr,
        tex('El Jacobiano geométrico J(q) (6×6) lleva las velocidades articulares al twist del TCP: [v; ω] = J(q) q̇. La columna i de una junta de giro es [zᵢ₋₁ × (p_TCP − pᵢ₋₁); zᵢ₋₁]. Cuando J pierde rango el robot no puede moverse en alguna dirección cartesiana y q̇ = J⁻¹[v; ω] crece sin límite: eso es una singularidad. El proyecto vigila σ_min (aviso < 0,04, bloqueo < 0,02) y el número de condición κ = σ_max/σ_min (aviso ≥ 150, bloqueo ≥ 500).'),
        ref.jacRes,
        tarjeta('Barrido de un eje: dónde aparecen las singularidades', el('div', { class: 'campos' }, eje, eje2, el('span', { class: 'tg-suave', style: 'font-size:12px', texto: 'los otros ejes quedan como en la barra de postura' })), ref.jacBarErr, ref.jacGraf, ref.jacMapa),
        tarjeta('Ecuaciones', el('p', { class: 'eq-intro', texto: 'J(q) = [z × (p − pᵢ)  ;  z],    det J = det(Jₚ brazo) · (± sen q₅),    κ = σ_max / σ_min' }),
          imagen(urlL('jacobiano', 0, 'q=0,0,0,0,0,0'), 'Definición del Jacobiano'),
          latexVivo('jacobiano', [[1, 'Jacobiano en la postura actual'], [2, 'Determinante'], [3, 'Valores singulares y condición']], () => 'q=' + qs(S.q))));
    }
    async function cargarJac() {
      const t = nuevo('jac');
      try { const d = await api('jacobiano?q=' + qs(S.q)); if (t !== tok.jac) return; error('jac', null); pintarJac(d); } catch (e) { error('jac', e); }
      cargarBarrido();
    }
    function pintarJac(d) {
      const mx = d.sigma[0] || 1, fila = (s, i) => el('div', { class: 'barra-sig' }, el('b', { texto: 'σ' + (i + 1) }), el('div', {}, el('i', { style: `width:${Math.max(1, 100 * s / mx)}%;background:${s < 0.02 ? 'var(--error)' : s < 0.04 ? 'var(--aviso)' : 'var(--acento)'}` })), el('span', { class: 'tg-num', style: 'text-align:right', texto: f1(s, 4) }));
      const cab = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'], filas = ['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz'];
      const dir = (v, nom) => el('div', { class: 'tg-num', style: 'font-size:12px;margin:3px 0', texto: v.map((a, i) => `${nom[i]} ${f1(a, 3)}`).join('   ') });
      poner(ref.jacRes, el('div', { class: 'tg-fila', style: 'gap:22px' },
        el('div', { class: 'tg-col', style: 'flex:1.4 1 420px' }, el('h3', { style: 'margin-bottom:6px', texto: 'J(q) · 6×6' }), el('div', { style: 'overflow:auto' }, tablaMatriz(d.J, { dec: 4, homogenea: false })),
          el('p', { class: 'tg-suave', style: 'font-size:12px;margin:4px 0', texto: 'Columnas J1…J6 · filas 1–3 velocidad lineal (m/s por rad/s), filas 4–6 velocidad angular (rad/s por rad/s).' }),
          el('p', { class: 'tg-num', style: 'margin:6px 0', texto: `Comparación con el Jacobiano numérico (diferencias centrales de la FK): máx |J − J_num| = ${exp(d.dif_max)}` }),
          chip(d.dif_max < 1e-6 ? 'ok' : 'falla', d.dif_max < 1e-6 ? 'coincide' : 'no coincide')),
        el('div', { class: 'tg-col', style: 'flex:1 1 320px' }, el('h3', { style: 'margin-bottom:6px', texto: 'Valores singulares (SVD)' }), d.sigma.map(fila),
          el('div', { class: 'tg-fila', style: 'margin-top:8px;align-items:center;gap:8px' }, el('span', { class: 'grande', texto: 'σ_min ' + f1(d.sigma_min, 4) }), chip(d.estado_sigma, { ok: 'lejos', aviso: 'aviso', falla: 'bloqueo' }[d.estado_sigma])),
          el('div', { class: 'tg-fila', style: 'align-items:center;gap:8px' }, el('span', { class: 'tg-num', texto: 'κ = ' + (d.kappa === null ? '∞' : f1(d.kappa, 1)) }), chip(d.estado_kappa, { ok: 'bien condicionado', aviso: 'aviso', falla: 'bloqueo' }[d.estado_kappa])),
          kv([['det J', exp(d.det)], ['rango (tol. 1e-6)', d.rango + ' de 6'], ['1/σ_min (amplificación de q̇)', d.amplificacion === null ? '∞' : f1(d.amplificacion, 1)]]))),
        el('div', { class: 'tg-fila', style: 'margin-top:10px;gap:22px' },
          el('div', { class: 'tg-col' }, el('h4', { texto: 'Dirección cartesiana más débil (u_min del SVD)' }), dir(d.u_min.slice(0, 3), filas.slice(0, 3)), dir(d.u_min.slice(3), filas.slice(3)),
            el('p', { class: 'tg-suave', style: 'font-size:12px', texto: 'Componente dominante: ' + d.u_min_dominante + '. Es la dirección del twist donde el TCP rinde menos.' })),
          el('div', { class: 'tg-col' }, el('h4', { texto: 'Movimiento articular asociado (v_min)' }), dir(d.v_min, cab),
            el('p', { class: 'tg-suave', style: 'font-size:12px', texto: 'J v_min = σ_min u_min: moverse así casi no mueve el TCP; pedir un twist unitario en u_min exige q̇ = v_min/σ_min.' })),
          el('div', { class: 'tg-col' }, el('h4', { texto: 'Determinante factorizado' }), kv([['|det J|', exp(d.abs_det)], ['|det Jₚ brazo|·|sen q5|', exp(d.det_producto)], ['sen q5', f1(d.sin_q5, 4)]]),
            el('p', { class: 'tg-suave', style: 'font-size:12px', texto: 'Con el centro de muñeca como referencia J es triangular por bloques: si q5 = 0 los ejes 4 y 6 se alinean y J pierde un rango.' }))));
    }
    async function cargarBarrido() {
      const t = nuevo('bar');
      try { const d = await api(`barrido?q=${qs(S.q)}&eje=${S.jac.eje}&eje2=${S.jac.eje2 === S.jac.eje ? 0 : S.jac.eje2}`); if (t !== tok.bar) return; ref.jacBarErr.textContent = ''; pintarBarrido(d); } catch (e) { ref.jacBarErr.textContent = 'No se pudo calcular el barrido: ' + e.message; }
    }
    function pintarBarrido(d) {
      const tr = (l) => (l.length ? l.map((a) => `${f1(a[0], 0)}° … ${f1(a[1], 0)}°`).join(' ; ') : 'ninguno');
      ref.jacGraf.replaceChildren(grafico({ titulo: 'σ_min al barrer J' + d.eje, unidad: '', x: d.x_deg, xunidad: '°', xdec: 0, series: [{ n: 'σ_min', c: 'var(--acento)', y: d.sigma_min }], log: true, alto: 210, vlinea: d.actual_deg,
        hbandas: [{ y0: 1e-6, y1: SIG[1], tipo: 'falla' }, { y0: SIG[1], y1: SIG[0], tipo: 'aviso' }], hlineas: [{ y: SIG[0], tipo: 'aviso' }, { y: SIG[1], tipo: 'falla' }] }),
        grafico({ titulo: 'κ = σ_max/σ_min al barrer J' + d.eje, x: d.x_deg, xunidad: '°', xdec: 0, series: [{ n: 'κ', c: '#4F7CAC', y: d.kappa.map((v) => (v === null ? 1e9 : Math.min(v, 1e9))) }], log: true, alto: 170, vlinea: d.actual_deg,
          hlineas: [{ y: 150, tipo: 'aviso' }, { y: 500, tipo: 'falla' }] }),
        el('p', { class: 'tg-suave', style: 'font-size:12.5px', texto: `Línea coral: la postura actual (J${d.eje} = ${f1(d.actual_deg, 1)}°). Bandas: ámbar entre 0,02 y 0,04, rojo por debajo de 0,02. Tramos en aviso: ${tr(d.tramos_aviso)}. Tramos en bloqueo: ${tr(d.tramos_bloqueo)}.` }));
      ref.jacMapa.replaceChildren();
      if (d.mapa) {
        const m = d.mapa, cv = el('canvas', { class: 'mapa', width: 41, height: 41, 'aria-label': 'Mapa de σ_min' }), tip = el('p', { class: 'tg-num tg-suave', style: 'font-size:12px;margin:4px 0', texto: 'Pasa el ratón por el mapa para leer σ_min.' });
        const g = cv.getContext('2d'), im = g.createImageData(41, 41);
        const rampa = (s) => { const t = Math.max(0, Math.min(1, (Math.log10(Math.max(s, 1e-4)) + 4) / 4)); const a = [181, 68, 58], b = [201, 138, 46], c = [91, 138, 78], d_ = [235, 232, 222];
          const mezcla = (x, y, k) => x.map((v, i) => v + (y[i] - v) * k); return t < .4 ? mezcla(a, b, t / .4) : t < .65 ? mezcla(b, c, (t - .4) / .25) : mezcla(c, d_, (t - .65) / .35); };
        for (let i = 0; i < 41; i++) for (let j = 0; j < 41; j++) { const o = ((40 - i) * 41 + j) * 4, [r, gg, b] = rampa(m.z[i][j]); im.data.set([r, gg, b, 255], o); }
        g.putImageData(im, 0, 0); cv.style.imageRendering = 'pixelated';
        const marco = el('div', { style: 'position:relative;max-width:520px' }, cv);
        const lim = (v, a) => (v - a[0]) / (a[a.length - 1] - a[0]);
        const px = lim(m.actual_deg[0], m.x_deg), py = lim(m.actual_deg[1], m.y_deg);
        marco.append(el('div', { style: `position:absolute;left:${px * 100}%;bottom:${py * 100}%;width:12px;height:12px;margin:0 0 -6px -6px;border:2px solid var(--tinta);border-radius:50%;pointer-events:none` }));
        cv.addEventListener('pointermove', (e) => { const r = cv.getBoundingClientRect(), a = Math.min(40, Math.max(0, Math.floor((e.clientX - r.left) / r.width * 41))), b = Math.min(40, Math.max(0, Math.floor((1 - (e.clientY - r.top) / r.height) * 41)));
          tip.textContent = `J${m.ejes[0]} = ${f1(m.x_deg[a], 0)}°, J${m.ejes[1]} = ${f1(m.y_deg[b], 0)}° → σ_min = ${f1(m.z[b][a], 4)}`; });
        ref.jacMapa.append(el('h4', { style: 'margin-top:14px', texto: `Mapa de σ_min: J${m.ejes[0]} (horizontal) × J${m.ejes[1]} (vertical)` }), marco, tip,
          el('p', { class: 'tg-suave', style: 'font-size:12px', texto: 'Rojo: bloqueo (σ_min < 0,02) · ámbar: aviso · verde y crema: lejos de singularidad. El círculo es la postura actual.' }));
      }
    }
    const SIG = [0.04, 0.02];

    /* ============================ 4 · LSPB ============================ */
    function montarLSPB(c) {
      ref.lErr = el('p', { class: 'tg-error-texto', role: 'alert' }); ref.lRes = el('div'); ref.lGraf = el('div');
      const L = S.lspb, seis = el('div', { class: 'seis' }); ref.lqf = [];
      L.qf.forEach((v, i) => { const n = num(v, { step: 1, et: 'qf J' + (i + 1), on: (x) => { if (isFinite(x)) { L.qf[i] = x; prog('l', () => cargar('lspb'), 200); } } }); ref.lqf.push(n); seis.append(el('label', { class: 'tg-suave', style: 'display:grid;gap:2px;font-size:11.5px' }, 'qf J' + (i + 1), n)); });
      const vel = el('input', { type: 'range', min: 1, max: 100, value: L.vel, style: 'width:200px;accent-color:var(--acento)', 'aria-label': 'Velocidad en porcentaje' }), vtxt = el('b', { class: 'tg-num', texto: L.vel + ' %' });
      vel.addEventListener('input', () => { L.vel = +vel.value; vtxt.textContent = L.vel + ' %'; prog('l', () => cargar('lspb'), 160); });
      const desde = el('button', { class: 'tg-btn', type: 'button', texto: 'qf = q0 + 30° en cada eje', onclick: () => { L.qf = S.q.map((v) => Math.max(-100, Math.min(100, v + 30))); L.qf.forEach((v, i) => { ref.lqf[i].value = v; }); cargar('lspb'); } });
      c.append(ref.lErr,
        tex('LSPB (Linear Segment with Parabolic Blends): un trapecio de velocidad. Arranca en reposo con aceleración constante, cruza a velocidad constante y frena hasta quedar en reposo. Los seis ejes comparten el tiempo de mezcla t_b y el total t_f, y llegan a la vez; el menor t_f factible respeta |V| ≤ vmax y |a| ≤ amax en cada eje (vmax = factor · datasheet ABB; amax = vmax / 0,25 s, supuesto de diseño declarado).'),
        el('div', { class: 'tg-fila', style: 'align-items:end;gap:16px' }, el('div', {}, el('p', { class: 'tg-suave', style: 'margin:0 0 2px;font-size:11.5px', texto: 'q0 = postura de la barra superior; q_f [°]' }), seis), el('label', { class: 'tg-suave', style: 'display:grid;gap:2px;font-size:11.5px' }, 'Velocidad (factor de vmax)', el('span', { style: 'display:flex;gap:8px;align-items:center' }, vel, vtxt)), desde),
        ref.lRes, ref.lGraf,
        tarjeta('Ecuaciones', imagen(urlL('lspb', 0, 'q=0,0,0,0,0,0&qf=10,10,10,10,10,10&vel=30'), 'Perfil LSPB'),
          latexVivo('lspb', [[1, 'Valores numéricos del eje dominante'], [2, 'Los seis ejes sincronizados']], () => `q=${qs(S.q)}&qf=${qs(S.lspb.qf)}&vel=${S.lspb.vel}`)));
    }
    async function cargarLSPB() {
      const t = nuevo('lspb');
      try { const d = await api(`lspb?q0=${qs(S.q)}&qf=${qs(S.lspb.qf)}&vel=${S.lspb.vel}`); if (t !== tok.lspb) return; error('l', null); pintarLSPB(d); } catch (e) { error('l', e); }
    }
    function pintarLSPB(d) {
      const tb = d.tb, tf = d.tf, cols = (m) => [0, 1, 2, 3, 4, 5].map((i) => ({ n: 'J' + (i + 1), c: COL[i], y: m.map((f) => f[i]) }));
      const vb = [{ x0: 0, x1: tb, c: 'var(--acento)', o: .12, et: 'acelera' }, { x0: tb, x1: tf - tb, c: 'var(--ok)', o: .07, et: 'crucero' }, { x0: tf - tb, x1: tf, c: 'var(--acento)', o: .12, et: 'frena' }];
      const base = { x: d.t, xunidad: 's', xdec: 2, vbandas: vb, alto: 190 };
      ref.lGraf.replaceChildren(el('div', { class: 'tg-fila' },
        el('div', { class: 'tg-col' }, grafico({ ...base, titulo: 'Posición q(t)', unidad: '°', series: cols(d.q_deg), dec: 1 })),
        el('div', { class: 'tg-col' }, grafico({ ...base, titulo: 'Velocidad q̇(t)', unidad: '°/s', series: cols(d.qd_deg_s), dec: 1 })),
        el('div', { class: 'tg-col' }, grafico({ ...base, titulo: 'Aceleración q̈(t)', unidad: '°/s²', series: cols(d.qdd_deg_s2), dec: 0 }))));
      const k = d.check;
      const ok = (b) => chip(b ? 'ok' : 'falla', b ? 'cumple' : 'falla');
      poner(ref.lRes, d.sin_movimiento ? chip('aviso', 'q0 = qf: sin movimiento (t_f = 1 s, t_b = 0,5 s de relleno)') : null,
        el('div', { class: 'tg-fila', style: 'gap:22px;margin-top:8px' },
          el('div', { class: 'tg-col' }, el('h3', { style: 'margin-bottom:6px', texto: 'Tiempos' }), kv([['t_b (mezcla)', f1(tb, 3) + ' s'], ['t_f (total)', f1(tf, 3) + ' s'], ['t_f − 2 t_b (crucero)', f1(d.t_crucero, 3) + ' s'], ['eje dominante', 'J' + d.eje_dominante], ['limita', d.regimen === 'velocidad' ? 'velocidad (crucero a vmax)' : 'aceleración']]),
            el('p', { class: 'tg-suave', style: 'font-size:12px', texto: `K = máx Δq/amax = ${f1(d.K, 3)} s² (t_b (t_f − t_b) ≥ K) · D_v = máx Δq/vmax = ${f1(d.Dv, 3)} s (t_f − t_b ≥ D_v).` })),
          el('div', { class: 'tg-col' }, el('h3', { style: 'margin-bottom:6px', texto: 'check_trajectory' }), el('table', { class: 'tg-tabla' }, el('tbody', {}, [
            ['Parte en reposo (|q̇(0)|)', exp(k.v_inicial) + ' °/s', ok(k.v_inicial < 1e-6)], ['Termina en reposo (|q̇(t_f)|)', exp(k.v_final) + ' °/s', ok(k.v_final < 1e-6)],
            ['Error de posición inicial / final', exp(k.error_q_inicial) + ' / ' + exp(k.error_q_final) + ' rad', ok(Math.max(k.error_q_inicial, k.error_q_final) < 1e-6)],
            ['Salto de q y q̇ en las mezclas', exp(k.salto_q) + ' / ' + exp(k.salto_v), ok(Math.max(k.salto_q, k.salto_v) < 1e-6)],
            ['Margen de velocidad (mín vmax − |V|)', f1(k.margen_v, 2) + ' °/s', ok(k.margen_v >= -1e-9)], ['Margen de aceleración (mín amax − |a|)', f1(k.margen_a, 1) + ' °/s²', ok(k.margen_a >= -1e-9)]]
            .map((r) => el('tr', {}, el('td', { texto: r[0] }), el('td', { class: 'n', texto: r[1] }), el('td', {}, r[2])))))),
          el('div', { class: 'tg-col', style: 'flex:2 1 420px' }, el('h3', { style: 'margin-bottom:6px', texto: 'Por eje' }), el('div', { style: 'overflow:auto' }, tabla(['Eje', '#Δq [°]', '#V [°/s]', '#vmax', '#uso v', '#a [°/s²]', '#amax', '#uso a', 'qf en límites'],
            d.ejes.map((e) => ['J' + e.eje, f1(e.dq_deg, 1), f1(e.V_deg_s, 1), f1(e.vmax_deg_s, 0), f1(e.uso_v * 100, 0) + ' %', f1(e.a_deg_s2, 0), f1(e.amax_deg_s2, 0), f1(e.uso_a * 100, 0) + ' %', chip(e.dentro_limites_q ? 'ok' : 'aviso', e.dentro_limites_q ? 'sí' : 'no')])))),
          el('p', { class: 'tg-suave', style: 'font-size:12px;flex-basis:100%', texto: d.limites.texto + ' ' + (k.paso ? 'La trayectoria pasa todas las comprobaciones.' : 'Alguna comprobación falla: revisa los límites.') })));
    }

    /* ============================ 5 · DINÁMICA ============================ */
    function montarDin(c) {
      ref.dErr = el('p', { class: 'tg-error-texto', role: 'alert' }); ref.dRes = el('div');
      const D = S.din, fila = (clave, tit) => { const s = el('div', { class: 'seis' }); D[clave].forEach((v, i) => s.append(el('label', { class: 'tg-suave', style: 'display:grid;gap:2px;font-size:11.5px' }, 'J' + (i + 1), num(v, { step: 5, et: tit + ' J' + (i + 1), on: (x) => { if (isFinite(x)) { D[clave][i] = x; prog('d', () => cargar('din'), 200); } } })))); return el('div', {}, el('p', { class: 'tg-suave', style: 'margin:0 0 2px;font-size:11.5px', texto: tit }), s); };
      c.append(ref.dErr,
        tex('Modelo de Lagrange del IRB 120 con parámetros inerciales por eslabón (Truc y Lam 2020) más la pinza SMC MHZ2-16D (115 g): τ = M(q) q̈ + C(q, q̇) q̇ + G(q). M es la matriz de inercia (simétrica, definida positiva), C q̇ reúne Coriolis y fuerzas centrífugas (por diferencias finitas de M) y G el efecto de la gravedad. Sirve para ver tendencias, no es una identificación del robot real.'),
        el('div', { class: 'tg-fila', style: 'gap:22px' }, fila('qd', 'q̇ [°/s]'), fila('qdd', 'q̈ [°/s²]')), ref.dRes,
        tarjeta('Ecuaciones', el('p', { class: 'eq-intro', texto: 'τ = M(q) q̈ + C(q, q̇) q̇ + G(q)        1R:  τ = J θ̈ + m g l_c sen θ,  J = I_c + m l_c²' }),
          latexVivo('dinamica', [[0, 'Dinámica inversa'], [1, 'Matriz de inercia'], [2, 'Torques resultantes']], () => `q=${qs(S.q)}&qd=${qs(S.din.qd)}&qdd=${qs(S.din.qdd)}`)));
    }
    async function cargarDin() {
      const t = nuevo('din');
      try { const d = await api(`dinamica?q=${qs(S.q)}&qd=${qs(S.din.qd)}&qdd=${qs(S.din.qdd)}`); if (t !== tok.din) return; error('d', null); pintarDin(d); } catch (e) { error('d', e); }
    }
    function barrasTorque(d) {
      const T = [['Inercia M q̈', d.inercia, 'var(--acento)'], ['Coriolis C q̇', d.coriolis, '#4F7CAC'], ['Gravedad G', d.gravedad, '#5B8A4E'], ['Total τ', d.tau, 'var(--tinta)']];
      const mx = Math.max(1e-6, ...T.flatMap((t) => t[1].map(Math.abs))), W = 560, fila = 62, x0 = 46, an = W - x0 - 70, alto = 6 * fila + 26;
      const s = svg('svg', { viewBox: `0 0 ${W} ${alto}`, role: 'img', 'aria-label': 'Contribución de cada término al torque por eje', style: 'width:100%;max-width:700px' });
      s.append(svg('line', { x1: x0 + an / 2, x2: x0 + an / 2, y1: 0, y2: alto - 18, stroke: 'var(--borde-f)' }), svg('text', { x: x0, y: alto - 4, 'font-size': 10.5, fill: 'var(--texto2)', texto: '−' + f1(mx, 2) + ' N·m' }), svg('text', { x: x0 + an, y: alto - 4, 'text-anchor': 'end', 'font-size': 10.5, fill: 'var(--texto2)', texto: '+' + f1(mx, 2) + ' N·m' }));
      for (let j = 0; j < 6; j++) {
        s.append(svg('text', { x: 4, y: j * fila + 28, 'font-size': 13, 'font-family': 'var(--serif)', 'font-weight': 600, fill: 'var(--tinta)', texto: 'J' + (j + 1) }));
        T.forEach(([n, v, c], k) => { const w = Math.abs(v[j]) / mx * an / 2, x = v[j] >= 0 ? x0 + an / 2 : x0 + an / 2 - w, y = j * fila + 6 + k * 13;
          s.append(svg('rect', { x, y, width: Math.max(w, .8), height: 9, rx: 2, fill: c, opacity: k === 3 ? .9 : .8 }), svg('text', { x: x0 + an + 8, y: y + 8, 'font-size': 10.5, 'font-family': 'var(--mono)', fill: 'var(--texto2)', texto: f1(v[j], 3) })); });
      }
      return el('div', {}, s, el('div', { class: 'leyenda', style: 'display:flex;gap:12px;flex-wrap:wrap;font-size:11.5px' }, T.map(([n, , c]) => el('span', {}, el('i', { style: `display:inline-block;width:10px;height:8px;border-radius:2px;margin-right:5px;background:${c}` }), n))));
    }
    function pintarDin(d) {
      const r = d.modelo_1r;
      ref.dRes.replaceChildren(el('div', { class: 'tg-fila', style: 'gap:22px;margin-top:8px' },
        el('div', { class: 'tg-col', style: 'flex:1.2 1 420px' }, el('h3', { style: 'margin-bottom:6px', texto: 'Contribución de cada término (N·m)' }), barrasTorque(d)),
        el('div', { class: 'tg-col', style: 'flex:1 1 360px' }, el('h3', { style: 'margin-bottom:6px', texto: 'Torque por eje' }), tabla(['Eje', '#M q̈', '#C q̇', '#G', '#τ'], d.tau.map((t, i) => ['J' + (i + 1), f1(d.inercia[i], 3), f1(d.coriolis[i], 3), f1(d.gravedad[i], 3), f1(t, 3)])),
          el('p', { class: 'tg-num', style: 'margin:8px 0', texto: 'máx |τ − inverse_dynamics| = ' + exp(Math.max(...d.tau.map((t, i) => Math.abs(t - d.tau_inverse_dynamics[i]))))}),
          el('div', { style: 'display:flex;gap:8px;flex-wrap:wrap' }, chip(d.M_simetrica ? 'ok' : 'falla', 'M simétrica'), chip(d.M_def_positiva ? 'ok' : 'falla', 'M definida positiva'), chip('inactivo', `autovalores de M: ${exp(d.autovalores_M[0])} … ${exp(d.autovalores_M[5])}`)))),
        tarjeta('Matriz de inercia M(q) [kg·m²]', el('div', { style: 'overflow:auto' }, tablaMatriz(d.M, { dec: 4, homogenea: false })), el('p', { class: 'tg-suave', style: 'font-size:12px', texto: 'Cambia con la postura: la inercia de J1 crece con el brazo extendido; J4–J6 casi no tienen inercia.' })),
        tarjeta('Comparación con el modelo 1R del hombro (junta 2)', el('p', { class: 'tg-suave', style: 'max-width:90ch;line-height:1.5;margin:0 0 8px', texto: 'Se congelan J3–J6 en la postura actual y todo lo que cuelga del hombro (eslabones 2 a 6 y pinza) se trata como un péndulo: τ = J θ̈ + m g l_c sen θ, con θ = q2 + φ₀. Sin Coriolis, porque en un 1R la energía cinética no depende de θ.' }),
          el('div', { class: 'tg-fila', style: 'gap:22px' },
            el('div', { class: 'tg-col' }, kv([['m (eslabones 2–6 + pinza)', f1(r.masa_kg, 3) + ' kg'], ['l_c', f1(r.lc_m * 1000, 1) + ' mm'], ['I_c', f1(r.Ic_kg_m2, 4) + ' kg·m²'], ['J = I_c + m l_c²', f1(r.J_kg_m2, 4) + ' kg·m²'], ['φ₀', f1(r.phi0_deg, 2) + ' °'], ['θ = q2 + φ₀', f1(r.theta_deg, 2) + ' °'], ['m g l_c (máx. gravedad)', f1(r.tau_max_gravedad, 2) + ' N·m']])),
            el('div', { class: 'tg-col' }, tabla(['Torque en J2', '#1R', '#Completo'], [['Inercia J θ̈', f1(r.tau_inercia, 3), '—'], ['Gravedad', f1(r.tau_gravedad, 3), f1(r.g2_completo, 3)], ['Total (solo q̈2, q̇ = 0)', f1(r.tau_total, 3), f1(r.tau2_completo_solo_q2, 3)], ['Total con tus q̇, q̈', '—', f1(r.tau2_completo, 3)]]),
              el('p', { class: 'tg-suave', style: 'font-size:12px', texto: 'Diferencia 1R − completo (solo q̈2): ' + exp(r.dif_total) + ' N·m. Con J3–J6 quietos coinciden; la diferencia aparece al mover los demás ejes (inercia cruzada y Coriolis).' }))),
          grafico({ titulo: 'Gravedad en J2 al barrer q2 (J3–J6 como en la barra)', unidad: 'N·m', x: r.curva_q2_deg, xunidad: '°', xdec: 0, series: [{ n: 'completo', c: 'var(--acento)', y: r.curva_g_completo }, { n: '1R', c: '#4F7CAC', y: r.curva_g_1r, dash: '5 3' }], alto: 180, dec: 2, vlinea: d.q_deg[1] })),
        el('details', { style: 'margin-top:12px' }, el('summary', { style: 'cursor:pointer;color:var(--texto2)', texto: 'Parámetros inerciales por eslabón (Truc y Lam 2020, eslabón 6 con la pinza)' }),
          tabla(['Eslabón', '#masa [kg]', 'centro de masa [m]', 'Ixx, Iyy, Izz [kg·m²]'], d.eslabones.map((e) => ['L' + e.eslabon, f1(e.masa_kg, 3), '(' + e.com_m.map((v) => f1(v, 3)).join(', ') + ')', e.inercia_diag.map((v) => f1(v, 5)).join(', ')]))));
    }

    /* ============================ shell ============================ */
    const SEC = { fk: { m: montarFK, c: cargarFK }, ik: { m: montarIK, c: cargarIK }, jac: { m: montarJac, c: cargarJac }, lspb: { m: montarLSPB, c: cargarLSPB }, din: { m: montarDin, c: cargarDin } };
    function cargar(k) { S.sucio[k] = false; SEC[k].c(); refrescos.forEach((f) => f()); }
    function mostrar(k) {
      S.sec = k; ref.tabs.forEach((b) => b.setAttribute('aria-selected', b.dataset.k === k ? 'true' : 'false'));
      for (const id of Object.keys(SEC)) ref.sec[id].classList.toggle('on', id === k);
      if (S.sucio[k] !== false) cargar(k); else ref.fkW && ref.fkW.redibujar();
      requestAnimationFrame(() => { ref.fkW && ref.fkW.redibujar(); ref.ikW && ref.ikW.redibujar(); window.dispatchEvent(new Event('resize')); });
    }
    function montar(cont) {
      if (!document.getElementById('h2-css')) { const s = document.createElement('style'); s.id = 'h2-css'; s.textContent = CSS; document.head.append(s); }
      const raiz = el('div', { class: 'tg h2', style: 'padding:18px 22px;max-width:1280px;margin:0 auto' });
      ref.tabs = []; ref.sec = {};
      const tabs = el('div', { class: 'tg-tabs', role: 'tablist' });
      for (const [k, t] of SECCIONES) { const b = el('button', { type: 'button', role: 'tab', 'data-k': k, texto: t, 'aria-selected': k === S.sec ? 'true' : 'false', onclick: () => mostrar(k) }); ref.tabs.push(b); tabs.append(b); }
      raiz.append(el('div', { class: 'tg-fila', style: 'align-items:baseline;gap:14px' }, el('h2', { texto: 'Hito 2 · Matemática del robot' }), el('span', { class: 'tg-suave', texto: 'ABB IRB 120 · DH clásico (Bahani et al. 2023) · TCP a 150 mm · solo análisis' })),
        barraPostura(), tabs);
      for (const [k] of SECCIONES) { const c = el('div', { class: 'h2-sec' + (k === S.sec ? ' on' : '') }); ref.sec[k] = c; SEC[k].m(c); raiz.append(c); }
      raiz.append(el('div', { class: 'refs' }, el('b', { texto: 'Referencias' }), el('ul', { style: 'margin:4px 0 0;padding-left:18px' }, el('li', { texto: 'Bahani et al. (2023), Tabla I: parámetros DH clásicos del IRB 120 (desfases q2 −90° y q6 +180°; TCP a 150 mm de la brida).' }),
        el('li', { texto: 'Truc y Lam (2020), ec. 18: masas, centros de masa e inercias por eslabón; pinza SMC MHZ2-16D (115 g).' }), el('li', { texto: 'ABB, Product specification IRB 120: límites y velocidades máximas por eje. El código es el de hito2/irb120, el mismo de la defensa.' }))));
      cont.append(raiz); sincronizar();
      api('info').then((i) => { S.info = i; ponerLimites(); }).catch(() => {});
    }
    function actualizar(estado) { if (S.activa) seguirMedida(estado, false); }
    G.registrar({ id: 'hito2', titulo: 'Hito 2', icono: ICONO, montar, actualizar,
      activar() { S.activa = true; for (const k of Object.keys(SEC)) S.sucio[k] = true; mostrar(S.sec); }, desactivar() { S.activa = false; } });
  }
  if (window.TabGraficos) iniciar();
  else { const s = document.createElement('script'); s.src = '/vistas/graficos.js'; s.onload = iniciar; document.head.append(s); }
})();
