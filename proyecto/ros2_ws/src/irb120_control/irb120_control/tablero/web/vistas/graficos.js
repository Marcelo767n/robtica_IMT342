/* Utilidades compartidas de las vistas de análisis (transformadas.js, estudio.js): DOM, SVG, matrices y gráficas. Sin librerías.
   Todo dato se escribe con textContent. */
(function () {
  'use strict';
  if (window.TabGraficos) return;
  const NS = 'http://www.w3.org/2000/svg';
  const COLORES_EJE = ['#D97757', '#5B8A4E', '#4F7CAC', '#C98A2E', '#8E6BB0', '#2F9A9A'];   // J1…J6, iguales en todas las gráficas

  function el(tag, attrs, ...hijos) {
    const e = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs || {})) {
      if (v === null || v === undefined || v === false) continue;
      if (k === 'class') e.className = v; else if (k === 'texto') e.textContent = v;
      else if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else e.setAttribute(k, v === true ? '' : v);
    }
    for (const h of hijos.flat()) if (h !== null && h !== undefined && h !== false) e.append(h.nodeType ? h : document.createTextNode(String(h)));
    return e;
  }
  function svg(tag, attrs, ...hijos) {
    const e = document.createElementNS(NS, tag);
    for (const [k, v] of Object.entries(attrs || {})) { if (k === 'texto') e.textContent = v; else if (v !== null && v !== undefined) e.setAttribute(k, v); }
    for (const h of hijos.flat()) if (h) e.append(h);
    return e;
  }
  function fmt(x, d = 2) {
    if (x === null || x === undefined || !isFinite(x)) return '—';
    const s = Number(x).toFixed(d);
    return (/^-0(\.0*)?$/.test(s) ? s.slice(1) : s).replace('.', ',');
  }
  function oscuro() {
    const t = document.documentElement.getAttribute('data-theme');
    return t ? t === 'dark' : !!(window.matchMedia && matchMedia('(prefers-color-scheme: dark)').matches);
  }
  function chip(estado, texto) { return el('span', { class: 'tg-chip tg-' + (estado || 'inactivo'), texto }); }

  const CSS = `
.tg { color: var(--tinta,#141413); font-family: var(--sans, system-ui, sans-serif); font-size: 13px; }
.tg h2, .tg h3, .tg h4 { text-transform: none; font-family: var(--serif, Georgia, serif); font-weight: 600; margin: 0; letter-spacing: .005em; }
.tg h2 { font-size: 22px; } .tg h3 { font-size: 16px; } .tg h4 { font-size: 13px; font-family: var(--sans, system-ui); text-transform: uppercase; letter-spacing: .08em; color: var(--texto2,#6B6A65); }
.tg .tg-num, .tg td.n, .tg .mono { font-family: var(--mono, ui-monospace, monospace); font-variant-numeric: tabular-nums; }
.tg .tg-tarjeta { background: var(--sup,#FAF9F5); border: 1px solid var(--borde,#E5E2D9); border-radius: 10px; padding: 14px 16px; }
.tg .tg-fila { display: flex; gap: 14px; flex-wrap: wrap; align-items: flex-start; }
.tg .tg-col { flex: 1 1 320px; min-width: 0; }
.tg .tg-suave { color: var(--texto2,#6B6A65); }
.tg .tg-aviso-solo { display: inline-block; padding: 2px 9px; border-radius: 99px; background: var(--acento-suave, rgba(217,119,87,.12)); color: var(--acento-h,#C6613F); font-size: 11px; font-weight: 600; letter-spacing: .06em; text-transform: uppercase; }
.tg .tg-chip { display: inline-block; padding: 1px 9px; border-radius: 99px; font-size: 11.5px; font-weight: 600; background: var(--pend-s, rgba(154,151,141,.16)); color: var(--texto2,#6B6A65); white-space: nowrap; }
.tg .tg-ok, .tg .tg-verificado { background: var(--ok-s, rgba(91,138,78,.14)); color: var(--ok,#5B8A4E); }
.tg .tg-aviso, .tg .tg-parcial { background: var(--aviso-s, rgba(201,138,46,.16)); color: var(--aviso,#C98A2E); }
.tg .tg-falla, .tg .tg-error, .tg .tg-fallido { background: var(--error-s, rgba(181,68,58,.13)); color: var(--error,#B5443A); }
.tg .tg-vivo { display: inline-flex; align-items: center; gap: 6px; font-size: 11.5px; font-weight: 600; color: var(--ok,#5B8A4E); }
.tg .tg-vivo::before { content: ""; width: 8px; height: 8px; border-radius: 50%; background: currentColor; animation: tg-pulso 1.6s ease-in-out infinite; }
.tg .tg-vivo.tg-parado { color: var(--pend,#9A978D); } .tg .tg-vivo.tg-parado::before { animation: none; }
@keyframes tg-pulso { 50% { opacity: .25; } }
.tg table.tg-tabla { border-collapse: collapse; width: 100%; font-size: 12.5px; }
.tg table.tg-tabla th { text-align: left; font-weight: 600; color: var(--texto2,#6B6A65); font-size: 11px; text-transform: uppercase; letter-spacing: .06em; padding: 5px 8px; border-bottom: 1px solid var(--borde-f,#D3CFC2); white-space: nowrap; }
.tg table.tg-tabla td { padding: 5px 8px; border-bottom: 1px solid var(--borde,#E5E2D9); vertical-align: top; }
.tg table.tg-tabla td.n, .tg table.tg-tabla th.n { text-align: right; }
.tg table.tg-tabla tr.sel td { background: var(--acento-suave, rgba(217,119,87,.12)); }
.tg table.tg-tabla tbody tr.click { cursor: pointer; } .tg table.tg-tabla tbody tr.click:hover td { background: var(--acento-suave, rgba(217,119,87,.08)); }
.tg .tg-matriz { display: inline-flex; align-items: stretch; gap: 0; font-family: var(--mono, monospace); font-variant-numeric: tabular-nums; }
.tg .tg-matriz table { border-collapse: separate; border-spacing: 14px 5px; }
.tg .tg-matriz td { text-align: right; font-size: 13.5px; min-width: 66px; }
.tg .tg-matriz td.sep-izq { border-left: 1px solid var(--borde-f,#D3CFC2); padding-left: 14px; color: var(--acento-h,#C6613F); }
.tg .tg-matriz tr.homog td { color: var(--texto2,#6B6A65); font-size: 12px; }
.tg .tg-matriz svg.corchete { width: 11px; flex: none; }
.tg .tg-tabs { display: flex; gap: 2px; border-bottom: 1px solid var(--borde,#E5E2D9); margin-bottom: 14px; flex-wrap: wrap; }
.tg .tg-tabs button { background: none; border: 0; border-bottom: 2px solid transparent; padding: 8px 14px; font: 600 13px var(--sans, system-ui); color: var(--texto2,#6B6A65); cursor: pointer; }
.tg .tg-tabs button[aria-selected="true"] { color: var(--tinta,#141413); border-bottom-color: var(--acento,#D97757); }
.tg .tg-tabs button:hover { color: var(--tinta,#141413); }
.tg button.tg-btn, .tg select, .tg input[type=text], .tg input[type=number] { font: 13px var(--sans, system-ui); color: var(--tinta,#141413); background: var(--sup2,#fff); border: 1px solid var(--borde-f,#D3CFC2); border-radius: 7px; padding: 6px 11px; }
.tg input.mono { font-family: var(--mono, monospace); }
.tg button.tg-btn { cursor: pointer; font-weight: 600; } .tg button.tg-btn.primario { background: var(--acento,#D97757); border-color: var(--acento,#D97757); color: #fff; }
.tg button.tg-btn:disabled { opacity: .55; cursor: wait; }
.tg .tg-img { background: #fff; border: 1px solid var(--borde,#E5E2D9); border-radius: 8px; padding: 8px; max-width: 100%; overflow: auto; }
.tg .tg-img img { max-width: 100%; display: block; }
.tg .tg-grafica { position: relative; }
.tg .tg-grafica svg { display: block; width: 100%; }
.tg .tg-grafica .leyenda { display: flex; gap: 12px; flex-wrap: wrap; font-size: 11.5px; margin-top: 2px; }
.tg .tg-grafica .leyenda i { display: inline-block; width: 10px; height: 3px; border-radius: 2px; margin-right: 5px; vertical-align: middle; }
.tg .tg-error-texto { color: var(--error,#B5443A); }
.tg .tg-rejilla { display: grid; grid-template-columns: repeat(auto-fill, minmax(420px, 1fr)); gap: 12px; }
@media (max-width: 760px) { .tg .tg-rejilla { grid-template-columns: 1fr; } .tg .tg-matriz td { min-width: 50px; font-size: 12px; } }
`;
  if (!document.getElementById('tg-estilos')) {
    const s = document.createElement('style'); s.id = 'tg-estilos'; s.textContent = CSS; document.head.append(s);
  }

  /* Matriz con corchetes dibujados. M: filas; si es 4×4 homogénea se separa R | t con una línea y la fila 0 0 0 1 atenuada. */
  function tablaMatriz(M, op = {}) {
    const dec = op.dec ?? 3, homog = op.homogenea ?? (M.length === 4 && M[0].length === 4);
    const filas = M.map((fila, i) => el('tr', { class: homog && i === 3 ? 'homog' : '' },
      fila.map((v, j) => el('td', { class: homog && j === 3 && i < 3 ? 'sep-izq' : '', texto: fmt(v, dec) }))));
    const corchete = (der) => svg('svg', { class: 'corchete', viewBox: '0 0 10 100', preserveAspectRatio: 'none' },
      svg('path', { d: der ? 'M1 2 H8 V98 H1' : 'M9 2 H2 V98 H9', fill: 'none', stroke: 'currentColor', 'stroke-width': 1.4, 'vector-effect': 'non-scaling-stroke' }));
    return el('div', { class: 'tg-matriz', role: 'table' }, corchete(false), el('table', {}, el('tbody', {}, filas)), corchete(true));
  }

  /* Gráfica SVG con ancho adaptable, bandas, cortes de tramo y cursor sincronizable.
     op: {titulo, unidad, t[], series:[{nombre,color,y[]}], log, bandas:[{y0,y1,tipo}], lineas:[{y,etiqueta,tipo}], cortes:[{t,nombre}], alto, dec} */
  function grafica(op, enlace) {
    const caja = el('div', { class: 'tg-grafica' });
    const titulo = el('h4', { style: 'text-transform:none;letter-spacing:.02em;margin-bottom:2px', texto: op.titulo + (op.unidad ? ' · ' + op.unidad : '') });
    const lienzo = svg('svg', { role: 'img', 'aria-label': op.titulo });
    const leyenda = el('div', { class: 'leyenda' }, op.series.map((s) => el('span', {}, el('i', { style: 'background:' + s.color }), s.nombre, ' ',
      el('b', { class: 'tg-num', 'data-v': s.nombre, texto: '' }))));
    caja.append(titulo, lienzo, leyenda);
    const M = { i: 44, d: 10, s: 8, b: 22 };
    const alto = op.alto || 170;
    let ancho = 0, geom = null, cursorX = null;
    const ys = op.series.flatMap((s) => s.y).filter((v) => v !== null && isFinite(v) && (!op.log || v > 0));
    let lo = Math.min(...ys), hi = Math.max(...ys);
    for (const l of op.lineas || []) { lo = Math.min(lo, l.y); hi = Math.max(hi, l.y); }
    if (!isFinite(lo)) { lo = 0; hi = 1; }
    if (op.log) { lo = Math.log10(Math.max(lo, 1e-9)); hi = Math.log10(Math.max(hi, 1e-9)); } if (hi - lo < 1e-9) { hi = lo + 1; }
    const pad = (hi - lo) * 0.06; lo -= pad; hi += pad;
    const T0 = op.t[0], T1 = op.t[op.t.length - 1] || 1;
    const X = (t) => M.i + (t - T0) / ((T1 - T0) || 1) * (ancho - M.i - M.d);
    const val = (v) => (op.log ? Math.log10(Math.max(v, 1e-9)) : v);
    const Y = (v) => M.s + (1 - (val(v) - lo) / (hi - lo)) * (alto - M.s - M.b);
    function ticks() {
      const out = [];
      if (op.log) { for (let e = Math.ceil(lo); e <= Math.floor(hi); e++) out.push([Math.pow(10, e), '10' + String(e).replace('-', '⁻').replace(/\d/g, (c) => '⁰¹²³⁴⁵⁶⁷⁸⁹'[c])]); return out; }
      const paso = (() => { const r = (hi - lo) / 4, p = Math.pow(10, Math.floor(Math.log10(r))), f = r / p; return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * p; })();
      for (let v = Math.ceil(lo / paso) * paso; v <= hi; v += paso) out.push([v, fmt(Math.abs(v) < paso * 1e-6 ? 0 : v, paso < 1 ? 2 : paso < 10 ? 1 : 0)]);
      return out;
    }
    function dibujar() {
      ancho = Math.max(240, caja.clientWidth || 480);
      lienzo.setAttribute('viewBox', `0 0 ${ancho} ${alto}`); lienzo.setAttribute('height', alto);
      lienzo.replaceChildren();
      const g = (c) => `var(--${c}, ${({ ok: '#5B8A4E', aviso: '#C98A2E', falla: '#B5443A' })[c]})`;
      for (const b of op.bandas || []) {
        const y0 = Y(b.y0), y1 = Y(b.y1);
        lienzo.append(svg('rect', { x: M.i, y: Math.min(y0, y1), width: ancho - M.i - M.d, height: Math.abs(y1 - y0), fill: g(b.tipo), opacity: .13 }));
      }
      for (const [v, et] of ticks()) {
        lienzo.append(svg('line', { x1: M.i, x2: ancho - M.d, y1: Y(v), y2: Y(v), stroke: 'var(--borde,#E5E2D9)', 'stroke-width': 1 }),
          svg('text', { x: M.i - 6, y: Y(v) + 4, 'text-anchor': 'end', 'font-size': 10.5, fill: 'var(--texto2,#6B6A65)', 'font-family': 'var(--mono,monospace)', texto: et }));
      }
      for (const l of op.lineas || []) {
        lienzo.append(svg('line', { x1: M.i, x2: ancho - M.d, y1: Y(l.y), y2: Y(l.y), stroke: g(l.tipo), 'stroke-dasharray': '4 3', 'stroke-width': 1.2 }));
      }
      const nt = Math.max(2, Math.min(8, Math.floor((ancho - M.i) / 70)));
      for (let k = 0; k <= nt; k++) {
        const t = T0 + (T1 - T0) * k / nt;
        lienzo.append(svg('text', { x: X(t), y: alto - 6, 'text-anchor': k === 0 ? 'start' : k === nt ? 'end' : 'middle', 'font-size': 10.5, fill: 'var(--texto2,#6B6A65)', 'font-family': 'var(--mono,monospace)', texto: fmt(t, 1) + (k === nt ? ' s' : '') }));
      }
      for (const c of op.cortes || []) if (c.t > T0 + 1e-6) lienzo.append(svg('line', { x1: X(c.t), x2: X(c.t), y1: M.s, y2: alto - M.b, stroke: 'var(--borde-f,#D3CFC2)', 'stroke-dasharray': '2 3' }));
      for (const s of op.series) {
        let d = '', pen = false;
        s.y.forEach((v, i) => { if (v === null || !isFinite(v) || (op.log && v <= 0)) { pen = false; return; } d += (pen ? 'L' : 'M') + X(op.t[i]).toFixed(1) + ' ' + Y(v).toFixed(1); pen = true; });
        lienzo.append(svg('path', { d, fill: 'none', stroke: s.color, 'stroke-width': 1.7, 'stroke-linejoin': 'round' }));
      }
      lienzo.append(svg('line', { class: 'cur', y1: M.s, y2: alto - M.b, stroke: 'var(--tinta,#141413)', 'stroke-width': 1, opacity: 0 }));
      geom = true; if (cursorX !== null) cursor(cursorX);
    }
    function cursor(t) {
      cursorX = t; if (!geom) return;
      const l = lienzo.querySelector('.cur'); if (!l) return;
      if (t === null) { l.setAttribute('opacity', 0); leyenda.querySelectorAll('[data-v]').forEach((b) => { b.textContent = ''; }); return; }
      let i = 0; { let a = 0, b = op.t.length - 1; while (a < b) { const m = (a + b) >> 1; if (op.t[m] < t) a = m + 1; else b = m; } i = a; if (i > 0 && Math.abs(op.t[i - 1] - t) < Math.abs(op.t[i] - t)) i--; }
      l.setAttribute('x1', X(op.t[i])); l.setAttribute('x2', X(op.t[i])); l.setAttribute('opacity', .55);
      for (const s of op.series) { const b = leyenda.querySelector(`[data-v="${CSS_escape(s.nombre)}"]`); if (b) b.textContent = fmt(s.y[i], op.dec ?? 2); }
    }
    const CSS_escape = (x) => String(x).replace(/"/g, '\\"');
    lienzo.addEventListener('pointermove', (e) => {
      const r = lienzo.getBoundingClientRect(); const px = (e.clientX - r.left) * ancho / r.width;
      const t = T0 + Math.max(0, Math.min(1, (px - M.i) / (ancho - M.i - M.d))) * (T1 - T0);
      if (enlace) enlace.emitir(t); else cursor(t);
    });
    lienzo.addEventListener('pointerleave', () => (enlace ? enlace.emitir(null) : cursor(null)));
    if (enlace) enlace.suscribir(cursor);
    const ro = new ResizeObserver(() => { if (caja.clientWidth && Math.abs(caja.clientWidth - ancho) > 1) dibujar(); });
    ro.observe(caja);
    requestAnimationFrame(dibujar);
    caja.destruir = () => ro.disconnect();
    return caja;
  }
  function enlaceCursor() {
    const subs = []; return { suscribir: (f) => subs.push(f), emitir: (t) => subs.forEach((f) => f(t)) };
  }

  async function pedir(ruta) {
    const api = window.Tablero && window.Tablero.api;
    if (api) return api(ruta);
    const r = await fetch(ruta, { cache: 'no-store' });
    const j = await r.json().catch(() => ({}));
    if (!r.ok) throw new Error(j.error || ('HTTP ' + r.status));
    return j;
  }
  /* Registra la vista cuando exista Tablero (sin fallar si todavía no se cargó app.js). */
  function registrar(vista, intentos = 200) {
    if (window.Tablero && window.Tablero.registrarVista) { window.Tablero.registrarVista(vista); return; }
    if (intentos > 0) setTimeout(() => registrar(vista, intentos - 1), 50);
  }
  window.TabGraficos = { el, svg, fmt, chip, tablaMatriz, grafica, enlaceCursor, pedir, registrar, oscuro, COLORES_EJE };
})();
