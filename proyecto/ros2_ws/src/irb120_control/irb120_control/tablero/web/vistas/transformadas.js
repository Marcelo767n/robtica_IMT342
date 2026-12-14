/* Vista «Transformadas»: cadena cámara → base → caja → TCP → IK y cinemática DH de la postura medida. Solo lectura. */
(function () {
  'use strict';
  function iniciar() {
    const G = window.TabGraficos, { el, svg, fmt, chip, tablaMatriz, pedir } = G;
    const ICONO = '<svg viewBox="0 0 24 24" width="22" height="22" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"><rect x="2.5" y="3" width="6" height="5" rx="1"/><rect x="15.5" y="3" width="6" height="5" rx="1"/><rect x="9" y="16" width="6" height="5" rx="1"/><path d="M8.5 5.5h7M5.5 8v4.5h6.5V16M18.5 8v4.5H12"/></svg>';
    let raiz = null, activa = false, datos = null, sel = 'T_bk', manual = null, ultimaClave = null, temporizador = null, cargando = false;
    const dh = { modo: 'medida', texto: '0,0,0,0,0,0', datos: null, qUsada: null, tUltimo: 0, cargando: false, grupo: 'cinematica' };
    const ref = {};

    /* ---- diagrama ---- */
    const NODOS = { cam: { x: 90, y: 110, t: 'Cámara', s: 'marco óptico' }, base: { x: 320, y: 110, t: 'Base', s: 'base_link' },
                    caja: { x: 560, y: 52, t: 'Caja', s: 'centro del cubo' }, tcp: { x: 560, y: 172, t: 'TCP', s: 'pinza, 150 mm' } };
    const FLECHAS = [
      { id: 'T_cb', de: 'base', a: 'cam', et: 'ᶜT_b', dy: -14 }, { id: 'T_bc', de: 'cam', a: 'base', et: 'ᵇT_c', dy: -14 },
      { id: 'T_bk', de: 'base', a: 'caja', et: 'ᵇT_k', dy: 0 }, { id: 'T_btcp', de: 'base', a: 'tcp', et: 'ᵇT_tcp', dy: 0 },
      { id: 'T_ktcp', de: 'caja', a: 'tcp', et: 'ᵏT_tcp', dy: 0 }];
    function diagrama() {
      const s = svg('svg', { viewBox: '0 0 650 225', class: 'tg-diagrama', role: 'img', 'aria-label': 'Cadena de marcos cámara, base, caja y TCP', style: 'width:100%;max-height:260px' });
      s.append(svg('defs', {}, svg('marker', { id: 'tg-pta', viewBox: '0 0 10 10', refX: 8, refY: 5, markerWidth: 7, markerHeight: 7, orient: 'auto-start-reverse' },
        svg('path', { d: 'M0 1 L9 5 L0 9z', fill: 'context-stroke' }))));
      const W = 104, H = 46;
      for (const f of FLECHAS) {
        const A = NODOS[f.de], B = NODOS[f.a];
        let x1 = A.x, y1 = A.y, x2 = B.x, y2 = B.y;
        const dx = x2 - x1, dy = y2 - y1, L = Math.hypot(dx, dy), ux = dx / L, uy = dy / L, nx = -uy, ny = ux;
        const off = f.dy;                                        // separa las dos flechas paralelas cámara↔base
        const rec = (u, v) => Math.min(Math.abs(W / 2 / (u || 1e-9)), Math.abs(H / 2 / (v || 1e-9))) + 4;
        x1 += ux * rec(ux, uy) + nx * off; y1 += uy * rec(ux, uy) + ny * off; x2 -= ux * rec(ux, uy) - nx * off; y2 -= uy * rec(ux, uy) - ny * off;
        const g = svg('g', { class: 'flecha', tabindex: 0, role: 'button', 'aria-label': 'Matriz ' + f.et, style: 'cursor:pointer', 'data-id': f.id });
        g.append(svg('line', { x1, y1, x2, y2, stroke: 'transparent', 'stroke-width': 16 }),
          svg('line', { class: 'trazo', x1, y1, x2, y2, 'stroke-width': 2, 'marker-end': 'url(#tg-pta)' }));
        const mx = (x1 + x2) / 2 + nx * (off ? Math.sign(off) * 12 : 14), my = (y1 + y2) / 2 + ny * (off ? Math.sign(off) * 12 : 14) + 4;
        const t = svg('text', { class: 'et', x: mx, y: my, 'text-anchor': 'middle', 'font-size': 14, 'font-family': 'var(--serif, Georgia, serif)', 'font-style': 'italic', texto: f.et });
        g.append(t);
        const elegir = () => { sel = f.id; pintarSeleccion(); };
        g.addEventListener('click', elegir); g.addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); elegir(); } });
        s.append(g);
      }
      for (const n of Object.values(NODOS)) {
        s.append(svg('g', {}, svg('rect', { x: n.x - W / 2, y: n.y - H / 2, width: W, height: H, rx: 8, fill: 'var(--sup2,#fff)', stroke: 'var(--borde-f,#D3CFC2)', 'stroke-width': 1 }),
          svg('text', { x: n.x, y: n.y - 3, 'text-anchor': 'middle', 'font-size': 14.5, 'font-family': 'var(--serif, Georgia, serif)', fill: 'var(--tinta,#141413)', 'font-weight': 600, texto: n.t }),
          svg('text', { x: n.x, y: n.y + 14, 'text-anchor': 'middle', 'font-size': 10.5, fill: 'var(--texto2,#6B6A65)', texto: n.s })));
      }
      return s;
    }
    function pintarSeleccion() {
      ref.diagrama.querySelectorAll('.flecha').forEach((g) => {
        const on = g.dataset.id === sel;
        g.querySelector('.trazo').setAttribute('stroke', on ? 'var(--acento,#D97757)' : 'var(--texto2,#6B6A65)');
        g.querySelector('.trazo').setAttribute('stroke-width', on ? 3 : 2);
        g.querySelector('.et').setAttribute('fill', on ? 'var(--acento-h,#C6613F)' : 'var(--tinta,#141413)');
      });
      pintarMatriz();
    }

    /* ---- panel de la matriz elegida ---- */
    function pintarMatriz() {
      const c = ref.matriz; c.replaceChildren();
      if (!datos) { c.append(el('p', { class: 'tg-suave', texto: 'Calculando la cadena…' })); return; }
      const m = datos.matrices.find((x) => x.id === sel); if (!m) return;
      const qs = manual ? `&x=${manual.x}&y=${manual.y}&yaw=${manual.yaw}` : '';
      const img = el('img', { alt: 'Matriz ' + m.simbolo + ' en LaTeX', loading: 'lazy', src: `/api/transformadas/png?id=${m.id}${qs}&oscuro=${G.oscuro() ? 1 : 0}` });
      img.addEventListener('error', () => { img.replaceWith(el('span', { class: 'tg-suave', texto: 'La imagen LaTeX no está disponible (falta matplotlib).' })); });
      c.append(el('div', { class: 'tg-fila', style: 'align-items:baseline;justify-content:space-between' },
        el('h3', { texto: m.simbolo + '  ·  ' + m.sentido }), el('span', { class: 'tg-suave', texto: 'unidades: mm (traslación) · rotación sin unidades' })),
        el('div', { style: 'margin:10px 0;overflow:auto' }, tablaMatriz(m.matriz, { dec: 3 })),
        el('p', { class: 'tg-suave', style: 'max-width:70ch;line-height:1.5', texto: m.significado }),
        el('details', {}, el('summary', { style: 'cursor:pointer;color:var(--texto2)', texto: 'Ver en LaTeX' }), el('div', { class: 'tg-img', style: 'margin-top:6px' }, img)));
    }
    function pintarLateral() {
      const c = ref.lateral; c.replaceChildren(); if (!datos) return;
      const ik = datos.ik, caja = datos.caja;
      c.append(el('h4', { texto: 'Cinemática inversa' }));
      if (ik.ok) {
        c.append(el('table', { class: 'tg-tabla' }, el('tbody', {}, ik.q_deg.map((q, i) => el('tr', {}, el('td', { texto: 'J' + (i + 1) }), el('td', { class: 'n', texto: fmt(q, 2) + ' °' }))))),
          el('p', { class: 'tg-num', style: 'margin:8px 0 0', texto: `Error FK(q) − ᵇT_tcp: ${(ik.error_fk_mm ?? 0).toExponential(1)} mm · ${(ik.error_fk_deg ?? 0).toExponential(1)}°` }),
          chip('ok', 'FK cierra con la IK'));
      } else c.append(chip('falla', 'sin solución'), el('p', { class: 'tg-suave', texto: ik.motivo || '' }));
      c.append(el('h4', { style: 'margin-top:14px', texto: 'Caja' }), el('p', { class: 'tg-num', style: 'margin:4px 0', texto:
        `x ${fmt(caja.centro_mm[0], 1)} · y ${fmt(caja.centro_mm[1], 1)} · tapa z ${fmt(caja.z_tapa_mm, 1)} mm · yaw ${fmt(caja.yaw_deg, 1)}°` }),
        el('p', { class: 'tg-num tg-suave', style: 'margin:4px 0', texto: `píxel de la tapa (${fmt(caja.uv_px[0], 1)}, ${fmt(caja.uv_px[1], 1)}) · reproyección ${fmt(datos.rayo.reproyeccion_px, 3)} px` }),
        el('p', { class: 'tg-num tg-suave', style: 'margin:4px 0', texto: `Agarre: inclinación ${fmt(datos.agarre.inclinacion_deg, 0)}° · homografía vs cadena: ${fmt(datos.consistencia_homografia_mm.cinta, 3)} mm` }));
    }
    function pintarCabecera() {
      const c = ref.cabecera; c.replaceChildren(); if (!datos) return;
      const vivo = datos.fuente === 'vivo' && !manual;
      c.append(el('span', { class: 'tg-vivo' + (vivo ? '' : ' tg-parado'), texto: vivo ? 'en vivo' : 'fijo' }),
        chip(datos.ejemplo ? 'aviso' : 'ok', datos.ejemplo ? 'EJEMPLO' : datos.fuente), el('span', { class: 'tg-suave', texto: datos.detalle }));
    }
    async function cargar() {
      if (cargando) return; cargando = true;
      try {
        const qs = manual ? `?x=${manual.x}&y=${manual.y}&yaw=${manual.yaw}` : '';
        const d = await pedir('/api/transformadas' + qs); datos = d; ref.error.textContent = '';
        ultimaClave = d.clave; pintarCabecera(); pintarLateral(); pintarMatriz();
      } catch (e) { ref.error.textContent = 'No se pudo calcular la cadena: ' + e.message; } finally { cargando = false; }
    }

    /* ---- Cinemática DH ---- */
    const NOM_Q = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];
    function qActual(estado) { const q = estado && estado.robot && estado.robot.q_deg; return q && q.length === 6 ? q : null; }
    function qParam() { return dh.modo === 'medida' ? (dh.qUsada ? dh.qUsada.join(',') : '') : dh.texto.replace(/\s/g, ''); }
    async function cargarDH(forzar) {
      if (dh.cargando) return;
      const q = qParam();
      if (!forzar && dh.datos && dh.datos.q.join(',') === q.split(',').map(Number).join(',')) return;
      dh.cargando = true; dh.tUltimo = Date.now();
      try {
        const [a, b] = await Promise.all([pedir(`/api/matematica?grupo=cinematica${q ? '&q=' + q : ''}`), pedir(`/api/matematica?grupo=jacobiano${q ? '&q=' + q : ''}`)]);
        dh.datos = a; dh.jac = b; ref.dhError.textContent = ''; pintarDH();
      } catch (e) { ref.dhError.textContent = 'No se pudo calcular la cinemática: ' + e.message; } finally { dh.cargando = false; }
    }
    function bloqueLatex(grupo, d, i) {
      const det = el('details', { style: 'margin-top:6px' }, el('summary', { style: 'cursor:pointer;color:var(--texto2)', texto: 'LaTeX: ' + d.bloques[i].titulo }));
      let hecho = false;
      det.addEventListener('toggle', () => {
        if (!det.open || hecho) return; hecho = true;
        const q = d.q.join(',');
        const img = el('img', { alt: d.bloques[i].titulo, src: `/api/matematica/png?grupo=${grupo}&q=${q}&i=${i}&oscuro=${G.oscuro() ? 1 : 0}` });
        img.addEventListener('error', () => img.replaceWith(el('span', { class: 'tg-suave', texto: 'imagen no disponible' })));
        det.append(el('div', { class: 'tg-img', style: 'margin-top:6px' }, img), el('p', { class: 'tg-suave', texto: d.bloques[i].explicacion }));
      });
      return det;
    }
    function pintarDH() {
      const c = ref.dh; c.replaceChildren(); const d = dh.datos, j = dh.jac; if (!d) return;
      const n = d.numerico, J = j.numerico;
      c.append(el('p', { class: 'tg-num tg-suave', texto: 'q = [' + d.q.map((v) => fmt(v, 2)).join(', ') + '] °  (' + (dh.modo === 'medida' ? 'medida' : 'ingresada') + ')' }));
      c.append(el('h4', { texto: 'Tabla Denavit-Hartenberg' }), el('div', { style: 'overflow:auto' }, el('table', { class: 'tg-tabla' },
        el('thead', {}, el('tr', {}, ['i', 'a [mm]', 'α [°]', 'd [mm]', 'θ = q + desfase', 'θ [°]'].map((h, k) => el('th', { class: k ? 'n' : '', texto: h })))),
        el('tbody', {}, n.dh.map((r) => el('tr', {}, el('td', { texto: r.i }), el('td', { class: 'n', texto: fmt(r.a_mm, 0) }), el('td', { class: 'n', texto: fmt(r.alpha_deg, 0) }),
          el('td', { class: 'n', texto: fmt(r.d_mm, 0) }), el('td', { class: 'n', texto: 'q' + r.i + (r.offset_deg ? (r.offset_deg > 0 ? ' + ' : ' − ') + Math.abs(r.offset_deg) + '°' : '') }),
          el('td', { class: 'n', texto: fmt(r.theta_deg, 2) })))))));
      c.append(bloqueLatex('cinematica', d, 0));
      c.append(el('h4', { style: 'margin-top:18px', texto: 'Matrices A₁ … A₆ (mm)' }));
      const rej = el('div', { class: 'tg-rejilla' });
      n.A.forEach((A, i) => rej.append(el('div', { class: 'tg-tarjeta' }, el('h3', { style: 'margin-bottom:6px', texto: `${i}A${i + 1}`.replace(/^(\d)A(\d)$/, (m, a, b) => '⁰¹²³⁴⁵'[a] + 'A' + '₀₁₂₃₄₅₆'[b]) }),
        el('div', { style: 'overflow:auto' }, tablaMatriz(A, { dec: 3 })), bloqueLatex('cinematica', d, 2 + i))));
      c.append(rej);
      c.append(el('div', { class: 'tg-fila', style: 'margin-top:18px' },
        el('div', { class: 'tg-tarjeta tg-col' }, el('h3', { style: 'margin-bottom:6px', texto: '⁰T₆ · brida' }), el('div', { style: 'overflow:auto' }, tablaMatriz(n.T06, { dec: 3 })), bloqueLatex('cinematica', d, 8)),
        el('div', { class: 'tg-tarjeta tg-col' }, el('h3', { style: 'margin-bottom:6px', texto: '⁰T_TCP · punta de la pinza' }), el('div', { style: 'overflow:auto' }, tablaMatriz(n.T_tcp, { dec: 3 })), bloqueLatex('cinematica', d, d.bloques.length - 1))));
      const est = J.estado;
      c.append(el('h4', { style: 'margin-top:18px', texto: 'Jacobiano geométrico' }), el('div', { class: 'tg-fila' },
        el('div', { class: 'tg-tarjeta tg-col' }, el('div', { style: 'overflow:auto' }, tablaMatriz(J.J, { dec: 4, homogenea: false })), bloqueLatex('jacobiano', j, 1)),
        el('div', { class: 'tg-tarjeta tg-col' }, el('table', { class: 'tg-tabla' }, el('tbody', {},
          J.sigma.map((s, i) => el('tr', {}, el('td', { texto: 'σ' + (i + 1) }), el('td', { class: 'n', texto: fmt(s, 4) }))),
          el('tr', {}, el('td', { texto: 'σ_min' }), el('td', { class: 'n' }, chip(est, fmt(J.sigma_min, 4)))),
          el('tr', {}, el('td', { texto: 'κ = σ_max/σ_min' }), el('td', { class: 'n', texto: J.kappa === null ? '∞' : fmt(J.kappa, 1) })),
          el('tr', {}, el('td', { texto: 'det J' }), el('td', { class: 'n', texto: J.det === null ? '—' : J.det.toExponential(3).replace('.', ',') })))),
          el('p', { class: 'tg-suave', texto: `Aviso por debajo de ${fmt(J.aviso, 2)}, bloqueo por debajo de ${fmt(J.bloqueo, 2)}.` }), bloqueLatex('jacobiano', j, 3))));
    }

    /* ---- montaje ---- */
    function montar(cont) {
      raiz = el('div', { class: 'tg', style: 'padding:18px 22px;max-width:1280px;margin:0 auto' });
      ref.cabecera = el('div', { class: 'tg-fila', style: 'align-items:center;gap:10px' });
      ref.error = el('p', { class: 'tg-error-texto', role: 'alert' });
      ref.diagrama = diagrama();
      ref.matriz = el('div', { class: 'tg-tarjeta', style: 'margin-top:12px' });
      ref.lateral = el('div', { class: 'tg-tarjeta', style: 'flex:0 1 330px' });
      const fx = el('input', { type: 'number', step: '1', class: 'mono', style: 'width:78px', 'aria-label': 'x mm', placeholder: 'x' });
      const fy = el('input', { type: 'number', step: '1', class: 'mono', style: 'width:78px', 'aria-label': 'y mm', placeholder: 'y' });
      const fw = el('input', { type: 'number', step: '1', class: 'mono', style: 'width:70px', 'aria-label': 'yaw °', placeholder: 'yaw' });
      const aplicar = el('button', { class: 'tg-btn', type: 'button', texto: 'Probar pose', onclick: () => {
        if ([fx, fy, fw].every((i) => i.value !== '')) { manual = { x: +fx.value, y: +fy.value, yaw: +fw.value }; datos = null; cargar(); } } });
      const vivo = el('button', { class: 'tg-btn', type: 'button', texto: 'Volver a la visión', onclick: () => { manual = null; datos = null; cargar(); } });
      const manualBox = el('div', { class: 'tg-fila', style: 'align-items:center;gap:6px;margin-left:auto' }, el('span', { class: 'tg-suave', texto: 'Caja a mano (mm, °):' }), fx, fy, fw, aplicar, vivo);
      ref.dhError = el('p', { class: 'tg-error-texto', role: 'alert' });
      ref.dh = el('div', { style: 'margin-top:12px' });
      const sel = el('select', { 'aria-label': 'Postura', onchange: () => { dh.modo = sel.value; ref.dhIn.style.display = dh.modo === 'manual' ? '' : 'none'; cargarDH(true); } },
        el('option', { value: 'medida', texto: 'Postura medida' }), el('option', { value: 'manual', texto: 'Ingresada a mano' }));
      ref.dhIn = el('input', { type: 'text', class: 'mono', style: 'display:none;width:300px', value: dh.texto, 'aria-label': 'q en grados, separados por comas',
        onchange: (e) => { dh.texto = e.target.value; cargarDH(true); } });
      raiz.append(el('div', { class: 'tg-fila', style: 'align-items:baseline;gap:14px' }, el('h2', { texto: 'Transformadas' }), ref.cabecera, manualBox),
        el('p', { class: 'tg-suave', style: 'margin:4px 0 12px;max-width:80ch', texto: 'De los píxeles de la cámara a los ángulos del robot: cada flecha es una matriz homogénea 4×4. Elige una flecha para ver sus números.' }),
        ref.error, el('div', { class: 'tg-tarjeta' }, ref.diagrama),
        el('div', { class: 'tg-fila', style: 'margin-top:12px' }, el('div', { class: 'tg-col' }, ref.matriz), ref.lateral),
        el('h2', { style: 'margin-top:30px', texto: 'Cinemática DH' }),
        el('div', { class: 'tg-fila', style: 'align-items:center;gap:10px;margin:8px 0' }, sel, ref.dhIn), ref.dhError, ref.dh);
      cont.append(raiz); pintarSeleccion();
    }
    function actualizar(estado) {
      if (!activa || !raiz) return;
      const p = estado && estado.camara && estado.camara.pose;
      const clave = p ? [p.x, p.y, p.z_tapa, p.yaw].map((v) => Math.round(v * 2) / 2).join('|') : 'sin';
      if (!manual && clave !== actualizar.k) {
        actualizar.k = clave; clearTimeout(temporizador); temporizador = setTimeout(cargar, 350);
      }
      const q = qActual(estado);
      if (dh.modo === 'medida' && q && (!dh.qUsada || q.some((v, i) => Math.abs(v - dh.qUsada[i]) > 0.1)) && Date.now() - dh.tUltimo > 1500) {
        dh.qUsada = q.map((v) => Math.round(v * 100) / 100); cargarDH(true);
      }
    }
    G.registrar({ id: 'transformadas', titulo: 'Transformadas', icono: ICONO, montar,
      actualizar, activar() { activa = true; actualizar.k = null; cargar(); cargarDH(true); }, desactivar() { activa = false; clearTimeout(temporizador); } });
  }
  if (window.TabGraficos) iniciar();
  else { const s = document.createElement('script'); s.src = '/vistas/graficos.js'; s.onload = iniciar; document.head.append(s); }
})();
