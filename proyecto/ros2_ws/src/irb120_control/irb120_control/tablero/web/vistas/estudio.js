/* Vista «Estudio»: Estado · Trayectoria · Reglas · Gráficas · Matemática · Validación. SOLO ANÁLISIS: nada se envía al robot. */
(function () {
  'use strict';
  function iniciar() {
    const G = window.TabGraficos, { el, svg, fmt, chip, pedir, tablaMatriz } = G;
    const ICONO = '<svg viewBox="0 0 24 24" width="22" height="22" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"><path d="M3.5 20.5h17M5.5 17V9.5M10 17V5M14.5 17v-6M19 17V7.5"/><path d="M4 7.5l5.5-3 4.5 5 5.5-4"/></svg>';
    const PESTANAS = [['estado', 'Estado'], ['trayectoria', 'Trayectoria'], ['reglas', 'Reglas'], ['graficas', 'Gráficas'], ['matematica', 'Matemática'], ['validacion', 'Validación']];
    const S = { tab: 'estado', estado: null, lista: null, archivo: null, tray: null, velocidad: 30, plan: null, planando: false, planError: '', activa: false,
                mat: { grupo: 'cinematica', modo: 'medida', texto: '0,10,-20,0,45,0', qf: '0,0,0,0,0,0', vel: 30, datos: null, error: '' }, val: null, valSel: 'fk', valDet: '',
                qTcp: null, tcp: null };
    const ref = {};
    const NOMBRES_GRUPO = { cinematica: 'Cinemática', jacobiano: 'Jacobiano', lspb: 'Perfil LSPB', dinamica: 'Dinámica' };

    const rotulo = () => el('span', { class: 'tg-aviso-solo', title: 'Este análisis no envía nada al robot ni a RViz', texto: 'solo análisis' });
    const vacio = (t) => el('p', { class: 'tg-suave', style: 'padding:14px 2px', texto: t });
    const qMedida = () => { const q = S.estado && S.estado.robot && S.estado.robot.q_deg; return q && q.length === 6 ? q : null; };
    const errorTxt = (t) => el('p', { class: 'tg-error-texto', role: 'alert', texto: t });

    /* ---------------- Estado ---------------- */
    function rpy(R) { const d = 180 / Math.PI; return [Math.atan2(R[2][1], R[2][2]) * d, -Math.asin(Math.max(-1, Math.min(1, R[2][0]))) * d, Math.atan2(R[1][0], R[0][0]) * d]; }
    async function refrescarTcp() {
      const q = qMedida(); if (!q) return;
      const k = q.map((v) => v.toFixed(1)).join(',');
      if (S.qTcp === k || refrescarTcp.ocupado) return; refrescarTcp.ocupado = true; S.qTcp = k;
      try { const d = await pedir('/api/matematica?grupo=cinematica&q=' + q.join(',')); S.tcp = d.numerico.T_tcp; if (S.tab === 'estado') pintarTab(); }
      catch (e) { S.tcp = null; } finally { refrescarTcp.ocupado = false; }
    }
    function tabEstado(c) {
      const r = (S.estado && S.estado.robot) || {}, q = r.q_deg, lim = (S.estado && S.estado.limites) || [];
      if (!q) { c.append(vacio('Sin ángulos medidos todavía (el robot o la simulación no publican).')); }
      else {
        c.append(el('h3', { style: 'margin-bottom:8px', texto: 'Ángulos medidos' }), el('div', { class: 'tg-tarjeta' }, q.map((v, i) => {
          const [a, b] = lim[i] || [-180, 180], f = Math.max(0, Math.min(1, (v - a) / (b - a)));
          return el('div', { style: 'display:grid;grid-template-columns:34px 78px 1fr 90px;gap:10px;align-items:center;padding:4px 0' },
            el('b', { style: 'color:' + G.COLORES_EJE[i], texto: 'J' + (i + 1) }), el('span', { class: 'tg-num', style: 'text-align:right', texto: fmt(v, 2) + ' °' }),
            el('div', { style: 'position:relative;height:6px;background:var(--borde,#E5E2D9);border-radius:3px' }, el('i', { style: `position:absolute;left:${f * 100}%;top:-4px;width:3px;height:14px;border-radius:2px;background:${G.COLORES_EJE[i]};transform:translateX(-1px)` })),
            el('span', { class: 'tg-num tg-suave', style: 'font-size:11px', texto: `${a}…${b}°` }));
        })));
      }
      const T = S.tcp;
      c.append(el('h3', { style: 'margin:18px 0 8px', texto: 'Pose del TCP (150 mm)' }));
      if (T) { const a = rpy(T);
        c.append(el('div', { class: 'tg-tarjeta tg-num', style: 'display:flex;gap:26px;flex-wrap:wrap' }, [['x', T[0][3], 'mm'], ['y', T[1][3], 'mm'], ['z', T[2][3], 'mm'], ['roll', a[0], '°'], ['pitch', a[1], '°'], ['yaw', a[2], '°']]
          .map(([n, v, u]) => el('div', {}, el('div', { class: 'tg-suave', style: 'font-size:11px', texto: n }), el('div', { style: 'font-size:17px', texto: fmt(v, 2) + ' ' + u })))));
      } else c.append(vacio('Esperando la cinemática directa de la postura medida…'));
      c.append(el('h3', { style: 'margin:18px 0 8px', texto: 'Tolerancias del Hito 2 (más estrictas)' }), tablaTolerancias(S.lista && S.lista.tolerancias));
      if (r.motores !== undefined) c.append(el('p', { class: 'tg-suave', style: 'margin-top:12px', texto: `Robot: motores ${r.motores || '—'} · RAPID ${r.rapid || '—'} · ${r.ocupado ? 'en movimiento' : 'quieto'}` }));
    }
    function tablaTolerancias(t) {
      if (!t) return vacio('Cargando tolerancias…');
      const F = [['σ_min(J)', 'sigma_aviso', 'sigma_bloqueo', 'mínimo', ''], ['κ(J)', 'cond_aviso', 'cond_bloqueo', 'máximo', ''], ['Margen a límites', 'margen_aviso_deg', 'margen_bloqueo_deg', 'mínimo', '°'],
        ['Velocidad articular', 'vel_aviso', 'vel_bloqueo', 'máximo', '× vmáx'], ['Aceleración', 'acc_aviso', 'acc_bloqueo', 'máximo', '× a'], ['Par', 'par_aviso', 'par_bloqueo', 'máximo', '× τ_ref'],
        ['Altura sobre la cinta', 'z_aviso_mm', 'z_bloqueo_mm', 'mínimo', 'mm']];
      return el('table', { class: 'tg-tabla' }, el('thead', {}, el('tr', {}, ['Regla', 'Aviso', 'Bloqueo', 'Sentido'].map((h, i) => el('th', { class: i && i < 3 ? 'n' : '', texto: h })))),
        el('tbody', {}, F.map(([n, a, b, s, u]) => el('tr', {}, el('td', { texto: n }), el('td', { class: 'n', texto: fmt(t[a], t[a] < 1 ? 2 : 0) + ' ' + u }), el('td', { class: 'n', texto: fmt(t[b], t[b] < 1 ? 2 : 0) + ' ' + u }), el('td', { class: 'tg-suave', texto: s })))));
    }

    /* ---------------- Trayectoria ---------------- */
    async function cargarLista() {
      try { S.lista = await pedir('/api/trayectorias'); if (!S.archivo && S.lista.trayectorias.length) await elegir(S.lista.trayectorias[0].archivo, true); }
      catch (e) { S.planError = e.message; } if (S.activa) pintarTab();
    }
    async function elegir(archivo, silencioso) {
      S.archivo = archivo; S.plan = null; S.planError = '';
      try { S.tray = await pedir('/api/trayectoria?nombre=' + encodeURIComponent(archivo)); } catch (e) { S.tray = null; S.planError = e.message; }
      if (!silencioso) pintarTab();
    }
    async function planificar() {
      if (!S.archivo || S.planando) return; S.planando = true; S.planError = ''; pintarTab();
      try { S.plan = await pedir(`/api/plan?nombre=${encodeURIComponent(S.archivo)}&velocidad=${S.velocidad}`); } catch (e) { S.plan = null; S.planError = e.message; }
      S.planando = false; pintarTab();
    }
    function tabTrayectoria(c) {
      if (!S.lista) { c.append(vacio('Cargando la biblioteca…')); return; }
      const L = S.lista.trayectorias;
      const sel = el('select', { 'aria-label': 'Trayectoria', onchange: (e) => elegir(e.target.value) }, L.map((t) => el('option', { value: t.archivo, texto: t.etiqueta, selected: t.archivo === S.archivo })));
      const vel = el('input', { type: 'range', min: 1, max: 100, value: S.velocidad, 'aria-label': 'Velocidad %', style: 'width:180px;accent-color:var(--acento,#D97757)' });
      const velTxt = el('b', { class: 'tg-num', texto: S.velocidad + ' %' });
      vel.addEventListener('input', () => { S.velocidad = +vel.value; velTxt.textContent = S.velocidad + ' %'; });
      const btn = el('button', { class: 'tg-btn primario', type: 'button', disabled: S.planando || !S.archivo, onclick: planificar, texto: S.planando ? 'Planificando…' : 'Planificar y verificar' });
      c.append(el('div', { class: 'tg-fila', style: 'align-items:center;gap:12px;margin-bottom:6px' }, sel, el('span', {}, 'Velocidad ', vel, ' ', velTxt), btn, rotulo()),
        el('p', { class: 'tg-suave', style: 'margin:0 0 12px', texto: `Biblioteca: ${S.lista.origen}. Se planifica desde la postura medida (o el primer punto si no hay) y se evalúan las reglas; no se envía nada al robot ni a RViz.` }));
      if (!L.length) c.append(vacio('No hay trayectorias en la biblioteca.'));
      if (S.planError) c.append(errorTxt(S.planError));
      if (S.plan) c.append(el('div', { class: 'tg-tarjeta', style: 'margin-bottom:12px;display:flex;gap:12px;align-items:center;flex-wrap:wrap' },
        chip(S.plan.ok ? 'ok' : 'falla', S.plan.ok ? 'apto' : 'NO apto'), el('span', { texto: S.plan.resumen }), el('span', { class: 'tg-num tg-suave', texto: `duración ${fmt(S.plan.duracion_s, 2)} s · desde ${S.plan.origen_q === 'medida' ? 'la postura medida' : S.plan.origen_q}` })));
      const T = S.tray; if (!T) return;
      c.append(el('h3', { style: 'margin-bottom:6px', texto: T.nombre + (T.cerrar ? '  ·  cierra A→…→A' : '') }), el('div', { style: 'overflow:auto' }, el('table', { class: 'tg-tabla' },
        el('thead', {}, el('tr', {}, ['#', 'Punto', 'Llegar con', 'Origen', 'x', 'y', 'z', 'roll', 'pitch', 'yaw', 'q (J1…J6) °'].map((h, i) => el('th', { class: i > 3 && i < 10 ? 'n' : '', texto: h })))),
        el('tbody', {}, T.puntos.map((p, i) => el('tr', {}, el('td', { class: 'tg-suave', texto: i + 1 }), el('td', { texto: p.nombre }), el('td', { texto: p.tipo }), el('td', { class: 'tg-suave', texto: p.origen }),
          (p.pose || [null, null, null, null, null, null]).map((v) => el('td', { class: 'n', texto: fmt(v, 1) })), el('td', { class: 'tg-num', texto: p.q ? p.q.map((v) => fmt(v, 1)).join('  ') : '—' })))))));
    }

    /* ---------------- Reglas ---------------- */
    function tabReglas(c) {
      const P = S.plan;
      if (!P) { c.append(vacio('Planifica una trayectoria en la pestaña «Trayectoria» para ver las reglas por tramo.'), botonPlan()); return; }
      c.append(el('div', { style: 'display:flex;gap:10px;align-items:center;margin-bottom:12px' }, chip(P.ok ? 'ok' : 'falla', P.ok ? 'plan apto' : 'plan NO apto'), el('span', { texto: P.resumen }), rotulo()),
        el('h3', { style: 'margin-bottom:8px', texto: 'Tolerancias' }), el('div', { class: 'tg-tarjeta', style: 'margin-bottom:16px' }, tablaTolerancias(P.tolerancias)));
      P.tramos.forEach((t) => {
        const peor = t.reglas.some((r) => r.estado === 'falla') ? 'falla' : t.reglas.some((r) => r.estado === 'aviso') ? 'aviso' : 'ok';
        c.append(el('div', { class: 'tg-tarjeta', style: 'margin-bottom:10px' },
          el('div', { style: 'display:flex;gap:10px;align-items:baseline;flex-wrap:wrap;margin-bottom:6px' }, el('h3', { texto: `Tramo ${t.indice + 1}: ${t.desde} → ${t.hasta}` }), chip(t.ok ? peor : 'falla', t.ok ? (peor === 'ok' ? 'ok' : 'con avisos') : 'falla'),
            chip('inactivo', t.tipo), el('span', { class: 'tg-num tg-suave', texto: fmt(t.duracion_s, 2) + ' s' }),
            Object.entries(t.opciones || {}).map(([k, o]) => el('span', { class: 'tg-suave', style: 'font-size:11.5px', texto: `${k}: ${o.factible ? o.peor : 'no factible'}` }))),
          el('p', { class: 'tg-suave', style: 'margin:0 0 6px', texto: t.motivo }),
          t.reglas.length ? el('table', { class: 'tg-tabla' }, el('thead', {}, el('tr', {}, ['Regla', 'Estado', 'Valor', 'Límite', 't [s]', 'Detalle'].map((h, i) => el('th', { class: i > 1 && i < 5 ? 'n' : '', texto: h })))),
            el('tbody', {}, t.reglas.map((r) => el('tr', {}, el('td', { texto: r.nombre }), el('td', {}, chip(r.estado, r.estado)), el('td', { class: 'n', texto: fmt(r.valor, 3) }), el('td', { class: 'n', texto: fmt(r.limite, 3) }),
              el('td', { class: 'n', texto: fmt(r.t, 2) }), el('td', { class: 'tg-suave', texto: r.detalle }))))) : null,
          t.sugerencias && t.sugerencias.length ? el('ul', { style: 'margin:8px 0 0;padding-left:18px' }, t.sugerencias.map((s) => el('li', { texto: s }))) : null));
      });
    }
    function botonPlan() { return el('button', { class: 'tg-btn primario', type: 'button', disabled: S.planando || !S.archivo, onclick: planificar, texto: S.planando ? 'Planificando…' : 'Planificar y verificar la trayectoria elegida' }); }

    /* ---------------- Gráficas ---------------- */
    function tabGraficas(c) {
      const P = S.plan;
      if (!P || !P.series) { c.append(vacio('Planifica una trayectoria para ver las gráficas.'), botonPlan()); return; }
      const s = P.series, tol = P.tolerancias, enlace = G.enlaceCursor();
      const porEje = (arr, pref) => arr.map((y, i) => ({ nombre: (pref || 'J') + (i + 1), color: G.COLORES_EJE[i], y }));
      const base = { t: s.t, cortes: s.cortes, enlace };
      const cfg = [
        { titulo: 'Posición articular q', unidad: '°', series: porEje(s.q) }, { titulo: 'Velocidad q̇', unidad: '°/s', series: porEje(s.qd) },
        { titulo: 'Aceleración q̈', unidad: '°/s²', series: porEje(s.qdd) }, { titulo: 'Par τ', unidad: 'N·m', series: porEje(s.tau), dec: 2 },
        { titulo: 'Valor singular mínimo σ_min', unidad: '', series: [{ nombre: 'σ_min', color: '#262624', y: s.sigma }], dec: 4,
          bandas: [{ y0: 0, y1: tol.sigma_bloqueo, tipo: 'falla' }, { y0: tol.sigma_bloqueo, y1: tol.sigma_aviso, tipo: 'aviso' }],
          lineas: [{ y: tol.sigma_aviso, tipo: 'aviso' }, { y: tol.sigma_bloqueo, tipo: 'falla' }] },
        { titulo: 'Condición κ(J) (escala log)', unidad: '', series: [{ nombre: 'κ', color: '#262624', y: s.cond }], log: true, dec: 1,
          bandas: [{ y0: tol.cond_aviso, y1: tol.cond_bloqueo, tipo: 'aviso' }, { y0: tol.cond_bloqueo, y1: tol.cond_bloqueo * 100, tipo: 'falla' }],
          lineas: [{ y: tol.cond_aviso, tipo: 'aviso' }, { y: tol.cond_bloqueo, tipo: 'falla' }] }];
      if (G.oscuro()) for (const g of cfg) for (const sr of g.series) if (sr.color === '#262624') sr.color = '#E8E6DC';
      ref.graficas = cfg.map((g) => G.grafica({ ...base, ...g }, enlace));
      c.append(el('div', { style: 'display:flex;gap:10px;align-items:center;margin-bottom:10px' }, el('h3', { texto: P.nombre + ' · ' + fmt(s.duracion_s, 2) + ' s' }), rotulo(),
        el('span', { class: 'tg-suave', texto: `${s.muestras} muestras${s.t.length < s.muestras ? ' (se dibujan ' + s.t.length + ')' : ''} · líneas punteadas: tramos` })),
        el('div', { class: 'tg-rejilla' }, ref.graficas.map((g) => el('div', { class: 'tg-tarjeta' }, g))));
    }

    /* ---------------- Matemática ---------------- */
    function qMat() { const m = S.mat; return m.modo === 'medida' ? (qMedida() || [0, 0, 0, 0, 0, 0]).map((v) => Math.round(v * 100) / 100).join(',') : m.texto.replace(/\s/g, ''); }
    async function cargarMat() {
      const m = S.mat; let url = `/api/matematica?grupo=${m.grupo}&q=${qMat()}`;
      if (m.grupo === 'lspb') url += `&qf=${m.qf.replace(/\s/g, '')}&vel=${m.vel}`;
      m.url = url; m.error = '';
      try { m.datos = await pedir(url); } catch (e) { m.datos = null; m.error = e.message; }
      if (S.tab === 'matematica') pintarTab();
    }
    function tabMatematica(c) {
      const m = S.mat;
      const g = el('select', { 'aria-label': 'Grupo', onchange: (e) => { m.grupo = e.target.value; cargarMat(); } }, Object.entries(NOMBRES_GRUPO).map(([k, v]) => el('option', { value: k, selected: k === m.grupo, texto: v })));
      const modo = el('select', { 'aria-label': 'Postura', onchange: (e) => { m.modo = e.target.value; cargarMat(); } },
        el('option', { value: 'medida', selected: m.modo === 'medida', texto: 'Postura medida' }), el('option', { value: 'manual', selected: m.modo === 'manual', texto: 'Ingresada a mano' }));
      const q = el('input', { type: 'text', class: 'mono', value: m.texto, style: 'width:270px', 'aria-label': 'q en grados', onchange: (e) => { m.texto = e.target.value; cargarMat(); } });
      c.append(el('div', { class: 'tg-fila', style: 'align-items:center;gap:10px;margin-bottom:12px' }, g, modo, m.modo === 'manual' ? q : null,
        m.grupo === 'lspb' ? [el('span', { class: 'tg-suave', texto: 'q final' }), el('input', { type: 'text', class: 'mono', value: m.qf, style: 'width:230px', onchange: (e) => { m.qf = e.target.value; cargarMat(); } }),
          el('span', { class: 'tg-suave', texto: 'vel %' }), el('input', { type: 'number', min: 1, max: 100, value: m.vel, style: 'width:70px', onchange: (e) => { m.vel = +e.target.value; cargarMat(); } })] : null,
        el('button', { class: 'tg-btn', type: 'button', onclick: cargarMat, texto: 'Recalcular' })));
      if (m.error) c.append(errorTxt(m.error));
      if (!m.datos) { if (!m.error) c.append(vacio('Calculando…')); return; }
      c.append(el('p', { class: 'tg-num tg-suave', texto: 'q = [' + m.datos.q.map((v) => fmt(v, 2)).join(', ') + '] °' + (m.datos.latex_real ? '' : '  · LaTeX por el respaldo mathtext') }));
      m.datos.bloques.forEach((b, i) => {
        const img = el('img', { alt: b.titulo, loading: 'lazy', src: `/api/matematica/png?grupo=${m.grupo}&q=${m.datos.q.join(',')}&i=${i}${m.grupo === 'lspb' ? '&qf=' + m.qf.replace(/\s/g, '') + '&vel=' + m.vel : ''}&oscuro=${G.oscuro() ? 1 : 0}` });
        img.addEventListener('error', () => img.replaceWith(el('code', { class: 'tg-suave', style: 'white-space:pre-wrap', texto: b.latex })));
        c.append(el('div', { class: 'tg-tarjeta', style: 'margin-bottom:10px' }, el('h3', { style: 'margin-bottom:4px', texto: b.titulo }), el('p', { class: 'tg-suave', style: 'margin:0 0 8px;max-width:80ch', texto: b.explicacion }), el('div', { class: 'tg-img' }, img)));
      });
    }

    /* ---------------- Validación ---------------- */
    async function cargarVal() {
      try { S.val = await pedir('/api/validacion'); } catch (e) { S.val = { error: e.message }; } if (S.tab === 'validacion') pintarTab();
    }
    async function detalleVal(i) {
      try { S.valDet = (await pedir(`/api/validacion/detalle?tabla=${S.valSel}&fila=${i}`)).texto; } catch (e) { S.valDet = e.message; } pintarTab();
    }
    function tabValidacion(c) {
      const V = S.val;
      if (!V) { c.append(vacio('Cargando los resultados del Hito 3…')); return; }
      if (V.error) { c.append(errorTxt(V.error)); return; }
      if (!V.hay_datos) { c.append(vacio('No hay resultados en ' + V.carpeta + '/resultados.')); return; }
      c.append(el('div', { style: 'display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-bottom:12px' }, el('span', { class: 'tg-chip', texto: 'solo lectura' }),
        Object.entries(V.estados).filter(([, n]) => n).map(([k, n]) => chip(k === 'verificado' ? 'ok' : k === 'parcial' ? 'aviso' : k === 'fallido' ? 'falla' : 'inactivo', `${k} ${n}`)),
        el('span', { class: 'tg-suave', texto: ' · evidencia ' + Object.entries(V.niveles).map(([k, n]) => `${k}: ${n}`).join('  ') })));
      c.append(el('div', { class: 'tg-tabs', role: 'tablist' }, V.orden.map((k) => el('button', { type: 'button', role: 'tab', 'aria-selected': k === S.valSel, onclick: () => { S.valSel = k; S.valDet = ''; pintarTab(); }, texto: V.tablas[k].titulo }))));
      const T = V.tablas[S.valSel];
      c.append(el('div', { style: 'overflow:auto;max-height:340px' }, el('table', { class: 'tg-tabla' }, el('thead', {}, el('tr', {}, T.columnas.map((h) => el('th', { texto: h })))),
        el('tbody', {}, T.filas.map((f, i) => el('tr', { class: 'click', onclick: () => detalleVal(i) }, f.celdas.map((v, j) => el('td', { class: j > 1 ? 'n' : '' }, j === 0 && v !== '—' ? chip(f.estado === 'verificado' ? 'ok' : f.estado === 'parcial' ? 'aviso' : f.estado === 'fallido' ? 'falla' : 'inactivo', v) : v))))))));
      if (S.valDet) c.append(el('pre', { class: 'tg-tarjeta tg-num', style: 'white-space:pre-wrap;font-size:12px;margin-top:12px;max-height:300px;overflow:auto', texto: S.valDet }));
      if (T.figuras.length) c.append(el('h3', { style: 'margin:18px 0 8px', texto: 'Figuras' }), el('div', { class: 'tg-rejilla' }, T.figuras.map((n) => el('div', { class: 'tg-tarjeta' },
        el('img', { src: '/api/validacion/figura?nombre=' + encodeURIComponent(n), alt: n, loading: 'lazy', style: 'max-width:100%;background:#fff;border-radius:6px' }), el('div', { class: 'tg-suave', style: 'font-size:11.5px;margin-top:4px', texto: n })))));
    }

    /* ---------------- armazón ---------------- */
    const PINTA = { estado: tabEstado, trayectoria: tabTrayectoria, reglas: tabReglas, graficas: tabGraficas, matematica: tabMatematica, validacion: tabValidacion };
    function pintarTab() {
      if (!ref.cuerpo) return;
      (ref.graficas || []).forEach((g) => g.destruir && g.destruir()); ref.graficas = null;
      const y = ref.cuerpo.scrollTop;
      ref.cuerpo.replaceChildren(); PINTA[S.tab](ref.cuerpo); ref.cuerpo.scrollTop = y;
      ref.tabs.querySelectorAll('button').forEach((b) => b.setAttribute('aria-selected', b.dataset.t === S.tab));
    }
    function ir(t) {
      S.tab = t; pintarTab();
      if (t === 'matematica' && !S.mat.datos) cargarMat(); if (t === 'validacion' && !S.val) cargarVal(); if (t === 'estado') refrescarTcp();
    }
    function montar(cont) {
      ref.tabs = el('div', { class: 'tg-tabs', role: 'tablist' }, PESTANAS.map(([id, n]) => el('button', { type: 'button', role: 'tab', 'data-t': id, onclick: () => ir(id), texto: n })));
      ref.cuerpo = el('div', {});
      cont.append(el('div', { class: 'tg', style: 'padding:18px 22px;max-width:1280px;margin:0 auto' }, el('div', { style: 'display:flex;gap:12px;align-items:baseline;margin-bottom:10px' }, el('h2', { texto: 'Estudio' }), rotulo()), ref.tabs, ref.cuerpo));
      pintarTab();
    }
    G.registrar({ id: 'estudio', titulo: 'Estudio', icono: ICONO, montar,
      actualizar(estado) { S.estado = estado; if (S.activa && S.tab === 'estado') { refrescarTcp(); const ahora = Date.now(); if (ahora - (actualizar_t || 0) > 1000) { actualizar_t = ahora; pintarTab(); } } },
      activar() { S.activa = true; if (!S.lista) cargarLista(); else pintarTab(); refrescarTcp(); }, desactivar() { S.activa = false; } });
    let actualizar_t = 0;
  }
  if (window.TabGraficos) iniciar();
  else { const s = document.createElement('script'); s.src = '/vistas/graficos.js'; s.onload = iniciar; document.head.append(s); }
})();
