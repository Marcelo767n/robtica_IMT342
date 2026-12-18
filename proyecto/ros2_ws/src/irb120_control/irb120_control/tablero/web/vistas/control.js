/* Vista «Control»: servicios (lanzar/parar), cámara y calibración, evaluación del detector y diagnóstico de red/cámara.
   Todo dato se escribe con textContent. Las acciones son POST a /api/control/... con el token de la página y siempre
   piden confirmación; ninguna mueve el robot SALVO el botón INICIAR (16/12, decisión del usuario): verifica todo y lanza la
   presentación automática (la cola con sus comprobaciones). Ninguna carga programas al PLC. */
(function () {
  'use strict';
  const ICONO = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M4 7h9M17 7h3M4 17h3M11 17h9M15 4.5v5M9 14.5v5"/></svg>';
  const CSS = `
.ct { max-width: 1280px; margin: 0 auto; padding: 4px 8px 40px; }
.ct h2 { font-size: 24px; } .ct h3 { font: 500 18px var(--serif); margin: 0 0 4px; }
.ct .sub { color: var(--texto2); font-size: 12.5px; margin: 2px 0 14px; }
.ct section { margin-top: 26px; }
.ct .cab { display: flex; align-items: baseline; gap: 12px; border-top: 1px solid var(--borde); padding-top: 12px; margin-bottom: 10px; }
.ct .cab .nota { margin-left: auto; }
.ct-msg { position: sticky; top: 0; z-index: 5; margin: 0 0 8px; padding: 8px 12px; border-radius: var(--radio-s); font-size: 13px; background: var(--sup); border: 1px solid var(--borde-f); }
.ct-msg.ok { border-color: var(--ok); } .ct-msg.error { border-color: var(--error); color: var(--error); } .ct-msg.trabajando { border-color: var(--aviso); }
.ct-rejilla { display: grid; grid-template-columns: repeat(auto-fill, minmax(330px, 1fr)); gap: 14px; }
.ct-tarjeta { border: 1px solid var(--borde); background: var(--sup); border-radius: var(--radio); padding: 12px 14px; display: grid; gap: 6px; align-content: start; }
.ct-tarjeta .fila { display: flex; gap: 8px; align-items: baseline; flex-wrap: wrap; }
.ct-tarjeta .fila .etiqueta { margin-left: auto; }
.ct-tarjeta p { margin: 0; color: var(--texto2); font-size: 12.5px; }
.ct-tarjeta .dato { font: 12px var(--mono); color: var(--texto2); }
.ct-acciones { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; }
.ct .boton[disabled] { opacity: .45; cursor: not-allowed; border-color: var(--borde-f); color: var(--texto2); }
.ct .boton.principal { border-color: var(--acento); color: var(--acento-h); }
.ct label.op { font-size: 12.5px; color: var(--texto2); display: inline-flex; gap: 5px; align-items: center; }
.ct details summary { cursor: pointer; font-size: 12.5px; color: var(--texto2); }
.ct pre.reg { margin: 6px 0 0; max-height: 220px; overflow: auto; background: var(--grafito2); color: var(--sobre-grafito); font: 11.5px/1.4 var(--mono); padding: 8px 10px; border-radius: var(--radio-s); white-space: pre-wrap; word-break: break-word; }
.ct-cam { display: grid; grid-template-columns: minmax(0, 1.7fr) minmax(300px, 1fr); gap: 20px; align-items: start; }
@media (max-width: 1000px) { .ct-cam { grid-template-columns: 1fr; } }
.ct-herr { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; margin-bottom: 8px; }
.ct-herr input[type=text] { width: 150px; padding: 5px 8px; border: 0; border-bottom: 1px solid var(--borde-f); background: transparent; }
.ct-visor { position: relative; background: var(--grafito2); border-radius: var(--radio); overflow: hidden; line-height: 0; }
.ct-visor img { width: 100%; display: block; min-height: 120px; }
.ct-visor canvas { position: absolute; left: 0; top: 0; width: 100%; height: 100%; pointer-events: none; }
.ct-visor.dibujando { cursor: crosshair; outline: 2px solid var(--acento); }
.ct-ayuda { font-size: 12.5px; color: var(--texto2); margin: 6px 0 0; min-height: 1.4em; }
.ct dl.kv { display: grid; grid-template-columns: auto 1fr; gap: 3px 14px; margin: 0; font-size: 13px; }
.ct dl.kv dt { color: var(--texto2); } .ct dl.kv dd { margin: 0; font-family: var(--mono); text-align: right; }
.ct .aviso-l { margin: 6px 0; padding: 6px 10px; border-left: 2px solid var(--aviso); background: var(--aviso-s); font-size: 12.5px; }
.ct .aviso-l.error { border-color: var(--error); background: var(--error-s); }
.ct .campos { display: grid; grid-template-columns: auto 90px 1fr; gap: 6px 10px; align-items: center; font-size: 13px; }
.ct input[type=number] { width: 90px; padding: 4px 6px; border: 1px solid var(--borde-f); border-radius: var(--radio-s); background: var(--sup2); font-family: var(--mono); text-align: right; }
.ct .barra-sat { height: 6px; border-radius: 3px; background: var(--borde); overflow: hidden; margin-top: 4px; } .ct .barra-sat i { display: block; height: 100%; background: var(--ok); }
.ct code.cmd { font: 12px var(--mono); background: var(--sup); border: 1px solid var(--borde); border-radius: 4px; padding: 2px 6px; user-select: all; }
.ct .diag { display: grid; grid-template-columns: 1fr; gap: 0; }
.ct .diag > div { display: grid; grid-template-columns: minmax(220px, 1fr) minmax(160px, 1fr) 2fr; gap: 12px; align-items: center; padding: 8px 0; border-bottom: 1px solid var(--borde); font-size: 13px; }
@media (max-width: 900px) { .ct .diag > div { grid-template-columns: 1fr; } }
.ct td.n, .ct th.n { text-align: right; font-family: var(--mono); }
.ct .enlaces { display: flex; gap: 14px; font-size: 12.5px; margin-bottom: 4px; } .ct .enlaces a { color: var(--acento-h); text-decoration: none; } .ct .enlaces a:hover { text-decoration: underline; }
.ct-inicio { border: 2px solid var(--acento); border-radius: var(--radio); padding: 14px 16px; background: var(--sup); display: grid; gap: 10px; }
.ct-inicio .fila { display: flex; gap: 12px; flex-wrap: wrap; align-items: center; }
.ct-inicio input[type=password] { width: 200px; padding: 6px 8px; border: 1px solid var(--borde-f); border-radius: var(--radio-s); background: var(--sup2); }
.ct-inicio select { padding: 5px 8px; border: 1px solid var(--borde-f); border-radius: var(--radio-s); background: var(--sup2); }
.ct-inicio .grande { font-size: 18px; padding: 10px 26px; font-weight: 600; }
.ct-inicio .grande.ir { background: var(--ok); color: #fff; border-color: var(--ok); }
.ct-inicio .grande.alto { background: var(--error); color: #fff; border-color: var(--error); }
.ct-inicio .lista > div { display: grid; grid-template-columns: 22px minmax(200px, 1fr) minmax(150px, 1fr) 2fr; gap: 8px; padding: 4px 0; border-bottom: 1px solid var(--borde); font-size: 13px; }
.ct-inicio .lista .ok::before { content: '✔'; color: var(--ok); } .ct-inicio .lista .aviso::before { content: '!'; color: var(--aviso); font-weight: 700; }
.ct-inicio .lista .error::before { content: '✘'; color: var(--error); }
.ct-inicio pre.reg { max-height: 300px; }
.ct-pasos { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 12px; }
.ct-paso { border: 1px solid var(--borde); border-radius: var(--radio-s); padding: 10px 12px; background: var(--sup2); display: grid; gap: 8px; align-content: start; }
.ct-paso h4 { margin: 0; font: 600 14px var(--sans, inherit); } .ct-paso h4 b { display: inline-block; width: 22px; height: 22px; border-radius: 11px; background: var(--acento); color: #fff; text-align: center; line-height: 22px; margin-right: 6px; font-size: 12px; }
.ct-paso p { margin: 0; font-size: 12.5px; color: var(--texto2); }
.ct-chips { display: flex; gap: 8px; flex-wrap: wrap; }
.ct-chip { font-size: 12.5px; padding: 3px 10px; border-radius: 12px; border: 1px solid var(--borde-f); background: var(--sup); }
.ct-chip.ok { border-color: var(--ok); color: var(--ok); } .ct-chip.error { border-color: var(--error); color: var(--error); } .ct-chip.aviso { border-color: var(--aviso); }
.ct-flechas { display: grid; grid-template-columns: repeat(3, 64px); grid-template-rows: repeat(3, 34px); gap: 4px; justify-content: start; }
.ct-flechas .boton { padding: 2px 4px; font-size: 12px; }
.ct-flechas .centro { font: 12px var(--mono); display: flex; align-items: center; justify-content: center; text-align: center; color: var(--texto2); }
`;
  function iniciar() {
    const T = window.Tablero;
    const el = (tag, clase, texto) => { const e = document.createElement(tag); if (clase) e.className = clase; if (texto !== undefined && texto !== null) e.textContent = String(texto); return e; };
    const num = (v, d) => (typeof v === 'number' && isFinite(v) ? v.toFixed(d === undefined ? 1 : d) : '—');
    const mmss = (s) => { s = Math.max(0, Math.round(s)); return Math.floor(s / 60) + ':' + String(s % 60).padStart(2, '0'); };
    const ESTADO = { corriendo: ['en marcha', 'ok'], iniciando: ['iniciando…', 'aviso'], parado: ['parado', ''], fallo: ['falló', 'error'], externo: ['externo (fuera del tablero)', 'ok'] };
    const S = { activa: false, token: null, ultimo: null, cartas: new Map(), temporizador: null, dibujando: null, ocupado: false, midiendoAntes: false };
    const R = {};

    /* ---------- red ---------- */
    async function obtenerToken() { const r = await fetch('/api/control/token', { cache: 'no-store' }); S.token = (await r.json()).token; }
    async function leer(ruta) { const r = await fetch('/api/control/' + ruta, { cache: 'no-store' }); if (!r.ok) throw new Error('HTTP ' + r.status); return r.json(); }
    function mensaje(texto, tipo) { R.msg.textContent = texto; R.msg.className = 'ct-msg ' + (tipo || ''); R.msg.hidden = !texto; }
    async function accion(ruta, cuerpo, confirmacion, trabajo) {
      if (confirmacion && !window.confirm(confirmacion)) return null;
      if (S.ocupado) { mensaje('Espera: hay otra acción en curso.', 'trabajando'); return null; }
      S.ocupado = true; mensaje(trabajo || 'Enviando…', 'trabajando');
      try {
        if (!S.token) await obtenerToken();
        let r = await fetch('/api/control/' + ruta, { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Token': S.token }, body: JSON.stringify(cuerpo || {}) });
        if (r.status === 403) { await obtenerToken(); r = await fetch('/api/control/' + ruta, { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Token': S.token }, body: JSON.stringify(cuerpo || {}) }); }
        const j = await r.json().catch(() => ({ ok: false, mensaje: 'HTTP ' + r.status }));
        mensaje(j.mensaje || (r.ok ? 'Hecho' : 'No se pudo'), r.ok && j.ok ? 'ok' : 'error');
        sondear();
        return j;
      } catch (e) { mensaje('No se pudo contactar con el tablero: ' + (e.message || e), 'error'); return null; }
      finally { S.ocupado = false; }
    }
    const boton = (txt, fn, clase) => { const b = el('button', 'boton' + (clase ? ' ' + clase : ''), txt); b.type = 'button'; b.addEventListener('click', fn); return b; };

    /* ---------- Servicios ---------- */
    function crearTarjeta(s) {
      const c = el('article', 'ct-tarjeta'), r = {};
      const f = el('div', 'fila'); r.titulo = el('h3', '', s.nombre); r.estado = el('span', 'etiqueta', ''); f.append(r.titulo, r.estado);
      r.desc = el('p', '', s.descripcion); r.dato = el('div', 'dato'); r.nota = el('p', ''); r.nota.hidden = true;
      r.opciones = el('div', 'ct-acciones'); r.chk = {};
      for (const [k, etq] of Object.entries(s.opciones || {})) { const l = el('label', 'op'); const i = document.createElement('input'); i.type = 'checkbox'; r.chk[k] = i; l.append(i, document.createTextNode(etq)); r.opciones.append(l); }
      const a = el('div', 'ct-acciones');
      r.ini = boton('Iniciar', () => {
        const ops = Object.keys(r.chk).filter((k) => r.chk[k].checked);
        const e = S.ultimo.servicios.find((x) => x.id === s.id);
        accion('servicio/iniciar', { id: s.id, opciones: ops }, '¿Iniciar «' + s.nombre + '»?' + (e.aviso ? '\n\n' + e.aviso : '') + (e.robot ? '\n\nAtención: es el lado robot de la celda; esto NO mueve el robot.' : ''), 'Lanzando…');
      }, 'principal');
      r.par = boton('Parar', () => accion('servicio/parar', { id: s.id }, '¿Parar «' + s.nombre + '»? Se cierran también sus ventanas.', 'Parando…'));
      r.rei = boton('Reiniciar', () => accion('servicio/reiniciar', { id: s.id }, '¿Reiniciar «' + s.nombre + '»?', 'Reiniciando…'));
      a.append(r.ini, r.par, r.rei);
      const d = el('details'); d.append(el('summary', '', 'Registro')); r.reg = el('pre', 'reg'); r.reg.textContent = ''; d.append(r.reg); r.det = d; r.sig = 0; r.vacio = true;
      d.addEventListener('toggle', () => { if (d.open) { r.sig = 0; r.reg.textContent = ''; pedirRegistro(s.id, r); } });
      c.append(f, r.desc, r.dato, r.nota, r.opciones, a, d);
      return { c, r };
    }
    async function pedirRegistro(id, r) {
      try {
        const j = await leer('registro?id=' + encodeURIComponent(id) + '&desde=' + r.sig);
        if (j.lineas.length) {
          const abajo = r.reg.scrollTop + r.reg.clientHeight >= r.reg.scrollHeight - 8;
          r.reg.textContent += (r.reg.textContent ? '\n' : '') + j.lineas.join('\n');
          if (abajo) r.reg.scrollTop = r.reg.scrollHeight;
        }
        r.sig = j.siguiente;
      } catch (e) { /* sin red: se reintenta en el siguiente ciclo */ }
    }
    function pintarServicios(lista) {
      for (const s of lista) {
        let t = S.cartas.get(s.id);
        if (!t) { t = crearTarjeta(s); S.cartas.set(s.id, t); R.rejilla.append(t.c); }
        const r = t.r, [txt, cls] = ESTADO[s.estado] || [s.estado, ''];
        r.estado.textContent = txt; r.estado.className = 'etiqueta ' + cls;
        const partes = [];
        if (s.pid) partes.push('pid ' + s.pid, mmss(s.segundos || 0));
        if (s.salud) partes.push('salud: ' + s.salud.texto);
        if (s.estado === 'fallo') partes.push('terminó con código ' + s.codigo_salida);
        if (s.url) partes.push(s.url);
        r.dato.textContent = partes.join(' · ') || '—';
        const nota = s.no_disponible || (s.externo ? 'Corre fuera del tablero: no se duplica ni se puede parar desde aquí.' : '');
        r.nota.textContent = nota; r.nota.hidden = !nota;
        const marcha = s.estado === 'corriendo' || s.estado === 'iniciando';
        r.ini.disabled = marcha || s.externo || !!s.no_disponible; r.par.disabled = !marcha; r.rei.disabled = !marcha;
        for (const k of Object.keys(r.chk)) { r.chk[k].disabled = marcha; if (marcha) r.chk[k].checked = s.opciones_activas.includes(k); }
        if (r.det.open) pedirRegistro(s.id, r);
      }
    }

    /* ---------- Cámara y calibración ---------- */
    function pintarOverlay() {
      const img = R.img, cv = R.cv; if (!img.naturalWidth) return;
      cv.width = img.clientWidth; cv.height = img.clientHeight;
      const g = cv.getContext('2d'), k = img.clientWidth / img.naturalWidth;
      const poli = (pts, color, ancho, cerrar) => { if (!pts || !pts.length) return; g.beginPath(); pts.forEach((p, i) => (i ? g.lineTo(p[0] * k, p[1] * k) : g.moveTo(p[0] * k, p[1] * k))); if (cerrar) g.closePath(); g.strokeStyle = color; g.lineWidth = ancho; g.stroke(); };
      const v = S.ultimo && S.ultimo.vision;
      if (!S.dibujando && v && v.poligono) poli(v.poligono, 'rgba(217,119,87,.9)', 2, true);
      if (S.dibujando) { poli(S.dibujando, '#D97757', 2, false); g.fillStyle = '#D97757'; S.dibujando.forEach((p) => { g.beginPath(); g.arc(p[0] * k, p[1] * k, 5, 0, 7); g.fill(); }); }
    }
    function dibujarRecuadro() {
      if (S.dibujando) { terminarDibujo('Dibujo cancelado.'); return; }
      S.dibujando = []; R.visor.classList.add('dibujando'); R.btnRec.textContent = 'Cancelar dibujo';
      R.ayuda.textContent = 'Haz clic en las 4 esquinas de la CW sobre la imagen (Esc cancela).'; pintarOverlay();
    }
    function terminarDibujo(txt) { S.dibujando = null; R.visor.classList.remove('dibujando'); R.btnRec.textContent = 'Dibujar recuadro de la CW'; R.ayuda.textContent = txt || ''; pintarOverlay(); }
    async function clicImagen(e) {
      if (!S.dibujando) return;
      const rc = R.img.getBoundingClientRect(), k = R.img.naturalWidth / rc.width;
      S.dibujando.push([Math.round((e.clientX - rc.left) * k), Math.round((e.clientY - rc.top) * k)]); pintarOverlay();
      R.ayuda.textContent = 'Punto ' + S.dibujando.length + ' de 4.';
      if (S.dibujando.length === 4) {
        const pts = S.dibujando.slice();
        const j = await accion('vision/recuadro', { puntos: pts }, '¿Guardar este recuadro de la CW?\n' + pts.map((p) => p.join(',')).join('  '), 'Guardando recuadro…');
        terminarDibujo(j && j.ok ? 'Recuadro enviado a la visión.' : 'No se guardó; vuelve a dibujarlo.');
      }
    }
    const fila = (dl, k, v) => { dl.append(el('dt', '', k), el('dd', '', v)); };
    function pintarCamara(est) {
      const v = est.vision, c = est.calibracion || {}, a = v && v.aruco;
      const sinVision = !v;
      for (const b of R.btnsVision) b.disabled = false;
      R.sinVision.hidden = !sinVision;
      R.btnArea.textContent = v && v.midiendo !== null && v.midiendo !== undefined ? 'Cancelar medición (' + v.midiendo + '/25)' : 'Área de referencia (25 muestras)';
      R.progreso.textContent = v && v.midiendo !== null && v.midiendo !== undefined ? 'Midiendo el área de referencia: ' + v.midiendo + ' de 25 muestras. Deja la caja quieta en la CW.' : '';
      R.visionMsg.textContent = v && v.mensaje ? 'Visión: ' + v.mensaje : '';
      // verificación
      const dl = R.verif; dl.replaceChildren();
      const medida = c.estado === 'medida';
      fila(dl, 'Calibración', c.estado ? (medida ? 'medida' : String(c.estado) + ' (no medida)') : (c.existe ? '—' : 'sin archivo'));
      fila(dl, 'Fecha', c.fecha ? c.fecha.replace('T', ' ') : '—');
      fila(dl, 'rms de ajuste', c.rms_px !== null && c.rms_px !== undefined ? num(c.rms_px, 2) + ' px' : '—');
      fila(dl, 'Reserva (media / máx.)', c.reserva_mm !== null && c.reserva_mm !== undefined ? num(c.reserva_mm, 2) + ' / ' + num(c.reserva_max_mm, 2) + ' mm' : '—');
      fila(dl, 'Marcadores', c.marcadores ? c.marcadores.join(', ') : '—');
      fila(dl, 'Cámara movida', v ? (v.camara_movida ? 'SÍ' : 'no') : '—');
      fila(dl, 'ArUco vistos', a ? (a.vistos || []).join(', ') + ' de ' + (a.registrados || []).join(', ') : '—');
      fila(dl, 'ArUco: estado · rms', a ? String(a.estado) + ' · ' + num(a.rms_px, 2) + ' px' : '—');
      fila(dl, 'Fondo de la CW vacía', c.fondo_cw ? c.fondo_cw.replace('T', ' ') : 'sin fondo');
      R.arucoDetalle.textContent = a && a.detalle ? a.detalle : '';
      R.avisos.replaceChildren();
      for (const x of est.avisos || []) R.avisos.append(el('div', 'aviso-l ' + (x.nivel === 'error' ? 'error' : ''), x.texto));
      // ajustes
      const aj = est.ajustes;
      if (aj && document.activeElement !== R.exp && !R.exp.dataset.sucio) R.exp.value = aj.exposicion === null ? '' : aj.exposicion;
      if (aj && document.activeElement !== R.gan && !R.gan.dataset.sucio) R.gan.value = aj.ganancia === null ? '' : aj.ganancia;
      const sat = est.saturacion;
      R.sat.textContent = sat ? sat.alguno + ' % de píxeles saturados (rojo: ' + sat.rojo + ' %)' : 'sin cuadro para medir la saturación';
      R.satBarra.style.width = sat ? Math.min(100, sat.alguno * 2) + '%' : '0%';
      R.satBarra.style.background = sat && sat.alguno > 10 ? 'var(--error)' : sat && sat.alguno > 3 ? 'var(--aviso)' : 'var(--ok)';
      pintarOverlay();
    }
    function pintarRafagas(j) {
      R.rafagas.replaceChildren();
      if (!j.lista.length) { R.rafagasNota.textContent = 'Aún no hay ráfagas grabadas.'; return; }
      R.rafagasNota.textContent = j.lista.length + ' ráfagas · ' + j.origen;
      const tb = el('tbody');
      for (const r of j.lista.slice().reverse().slice(0, 40)) { const tr = el('tr'); tr.append(el('td', 't', r.fecha || ''), el('td', '', r.etiqueta), el('td', 'n', r.cuadros + ' cuadros')); tb.append(tr); }
      const t = el('table', 'tabla'); t.append(tb); R.rafagas.append(t);
    }

    /* ---------- Detector ---------- */
    function pintarDetector(d) {
      const ocupado = d.estado === 'corriendo';
      R.btnEval.disabled = ocupado;
      R.detEstado.textContent = d.estado === 'ocioso' ? 'Sin evaluar todavía.' : ocupado ? 'Evaluando ' + d.rafagas + ' ráfagas…' : (d.estado === 'listo' ? 'Terminó (' + (d.codigo === 0 ? 'todo correcto' : 'hay casos con falla') + ') · ' : 'Falló · ') + 'etiquetas: ' + (d.etiquetas || 'por nombre de carpeta');
      R.detTabla.replaceChildren();
      if (d.tabla) {
        const t = el('table', 'tabla'), h = el('thead'), trh = el('tr');
        d.tabla.cabecera.forEach((c, i) => trh.append(el('th', i ? 'n' : '', c))); h.append(trh); t.append(h);
        const tb = el('tbody');
        for (const f of d.tabla.filas) { const tr = el('tr'); f.forEach((c, i) => tr.append(el('td', i ? 'n' : '', c))); tb.append(tr); }
        t.append(tb); R.detTabla.append(t);
      }
      R.detTexto.textContent = d.texto || ''; R.detDet.hidden = !d.texto;
    }

    /* ---------- Diagnóstico ---------- */
    function copiar(texto, b) {
      const ok = () => { const t = b.textContent; b.textContent = 'Copiado'; setTimeout(() => { b.textContent = t; }, 1400); };
      if (navigator.clipboard && window.isSecureContext !== false) navigator.clipboard.writeText(texto).then(ok, () => seleccionar());
      else seleccionar();
      function seleccionar() { const ta = document.createElement('textarea'); ta.value = texto; document.body.append(ta); ta.select(); try { document.execCommand('copy'); ok(); } catch (e) { /* queda el texto seleccionable */ } ta.remove(); }
    }
    function lineaComando(cmd) {
      const w = el('span', 'ct-acciones'); w.append(el('code', 'cmd', cmd)); w.append(boton('Copiar', function () { copiar(cmd, this); })); return w;
    }
    async function diagnosticar() {
      R.diagNota.textContent = 'Comprobando…';
      try {
        const j = await leer('diagnostico'); R.diag.replaceChildren();
        for (const it of j.items) {
          const d = el('div'); const et = el('span', 'etiqueta ' + (it.estado === 'ok' ? 'ok' : it.estado === 'aviso' ? 'aviso' : 'error'), it.titulo);
          const txt = el('span', '', it.texto); const ay = el('div'); ay.style.display = 'grid'; ay.style.gap = '4px';
          if (it.ayuda) ay.append(el('span', 'nota', it.ayuda)); if (it.comando) ay.append(lineaComando(it.comando));
          d.append(et, txt, ay); R.diag.append(d);
        }
        R.diagNota.textContent = 'solo lectura · ' + new Date(j.t * 1000).toLocaleTimeString('es', { hour12: false });
      } catch (e) { R.diagNota.textContent = 'No se pudo comprobar'; }
    }

    /* ---------- sondeo ---------- */
    async function sondear() {
      if (!S.activa) return;
      try {
        const est = await leer('estado'); S.ultimo = est;
        R.demo.hidden = !est.demo;
        pintarServicios(est.servicios); pintarCamara(est); pintarDetector(est.detector); sondearInicio(est.servicios);
        R.sesion.textContent = 'Sesión: ' + est.sesion;
        if (S.sinRespuesta) { S.sinRespuesta = false; if (R.msg.textContent === 'Sin respuesta del tablero…') mensaje(''); }
      } catch (e) { S.sinRespuesta = true; mensaje('Sin respuesta del tablero…', 'error'); }   // 14/12: se borra solo al volver
    }
    async function cargarRafagas() { try { pintarRafagas(await leer('rafagas')); } catch (e) { /* lo reintenta el ciclo */ } }

    /* ---------- construcción ---------- */
    function montar(cont) {
      if (!document.getElementById('ct-css')) { const s = document.createElement('style'); s.id = 'ct-css'; s.textContent = CSS; document.head.append(s); }
      const raiz = el('div', 'ct');
      raiz.append(el('h2', '', 'Control de la celda'));
      const sub = el('p', 'sub', 'Lanza y vigila los servicios, calibra la cámara y comprueba la red desde aquí. Solo INICIAR mueve el robot. '); R.sesion = el('span'); sub.append(R.sesion);
      R.demo = el('p', 'sub', 'Modo demostración: la visión y los servicios reales no están en marcha, así que las acciones informarán que no están disponibles.'); R.demo.hidden = true;
      R.msg = el('div', 'ct-msg'); R.msg.hidden = true; R.msg.setAttribute('role', 'status'); R.msg.setAttribute('aria-live', 'polite');
      raiz.append(sub, R.demo, R.msg);
      raiz.append(montarInicio());
      const enl = el('div', 'enlaces'); for (const [h, t] of [['#ct-servicios', 'Servicios'], ['#ct-camara', 'Cámara y calibración'], ['#ct-detector', 'Detector'], ['#ct-diag', 'Diagnóstico']]) { const a = el('a', '', t); a.href = h; a.addEventListener('click', (e) => { e.preventDefault(); const d = raiz.querySelector(h); if (d) d.scrollIntoView({ behavior: 'smooth', block: 'start' }); }); enl.append(a); }
      raiz.append(enl);

      // Servicios
      const sv = el('section'); sv.id = 'ct-servicios';
      sv.append(div2('Servicios', 'procesos hijos del tablero: se cierran con él'));
      R.rejilla = el('div', 'ct-rejilla'); sv.append(R.rejilla); raiz.append(sv);

      // Cámara
      const cm = el('section'); cm.id = 'ct-camara'; cm.append(div2('Cámara y calibración', 'imagen en vivo de la visión'));
      const cols = el('div', 'ct-cam'), izq = el('div'), der = el('div');
      const herr = el('div', 'ct-herr');
      R.btnRec = boton('Dibujar recuadro de la CW', dibujarRecuadro);
      const bAru = boton('Recalibrar con ArUco', () => accion('vision/recalibrar_aruco', {}, '¿Recalibrar la cámara con los ArUco? Hacen falta 3 marcadores quietos; mejor con la CW vacía.', 'Pidiendo recalibración…'));
      const bFondo = boton('Fondo: CW vacía', () => { if (window.confirm('¿La CW está VACÍA (sin cubo, mano ni objetos)?\n\nSe guarda el cuadro actual como fondo (la copia anterior queda de respaldo).')) accion('vision/fondo_cw', { cw_vacia: true }, null, 'Guardando el fondo…'); });
      R.btnArea = boton('Área de referencia (25 muestras)', () => accion('vision/area_ref', {}, '¿Medir (o cancelar) el área de referencia? Deja la caja quieta en la CW.', 'Enviando…'));
      R.btnsVision = [R.btnRec, bAru, bFondo, R.btnArea];
      herr.append(R.btnRec, bAru, bFondo, R.btnArea);
      const graba = el('div', 'ct-herr'); R.etq = document.createElement('input'); R.etq.type = 'text'; R.etq.value = 'toma'; R.etq.maxLength = 40; R.etq.setAttribute('aria-label', 'Etiqueta de la ráfaga');
      graba.append(el('span', 'nota', 'Ráfaga de 10 s:'), R.etq, boton('Grabar', () => {
        const et = R.etq.value.trim(); if (!/^[A-Za-z0-9_-]{1,40}$/.test(et)) { mensaje('Etiqueta inválida: letras, números, «_» o «-».', 'error'); return; }
        accion('vision/grabar', { etiqueta: et }, '¿Grabar 10 s de cuadros crudos con la etiqueta «' + et + '»?', 'Pidiendo grabación…').then(() => setTimeout(cargarRafagas, 12000));
      }));
      R.sinVision = el('div', 'aviso-l', 'Visión no disponible: lánzala arriba en «Visión CW» (o «Visión con cámara simulada») para usar estas herramientas.');
      R.visor = el('div', 'ct-visor'); R.img = document.createElement('img'); R.img.alt = 'Cámara en vivo'; R.img.draggable = false; R.img.src = '/camara';
      R.cv = document.createElement('canvas'); R.visor.append(R.img, R.cv);
      R.img.addEventListener('click', clicImagen); R.img.addEventListener('load', pintarOverlay); window.addEventListener('resize', pintarOverlay);
      R.ayuda = el('p', 'ct-ayuda'); R.progreso = el('p', 'ct-ayuda'); R.visionMsg = el('p', 'ct-ayuda');
      izq.append(herr, graba, R.sinVision, R.visor, R.ayuda, R.progreso, R.visionMsg);
      const gr = el('h3', '', 'Ráfagas grabadas'); R.rafagasNota = el('p', 'nota'); R.rafagas = el('div', 'tabla-marco'); R.rafagas.style.maxHeight = '200px';
      izq.append(el('div', '', '')); izq.lastChild.style.height = '14px'; izq.append(gr, R.rafagasNota, R.rafagas);
      // derecha
      der.append(el('h3', '', 'Verificación de la calibración')); R.verif = el('dl', 'kv'); der.append(R.verif);
      R.arucoDetalle = el('p', 'ct-ayuda'); der.append(R.arucoDetalle);
      const lk = el('a', '', 'Ver la cadena de transformadas →'); lk.href = '#transformadas'; lk.style.cssText = 'font-size:12.5px;color:var(--acento-h);text-decoration:none'; der.append(lk);
      R.avisos = el('div'); R.avisos.style.marginTop = '10px'; der.append(R.avisos);
      const aj = el('div'); aj.style.marginTop = '18px'; aj.append(el('h3', '', 'Ajustes de la cámara'));
      const campos = el('div', 'campos');
      R.exp = numero(0, 255); R.gan = numero(0, 63);
      campos.append(el('label', '', 'Exposición'), R.exp, el('span', 'nota', '0–255'), el('label', '', 'Ganancia'), R.gan, el('span', 'nota', '0–63'));
      R.sat = el('p', 'ct-ayuda'); const bs = el('div', 'barra-sat'); R.satBarra = el('i'); bs.append(R.satBarra);
      const accs = el('div', 'ct-acciones'); accs.style.marginTop = '8px';
      const guardar = (reiniciar) => {
        const e = R.exp.value === '' ? null : Number(R.exp.value), g = R.gan.value === '' ? null : Number(R.gan.value);
        accion('camara/ajustes', { exposicion: e, ganancia: g, reiniciar }, '¿Escribir exposición ' + e + ' y ganancia ' + g + ' en perfil.yaml (con copia .bak)?' + (reiniciar ? '\n\nSe reinicia la visión.' : ''), 'Guardando…').then((j) => { if (j && j.ok) { delete R.exp.dataset.sucio; delete R.gan.dataset.sucio; } });
      };
      accs.append(boton('Guardar', () => guardar(false)), boton('Guardar y reiniciar la visión', () => guardar(true), 'principal'));
      aj.append(campos, R.sat, bs, accs, el('p', 'ct-ayuda', 'Sugerencia: si más del 10 % de los píxeles saturan, baja la exposición (13/12: con 130 saturaba el 47 %; hoy 70).'));
      der.append(aj);
      cols.append(izq, der); cm.append(cols); raiz.append(cm);

      // Detector
      const dt = el('section'); dt.id = 'ct-detector'; dt.append(div2('Evaluar el detector', 'corre irb120_vision.evaluar_cw sobre las ráfagas grabadas'));
      const dh = el('div', 'ct-herr'); R.btnEval = boton('Evaluar ráfagas', () => accion('detector/evaluar', {}, '¿Evaluar el detector sobre todas las ráfagas? Tarda unos minutos y usa CPU.', 'Iniciando la evaluación…'), 'principal');
      R.detEstado = el('span', 'nota'); dh.append(R.btnEval, R.detEstado);
      R.detTabla = el('div', 'tabla-marco'); R.detTabla.style.maxHeight = '360px';
      R.detDet = el('details'); R.detDet.hidden = true; R.detDet.append(el('summary', '', 'Salida completa')); R.detTexto = el('pre', 'reg'); R.detDet.append(R.detTexto);
      dt.append(dh, R.detTabla, R.detDet); raiz.append(dt);

      // Diagnóstico
      const dg = el('section'); dg.id = 'ct-diag'; const cab = div2('Diagnóstico', ''); R.diagNota = cab.querySelector('.nota'); dg.append(cab);
      const dgb = el('div', 'ct-herr'); dgb.append(boton('Comprobar de nuevo', diagnosticar)); R.diag = el('div', 'diag');
      dg.append(dgb, R.diag); raiz.append(dg);

      // No desde la web
      const nw = el('section'); nw.append(div2('Solo desde la terminal', 'por seguridad no están en la web'));
      R.noweb = el('div', 'diag'); nw.append(R.noweb); raiz.append(nw);
      fetch('/api/control/estado', { cache: 'no-store' }).then((r) => r.json()).then((e) => {
        for (const x of e.no_web || []) { const d = el('div'); d.append(el('b', '', x.titulo), el('span', 'nota', x.motivo), lineaComando(x.comando)); R.noweb.append(d); }
      }).catch(() => {});
      cont.append(raiz);
      document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && S.dibujando) terminarDibujo('Dibujo cancelado.'); });
    }
    /* ---------- INICIAR (16/12): verifica todo y lanza la presentación automática ---------- */
    function montarInicio() {
      const c = el('section', 'ct-inicio'); c.id = 'ct-inicio';
      c.append(el('h3', '', 'Celda automática'));
      c.append(el('p', 'sub', 'Tres pasos. Al pulsar INICIAR se verifica todo (red, robot, PLC, cámara) y la celda arranca sola: ubica la cámara, '
        + 'toma el fondo con la CW vacía y retira cada caja negra al recipiente. Parar el robot: Stop o paro de emergencia.'));
      R.chips = el('div', 'ct-chips'); R.chip = {};
      for (const [k, t] of [['camara', 'Cámara'], ['robot', 'Robot'], ['plc', 'PLC'], ['caja', 'Caja']]) { R.chip[k] = el('span', 'ct-chip', t + ': —'); R.chip[k].dataset.t = t; R.chips.append(R.chip[k]); }
      c.append(R.chips);
      const pasos = el('div', 'ct-pasos');
      // Paso 1: preparación
      const p1 = el('div', 'ct-paso'); p1.append(el('h4'), el('p', '', 'Brazo en cero, pinza abierta y vacía, CW VACÍA, llave en AUTO y motores ON. Nadie dentro del alcance.'));
      p1.firstChild.innerHTML = '<b>1</b>Preparar';
      const l = el('label', 'op'); R.conf = document.createElement('input'); R.conf.type = 'checkbox'; l.append(R.conf, document.createTextNode('Listo: CW vacía y nadie dentro del alcance'));
      p1.append(l);
      // Paso 2: opciones
      const p2 = el('div', 'ct-paso'); p2.append(el('h4')); p2.firstChild.innerHTML = '<b>2</b>Elegir cómo';
      R.vel = document.createElement('select'); for (const v of [15, 30, 40]) { const o = el('option', '', { 15: 'Lenta (recomendada): la de los agarres sin fallas', 30: 'Normal', 40: 'Rápida' }[v] + ' (' + v + ' % cerca, ' + { 15: 30, 30: 70, 40: 100 }[v] + ' % por el aire)'); o.value = v; R.vel.append(o); }
      R.vel.value = '15';            // 18/12: 5 de 5 agarres en Lenta; en Normal fallaron casi todos
      //            // 16/12: llegando a la caja baja sola al 5 / 10 / 12 %
      R.cal = document.createElement('select');
      for (const [v, t] of [['aruco', 'Cámara: automática (segundos)'], ['robot', 'Cámara: calibrar con el brazo (solo si no ve los ArUco)']]) { const o = el('option', '', t); o.value = v; R.cal.append(o); }
      R.modo = document.createElement('select');
      for (const [v, t] of [['solo', 'Solo robot (sin PLC): la cámara ve la caja'], ['plc', 'Con PLC: el PLC avisa la caja detenida']]) { const o = el('option', '', t); o.value = v; R.modo.append(o); }
      const ayuda = el('p', '');
      const textoModo = () => { ayuda.textContent = R.modo.value === 'plc' ? 'HMI en AUTO, modo NORMAL (Modo_Ciclico = FALSE) y selector del FlexPendant al 100 %.'
        : 'Cinta parada. Pon la caja a 2 cm o más del pistón y sal del alcance: el robot arranca solo a los 3 s. Selector del FlexPendant al 100 %.'; };
      R.modo.addEventListener('change', textoModo); textoModo();
      const lb = el('label', 'op'); R.baile = document.createElement('input'); R.baile.type = 'checkbox'; lb.append(R.baile, document.createTextNode('Bailar con la caja de camino al recipiente'));
      for (const x of [R.modo, R.vel, R.cal]) { x.style.width = '100%'; x.style.boxSizing = 'border-box'; }
      p2.append(R.modo, R.vel, R.cal, lb, ayuda);
      // Paso 3: contraseña e INICIAR
      const p3 = el('div', 'ct-paso'); p3.append(el('h4')); p3.firstChild.innerHTML = '<b>3</b>Iniciar';
      R.clave = document.createElement('input'); R.clave.type = 'password'; R.clave.placeholder = 'contraseña RWS (no se guarda)'; R.clave.autocomplete = 'off';
      p3.append(R.clave, el('p', '', 'Si RAPID estaba parado: pulsa «Iniciar» en el FlexPendant cuando lo pida.'));
      pasos.append(p1, p2, p3); c.append(pasos);
      const b = el('div', 'fila');
      R.bVer = boton('Verificar', () => presentacion('verificar'));
      R.bIni = boton('INICIAR', () => presentacion('iniciar'), 'grande ir');
      R.bDet = boton('DETENER', () => presentacion('detener'), 'grande alto');
      R.estadoIni = el('span', 'nota', '');
      b.append(R.bVer, R.bIni, R.bDet, R.estadoIni); c.append(b);
      R.lista = el('div', 'lista'); c.append(R.lista);
      R.nodos = el('div', 'lista'); c.append(el('h4', '', 'Nodos ROS 2 (en vivo)'), R.nodos);
      const dc = el('details'); dc.append(el('summary', '', 'Corrección a mano del agarre (normalmente no hace falta: la cámara centra la pinza sola)'), montarCorreccion()); c.append(dc);
      const d = el('details'); d.open = true; d.append(el('summary', '', 'Lo que hace (en vivo)')); R.regIni = el('pre', 'reg'); d.append(R.regIni); c.append(d);
      R.sigIni = 0;
      return c;
    }
    /* ---------- Corrección del agarre (15/12 22:30): flechas mirando DE FRENTE al brazo ---------- */
    function montarCorreccion() {
      const d = el('div', 'ct-paso'); d.id = 'ct-ajuste';
      d.append(el('p', '', 'Mirando DE FRENTE al brazo: si la pinza baja corrida, pulsa la flecha hacia donde debe ir. Vale desde la caja siguiente.'));
      R.ajEstado = el('p', 'dato', '');
      const g = el('div', 'ct-flechas');
      const paso = (dx, dy, t) => boton(t, () => corregir({ dx, dy }));
      R.corrTxt = el('div', 'centro', '—');
      g.append(el('span'), paso(1, 0, '▲ lejos 1'), el('span'),
        paso(0, -1, '◀ 1'), R.corrTxt, paso(0, 1, '1 ▶'),
        el('span'), paso(-1, 0, '▼ cerca 1'), boton('poner en 0', () => { if (window.confirm('¿Borrar la corrección?')) corregir({ cero: true }); }));
      const g5 = el('div', 'ct-acciones');      // 16/12: pasos de 5 mm (la cámara movida pedía más de 15 mm)
      g5.append(paso(0, -5, '◀◀ 5 mm'), paso(0, 5, '5 mm ▶▶'), paso(5, 0, '▲▲ lejos 5'), paso(-5, 0, '▼▼ cerca 5'));
      const gp = el('div', 'ct-acciones');      // 16/12: cuánto bajan los dedos bajo la tapa al agarrar
      R.profTxt = el('span', 'dato', 'profundidad —');
      gp.append(boton('▼ Agarrar más abajo 5 mm', () => corregir({ profundidad: 5 })), boton('▲ Más arriba 5 mm', () => corregir({ profundidad: -5 })), R.profTxt,
        boton('Guardar ajustes 💾', () => corregir({ guardar: true }), 'principal'));
      d.append(g, g5, gp, R.ajEstado);
      leer('celda/correccion').then(pintarCorreccion).catch(() => {});
      return d;
    }
    function pintarCorreccion(j) {
      if (!j || typeof j.y_mm !== 'number') return;
      const y = j.y_mm, x = j.x_mm;
      R.corrTxt.textContent = (y ? Math.abs(y) + ' mm ' + (y > 0 ? 'der.' : 'izq.') : 'Y 0') + '\n' + (x ? Math.abs(x) + ' mm ' + (x > 0 ? 'lejos' : 'cerca') : 'X 0');
      R.corrTxt.style.whiteSpace = 'pre';
      if (typeof j.profundidad_mm === 'number') R.profTxt.textContent = 'los dedos cierran ' + j.profundidad_mm + ' mm bajo la tapa';
    }
    async function corregir(cuerpo) {
      const j = await accion('celda/correccion', cuerpo, null, 'Guardando la corrección…');
      pintarCorreccion(j);
    }
    async function pintarNodos() {
      let j; try { j = await leer('nodos'); } catch (e) { return; }
      const n = j.nodos, f = (k, t, txt) => ({ estado: n[k] ? 'ok' : 'aviso', titulo: t, texto: n[k] ? txt(n[k]) : 'sin datos' });
      const filas = [
        f('vision', 'celda_vision', (v) => (v.decision || 'sin caja') + (v.pose ? ' · X ' + v.pose.x + ' Y ' + v.pose.y + ' giro ' + v.pose.yaw + '°' : '')),
        f('robot', 'celda_robot', (v) => (v.problemas && v.problemas.length ? v.problemas[0] : (v.moviendo ? 'moviéndose: ' + v.orden : 'listo')) + ' · punta ' + v.punta.map((p) => Math.round(p)).join(' / ') + (v.pinza === 1 ? ' · pinza cerrada' : ' · pinza abierta')),
        f('plc', 'celda_plc', (v) => (v.enlace ? 'enlazado · etapa ' + v.etapa_plc : 'esperando al PLC')),
        f('ciclo', 'celda_ciclo', (v) => v.etapa + (v.contadores ? ' · retiradas ' + v.contadores.retiros + ' · blancas ' + v.contadores.blancas : '')),
      ];
      R.nodos.textContent = '';
      if (j.motivo) filas.unshift({ estado: 'aviso', titulo: 'ROS 2', texto: j.motivo });
      for (const it of filas) { const d = el('div'); d.append(el('span', it.estado), el('b', '', it.titulo), el('span', 'dato', it.texto)); R.nodos.append(d); }
    }
    function pintarChips(lineas) {
      const pon = (k, txt, cls) => { R.chip[k].textContent = R.chip[k].dataset.t + ': ' + txt; R.chip[k].className = 'ct-chip ' + (cls || ''); };
      for (const x of lineas) {
        if (/cámara ubicada|cámara calibrada con el robot|la cámara NO se movió/.test(x)) pon('camara', 'ubicada ✔', 'ok');
        else if (/CÁMARA NO CONECTADA|calibración con el robot FALLÓ|vista CW no arrancó/.test(x)) pon('camara', 'falla', 'error');
        else if (/calibración (RÁPIDA|COMPLETA)/.test(x)) pon('camara', 'calibrando con el brazo…', 'aviso');
        if (/\[ajuste\]/.test(x)) { R.ajEstado.textContent = x.replace('[ajuste] ', ''); if (/CALIBRACIÓN DE LA HERRAMIENTA/.test(x)) { const a = document.getElementById('ct-ajuste'); if (a) a.scrollIntoView({ behavior: 'smooth', block: 'center' }); } }
        if (/ServidorPC ACTIVO|brazo en el reposo ✔/.test(x)) pon('robot', 'listo ✔', 'ok');
        else if (/EL ROBOT SE MUEVE/.test(x)) pon('robot', 'moviéndose', 'aviso');
        else if (/NO EMPIEZA|DETENIDO|no llegó/.test(x)) pon('robot', 'detenido', 'error');
        if (/solo robot \(sin PLC\)/.test(x)) pon('plc', 'no se usa', '');
        else if (/enlace con el PLC ACTIVO/.test(x)) pon('plc', 'enlazado ✔', 'ok');
        else if (/enlace con el PLC SIN ENLACE/.test(x)) pon('plc', 'esperando al PLC…', 'aviso');
        else if (/MODO CÍCLICO/.test(x)) pon('plc', 'en MODO CÍCLICO: no retira', 'error');
        let m;
        if ((m = x.match(/resultado «(\w+)»/))) pon('caja', m[1], m[1] === 'negro' ? 'ok' : '');
        else if (/EN EL RECIPIENTE|caja soltada/.test(x)) pon('caja', 'en el recipiente ✔', 'ok');
        else if (/\bFALLA\b|fallo:/.test(x)) pon('caja', 'falla (ver abajo)', 'error');
      }
    }
    async function presentacion(acc) {
      const cuerpo = { clave: R.clave.value, velocidad: Number(R.vel.value), confirmo: R.conf.checked, plc: R.modo.value === 'plc', baile: R.baile.checked, calibrar: R.cal.value === 'robot' };
      let conf = null;
      if (acc === 'iniciar') conf = '¿INICIAR la celda automática ' + (R.modo.value === 'plc' ? 'CON PLC' : 'SIN PLC (solo robot)') + '?\n\nEl robot se moverá SOLO, caja tras caja, a ' + R.vel.value + ' %.\nTen la mano en el Stop.';
      if (acc === 'detener') conf = '¿Detener el programa? (El tramo en curso termina; para el robot al instante: Stop.)';
      const j = await accion('presentacion/' + acc, cuerpo, conf, acc === 'verificar' ? 'Verificando todo…' : (acc === 'iniciar' ? 'Verificando e iniciando…' : 'Deteniendo…'));
      if (acc !== 'detener') R.clave.value = acc === 'iniciar' && j && j.ok ? '' : R.clave.value;
      if (j && j.items) pintarLista(j.items);
    }
    function pintarLista(items) {
      R.lista.textContent = '';
      for (const it of items) {
        const d = el('div'); d.append(el('span', it.estado), el('b', '', it.titulo), el('span', 'dato', it.texto), el('span', 'nota', it.ayuda || ''));
        R.lista.append(d);
      }
    }
    async function sondearInicio(estado) {
      pintarNodos();
      const s = (estado || []).find((x) => x.id === 'presentacion');
      const marcha = s && (s.estado === 'corriendo' || s.estado === 'iniciando');
      R.estadoIni.textContent = s ? ((ESTADO[s.estado] || [s.estado])[0] + (s.pid ? ' · ' + mmss(s.segundos || 0) : '')) : '';
      R.bIni.disabled = !!marcha; R.bDet.disabled = !marcha;
      if (!s || (!marcha && s.estado === 'parado' && !R.sigIni)) return;
      try {
        const j = await leer('registro?id=presentacion&desde=' + R.sigIni);
        const utiles = j.lineas.filter((x) => /\[ciclo\]|\[plc\]|\[centrado\]|\[celda\]|\[presentaci|AUTOM|FALTA|ERROR|RECHAZ|no lleg|LLEGADA: punta|Contrase|ServidorPC|Iniciar|calNN|^cal\d|Stop/.test(x));
        if (utiles.length) { R.regIni.textContent += (R.regIni.textContent ? '\n' : '') + utiles.join('\n'); R.regIni.scrollTop = R.regIni.scrollHeight; }
        pintarChips(j.lineas);
        R.sigIni = j.siguiente;
      } catch (e) { /* se reintenta */ }
    }
    function div2(titulo, nota) { const d = el('div', 'cab'); d.append(el('h3', '', titulo), el('span', 'nota', nota)); return d; }
    function numero(min, max) { const i = document.createElement('input'); i.type = 'number'; i.min = min; i.max = max; i.step = 1; i.addEventListener('input', () => { i.dataset.sucio = '1'; }); return i; }
    function activar() {
      S.activa = true; obtenerToken().catch(() => {}); sondear(); cargarRafagas(); diagnosticar();
      S.temporizador = setInterval(sondear, 1500);
      S.temporizadorR = setInterval(cargarRafagas, 10000);
    }
    function desactivar() { S.activa = false; clearInterval(S.temporizador); clearInterval(S.temporizadorR); if (S.dibujando) terminarDibujo(''); }
    T.registrarVista({ id: 'control', titulo: 'Control', icono: ICONO, montar, activar, desactivar });
  }
  function esperar(n) { if (window.Tablero && window.Tablero.registrarVista) iniciar(); else if (n > 0) setTimeout(() => esperar(n - 1), 50); }
  esperar(200);
})();
