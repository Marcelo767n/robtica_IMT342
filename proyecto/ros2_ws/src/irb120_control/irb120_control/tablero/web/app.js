/* Centro de control de la celda IRB 120: shell (barra, riel, rutas), contrato de vistas y las vistas «Celda» y «Diario».
   Todo texto de datos va con textContent. Contrato:
   window.Tablero = { registrarVista({id, titulo, icono, montar(cont), actualizar(estado), activar?(), desactivar?()}),
                      estado, api(ruta) -> Promise<json>, suscribir(fn), ir(id), registro, el, icono, num } */
(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const NS = 'http://www.w3.org/2000/svg';
  function el(tag, clase, texto) {
    const e = document.createElement(tag);
    if (clase) e.className = clase;
    if (texto !== undefined && texto !== null) e.textContent = String(texto);
    return e;
  }
  const ICONOS = {
    enviado: 'M2.5 8h9M8 4l4 4-4 4', confirmado: 'M1.5 8.7l2.8 2.8L9.5 6M6.5 11.4l.4.1L14 4.5',
    pendiente: 'M8 2.5a5.5 5.5 0 1 0 .01 0zM8 4.8V8l2.3 1.4', error: 'M8 2.2L14.3 13H1.7zM8 6.4v3.2M8 11.2v.2',
    info: 'M8 5v.2M8 7.5V11.5M8 1.8a6.2 6.2 0 1 0 .01 0z', fase: 'M6 3.5L10.5 8 6 12.5',
    escaneo: 'M2.5 5.5v-3h3M10.5 2.5h3v3M13.5 10.5v3h-3M5.5 13.5h-3v-3M2.5 8h11', check: 'M3 8.5l3.2 3.2L13 4.8',
    no_enviado: 'M3.5 3.5l9 9M12.5 3.5l-9 9', sol: 'M8 3V1.5M8 14.5V13M3 8H1.5M14.5 8H13M4.5 4.5L3.4 3.4M12.6 12.6l-1.1-1.1M4.5 11.5l-1.1 1.1M12.6 3.4l-1.1 1.1M8 5.2a2.8 2.8 0 1 0 .01 0z',
    luna: 'M13 9.6A5.4 5.4 0 0 1 6.4 3 5.6 5.6 0 1 0 13 9.6z', pantalla: 'M2.5 6V2.5H6M10 2.5h3.5V6M13.5 10v3.5H10M6 13.5H2.5V10',
    flecha: 'M5 3l5 5-5 5', ros: 'M3 4h10M3 8h10M3 12h6', descargar: 'M8 2.5v8M4.5 7.5L8 11l3.5-3.5M2.5 13.5h11',
  };
  function icono(nombre) {
    const s = document.createElementNS(NS, 'svg');
    s.setAttribute('viewBox', '0 0 16 16'); s.setAttribute('fill', 'none'); s.setAttribute('stroke', 'currentColor');
    s.setAttribute('stroke-width', '1.6'); s.setAttribute('stroke-linecap', 'round'); s.setAttribute('stroke-linejoin', 'round'); s.setAttribute('aria-hidden', 'true');
    const p = document.createElementNS(NS, 'path'); p.setAttribute('d', ICONOS[nombre] || ICONOS.info); s.appendChild(p);
    return s;
  }
  // Iconos propios de 24 × 24 para el riel (SVG como texto fijo, sin datos).
  const svg24 = (d) => '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="' + d + '"/></svg>';
  const NAV = {
    celda: { titulo: 'Celda', icono: svg24('M3 7.5h4l1.5-2.5h7L17 7.5h4V19H3zM12 10.5a3.4 3.4 0 1 0 .01 0') },
    control: { titulo: 'Control', icono: svg24('M4 7h9M17 7h3M4 17h3M11 17h9M15 4.5v5M9 14.5v5') },
    gemelo: { titulo: 'Gemelo digital', icono: svg24('M12 3l8 4.5v9L12 21l-8-4.5v-9zM4 7.5l8 4.5 8-4.5M12 12v9') },
    transformadas: { titulo: 'Transformadas', icono: svg24('M5 19V5M5 19h14M5 19l7-7M12 12V7M12 12h5') },
    hito2: { titulo: 'Hito 2', icono: svg24('M4 20V4M4 20h16M7 9c3 0 3 7 6 7s2-5 5-5M16 6l3 0M17.5 4.5v3') },
    estudio: { titulo: 'Estudio', icono: svg24('M3 9l9-4.5L21 9l-9 4.5zM7 11.5V16c0 1.5 2.5 3 5 3s5-1.5 5-3v-4.5M21 9v5') },
    hmi: { titulo: 'HMI', icono: svg24('M3 5h18v11H3zM8 20h8M12 16v4M7 12l3-3 2.5 2L17 8') },
    diario: { titulo: 'Diario', icono: svg24('M6 3.5h12v17H6zM9 8h6M9 12h6M9 16h3.5') },
  };
  const ORDEN = ['celda', 'control', 'gemelo', 'transformadas', 'hito2', 'estudio', 'hmi', 'diario'];
  const num = (v, d) => (typeof v === 'number' && isFinite(v) ? v.toFixed(d === undefined ? 1 : d) : '—');
  const DEC = { negro: 'NEGRO', blanco: 'BLANCO', no_seguro: 'NO SEGURO' };
  const DEC_MIN = { negro: 'negro', blanco: 'blanco', no_seguro: 'no seguro' };
  const ENVIO = { pendiente: ['pendiente', 'pendiente'], enviado: ['enviado', 'check'], confirmado: ['confirmado por el PLC', 'confirmado'], no_enviado: ['no enviado', 'no_enviado'] };
  const PASOS = [['espera_caja', 'Espera de caja'], ['lectura', 'Lectura'], ['resultado', 'Resultado'], ['borrado', 'Borrado'], ['retiro', 'Retiro']];
  const FASES_ESPECIALES = { deshabilitada: 'Celda deshabilitada', emergencia: 'Emergencia', falla: 'Falla', sin_enlace: 'Sin enlace con el PLC' };
  const hhmmss = (t) => new Date(t * 1000).toLocaleTimeString('es', { hour12: false });

  /* =====================================================================
     Contrato de vistas
     ===================================================================== */
  const vistas = new Map();          // id → {def, cont, montada, activa, marcador}
  const suscriptores = new Set();
  const Tablero = window.Tablero = {
    estado: null, el, icono, num, registro: [],
    registrarVista(def) {
      if (!def || !def.id) return;
      const previa = vistas.get(def.id);
      if (previa && previa.marcador) previa.cont.remove();
      vistas.set(def.id, { def, cont: null, montada: false, activa: false, marcador: false });
      if (iniciado) { crearContenedor(def.id); pintarRiel(); if (rutaActual() === def.id) mostrar(def.id, true); }
    },
    api(ruta) {
      const r = String(ruta || '');
      return fetch('/api/' + r.replace(/^\/?(api\/)?/, '')).then((res) => { if (!res.ok) throw new Error('HTTP ' + res.status); return res.json(); });
    },
    suscribir(fn) { suscriptores.add(fn); return () => suscriptores.delete(fn); },
    ir(id) { location.hash = '#' + id; },
  };
  let iniciado = false, actual = null;
  const rutaActual = () => { const h = (location.hash || '').replace('#', ''); return h || 'celda'; };

  function crearContenedor(id) {
    const v = vistas.get(id);
    const c = el('section', 'vista'); c.id = 'vista-' + id; c.setAttribute('aria-label', (v.def.titulo || id));
    $('vistas').appendChild(c); v.cont = c;
  }
  function pintarMarcador(id) {                                          // vista que aún no existe: estado vacío diseñado
    const v = { def: { id, titulo: (NAV[id] || {}).titulo || id }, cont: null, montada: true, activa: false, marcador: true };
    vistas.set(id, v); crearContenedor(id);
    const e = el('div', 'vacio'); e.style.margin = '40px auto'; e.style.maxWidth = '520px';
    e.insertAdjacentHTML('afterbegin', (NAV[id] || NAV.celda).icono);
    e.append(el('b', '', v.def.titulo + ' · todavía no disponible'), el('p', '', 'Esta sección se está construyendo y aparecerá aquí en cuanto esté lista. El resto del tablero sigue funcionando.'));
    v.cont.appendChild(e);
  }
  function pintarRiel() {
    const riel = $('riel'); riel.replaceChildren();
    const ids = ORDEN.concat([...vistas.keys()].filter((k) => !ORDEN.includes(k)));
    for (const id of ids) {
      const v = vistas.get(id); if (!v) continue;
      const a = el('a'); a.href = '#' + id; a.dataset.vista = id;
      a.insertAdjacentHTML('afterbegin', (v.def.icono && !v.marcador) ? v.def.icono : (NAV[id] || NAV.celda).icono);
      a.appendChild(el('span', '', v.def.titulo || (NAV[id] || {}).titulo || id));
      if (v.marcador) a.classList.add('falta');
      if (id === actual) a.setAttribute('aria-current', 'page');
      riel.appendChild(a);
    }
  }
  function mostrar(id, forzar) {
    if (!vistas.has(id)) id = 'celda';
    if (id === actual && !forzar) return;
    const previa = actual && vistas.get(actual);
    if (previa && previa.activa) {
      previa.activa = false; previa.cont.classList.remove('activa');
      try { if (previa.def.desactivar) previa.def.desactivar(); } catch (e) { console.error(e); }
    }
    actual = id;
    const v = vistas.get(id);
    if (!v.montada) {
      v.montada = true;
      try { v.def.montar(v.cont); } catch (e) {
        console.error(e); v.cont.replaceChildren();
        const b = el('div', 'vacio'); b.append(el('b', '', 'No se pudo montar «' + (v.def.titulo || id) + '»'), el('p', '', String(e && e.message || e))); v.cont.appendChild(b);
      }
    }
    v.activa = true;
    // 14/12: la clase se pone un cuadro después (transición); si entretanto se cambió de vista, no se pone, y nunca quedan
    // dos vistas «activa» a la vez (pasaba al navegar rápido o con la pestaña en segundo plano)
    requestAnimationFrame(() => {
      for (const [k, o] of vistas) if (k !== actual && o.cont) o.cont.classList.remove('activa');
      if (actual === id && v.activa) v.cont.classList.add('activa');
    });
    $('titulo-vista').textContent = v.def.titulo || id;
    document.title = (v.def.titulo || id) + ' · Celda IRB 120';
    try { if (v.def.activar) v.def.activar(); if (Tablero.estado && v.def.actualizar) v.def.actualizar(Tablero.estado); } catch (e) { console.error(e); }
    $('riel').querySelectorAll('a').forEach((a) => { if (a.dataset.vista === id) a.setAttribute('aria-current', 'page'); else a.removeAttribute('aria-current'); });
  }

  /* =====================================================================
     Registro unificado (alimenta la vista «Diario» y sirve a las demás)
     ===================================================================== */
  const GRUPOS = [['telegrama', 'Telegramas'], ['escaneo', 'Escaneos'], ['fase', 'Fases'], ['alarma', 'Alarmas'], ['ros', 'ROS'], ['info', 'Info']];
  const GRUPO_DE = { enviado: 'telegrama', confirmado: 'telegrama', pendiente: 'telegrama', escaneo: 'escaneo', fase: 'fase', error: 'alarma', info: 'info' };
  const vistosEv = new Set(), vistosRos = new Set();
  let registroSucio = false;
  function ingerir(est) {
    const reg = Tablero.registro, d = est.diario || {};
    for (const e of d.eventos || []) {
      const k = e.n + ':' + Math.round(e.t);
      if (vistosEv.has(k)) continue; vistosEv.add(k);
      reg.push({ t: e.t, tipo: e.tipo, grupo: GRUPO_DE[e.tipo] || 'info', nivel: e.tipo === 'error' ? 'error' : e.tipo === 'pendiente' ? 'aviso' : 'info', titulo: e.titulo, detalle: e.detalle || '', menor: !!e.menor });
      registroSucio = true;
    }
    for (const r of est.registro || []) {
      const k = r.t + '|' + r.nodo + '|' + r.msg;
      if (vistosRos.has(k)) continue; vistosRos.add(k);
      reg.push({ t: r.t, tipo: 'ros', grupo: 'ros', nivel: String(r.nivel || 'info'), titulo: String(r.msg || ''), detalle: String(r.nodo || ''), menor: false });
      registroSucio = true;
    }
    if (registroSucio) {
      reg.sort((a, b) => a.t - b.t);
      if (reg.length > 3000) reg.splice(0, reg.length - 3000);
    }
  }

  /* =====================================================================
     Vista «Celda»
     ===================================================================== */
  const Celda = (function () {
    let raiz = null, gemelo = null, activa = false, primeraTira = true, ultimoEvento = 0, idDecision = null, ejes = null, pasosEl = null, tex = null, texOcupado = false;
    const q = (s) => raiz.querySelector(s);
    const tarjetas = new Map(), leds = { pc: {}, plc: {} }, cont = {};
    const PLANTILLA = `
<div class="celda">
  <section class="panel c-camara esqueleto" aria-label="Cámara en vivo">
    <div class="panel-t">Cámara CW · visión<span class="nota" data-r="hud-nota"></span><a href="#control" style="margin-left:12px" title="Calibración de la cámara y servicios">Calibración →</a></div>
    <div class="visor">
      <div class="visor-vacio" data-r="camara-vacio">Esperando imagen de la cámara…</div>
      <img data-r="camara" alt="Cámara de la celda en vivo" src="/camara" draggable="false">
      <div class="hud hud-sup-izq"><div data-r="insignia" class="insignia insignia-nada">Sin decisión</div><span data-r="hud-pose" style="display:contents"></span></div>
      <div class="hud hud-sup-der"><span data-r="hud-fps" class="chip-hud">— fps</span><span data-r="hud-aruco" class="chip-hud" hidden></span></div>
      <div class="hud hud-inf-der" data-r="hud-motivos"></div>
    </div>
  </section>
  <section class="panel c-escaneos esqueleto" aria-label="Escaneos">
    <div class="panel-t">Escaneos<span class="nota" data-r="escaneos-nota">últimos 30</span></div>
    <ol data-r="tira" class="tira"></ol>
    <div class="vacio"><div class="vacio-ic"></div><p>Aún no hay escaneos: aparecerán cuando la visión decida una caja.</p></div>
  </section>
  <section class="panel c-flujo esqueleto" aria-label="Flujo de la celda">
    <div data-r="pasos" class="pasos"></div>
    <div data-r="contadores" class="contadores"></div>
    <div data-r="aviso" class="aviso-fase" hidden></div>
  </section>
  <div class="c-lateral">
    <section class="panel c-robot esqueleto" aria-label="Robot">
      <div class="panel-t">Robot · IRB 120<a href="#gemelo">Abrir el gemelo digital →</a></div>
      <div class="lienzo-caja mini-gemelo" data-r="caja3d" title="Abrir el gemelo digital"><canvas id="robot3d" data-r="canvas" aria-label="Miniatura del gemelo digital"></canvas><div class="lienzo-vacio" data-r="vacio3d" hidden>Sin posición del robot</div></div>
      <div data-r="ejes" class="ejes"></div>
      <dl data-r="datos" class="datos"></dl>
    </section>
    <section class="panel c-plc esqueleto" aria-label="PLC">
      <div class="panel-t">PLC S7-1200<span data-r="enlace" class="etiqueta">—</span></div>
      <div class="leds">
        <div><h3>PC → PLC <small>lo que realmente recibió</small></h3><ul data-r="leds-pc" class="lista-leds"></ul></div>
        <div><h3>PLC → PC</h3><ul data-r="leds-plc" class="lista-leds"></ul></div>
      </div>
      <h3>Telegramas recientes</h3>
      <ol data-r="diario" class="diario-mini"></ol>
    </section>
  </div>
</div>`;
    const r = (n) => raiz.querySelector('[data-r="' + n + '"]');

    function montar(cont0) {
      raiz = cont0; raiz.innerHTML = PLANTILLA;
      r('camara').addEventListener('error', () => setTimeout(() => { r('camara').src = '/camara?r=' + Date.now(); }, 2000));
      q('.tira ~ .vacio .vacio-ic').replaceWith(icono('escaneo'));
      try { gemelo = window.Gemelo3D ? window.Gemelo3D.crear(r('canvas')) : null; } catch (e) { console.error(e); gemelo = null; }
      if (!gemelo) { const v = r('vacio3d'); v.hidden = false; v.textContent = 'Gemelo no disponible: abre la sección «Gemelo digital».'; }
      r('caja3d').addEventListener('click', () => Tablero.ir('gemelo'));
      fetch('/mesa').then((x) => x.json()).then((m) => { if (gemelo) gemelo.fijarMesa(m); }).catch(() => {});
      setInterval(() => {
        if (texOcupado || document.hidden || !gemelo || !activa) return;
        texOcupado = true; const im = new Image();
        im.onload = () => { texOcupado = false; gemelo.fijarTextura(im); }; im.onerror = () => { texOcupado = false; };
        im.src = '/camara.jpg?t=' + Date.now();
      }, 250);
    }

    function pintarCamara(c, est) {
      const ins = r('insignia'), sub = r('hud-nota');
      if (!c) {
        ins.className = 'insignia insignia-nada'; ins.textContent = 'Sin visión'; sub.textContent = est.demo ? '' : 'no responde la visión CW';
        r('hud-fps').textContent = '— fps'; r('hud-aruco').hidden = true; r('hud-pose').replaceChildren(); r('hud-motivos').replaceChildren(); return;
      }
      const dec = DEC[c.decision] ? c.decision : null;
      ins.className = 'insignia ' + (dec ? 'insignia-' + dec : 'insignia-nada');
      ins.textContent = dec ? DEC_MIN[dec][0].toUpperCase() + DEC_MIN[dec].slice(1) : (c.clase && c.clase !== 'nada' ? 'Midiendo…' : 'CW vacía');
      if (dec && c.id !== idDecision) ins.classList.add('nuevo');
      idDecision = dec ? c.id : null;
      sub.textContent = c.motivo || '';
      r('hud-fps').textContent = `${num(c.fps, 0)} fps · ${num(c.ms, 0)} ms`;
      const ar = r('hud-aruco');
      if (c.aruco && typeof c.aruco === 'object') {
        ar.hidden = false; ar.textContent = 'ArUco ' + (c.aruco.vistos !== undefined ? (Array.isArray(c.aruco.vistos) ? c.aruco.vistos.length : c.aruco.vistos) : '') + (c.aruco.estado ? ' · ' + c.aruco.estado : '');
      } else ar.hidden = true;
      ar.classList.toggle('malo', !!c.camara_movida);
      if (c.camara_movida) { ar.hidden = false; ar.textContent = 'cámara movida'; }
      const hp = r('hud-pose'); hp.replaceChildren();
      if (c.pose) for (const [k, v, u] of [['X', c.pose.x, ' mm'], ['Y', c.pose.y, ' mm'], ['yaw', c.pose.yaw, '°']]) {
        const d = el('span', 'hud-dato'); d.append(el('b', '', k), document.createTextNode(num(v) + u)); hp.appendChild(d);
      }
      const hm = r('hud-motivos'); hm.replaceChildren();
      const ms = Array.isArray(c.motivos) ? c.motivos : [];
      ms.slice(0, 4).forEach((m) => hm.appendChild(el('span', 'chip-motivo', m)));
      if (!ms.length && dec) hm.appendChild(el('span', 'chip-motivo bien', c.listo === false ? 'decisión sin enviar' : 'sin bloqueos'));
    }
    function pintarEscaneos(lista) {
      const tira = r('tira'), vivos = new Set(lista.map((e) => e.n));
      for (const [n, t] of tarjetas) if (!vivos.has(n)) { t.raiz.remove(); tarjetas.delete(n); }
      for (const e of lista) {
        let t = tarjetas.get(e.n);
        if (!t) {
          t = { raiz: el('li', 'escaneo' + (primeraTira ? '' : ' nueva')), envio: el('div', 'envio') };
          if (e.miniatura) { const im = el('img', 'mini'); im.alt = 'Miniatura del escaneo ' + e.n; im.src = '/miniatura/' + e.n + '.jpg'; im.loading = 'lazy'; t.raiz.appendChild(im); }
          else t.raiz.appendChild(el('div', 'mini'));
          const f1 = el('div', 'fila1');
          f1.append(el('span', 'chip-color chip-' + (DEC[e.decision] ? e.decision : 'negro'), DEC_MIN[e.decision] || e.decision), el('span', 'hora', e.hora));
          const pose = el('div', 'pose', e.pose ? `X ${num(e.pose.x)} · Y ${num(e.pose.y)}\nyaw ${num(e.pose.yaw)}°` : (e.motivo || ''));
          pose.style.whiteSpace = 'pre-line';
          const col = el('div'); col.append(f1, pose); t.raiz.append(col, t.envio);
          t.raiz.addEventListener('animationend', () => t.raiz.classList.remove('nueva'));
          tira.insertBefore(t.raiz, tira.firstChild); tarjetas.set(e.n, t);
          if (!primeraTira) tira.scrollTo({ left: 0, behavior: 'smooth' });
        }
        const [texto, ic] = ENVIO[e.estado_envio] || ENVIO.pendiente;
        if (t.envio.dataset.estado !== e.estado_envio) {
          t.envio.dataset.estado = e.estado_envio; t.envio.className = 'envio envio-' + e.estado_envio;
          t.envio.replaceChildren(icono(ic), el('span', '', texto));
        }
      }
      primeraTira = false;
      r('escaneos-nota').textContent = lista.length ? `${lista.length} guardados` : 'últimos 30';
    }
    function pintarRobot(rb, limites) {
      if (!ejes) {
        ejes = []; const c = r('ejes');
        for (let i = 0; i < 6; i++) {
          const fila = el('div', 'eje'), barra = el('div', 'barra-eje'), marca = el('i'), val = el('span', 'valor', '—');
          barra.append(el('b'), marca); fila.append(el('span', 'nombre', 'J' + (i + 1)), barra, val); c.appendChild(fila); ejes.push({ marca, val });
        }
      }
      r('vacio3d').hidden = !!gemelo && !!(rb.q_deg || rb.puntos);
      if (gemelo && !(rb.q_deg || rb.puntos)) { r('vacio3d').hidden = false; r('vacio3d').textContent = 'Sin posición del robot'; }
      for (let i = 0; i < 6; i++) {
        const qv = rb.q_deg ? rb.q_deg[i] : null, lim = limites && limites[i] ? limites[i] : [-180, 180], e = ejes[i];
        if (qv === null) { e.val.textContent = '—'; continue; }
        const f = Math.max(0, Math.min(1, (qv - lim[0]) / (lim[1] - lim[0])));
        e.marca.style.left = (f * 100).toFixed(1) + '%'; e.marca.classList.toggle('fuera', qv < lim[0] || qv > lim[1]);
        e.val.textContent = num(qv) + '°';
      }
      const pz = rb.pinza;
      const pinzaTxt = !pz ? '—' : ((pz.leida === 1 || (pz.leida == null && pz.pedida === 1)) ? 'cerrada' : 'abierta') + (pz.ok === false ? ' (≠ pedida)' : '') + (pz.simulada ? ' · sim.' : '');
      const datos = [['Motores', rb.motores || '—'], ['RAPID', rb.rapid || '—'], ['Velocidad', rb.velocidad_pct != null ? rb.velocidad_pct + ' %' : '—'],
        ['Modo', rb.modo || '—'], ['Pinza DO7', pinzaTxt], ['Trayectoria', rb.trayectoria || (rb.ocupado ? 'en movimiento' : 'quieto')]];
      const dl = r('datos'); dl.replaceChildren();
      for (const [k, v] of datos) { const d = el('div'); d.append(el('dt', '', k), el('dd', '', v)); dl.appendChild(d); }
    }
    function construirLeds(ul, nombres, grupo) {
      for (const n of nombres) { const li = el('li'), led = el('span', 'led'), extra = el('span', 'extra'); li.append(led, el('span', 'nombre', n), extra); ul.appendChild(li); grupo[n] = { led, extra }; }
    }
    function pintarPlc(p) {
      if (!leds.pc.RB_Listo && p.rb && p.rb.length) { construirLeds(r('leds-pc'), p.rb, leds.pc); construirLeds(r('leds-plc'), p.plc_nombres, leds.plc); }
      const pend = new Set(p.pendientes || []);
      for (const n of p.rb || []) {
        const v = p.enviado ? p.enviado[n] : undefined, l = leds.pc[n]; if (!l) continue;
        l.led.className = 'led' + (v === 1 ? ' on' : '') + (n === 'RB_FueraDeZona' && v === 1 ? ' rojo' : '') + (pend.has(n) ? ' pend' : '');
        l.extra.textContent = pend.has(n) ? 'pide ' + (p.quiere ? p.quiere[n] : '?') : '';
      }
      for (const n of p.plc_nombres || []) {
        const v = p.senales ? p.senales[n] : undefined, l = leds.plc[n]; if (!l) continue;
        l.led.className = 'led' + (v === 1 ? ' on' : '') + (n === 'PLC_Emergencia' && v === 1 ? ' rojo' : '');
      }
      const et = r('enlace');
      et.className = 'etiqueta ' + (p.enlace === true ? 'ok' : p.enlace === false ? 'error' : '');
      et.textContent = p.enlace === true ? `enlace ok · ${p.fuente || ''}` : p.enlace === false ? 'SIN ENLACE' : 'sin datos';
    }
    function pintarDiarioMini(eventos) {
      const ol = r('diario');
      for (const e of eventos) {
        if (e.n <= ultimoEvento) continue;
        const li = el('li', 't-' + e.tipo + (e.menor ? ' menor' : '') + (ultimoEvento ? ' nuevo' : ''));
        li.append(icono(ICONOS[e.tipo] ? e.tipo : 'info'), el('span', 'tit', e.titulo), el('span', 'hora', e.hora));
        if (e.detalle) li.appendChild(el('span', 'det', e.detalle));
        ol.appendChild(li); ultimoEvento = e.n;
      }
      while (ol.children.length > 60) ol.removeChild(ol.firstChild);
    }
    function pintarFlujo(c) {
      if (!pasosEl) {
        pasosEl = {}; const caja = r('pasos');
        PASOS.forEach(([k, nombre], i) => {
          if (i) { const u = el('span', 'union'); caja.appendChild(u); pasosEl['u' + i] = u; }
          const p = el('div', 'paso'); p.append(el('span', 'n', i + 1), el('span', '', nombre)); caja.appendChild(p); pasosEl[k] = p;
        });
        for (const [k, t] of [['negras', 'Negras'], ['blancas', 'Blancas'], ['no_seguras', 'No seguras'], ['retiros', 'Retiros']]) {
          const d = el('div', 'contador'), b = el('b', '', '0'); d.append(b, el('span', '', t)); r('contadores').appendChild(d); cont[k] = { b, d, v: 0 };
        }
      }
      const aviso = r('aviso');
      if (!c) {
        aviso.hidden = false; aviso.className = 'aviso-fase suave'; aviso.textContent = 'Sin datos de la celda';
        PASOS.forEach(([k], i) => { pasosEl[k].className = 'paso'; if (i) pasosEl['u' + i].className = 'union'; }); return;
      }
      const idx = PASOS.findIndex(([k]) => k === c.fase), esp = FASES_ESPECIALES[c.fase], parada = ['falla', 'emergencia', 'sin_enlace'].includes(c.fase);
      PASOS.forEach(([k], i) => {
        pasosEl[k].className = 'paso' + (idx >= 0 && i < idx ? ' hecho' : '') + (i === idx ? ' actual' : '') + (parada && i === idx ? ' parado' : '');
        if (i) pasosEl['u' + i].className = 'union' + (idx >= 0 && i <= idx ? ' hecho' : '');
      });
      if (esp) {
        aviso.hidden = false; aviso.className = 'aviso-fase' + (c.fase === 'deshabilitada' ? ' suave' : '');
        aviso.textContent = esp + (c.falla ? ': ' + c.falla : c.detalle ? ': ' + c.detalle : '');
      } else if (c.espera_confirmacion) {
        aviso.hidden = false; aviso.className = 'aviso-fase suave'; aviso.textContent = 'Esperando la confirmación del operador para retirar la caja negra';
      } else if (c.listo === false && c.motivos_no_listo && c.motivos_no_listo.length) {
        aviso.hidden = false; aviso.className = 'aviso-fase suave'; aviso.textContent = 'No lista: ' + c.motivos_no_listo.join(' · ');
      } else aviso.hidden = true;
      const k = c.contadores || {};
      for (const n of Object.keys(cont)) {
        const v = Number(k[n]) || 0, o = cont[n];
        if (v !== o.v) { o.b.textContent = v; if (v > o.v) { o.d.classList.remove('sube'); void o.d.offsetWidth; o.d.classList.add('sube'); } o.v = v; }
      }
    }
    function actualizar(est) {
      if (!raiz) return;
      raiz.querySelectorAll('.esqueleto').forEach((n) => n.classList.remove('esqueleto'));
      pintarCamara(est.camara, est); pintarEscaneos((est.diario && est.diario.escaneos) || []);
      pintarRobot(est.robot || {}, est.limites); pintarPlc(est.plc || { rb: [], plc_nombres: [] });
      pintarDiarioMini((est.diario && est.diario.eventos) || []); pintarFlujo(est.celda);
      if (gemelo) gemelo.fijar(est);
    }
    return { id: 'celda', titulo: 'Celda', icono: NAV.celda.icono, montar, actualizar,
      activar() { activa = true; if (gemelo) { gemelo.sucio = true; if (gemelo._ajustar) gemelo._ajustar(); } },
      desactivar() { activa = false; } };
  })();

  /* =====================================================================
     Vista «Diario»
     ===================================================================== */
  const DiarioVista = (function () {
    let raiz = null, activa = false, filtro = 'todos', busca = '', vistos = -1, sucio = true, cuerpo, cuenta, vacio, tabla, botones = {};
    const MAX_FILAS = 500;
    function rel(t) {
      const s = Math.max(0, Date.now() / 1000 - t);
      if (s < 2) return 'ahora'; if (s < 60) return 'hace ' + Math.round(s) + ' s';
      if (s < 3600) return 'hace ' + Math.floor(s / 60) + ' min'; if (s < 86400) return 'hace ' + Math.floor(s / 3600) + ' h';
      return 'hace ' + Math.floor(s / 86400) + ' d';
    }
    function filtrados() {
      const b = busca.trim().toLowerCase();
      return Tablero.registro.filter((e) => (filtro === 'todos' || e.grupo === filtro) && (!b || (e.titulo + ' ' + e.detalle + ' ' + e.tipo + ' ' + e.nivel).toLowerCase().includes(b)));
    }
    function pintar() {
      sucio = false;
      const todas = filtrados(), lista = todas.slice(-MAX_FILAS).reverse();
      const n = { todos: Tablero.registro.length };
      for (const [g] of GRUPOS) n[g] = 0;
      for (const e of Tablero.registro) n[e.grupo] = (n[e.grupo] || 0) + 1;
      for (const k of Object.keys(botones)) botones[k].c.textContent = n[k] || 0;
      cuenta.textContent = todas.length + (todas.length === 1 ? ' registro' : ' registros') + (todas.length > MAX_FILAS ? ` · se muestran los ${MAX_FILAS} más recientes` : '');
      vacio.hidden = lista.length > 0; tabla.hidden = lista.length === 0;
      const frag = document.createDocumentFragment();
      for (const e of lista) {
        const tr = el('tr', e.nivel === 'error' || e.nivel === 'fatal' ? 'fila-error' : (e.nivel === 'aviso' || e.nivel === 'warn' || e.nivel === 'warning') ? 'fila-aviso' : '');
        const h = el('td', 't', hhmmss(e.t)); h.title = new Date(e.t * 1000).toLocaleString('es');
        const r = el('td', 'rel', rel(e.t)); r.dataset.t = e.t;
        const tp = el('td'); const ins = el('span', 'insig g-' + e.grupo); ins.append(icono(ICONOS[e.tipo] ? e.tipo : 'info'), document.createTextNode((GRUPOS.find((g) => g[0] === e.grupo) || [0, e.grupo])[1].replace(/s$/, '')));
        tp.appendChild(ins);
        const m = el('td'); m.appendChild(el('div', '', e.titulo)); if (e.detalle) m.appendChild(el('div', 'det', e.detalle));
        tr.append(h, r, tp, m); frag.appendChild(tr);
      }
      cuerpo.replaceChildren(frag);
    }
    function csv() {
      const esc = (v) => { let s = String(v == null ? '' : v); if (/^[=+\-@\t\r]/.test(s)) s = "'" + s; return '"' + s.replace(/"/g, '""') + '"'; };
      const filas = [['fecha_hora', 'grupo', 'tipo', 'nivel', 'titulo', 'detalle'].join(',')];
      for (const e of filtrados()) filas.push([new Date(e.t * 1000).toISOString(), e.grupo, e.tipo, e.nivel, e.titulo, e.detalle].map(esc).join(','));
      const blob = new Blob(['﻿' + filas.join('\r\n') + '\r\n'], { type: 'text/csv;charset=utf-8' });
      const a = el('a'); const d = new Date(); const p = (x) => String(x).padStart(2, '0');
      a.href = URL.createObjectURL(blob); a.download = `diario-celda-${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}-${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}.csv`;
      document.body.appendChild(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 4000);
    }
    function montar(c) {
      raiz = c;
      const v = el('div', 'diario-v'); c.appendChild(v);
      const herr = el('div', 'herr'), grupo = el('div', 'grupo-filtros'); grupo.setAttribute('role', 'group'); grupo.setAttribute('aria-label', 'Filtrar por tipo');
      for (const [k, nombre] of [['todos', 'Todos']].concat(GRUPOS)) {
        const b = el('button', 'filtro'); b.type = 'button'; b.setAttribute('aria-pressed', String(k === filtro));
        const cc = el('small', '', '0'); b.append(document.createTextNode(nombre), cc); botones[k] = { b, c: cc };
        b.addEventListener('click', () => { filtro = k; for (const kk of Object.keys(botones)) botones[kk].b.setAttribute('aria-pressed', String(kk === k)); sucio = true; });
        grupo.appendChild(b);
      }
      const bus = el('input', 'buscar'); bus.type = 'search'; bus.placeholder = 'Buscar en el diario…'; bus.setAttribute('aria-label', 'Buscar en el diario');
      bus.addEventListener('input', () => { busca = bus.value; sucio = true; });
      const exp = el('button', 'boton coral'); exp.type = 'button'; exp.append(icono('descargar'), document.createTextNode('Exportar CSV')); exp.addEventListener('click', csv);
      cuenta = el('span', 'cuenta'); herr.append(grupo, bus, exp, cuenta);
      const marco = el('div', 'panel tabla-marco'); tabla = el('table', 'tabla-d');
      const th = el('thead'), trh = el('tr'); ['Hora', 'Hace', 'Tipo', 'Evento'].forEach((t) => trh.appendChild(el('th', '', t))); th.appendChild(trh);
      cuerpo = el('tbody'); tabla.append(th, cuerpo);
      vacio = el('div', 'vacio'); vacio.style.margin = '24px'; vacio.append(icono('ros'), el('b', '', 'Nada que mostrar'), el('p', '', 'Todavía no hay registros con este filtro. Los telegramas PC↔PLC, escaneos, fases y líneas de /rosout aparecen aquí en cuanto ocurren.'));
      marco.append(tabla, vacio); v.append(herr, marco);
      setInterval(() => {
        if (!activa) return;
        if (sucio || vistos !== Tablero.registro.length) { vistos = Tablero.registro.length; pintar(); }
        else cuerpo.querySelectorAll('td.rel').forEach((td) => { td.textContent = rel(Number(td.dataset.t)); });
      }, 1000);
    }
    return { id: 'diario', titulo: 'Diario', icono: NAV.diario.icono, montar, actualizar() { if (activa && vistos !== Tablero.registro.length) { vistos = Tablero.registro.length; pintar(); } },
      activar() { activa = true; sucio = true; if (cuerpo) { vistos = Tablero.registro.length; pintar(); } }, desactivar() { activa = false; } };
  })();

  /* =====================================================================
     Shell: píldoras, tema, reloj, SSE
     ===================================================================== */
  const pildoras = {};
  function pintarPildoras(lista) {
    const c = $('pildoras');
    for (const p of lista) {
      let rr = pildoras[p.id];
      if (!rr) { rr = pildoras[p.id] = { raiz: el('div', 'pildora'), nombre: el('b'), texto: el('span', 't') }; rr.raiz.append(el('span', 'punto'), rr.nombre, rr.texto); c.appendChild(rr.raiz); }
      rr.raiz.className = 'pildora est-' + (['ok', 'aviso', 'error', 'inactivo'].includes(p.estado) ? p.estado : 'inactivo');
      rr.nombre.textContent = p.nombre; rr.texto.textContent = p.texto;
    }
  }
  function pintar(est) {
    Tablero.estado = est;
    $('marca-demo').hidden = !est.demo;
    $('subtitulo').textContent = 'Centro de control · solo INICIAR mueve el robot · ' + (est.demo ? 'demostración' : est.modo === 'real' ? 'mesa real' : 'celda simulada') + (est.ros && est.ros.activo === false && !est.demo ? ' · sin ROS' : '');
    pintarPildoras(est.pildoras || []);
    ingerir(est);
    const v = vistas.get(actual);
    if (v && v.montada && v.activa && v.def.actualizar) { try { v.def.actualizar(est); } catch (e) { console.error(e); } }
    for (const fn of suscriptores) { try { fn(est); } catch (e) { console.error(e); } }
    if (window.Mascotas) window.Mascotas.actualizar(est);
  }
  function conectar() {
    const aviso = $('marca-conexion');
    if (!window.EventSource) { setInterval(() => fetch('/estado').then((r) => r.json()).then(pintar).catch(() => {}), 500); return; }
    const es = new EventSource('/eventos');
    es.onmessage = (m) => { aviso.hidden = true; try { pintar(JSON.parse(m.data)); } catch (e) { console.error(e); } };
    es.onerror = () => { aviso.hidden = false; };
  }
  function aplicarTema(t) {
    t = t === 'dark' ? 'dark' : 'light'; document.documentElement.dataset.theme = t;
    const oscuro = t === 'dark';
    $('btn-tema').replaceChildren(icono(oscuro ? 'sol' : 'luna'));
    document.dispatchEvent(new CustomEvent('tablero-tema', { detail: { oscuro } }));
    const v = vistas.get('celda'); if (v && v.montada) { /* el gemelo relee los colores en su siguiente cuadro */ }
  }
  function alternarTema() {
    const actualT = document.documentElement.dataset.theme || 'light';
    const nuevo = actualT === 'dark' ? 'light' : 'dark';
    try { localStorage.setItem('tablero-tema', nuevo); } catch (e) { /* sin almacenamiento */ }
    aplicarTema(nuevo);
  }
  function alternarPantalla() {
    if (document.fullscreenElement) document.exitFullscreen(); else if (document.documentElement.requestFullscreen) document.documentElement.requestFullscreen();
  }

  function iniciar() {
    iniciado = true;
    vistas.set('celda', { def: Celda, cont: null, montada: false, activa: false, marcador: false });
    if (!vistas.has('diario') || !vistas.get('diario').def.montar) vistas.set('diario', { def: DiarioVista, cont: null, montada: false, activa: false, marcador: false });
    for (const id of ORDEN) {
      if (!vistas.has(id)) pintarMarcador(id);
      else if (!vistas.get(id).cont) crearContenedor(id);
    }
    for (const id of vistas.keys()) if (!vistas.get(id).cont) crearContenedor(id);
    pintarRiel();
    let guardado = null; try { guardado = localStorage.getItem('tablero-tema'); } catch (e) { /* nada */ }
    aplicarTema(guardado === 'dark' ? 'dark' : 'light');
    $('btn-pantalla').replaceChildren(icono('pantalla'));
    $('btn-tema').addEventListener('click', alternarTema); $('btn-pantalla').addEventListener('click', alternarPantalla);
    document.addEventListener('keydown', (e) => {
      if (e.ctrlKey || e.metaKey || e.altKey) return;
      const t = e.target; if (t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' || t.isContentEditable)) return;
      const k = e.key.toLowerCase();
      if (k === 'f') alternarPantalla(); else if (k === 't') alternarTema();
      else if (/^[1-8]$/.test(k) && ORDEN[Number(k) - 1]) Tablero.ir(ORDEN[Number(k) - 1]);
    });
    window.addEventListener('hashchange', () => mostrar(rutaActual()));
    const reloj = $('reloj'); const tic = () => { reloj.textContent = new Date().toLocaleTimeString('es', { hour12: false }); }; tic(); setInterval(tic, 1000);
    if (window.Mascotas) window.Mascotas.iniciar({ logo: $('logo-mascota'), pie: $('mascota-pie') });
    mostrar(rutaActual(), true);
    conectar();
  }
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', iniciar); else iniciar();
})();
