/* Vista «Gemelo digital»: el gemelo 3D (robot3d.js, WebGL) a pantalla completa con un panel lateral plegable:
   ángulos J1–J6 en vivo, pose de la punta, pinza, pose del cubo, distancia punta–cubo y conmutadores de capas.
   Solo lectura: nada de aquí manda nada al robot. Espera a window.Tablero y a Gemelo3D sin fallar si tardan. */
(function () {
  'use strict';
  const NS = 'http://www.w3.org/2000/svg';
  const CSS = `
  .gm { position: relative; width: 100%; height: calc(100vh - 120px); min-height: 420px; border-radius: 14px; overflow: hidden; border: 1px solid var(--borde); background: var(--sup); }
  .gm canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; cursor: grab; }
  .gm canvas:active { cursor: grabbing; }
  .gm-vistas { position: absolute; left: 12px; top: 12px; display: flex; gap: 6px; flex-wrap: wrap; z-index: 2; }
  .gm-vistas button, .gm-plegar { font: 600 12px/1 var(--sans, system-ui); padding: 7px 11px; border-radius: 999px; border: 1px solid var(--borde); background: var(--sup2, #fff); color: var(--tinta); cursor: pointer; opacity: .94; }
  .gm-vistas button:hover, .gm-plegar:hover { border-color: var(--acento); color: var(--acento-h, var(--acento)); }
  .gm-vistas button[aria-pressed="true"] { background: var(--acento); border-color: var(--acento); color: #fff; }
  .gm-plegar { position: absolute; right: 12px; top: 12px; z-index: 3; }
  .gm-panel { position: absolute; right: 12px; top: 50px; bottom: 12px; width: 268px; overflow: auto; z-index: 2; padding: 12px 14px; border-radius: 14px; border: 1px solid var(--borde);
    background: color-mix(in srgb, var(--sup2, #fff) 92%, transparent); backdrop-filter: blur(6px); font-size: 12.5px; transition: transform .22s ease, opacity .22s ease; }
  .gm.plegado .gm-panel { transform: translateX(300px); opacity: 0; pointer-events: none; }
  .gm-panel h3 { margin: 12px 0 6px; font-size: 10.5px; letter-spacing: .08em; text-transform: uppercase; color: var(--texto2); font-weight: 600; }
  .gm-panel h3:first-child { margin-top: 0; }
  .gm-fila { display: grid; grid-template-columns: 34px 1fr 62px; gap: 8px; align-items: center; margin: 4px 0; }
  .gm-fila .n { color: var(--texto2); font-weight: 600; }
  .gm-fila .v { text-align: right; font-variant-numeric: tabular-nums; }
  .gm-barra { height: 4px; border-radius: 2px; background: var(--borde); position: relative; }
  .gm-barra i { position: absolute; top: -3px; width: 3px; height: 10px; border-radius: 2px; background: var(--acento); transform: translateX(-1px); }
  .gm-kv { display: flex; justify-content: space-between; margin: 3px 0; gap: 8px; }
  .gm-kv span:first-child { color: var(--texto2); }
  .gm-kv span:last-child { font-variant-numeric: tabular-nums; text-align: right; }
  .gm-capas label { display: flex; align-items: center; gap: 8px; margin: 5px 0; cursor: pointer; }
  .gm-capas input { accent-color: var(--acento); }
  .gm-foto { position: absolute; top: 0; left: 50%; height: 100%; transform: translateX(-50%); pointer-events: none; z-index: 1; display: none; opacity: .5; }
  .gm-mezcla { position: absolute; left: 12px; bottom: 12px; z-index: 3; display: none; align-items: center; gap: 10px; padding: 8px 14px; border-radius: 999px; border: 1px solid var(--borde);
    background: color-mix(in srgb, var(--sup2, #fff) 92%, transparent); font-size: 12px; color: var(--tinta); }
  .gm-mezcla input { width: 190px; accent-color: var(--acento); }
  .gm-pie { margin-top: 10px; color: var(--texto2); font-size: 11px; line-height: 1.4; }
  `;
  const CAPAS = [['mesa', 'Mesa medida'], ['soporte', 'Soporte azul del robot (estimado)'], ['proyeccion', 'Proyección de la cámara'], ['frustum', 'Frustum'], ['aruco', 'ArUco'],
    ['cubo', 'Cubo'], ['agarre', 'Agarre'], ['estela', 'Estela'], ['rotulos', 'Rótulos'], ['camobj', 'Cámara y su soporte (estimado)']];
  const CAPAS_APAGADAS = { proyeccion: true };                          // la imagen de la cámara es opcional: apagada por defecto
  const VISTAS = [['iso', 'Isométrica'], ['frente', 'Frente'], ['arriba', 'Arriba'], ['camara', 'Cámara']];
  const f1 = (v) => (v == null || !isFinite(v) ? '—' : v.toFixed(1));
  const f0 = (v) => (v == null || !isFinite(v) ? '—' : v.toFixed(0));

  function el(tag, clase, texto) { const e = document.createElement(tag); if (clase) e.className = clase; if (texto != null) e.textContent = texto; return e; }

  function crearVista() {
    let g = null, raiz = null, activa = false, limites = [[-165, 165], [-110, 110], [-110, 70], [-160, 160], [-120, 120], [-400, 400]];
    let est = null, tick = null, tex = null, texOcupado = false, texTimer = null;
    const refs = { j: [], kv: {}, capas: {} };

    function kv(padre, clave, etiqueta) {
      const f = el('div', 'gm-kv'), a = el('span', '', etiqueta), b = el('span', '', '—'); f.append(a, b); padre.appendChild(f); refs.kv[clave] = b;
    }
    function montar(cont) {
      if (!document.getElementById('gm-css')) { const s = el('style'); s.id = 'gm-css'; s.textContent = CSS; document.head.appendChild(s); }
      raiz = el('div', 'gm'); cont.appendChild(raiz);
      const cv = el('canvas'); cv.setAttribute('aria-label', 'Gemelo digital 3D del robot y la mesa'); raiz.appendChild(cv);
      const foto = el('img', 'gm-foto'); foto.alt = 'Foto real de la cámara superpuesta al modelo'; raiz.appendChild(foto); refs.foto = foto;
      const mez = el('label', 'gm-mezcla'), mezTxt = el('span', '', 'Modelo'), mezIn = el('input'), mezTxt2 = el('span', '', 'Foto');
      mezIn.type = 'range'; mezIn.min = '0'; mezIn.max = '100'; mezIn.value = '50'; mezIn.setAttribute('aria-label', 'Mezcla entre el modelo 3D y la foto de la cámara');
      mezIn.addEventListener('input', () => { foto.style.opacity = String(mezIn.value / 100); });
      mez.append(mezTxt, mezIn, mezTxt2); raiz.appendChild(mez); refs.mez = mez;
      const barra = el('div', 'gm-vistas'); raiz.appendChild(barra);
      const botones = {};
      for (const [id, txt] of VISTAS) {
        const b = el('button', '', txt); b.type = 'button'; b.setAttribute('aria-pressed', id === 'iso' ? 'true' : 'false');
        b.addEventListener('click', () => { if (g) g.preset(id); refrescarVista(); });
        botones[id] = b; barra.appendChild(b);
      }
      refs.botones = botones;
      cv.addEventListener('dblclick', () => setTimeout(refrescarVista, 0));
      const plegar = el('button', 'gm-plegar', 'Panel'); plegar.type = 'button'; plegar.setAttribute('aria-expanded', 'true');
      plegar.addEventListener('click', () => { const p = raiz.classList.toggle('plegado'); plegar.setAttribute('aria-expanded', p ? 'false' : 'true'); });
      raiz.appendChild(plegar);
      const panel = el('aside', 'gm-panel'); panel.setAttribute('aria-label', 'Datos del gemelo'); raiz.appendChild(panel);
      panel.appendChild(el('h3', '', 'Ejes (grados)'));
      for (let i = 0; i < 6; i++) {
        const f = el('div', 'gm-fila'), n = el('span', 'n', 'J' + (i + 1)), b = el('div', 'gm-barra'), m = el('i'), v = el('span', 'v', '—');
        b.appendChild(m); f.append(n, b, v); panel.appendChild(f); refs.j.push({ m, v });
      }
      panel.appendChild(el('h3', '', 'Punta de la pinza (mm)'));
      kv(panel, 'x', 'X'); kv(panel, 'y', 'Y'); kv(panel, 'z', 'Z'); kv(panel, 'inc', 'Inclinación de la herramienta'); kv(panel, 'pinza', 'Pinza');
      panel.appendChild(el('h3', '', 'Cubo'));
      kv(panel, 'cestado', 'Estado'); kv(panel, 'cx', 'X'); kv(panel, 'cy', 'Y'); kv(panel, 'cz', 'Z'); kv(panel, 'cyaw', 'Giro'); kv(panel, 'dist', 'Distancia punta–cubo');
      panel.appendChild(el('h3', '', 'Capas'));
      const capas = el('div', 'gm-capas'); panel.appendChild(capas);
      for (const [k, txt] of CAPAS) {
        const l = el('label'), c = el('input'); c.type = 'checkbox'; c.checked = !CAPAS_APAGADAS[k]; refs.capas[k] = c;
        c.addEventListener('change', () => { if (g) { g.capas[k] = c.checked; g.sucio = true; } refrescarVista(); });
        l.append(c, el('span', '', txt)); capas.appendChild(l);
      }
      panel.appendChild(el('div', 'gm-pie', 'Arrastrar: girar · Mayús o botón derecho: desplazar · rueda: zoom · doble clic: vista inicial. La mesa está medida sobre la foto de la CW vacía (posiciones y cintas a Z = 295 mm); alturas de guías, mesa, soporte azul y suelo son estimadas. En la vista Cámara, el deslizador mezcla modelo y foto.'));
      refs.pie = el('div', 'gm-pie'); panel.appendChild(refs.pie);
      const arrancar = () => {
        if (!window.Gemelo3D) { setTimeout(arrancar, 150); return; }
        g = window.Gemelo3D.crear(cv);
        for (const k in refs.capas) g.capas[k] = refs.capas[k].checked;
        fetch('/mesa').then((r) => r.json()).then((m) => { if (g) g.fijarMesa(m); }).catch(() => {});
        if (est) g.fijar(est);
      };
      arrancar();
    }
    function refrescarVista() {                                          // botones de vista y superposición de la foto (solo en la vista Cámara)
      if (!g || !refs.botones) return;
      for (const k in refs.botones) refs.botones[k].setAttribute('aria-pressed', g.presetActual === k ? 'true' : 'false');
      const cam = g.presetActual === 'camara', fuente = (g.capas.proyeccion && tex && tex.src) ? tex.src : g.fotoSrc;
      refs.mez.style.display = cam && fuente ? 'flex' : 'none';
      refs.foto.style.display = cam && fuente ? 'block' : 'none';
      if (cam && fuente && refs.foto.dataset.src !== fuente) { refs.foto.dataset.src = fuente; refs.foto.src = fuente; }
    }
    function pedirTextura() {
      if (texOcupado || document.hidden || !g || !activa || !g.capas.proyeccion) return;
      texOcupado = true; const im = new Image();
      im.onload = () => { texOcupado = false; tex = im; if (g) g.fijarTextura(im); if (g && g.presetActual === 'camara' && g.capas.proyeccion) refrescarVista(); }; im.onerror = () => { texOcupado = false; };
      im.src = '/camara.jpg?t=' + Date.now();
    }
    function pintarPanel() {
      if (!g || !activa) return;
      refrescarVista();
      const l = g.lectura(), k = refs.kv;
      for (let i = 0; i < 6; i++) {
        const q = l.q ? l.q[i] : null, [lo, hi] = limites[i] || [-180, 180], r = refs.j[i];
        r.v.textContent = f1(q);
        r.m.style.left = q == null ? '50%' : Math.max(0, Math.min(100, (q - lo) / (hi - lo) * 100)) + '%';
      }
      k.x.textContent = l.punta ? f1(l.punta[0]) : '—'; k.y.textContent = l.punta ? f1(l.punta[1]) : '—'; k.z.textContent = l.punta ? f1(l.punta[2]) : '—';
      k.inc.textContent = l.inclinacion == null ? '—' : f1(l.inclinacion) + '°';
      k.pinza.textContent = l.cerrada ? 'cerrada' : (l.pinza > 0.05 ? 'cerrando' : 'abierta');
      const c = l.cubo;
      k.cestado.textContent = c ? ({ cinta: 'en la cinta', llevado: 'en la pinza', cae: 'cayendo', dejado: 'dejado' }[c.estado] || c.estado) + (c.dec ? ' · ' + c.dec.replace('_', ' ') : '') : 'sin cubo';
      k.cx.textContent = c ? f1(c.x) : '—'; k.cy.textContent = c ? f1(c.y) : '—'; k.cz.textContent = c ? f1(c.z) : '—'; k.cyaw.textContent = c ? f1(c.yaw) + '°' : '—';
      k.dist.textContent = l.dist == null ? '—' : f0(l.dist) + ' mm';
      refs.pie.textContent = 'Render: ' + f0(g.fps) + ' fps · ' + f1(g.msCuadro) + ' ms por cuadro';
    }
    function actualizar(e) {
      est = e;
      if (e && e.limites && e.limites.length === 6) limites = e.limites;
      if (g) g.fijar(e);
    }
    function activar() {
      activa = true;
      if (g) { g.pausar(false); g._ajustar(); g.sucio = true; }
      if (est && g) g.fijar(est);
      clearInterval(tick); tick = setInterval(pintarPanel, 200);
      clearInterval(texTimer); texTimer = setInterval(pedirTextura, 250); pedirTextura();
    }
    function desactivar() {
      activa = false; clearInterval(tick); clearInterval(texTimer);
      if (g) g.pausar(true);                                             // sin vista activa no se dibuja
    }
    return { id: 'gemelo', titulo: 'Gemelo digital', montar, actualizar, activar, desactivar,
      icono: `<svg xmlns="${NS}" viewBox="0 0 24 24" width="20" height="20" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M12 3 4 7.5v9L12 21l8-4.5v-9z"/><path d="M4 7.5 12 12l8-4.5M12 12v9"/></svg>` };
  }

  let intentos = 0;
  (function registrar() {
    if (window.Tablero && window.Tablero.registrarVista) { window.Tablero.registrarVista(crearVista()); return; }
    if (intentos++ < 200) { if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', registrar, { once: true }); else setTimeout(registrar, 50); }
  })();
})();
