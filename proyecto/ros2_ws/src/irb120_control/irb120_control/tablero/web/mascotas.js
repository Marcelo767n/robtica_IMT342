/* Mascota pixel-art original (criaturita coral al estilo de Claude Code), SVG de rectángulos nítidos.
   Dos ejemplares: el logo de la barra superior y uno principal en la esquina inferior derecha, con globo de consejos.
   Animaciones solo con transform/opacity. Conmutadores propios (localStorage): animaciones y consejos.
   Si el sistema pide reducir movimiento y el usuario no lo ha encendido a mano, solo hay fundidos de opacidad. */
(function () {
  'use strict';
  const NS = 'http://www.w3.org/2000/svg';
  const CUERPO = '#D97757', LUZ = '#E58F6F', SOMBRA = '#B9573B', TINTA = '#141413', CREMA = '#FAF9F5';
  const K_ANIM = 'tablero-mascota-anim', K_CONSEJOS = 'tablero-mascota-consejos';

  // Cuadrícula 16 × 11: cuerpo ancho (x 2–13, y 1–6), bracitos (y 3–4), cuatro patitas (y 7–8).
  const PIEZAS = {
    cuerpo: [[2, 1, 12, 1, LUZ], [2, 2, 12, 5, CUERPO], [2, 6, 12, 1, SOMBRA]],
    brazoI: [[0, 3, 2, 2, CUERPO]],
    brazoD: [[14, 3, 2, 2, CUERPO]],
    patasA: [[3, 7, 1, 2, SOMBRA], [10, 7, 1, 2, SOMBRA]],
    patasB: [[5, 7, 1, 2, SOMBRA], [12, 7, 1, 2, SOMBRA]],
    ojos: [[5, 2, 1, 3, TINTA], [10, 2, 1, 3, TINTA]],
    ojosX: [[4, 2, 1, 1], [6, 2, 1, 1], [5, 3, 1, 1], [4, 4, 1, 1], [6, 4, 1, 1], [9, 2, 1, 1], [11, 2, 1, 1], [10, 3, 1, 1], [9, 4, 1, 1], [11, 4, 1, 1]],
  };

  /* ---------- consejos didácticos por vista (≤ ~95 caracteres, caben en 2 líneas) ---------- */
  const CONSEJOS = {
    celda: [
      'El color se decide por votos de 10 cuadros: un reflejo suelto no cambia el resultado.',
      'NO SEGURO significa que los votos no logran consenso: la celda prefiere no adivinar.',
      'Cada caja pasa por espera, lectura, resultado, borrado y retiro, siempre en ese orden.',
    ],
    gemelo: [
      'Arrastra para orbitar; la vista Cámara compara el modelo con la foto.',
      'Si el modelo y la foto no coinciden, revisa la calibración ArUco del día.',
      'El gemelo solo lee las articulaciones: nunca mueve el robot.',
    ],
    transformadas: [
      'ᵇT_c es la inversa de ᶜT_b: la rotación se traspone y la traslación se gira.',
      'Componer marcos es multiplicar matrices 4×4, y el orden importa: AB no es BA.',
      'La última fila [0 0 0 1] no cambia nunca: es lo que hace homogénea a la matriz.',
    ],
    hito2: [
      'Pieper separa posición de muñeca y orientación: hasta 8 ramas de solución.',
      'Con muñeca esférica, θ1–θ3 colocan la muñeca y θ4–θ6 la orientan.',
      'Varias ramas dan la misma pose: gana la más cercana a la articulación actual.',
    ],
    estudio: [
      'σ_min bajo = cerca de una singularidad: se pierde movilidad en alguna dirección.',
      'κ(J) alto: el jacobiano está mal condicionado y los errores pequeños se amplifican.',
      'Compara q, q̇ y q̈: una velocidad suave no garantiza una aceleración suave.',
    ],
    hmi: [
      'El HMI es la vista de operador: estados grandes y claros, para verlos de lejos.',
      'Antes de operar, comprueba que el enlace con el PLC esté vivo.',
    ],
    diario: [
      'El Diario junta telegramas, escaneos, fases y alarmas: filtra por grupo.',
      'Si algo falla, el Diario cuenta qué pasó justo antes: léelo de abajo hacia arriba.',
    ],
  };
  const NOMBRES_VISTA = ['celda', 'gemelo', 'transformadas', 'hito2', 'estudio', 'hmi', 'diario'];
  const SALUDOS = { celda: 'Celda', gemelo: 'Gemelo digital', transformadas: 'Transformadas', hito2: 'Hito 2', estudio: 'Estudio', hmi: 'HMI', diario: 'Diario' };

  /* ---------- utilidades SVG ---------- */
  function nodo(tag, atrib, padre) {
    const n = document.createElementNS(NS, tag);
    for (const k in (atrib || {})) n.setAttribute(k, atrib[k]);
    if (padre) padre.appendChild(n);
    return n;
  }
  function rect(x, y, w, h, fill, padre, extra) {
    const r = nodo('rect', Object.assign({ x, y, width: w, height: h }, fill ? { fill } : {}, extra || {}));
    if (padre) padre.appendChild(r); return r;
  }
  function grupo(padre, clase, piezas) {
    const g = nodo('g', { class: clase }, padre);
    (piezas || []).forEach((p) => rect(p[0], p[1], p[2], p[3], p[4], g));
    return g;
  }

  /* ---------- accesorios por vista (tinta / coral / crema) ---------- */
  const ACC = {
    celda(g) {                                           // lupa
      rect(15, -2, 4, 4, CREMA, g, { opacity: .9 });
      [[15, -2, 4, .8], [15, 1.2, 4, .8]].forEach((p) => rect(p[0], p[1], p[2], p[3], TINTA, g));
      [[15, -2, .8, 4], [18.2, -2, .8, 4]].forEach((p) => rect(p[0], p[1], p[2], p[3], TINTA, g));
      rect(14.4, 2, 1, 1, SOMBRA, g); rect(13.8, 2.8, 1, 1, SOMBRA, g);
    },
    gemelo(g) {                                          // anillo de órbita y puntito que gira
      nodo('ellipse', { cx: 8, cy: -1.2, rx: 7, ry: 1.5, fill: 'none', stroke: TINTA, 'stroke-opacity': .45, 'stroke-width': .5, 'shape-rendering': 'geometricPrecision' }, g);
      const ox = nodo('g', { class: 'orb-x' }, g), oy = nodo('g', { class: 'orb-y' }, ox);
      rect(7.4, -1.8, 1.2, 1.2, CUERPO, oy);
    },
    transformadas(g) {                                   // matriz 4×4 diminuta
      rect(14.6, -3.6, 6.6, 6.6, CREMA, g);
      rect(14.6, -3.6, .6, 6.6, TINTA, g); rect(20.6, -3.6, .6, 6.6, TINTA, g);
      rect(14.6, -3.6, 1.5, .5, TINTA, g); rect(14.6, 2.5, 1.5, .5, TINTA, g); rect(19.7, -3.6, 1.5, .5, TINTA, g); rect(19.7, 2.5, 1.5, .5, TINTA, g);
      for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) rect(15.5 + j * 1.3, -2.8 + i * 1.4, .8, .8, i === j ? CUERPO : TINTA, g, i === j ? {} : { opacity: .55 });
    },
    hito2(g) {                                           // pizarra con θ
      rect(13.8, -4.6, 8, 6.2, CREMA, g);
      rect(13.8, -4.6, 8, .6, TINTA, g); rect(13.8, 1, 8, .6, TINTA, g); rect(13.8, -4.6, .6, 6.2, TINTA, g); rect(21.2, -4.6, .6, 6.2, TINTA, g);
      const t = nodo('text', { x: 17.8, y: -0.4, 'text-anchor': 'middle', 'font-size': 4.6, fill: CUERPO, 'shape-rendering': 'auto', 'font-family': 'Georgia, serif', 'font-weight': 700 }, g);
      t.textContent = 'θ';
      rect(17.5, 1.6, .6, 2, TINTA, g);
    },
    estudio(g) {                                         // gráfica descendente
      rect(14.4, -4, 7.2, 6.6, CREMA, g);
      rect(15.2, -3.2, .6, 5, TINTA, g); rect(15.2, 1.2, 5.6, .6, TINTA, g);
      [[16.2, -2.6], [17.2, -1.8], [18.2, -0.6], [19.2, 0.2]].forEach((p, i) => rect(p[0], p[1], 1, 1, i === 3 ? TINTA : CUERPO, g, { class: 'punto-g p' + i }));
    },
    hmi(g) {                                             // casco y llave
      rect(4, -1.4, 8, 2.6, CREMA, g); rect(6, -2.4, 4, 1.2, CREMA, g);
      rect(7.5, -2.8, 1, 4, CUERPO, g); rect(2.8, 1, 10.4, .9, TINTA, g);
      const w = nodo('g', { transform: 'rotate(24 17 2)' }, g);
      rect(16.5, -1, 1, 5.4, TINTA, w); rect(15.6, -2.6, 2.8, 1.8, TINTA, w); rect(16.6, -2.6, .8, 1, CREMA, w);
    },
    diario(g) {                                          // libreta
      rect(14.4, -2.4, 6.4, 7.4, CREMA, g);
      rect(14.4, -2.4, 1.1, 7.4, CUERPO, g);
      [-0.8, .8, 2.4].forEach((y, i) => rect(16.4, y, i === 2 ? 2 : 3.2, .5, TINTA, g, { opacity: .8 }));
      rect(19.6, -2.4, .8, 2.6, SOMBRA, g);
    },
  };

  function crear(clase) {
    const caja = document.createElement('span');
    caja.className = 'mascota ' + clase; caja.dataset.estado = 'reposo';
    const svg = nodo('svg', { viewBox: '0 0 16 11', 'aria-hidden': 'true', focusable: 'false' });
    nodo('ellipse', { class: 'suelo', cx: 8, cy: 9.7, rx: 6.2, ry: .7 }, svg);                  // sombra suave bajo las patas
    const sal = nodo('g', { class: 'salta' }, svg);                                           // saltos, entrada, temblor, ladeo
    const m = nodo('g', { class: 'm' }, sal);                                                 // respiración
    grupo(m, 'patasA', PIEZAS.patasA); grupo(m, 'patasB', PIEZAS.patasB);
    grupo(m, 'brazoI', PIEZAS.brazoI); grupo(m, 'brazoD', PIEZAS.brazoD);
    grupo(m, 'cuerpo', PIEZAS.cuerpo);
    const mira = nodo('g', { class: 'mirada' }, m);                                           // dirección de la mirada
    grupo(mira, 'ojos', PIEZAS.ojos);
    grupo(mira, 'ojos-x', PIEZAS.ojosX.map((p) => [p[0], p[1], p[2], p[3], TINTA]));
    if (clase === 'esquina') {
      nodo('g', { class: 'acc' }, m);
      const ch = nodo('g', { class: 'chispa' }, sal);
      [[-3, -3], [0, -4], [3, -3], [-4, 0], [4, 0]].forEach((d, i) => {
        const r = rect(7.4, 0, 1.2, 1.2, TINTA, ch, { class: 'ch' }); r.style.setProperty('--dx', d[0] * 1.3 + 'px'); r.style.setProperty('--dy', (d[1] * 1.3 - 1) + 'px');
      });
    }
    caja.appendChild(svg);
    const z = document.createElement('span'); z.className = 'zzz'; z.textContent = 'z'; caja.appendChild(z);
    return caja;
  }

  /* ---------- estado ---------- */
  const ctrl = {
    el: [], esq: null, globo: null, idVisto: null, ocupadoVisto: false, base: 'reposo', vista: null, ultima: -1,
    anim: true, consejos: true, visitas: {}, tGlobo: 0, tRot: 0, tPose: 0, cursor: null, ultimoGlobo: 0, alerta: '',
  };
  const lee = (k) => { try { return localStorage.getItem(k); } catch (e) { return null; } };
  const guarda = (k, v) => { try { localStorage.setItem(k, v); } catch (e) { /* sin almacenamiento */ } };
  const reduce = () => !!(window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches);
  function resolverAnim() {
    const g = lee(K_ANIM);
    ctrl.anim = g === '1' ? true : g === '0' ? false : !reduce();
    document.documentElement.dataset.mascota = ctrl.anim ? 'anim' : 'quieta';
    pintarBotones();
  }

  const EXCL = ['entrada', 'salto', 'temblor'];       // reacciones que animan el mismo grupo: una a la vez
  function reaccion(nombre, ms, solo) {
    if (!ctrl.anim) return;
    for (const e of (solo ? [solo] : ctrl.el)) {
      if (EXCL.includes(nombre)) EXCL.forEach((x) => e.classList.remove('r-' + x));
      e.classList.remove('r-' + nombre); void e.getBoundingClientRect();
      e.classList.add('r-' + nombre);
      e._t = e._t || {}; clearTimeout(e._t[nombre]);
      e._t[nombre] = setTimeout(() => e.classList.remove('r-' + nombre), ms);
    }
  }
  function mirar(x, y, ms) {
    for (const e of ctrl.el) { e.style.setProperty('--mx', x.toFixed(2) + 'px'); e.style.setProperty('--my', y.toFixed(2) + 'px'); }
    clearTimeout(ctrl.tMira);
    if (ms) ctrl.tMira = setTimeout(() => mirar(0, 0), ms);
  }
  function base(estado) {
    if (ctrl.base === estado) return;
    ctrl.base = estado;
    for (const e of ctrl.el) e.dataset.estado = estado;
  }
  const activa = () => ctrl.anim && ctrl.base !== 'duerme' && ctrl.base !== 'falla' && !document.hidden;

  /* ---------- entrada: emerge con squash and stretch, mira a los lados y saluda ---------- */
  function entrada(completa) {
    if (!ctrl.anim) {                                  // movimiento reducido: solo fundido de opacidad
      for (const e of ctrl.el) { e.classList.add('oculta'); setTimeout(() => e.classList.remove('oculta'), 60); }
      return;
    }
    reaccion('entrada', 1100);
    clearTimeout(ctrl.tSec); ctrl.sec = (ctrl.sec || 0) + 1; const mi = ctrl.sec;
    const paso = (ms, f) => setTimeout(() => { if (mi === ctrl.sec && ctrl.anim && ctrl.base === 'reposo') f(); }, ms);
    paso(1250, () => reaccion('parpadeo', 240));
    if (completa) { paso(1650, () => mirar(-1.3, 0, 600)); paso(2350, () => mirar(1.3, 0, 600)); }
    paso(completa ? 3050 : 1500, () => reaccion('saludo', 950));
  }

  /* ---------- vida propia en reposo: parpadeo, mirada y saltitos ocasionales ---------- */
  function azar(min, max) { return min + Math.random() * (max - min); }
  function ciclo(f, min, max) { const t = () => { try { if (activa() && ctrl.base === 'reposo') f(); } catch (e) { /* nada */ } setTimeout(t, azar(min, max)); }; setTimeout(t, azar(min, max)); }
  function iniciarVida() {
    ciclo(() => { reaccion('parpadeo', 240); if (Math.random() < .25) setTimeout(() => reaccion('parpadeo', 240), 330); }, 2600, 5800);
    ciclo(() => {                                      // mira al cursor (si lo hay) o a un lado
      const e = ctrl.esq || ctrl.el[0]; let x = azar(-1.3, 1.3), y = azar(-.3, .3);
      if (e && ctrl.cursor && Math.random() < .6) {
        const r = e.getBoundingClientRect(), dx = ctrl.cursor.x - (r.left + r.width / 2), dy = ctrl.cursor.y - (r.top + r.height / 2), d = Math.hypot(dx, dy) || 1;
        x = 1.4 * dx / d; y = .5 * dy / d;
      }
      mirar(x, y, azar(900, 1700));
    }, 4500, 9000);
    ciclo(() => reaccion('salto', 700, ctrl.esq || undefined), 16000, 30000);       // saltito
    document.addEventListener('pointermove', (ev) => { ctrl.cursor = { x: ev.clientX, y: ev.clientY }; }, { passive: true });
  }

  /* ---------- globo de diálogo ---------- */
  function crearGlobo(pie) {
    const g = document.createElement('div'); g.className = 'globo-mascota'; g.hidden = true; g.setAttribute('role', 'status'); g.setAttribute('aria-live', 'polite');
    const t = document.createElement('p'); t.className = 'globo-texto';
    const x = document.createElement('button'); x.type = 'button'; x.className = 'globo-x'; x.textContent = '×'; x.title = 'Cerrar'; x.setAttribute('aria-label', 'Cerrar el consejo');
    const s = document.createElement('button'); s.type = 'button'; s.className = 'globo-silencio'; s.textContent = 'silenciar consejos';
    g.append(t, x, s); pie.appendChild(g);
    x.addEventListener('click', () => ocultarGlobo());
    s.addEventListener('click', () => { fijarConsejos(false); });
    ctrl.globo = { g, t, s };
  }
  function ocultarGlobo() {
    const G = ctrl.globo; if (!G) return;
    clearTimeout(ctrl.tGlobo); G.g.classList.remove('visible'); ctrl.alerta = '';
    ctrl.tOcultar = setTimeout(() => { if (!G.g.classList.contains('visible')) G.g.hidden = true; }, 350);
    quitarPose();
  }
  function mostrarGlobo(texto, opc) {
    const G = ctrl.globo; if (!G) return;
    opc = opc || {};
    if (!opc.alerta && (!ctrl.consejos || ctrl.alerta)) return;
    clearTimeout(ctrl.tOcultar); clearTimeout(ctrl.tGlobo);
    G.t.textContent = texto; G.g.hidden = false; G.g.classList.toggle('alerta', !!opc.alerta); G.s.hidden = !!opc.alerta;
    ctrl.alerta = opc.alerta ? texto : '';
    void G.g.offsetWidth; G.g.classList.add('visible'); ctrl.ultimoGlobo = Date.now();
    ctrl.tGlobo = setTimeout(ocultarGlobo, opc.ms || 6200);
  }
  function fijarConsejos(on) {
    ctrl.consejos = on; guarda(K_CONSEJOS, on ? 'on' : 'off');
    if (!on) ocultarGlobo(); else consejo(true);
    pintarBotones();
  }

  /* ---------- pose por vista y consejo ---------- */
  function ponerAcc(v) {
    const e = ctrl.esq; if (!e) return;
    const g = e.querySelector('.acc'); g.replaceChildren();
    if (ACC[v]) ACC[v](g);
    e.dataset.vista = v;
  }
  function pose() {
    const e = ctrl.esq; if (!e || !ctrl.anim) return;
    e.classList.add('pose'); clearTimeout(ctrl.tPose);
    ctrl.tPose = setTimeout(quitarPose, 6200);
  }
  function quitarPose() { clearTimeout(ctrl.tPose); if (ctrl.esq) ctrl.esq.classList.remove('pose'); }
  function consejo(forzar) {
    const v = ctrl.vista, lista = CONSEJOS[v]; if (!lista) return;
    if (!ctrl.consejos || ctrl.alerta) return;
    const n = ctrl.visitas[v] = ((ctrl.visitas[v] === undefined ? -1 : ctrl.visitas[v]) + 1);
    mostrarGlobo(lista[n % lista.length]); if (forzar !== 'sin-pose') pose();
  }
  function cambioVista(v, primera) {
    if (!NOMBRES_VISTA.includes(v)) v = 'celda';
    if (v === ctrl.vista) return;
    ctrl.vista = v; quitarPose(); ponerAcc(v);
    entrada(primera);
    clearTimeout(ctrl.tConsejo); clearTimeout(ctrl.tRot);
    ctrl.tConsejo = setTimeout(() => consejo(), primera ? 3600 : 1500);
    const rota = () => { if (ctrl.consejos && !ctrl.alerta && !document.hidden) consejo(); ctrl.tRot = setTimeout(rota, 90000); };
    ctrl.tRot = setTimeout(rota, 90000);
  }

  /* ---------- conmutadores en la barra ---------- */
  function pintarBotones() {
    const a = document.getElementById('btn-mascota'), c = document.getElementById('btn-consejos');
    if (a) { a.setAttribute('aria-pressed', ctrl.anim ? 'true' : 'false'); a.title = 'Animaciones de la mascota: ' + (ctrl.anim ? 'encendidas' : 'apagadas'); a.classList.toggle('apagado', !ctrl.anim); }
    if (c) { c.setAttribute('aria-pressed', ctrl.consejos ? 'true' : 'false'); c.title = 'Consejos de la mascota: ' + (ctrl.consejos ? 'activados' : 'silenciados'); c.classList.toggle('apagado', !ctrl.consejos); }
  }
  function iconoBoton(b, tipo) {
    const s = nodo('svg', { viewBox: '0 0 16 16', fill: 'none', stroke: 'currentColor', 'stroke-width': 1.5, 'stroke-linecap': 'round', 'stroke-linejoin': 'round', 'aria-hidden': 'true' });
    if (tipo === 'mascota') { nodo('path', { d: 'M3 4.5h10v6H3zM5.6 6.4v2.2M10.4 6.4v2.2M5 10.5v2M11 10.5v2' }, s); }
    else { nodo('path', { d: 'M2.5 3.5h11v7h-6l-3 2.5v-2.5h-2z' }, s); }
    b.replaceChildren(s);
  }
  function conectarBotones() {
    const a = document.getElementById('btn-mascota'), c = document.getElementById('btn-consejos');
    if (a) { iconoBoton(a, 'mascota'); a.addEventListener('click', () => {
      ctrl.anim = !ctrl.anim; guarda(K_ANIM, ctrl.anim ? '1' : '0'); document.documentElement.dataset.mascota = ctrl.anim ? 'anim' : 'quieta'; pintarBotones();
      if (ctrl.anim) entrada(false);
    }); }
    if (c) { iconoBoton(c, 'consejos'); c.addEventListener('click', () => fijarConsejos(!ctrl.consejos)); }
    pintarBotones();
  }

  /* ---------- API ---------- */
  function iniciar(destinos) {
    ctrl.consejos = lee(K_CONSEJOS) !== 'off';
    resolverAnim();
    if (window.matchMedia) { const q = window.matchMedia('(prefers-reduced-motion: reduce)'); (q.addEventListener ? q.addEventListener.bind(q, 'change') : q.addListener.bind(q))(() => { if (lee(K_ANIM) === null) resolverAnim(); }); }
    for (const [clave, clase] of [['logo', 'logo'], ['pie', 'esquina']]) {
      const d = destinos && destinos[clave]; if (!d) continue;
      const e = crear(clase); d.appendChild(e); ctrl.el.push(e);
      if (clase === 'esquina') { ctrl.esq = e; crearGlobo(d); }
    }
    conectarBotones(); iniciarVida();
    const ruta = () => (location.hash || '').replace('#', '') || 'celda';
    window.addEventListener('hashchange', () => cambioVista(ruta(), false));
    cambioVista(ruta(), true);
  }

  function actualizar(est) {
    if (!ctrl.el.length) return;
    const celda = est.celda || {}, plc = est.plc || {}, cam = est.camara, robot = est.robot || {};
    const fase = celda.fase;
    const emerg = fase === 'emergencia' || !!(plc.senales && plc.senales.PLC_Emergencia === 1);
    const sinEnlace = fase === 'sin_enlace' || plc.enlace === false;
    const falla = emerg || sinEnlace || fase === 'falla';
    const duerme = fase === 'deshabilitada';
    const estado = falla ? 'falla' : duerme ? 'duerme' : (cam && cam.pose && !cam.decision ? 'mira' : 'reposo');
    if (estado === 'falla' && ctrl.base !== 'falla') {
      reaccion('temblor', 700);
      mostrarGlobo(emerg ? 'Emergencia activa: el PLC detuvo la celda.' : sinEnlace ? 'Sin enlace con el PLC: los datos pueden estar viejos.' : 'Falla en la celda: revisa el Diario para ver el motivo.', { alerta: true, ms: 9000 });
    } else if (estado !== 'falla' && ctrl.base === 'falla' && ctrl.alerta) ocultarGlobo();
    if (estado === 'duerme' && ctrl.base !== 'duerme') mostrarGlobo('Celda deshabilitada: me echo una siesta.', { alerta: true, ms: 5000 });
    base(estado);
    const id = cam && cam.decision ? cam.id : null;
    if (id != null && id !== ctrl.idVisto && !falla && !duerme) {
      reaccion('salto', 800);
      const col = { negro: TINTA, blanco: CREMA, no_seguro: '#C98A2E' }[cam.decision] || CUERPO;
      for (const e of ctrl.el) e.querySelectorAll('.ch').forEach((r) => { r.setAttribute('fill', col); r.setAttribute('stroke', cam.decision === 'blanco' ? TINTA : 'none'); r.setAttribute('stroke-width', .3); });
      reaccion('chispa', 900);
    }
    ctrl.idVisto = id;
    const mueve = !!robot.ocupado;
    if (mueve && !ctrl.ocupadoVisto && !falla && !duerme) { mirar(-1.2, -.35, 2200); reaccion('saludo', 950); }
    ctrl.ocupadoVisto = mueve;
  }
  window.Mascotas = { iniciar, actualizar, consejos: CONSEJOS };
})();
