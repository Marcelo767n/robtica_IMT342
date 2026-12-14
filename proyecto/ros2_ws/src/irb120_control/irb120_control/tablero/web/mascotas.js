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
    control: [
      'La calibración ArUco fija dónde está la cámara respecto al robot: repítela si algo se movió.',
      'Ajusta una cosa a la vez y comprueba el efecto antes de tocar la siguiente.',
    ],
    diario: [
      'El Diario junta telegramas, escaneos, fases y alarmas: filtra por grupo.',
      'Si algo falla, el Diario cuenta qué pasó justo antes: léelo de abajo hacia arriba.',
    ],
  };
  const NOMBRES_VISTA = ['celda', 'gemelo', 'transformadas', 'hito2', 'control', 'estudio', 'hmi', 'diario'];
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
    control(g) {                                         // destornillador y marcador ArUco
      rect(15.6, -3.6, 1.4, 2.8, CUERPO, g); rect(16.1, -.8, .5, 4.4, TINTA, g); rect(15.9, 3.4, .9, .5, TINTA, g);
      rect(18.6, -3, 3.4, .5, TINTA, g); rect(18.6, -.1, 3.4, .5, TINTA, g); rect(18.6, -3, .5, 3.4, TINTA, g); rect(21.5, -3, .5, 3.4, TINTA, g);
      rect(19.5, -2.1, 1, 1, TINTA, g); rect(20.5, -1.1, 1, 1, TINTA, g);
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
    caja.className = 'mascota ' + clase; caja.dataset.estado = 'reposo'; caja.dataset.cara = 'frente';
    const svg = nodo('svg', { viewBox: '0 0 16 11', 'aria-hidden': 'true', focusable: 'false' });
    nodo('ellipse', { class: 'suelo', cx: 8, cy: 9.7, rx: 6.2, ry: .7 }, svg);                  // sombra suave bajo las patas
    const sal = nodo('g', { class: 'salta' }, svg);                                           // saltos, entrada, temblor, ladeo
    const m = nodo('g', { class: 'm' }, sal);                                                 // respiración
    const dir = nodo('g', { class: 'dir' }, m), gira = nodo('g', { class: 'gira' }, dir);      // dir: espejo; gira: escala X al darse vuelta
    const vf = nodo('g', { class: 'vf' }, gira), vp = nodo('g', { class: 'vp' }, gira), vb = nodo('g', { class: 'vb' }, gira);
    grupo(vf, 'patasA', PIEZAS.patasA); grupo(vf, 'patasB', PIEZAS.patasB);
    grupo(vf, 'brazoI', PIEZAS.brazoI); grupo(vf, 'brazoD', PIEZAS.brazoD);
    grupo(vf, 'cuerpo', PIEZAS.cuerpo);
    const mira = nodo('g', { class: 'mirada' }, vf);                                          // dirección de la mirada
    grupo(mira, 'ojos', PIEZAS.ojos);
    grupo(mira, 'ojos-x', PIEZAS.ojosX.map((p) => [p[0], p[1], p[2], p[3], TINTA]));
    grupo(vf, 'boca', [[7, 4.6, 2, 1.4, TINTA]]);
    // perfil (mira a la derecha): un solo ojo, dos patas, bracito delantero y otro detrás
    grupo(vp, 'pa2', [[10, 3.8, 4, 1.4, SOMBRA]]);
    grupo(vp, 'pl1', [[5, 7, 1.2, 2, SOMBRA]]); grupo(vp, 'pl2', [[9.5, 7, 1.2, 2, SOMBRA]]);
    grupo(vp, 'cuerpo', [[4, 1, 8, 1, LUZ], [4, 2, 8, 5, CUERPO], [4, 6, 8, 1, SOMBRA]]);
    grupo(vp, 'ojo-p', [[9.6, 2, 1, 3, TINTA]]);
    grupo(vp, 'pa', [[7, 3.4, 7, 1.5, '#C9664A']]);
    // espalda: sin ojos, con una costura y los bracitos a los lados
    grupo(vb, 'patasA', PIEZAS.patasA); grupo(vb, 'patasB', PIEZAS.patasB);
    grupo(vb, 'bI', [[0, 3, 2, 2, CUERPO]]); grupo(vb, 'bD', [[14, 3, 2, 2, CUERPO]]);
    grupo(vb, 'cuerpo', PIEZAS.cuerpo);
    grupo(vb, 'costura', [[7.6, 2, .8, 4, SOMBRA], [3, 2, 2, 1, LUZ], [11, 2, 2, 1, LUZ]]);
    if (clase === 'esquina') {
      nodo('g', { class: 'acc' }, m);
      svg.insertBefore(nodo('g', { class: 'escena' }), sal);                                   // atrezo de las escenas, detrás de la mascota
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
    if (estado === 'falla' || estado === 'duerme') cancelarTodo();
    for (const e of ctrl.el) e.dataset.estado = estado;
  }
  const activa = () => ctrl.anim && ctrl.base !== 'duerme' && ctrl.base !== 'falla' && !document.hidden && !ctrl.enEscena;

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
    ctrl.vista = v; quitarPose(); ponerAcc(v); cancelarTodo();
    entrada(primera);
    clearTimeout(ctrl.tConsejo); clearTimeout(ctrl.tRot);
    clearTimeout(ctrl.tEsc);
    if (ESC[v] && ctrl.anim) ctrl.tEsc = setTimeout(() => escena(v, () => { ctrl.ultEsc = Date.now(); consejo(); }), primera ? 4300 : 2700);
    else ctrl.tConsejo = setTimeout(() => consejo(), primera ? 3600 : 1500);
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
      ctrl.anim = !ctrl.anim; if (!ctrl.anim) cancelarTodo(); guarda(K_ANIM, ctrl.anim ? '1' : '0'); document.documentElement.dataset.mascota = ctrl.anim ? 'anim' : 'quieta'; pintarBotones();
      if (ctrl.anim) entrada(false);
    }); }
    if (c) { iconoBoton(c, 'consejos'); c.addEventListener('click', () => fijarConsejos(!ctrl.consejos)); }
    pintarBotones();
  }


  /* ======================================================================
     Giros (frente / perfil / espalda), escenas por vista y acciones de reposo
     ====================================================================== */
  ctrl.cola = []; ctrl.enEscena = false; ctrl.ultEsc = Date.now();
  const ag = (ms, f) => { const t = setTimeout(() => { try { f(); } catch (e) { console.error(e); } }, ms); ctrl.cola.push(t); return t; };
  function caraYa(c, tipo, dir) {
    const g = c.querySelector('.gira'), d = c.querySelector('.dir');
    g.style.transition = 'none'; g.style.transform = '';
    c.dataset.cara = tipo; c._cara = tipo; c._dir = dir; d.setAttribute('transform', dir < 0 ? 'translate(16 0) scale(-1 1)' : '');
  }
  // Se da vuelta: escala X → 0, cambia de sprite, escala X → 1.
  function cara(c, tipo, dir) {
    dir = dir || 1;
    if ((c._cara || 'frente') === tipo && (c._dir || 1) === dir) return;
    const g = c.querySelector('.gira'), d = c.querySelector('.dir');
    g.style.transition = 'transform .16s ease-in'; g.style.transform = 'scaleX(0)';
    ag(170, () => {
      c.dataset.cara = tipo; c._cara = tipo; c._dir = dir; d.setAttribute('transform', dir < 0 ? 'translate(16 0) scale(-1 1)' : '');
      g.style.transition = 'transform .2s ease-out'; g.style.transform = 'scaleX(1)';
    });
  }
  function desplaza(c, px) {                             // desplazamiento lateral por la esquina, con pasos
    const ms = Math.max(300, Math.abs(px - (c._x || 0)) * 24);
    c.style.setProperty('--tw', ms + 'ms'); c.style.transform = px ? 'translateX(' + px + 'px)' : ''; c._x = px;
    c.classList.add('camina'); ag(ms, () => c.classList.remove('camina')); return ms;
  }
  function limpiar(c, ya) {
    const e = c.querySelector('.escena');
    c.className = c.className.split(' ').filter((x) => !/^(sentada|teclea|camina|escribe|escribeb|pulsa|ajusta|orbita-e|en-escena|r-bosteza|r-estira)$/.test(x)).join(' ');
    c.style.transform = ''; c._x = 0; caraYa(c, 'frente', 1);
    if (ya) { e.replaceChildren(); e.classList.remove('entra'); }
    else { e.classList.add('sale'); setTimeout(() => { if (e.classList.contains('sale')) { e.replaceChildren(); e.classList.remove('sale', 'entra'); } }, 450); }
  }
  function cancelarTodo() {
    ctrl.cola.forEach(clearTimeout); ctrl.cola = [];
    if (ctrl.esq && (ctrl.enEscena || ctrl.esq._x || ctrl.esq.dataset.cara !== 'frente' || ctrl.esq.classList.contains('en-escena'))) limpiar(ctrl.esq, true);
    ctrl.enEscena = false; if (ctrl.esq) ctrl.esq.querySelector('.escena').classList.remove('sale');
  }
  function reproducir(dur, fn, alFin) {                  // ejecuta una escena o acción; siempre acaba devolviendo la mascota al frente
    const c = ctrl.esq; if (!c || !ctrl.anim || (ctrl.base !== 'reposo' && ctrl.base !== 'mira') || ctrl.enEscena) { if (alFin) alFin(); return false; }
    cancelarTodo(); ctrl.enEscena = true; ctrl.sec = (ctrl.sec || 0) + 1; quitarPose(); c.classList.add('en-escena');
    const esc = c.querySelector('.escena'); esc.replaceChildren(); esc.classList.remove('sale', 'entra'); void esc.getBoundingClientRect(); esc.classList.add('entra');
    fn(c, esc);
    ag(dur, () => { ctrl.enEscena = false; limpiar(c, false); if (alFin) alFin(); });
    return true;
  }
  const escena = (v, alFin) => reproducir(ESC[v].dur, ESC[v].run, alFin);

  // Atrezo: rc dibuja un rectángulo; ln hace que aparezca con retraso (líneas de código, números, trazos).
  const rc = (esc, x, y, w, h, fill, extra) => rect(x, y, w, h, fill, esc, extra);
  const ln = (esc, x, y, w, h, fill, t) => rect(x, y, w, h, fill, esc, { class: 'ln', style: 'animation-delay:' + t + 's' });
  function marco(esc, x, y, w, h, fondo, borde) {
    rc(esc, x, y, w, h, fondo); rc(esc, x, y, w, .5, borde); rc(esc, x, y + h - .5, w, .5, borde); rc(esc, x, y, .5, h, borde); rc(esc, x + w - .5, y, .5, h, borde);
  }
  function texto(esc, x, y, tam, t, delay, fill, anchor) {
    const n = nodo('text', { x, y, 'font-size': tam, fill: fill || TINTA, 'shape-rendering': 'auto', 'font-family': 'Georgia, serif', 'text-anchor': anchor || 'start', class: 'ln', style: 'animation-delay:' + delay + 's' }, esc);
    n.textContent = t; return n;
  }
  const ESC = {
    celda: { dur: 6200, run(c, esc) {                    // sentada tecleando en una laptop y mirando la cámara
      cara(c, 'perfil', -1);
      marco(esc, -7, 1, 9.5, 6.2, TINTA, TINTA); rc(esc, -6.3, 1.7, 8.1, 4.8, '#2d2c2a'); rc(esc, -8.5, 7.2, 12, 1, TINTA); rc(esc, -8.5, 7.8, 12, .4, SOMBRA);
      [4.6, 6.2, 3.4, 5.4, 2.8, 6].forEach((w, i) => ln(esc, -5.7 + (i % 3) * .8, 2.2 + i * .7, w, .4, i % 2 ? CREMA : CUERPO, 0.9 + i * .55));
      rc(esc, 0, 5.6, .5, .6, CREMA, { class: 'cursor' });
      ag(500, () => c.classList.add('sentada')); ag(900, () => c.classList.add('teclea'));
      ag(4300, () => { c.classList.remove('teclea'); cara(c, 'frente', 1); mirar(0, -.5, 1500); });
    } },
    gemelo: { dur: 6400, run(c, esc) {                   // camina de perfil y orbita un mini robot
      cara(c, 'perfil', -1); ag(250, () => desplaza(c, -34));
      const rob = nodo('g', { class: 'rob-caja' }, esc), r = nodo('g', { class: 'rob' }, rob);
      rc(r, -9, 7.2, 5, 1, TINTA); rc(r, -7.2, 3.6, 1.4, 3.8, CUERPO); rc(r, -7.2, 3.4, 4, 1.3, SOMBRA); rc(r, -3.9, 3.4, 1.2, 2.4, CUERPO); rc(r, -4.4, 5.6, 2.2, .8, TINTA);
      rob.style.animationDelay = '1.7s';
      nodo('ellipse', { cx: -6.5, cy: 5.5, rx: 5.2, ry: 1.2, fill: 'none', stroke: TINTA, 'stroke-opacity': .4, 'stroke-width': .4, 'shape-rendering': 'geometricPrecision', class: 'ln', style: 'animation-delay:2s' }, esc);
      ag(2200, () => c.classList.add('orbita-e')); ag(4300, () => { c.classList.remove('orbita-e'); cara(c, 'perfil', 1); desplaza(c, 0); });
    } },
    transformadas: { dur: 5800, run(c, esc) {            // escribe una matriz en la pizarra
      cara(c, 'perfil', -1);
      marco(esc, -11, -2.5, 13, 9, CREMA, TINTA); rc(esc, -4.6, 6.5, .6, 2.5, TINTA);
      rc(esc, -9.6, -1.4, .5, 6.8, TINTA); rc(esc, -9.6, -1.4, 1, .5, TINTA); rc(esc, -9.6, 4.9, 1, .5, TINTA);
      rc(esc, -.9, -1.4, .5, 6.8, TINTA); rc(esc, -1.4, -1.4, 1, .5, TINTA); rc(esc, -1.4, 4.9, 1, .5, TINTA);
      for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) ln(esc, -8.3 + j * 1.9, -.8 + i * 1.6, 1, 1, i === j ? CUERPO : TINTA, 0.8 + (i * 4 + j) * .22);
      ag(600, () => c.classList.add('escribe')); ag(4700, () => { c.classList.remove('escribe'); cara(c, 'frente', 1); });
    } },
    hito2: { dur: 7600, run(c, esc) {                    // de espaldas escribiendo ecuaciones, luego se gira
      cara(c, 'espalda', 1);
      marco(esc, -5, -11, 26, 12, CREMA, TINTA);
      texto(esc, -3, -8, 2.3, 'θ₁ = atan2(yc, xc)', 1.2); texto(esc, -3, -5.2, 2.3, 'q̇ = J⁻¹ v', 2.5); texto(esc, -3, -2.4, 2.3, 'τ = Jᵀ F', 3.8);
      texto(esc, 18.5, -4.2, 6, 'θ', 4.6, CUERPO, 'middle');
      ag(700, () => c.classList.add('escribeb')); ag(5400, () => { c.classList.remove('escribeb'); cara(c, 'frente', 1); });
      ag(6000, () => { reaccion('saludo', 950); mirar(0, .2, 1200); });
    } },
    control: { dur: 6000, run(c, esc) {                  // ajusta la cámara con una llave frente a un marcador ArUco
      cara(c, 'perfil', -1);
      const cm = nodo('g', { class: 'camx' }, esc);
      rc(esc, -7.4, 3, 1, 5.2, TINTA); rc(esc, -9.4, 7.8, 5, .8, TINTA);
      rc(cm, -10, -.6, 6, 3.2, TINTA); rc(cm, -4.2, .2, 1.4, 1.6, CUERPO); rc(cm, -9.2, .1, 1.2, .6, CREMA);
      marco(esc, -2.8, 2.6, 4.6, 4.6, CREMA, TINTA);
      [[-1.8, 3.6], [-.2, 3.6], [-1, 4.4], [-1.8, 5.2], [-.2, 5.2]].forEach((p, i) => ln(esc, p[0], p[1], .8, .8, TINTA, 1 + i * .2));
      const ll = nodo('g', { class: 'llave' }, esc); rc(ll, 1.6, 3.6, 4, .9, SOMBRA); rc(ll, .6, 3, 1.6, 2.1, SOMBRA); rc(ll, .9, 3.6, .9, .9, CREMA);
      ag(900, () => c.classList.add('ajusta')); ag(4600, () => { c.classList.remove('ajusta'); cara(c, 'frente', 1); mirar(0, -.4, 1000); });
    } },
    estudio: { dur: 5200, run(c, esc) {                  // dibuja una curva en un papel
      cara(c, 'perfil', -1);
      marco(esc, -9.5, -.5, 10, 8.2, CREMA, TINTA); rc(esc, -8, 0.8, .5, 5.6, TINTA); rc(esc, -8, 6, 8, .5, TINTA);
      [[-7, 5], [-5.7, 3.6], [-4.4, 2.4], [-3.1, 1.7], [-1.8, 1.9], [-.6, 3]].forEach((p, i) => ln(esc, p[0], p[1], 1, 1, CUERPO, 0.9 + i * .5));
      ag(500, () => c.classList.add('escribe')); ag(4200, () => { c.classList.remove('escribe'); cara(c, 'frente', 1); });
    } },
    hmi: { dur: 5200, run(c, esc) {                      // aprieta botones de un panel
      cara(c, 'perfil', -1);
      marco(esc, -10, -.5, 10, 8.4, TINTA, TINTA);
      for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) { rc(esc, -8.6 + i * 2.8, 1 + j * 3.4, 2, 2, '#4A4945'); rc(esc, -8.6 + i * 2.8, 1 + j * 3.4, 2, 2, CUERPO, { class: 'bt', style: 'animation-delay:' + (.8 + (i + j * 3) * .55) + 's' }); }
      ag(500, () => c.classList.add('pulsa')); ag(4300, () => { c.classList.remove('pulsa'); cara(c, 'frente', 1); });
    } },
    diario: { dur: 6200, run(c, esc) {                   // escribe en una libreta y pasa página
      cara(c, 'perfil', -1);
      marco(esc, -10, 2.5, 10, 6, CREMA, TINTA); rc(esc, -5.2, 2.5, .5, 6, TINTA);
      [0, 1, 2].forEach((i) => ln(esc, -9, 3.6 + i * 1.3, 3.4, .4, TINTA, .8 + i * .6));
      [0, 1, 2].forEach((i) => ln(esc, -4.2, 3.6 + i * 1.3, 3.2, .4, CUERPO, 3.7 + i * .5));
      const pg = nodo('g', { class: 'pag', style: 'animation-delay:2.7s' }, esc); marco(pg, -5, 2.8, 4.6, 5.4, CREMA, TINTA);
      ag(500, () => c.classList.add('escribe')); ag(5200, () => { c.classList.remove('escribe'); cara(c, 'frente', 1); });
    } },
  };

  // Acciones de reposo: caminar de lado a lado, sentarse, estirarse, bostezar, mirar por encima del hombro.
  const ACCIONES = {
    caminar: [6000, (c) => { const n = 40 + Math.round(Math.random() * 40); cara(c, 'perfil', -1); ag(300, () => desplaza(c, -n)); ag(300 + n * 24 + 500, () => { cara(c, 'perfil', 1); ag(300, () => desplaza(c, 0)); }); ag(300 + n * 48 + 1500, () => cara(c, 'frente', 1)); }],
    sentarse: [3600, (c) => { c.classList.add('sentada'); ag(600, () => reaccion('parpadeo', 240, c)); ag(1800, () => { mirar(1.2, 0, 700); }); ag(3000, () => c.classList.remove('sentada')); }],
    estirarse: [2000, (c) => { c.classList.add('r-estira'); }],
    bostezar: [2200, (c) => { c.classList.add('r-bosteza'); }],
    hombro: [3800, (c) => { cara(c, 'espalda', 1); ag(1300, () => cara(c, 'perfil', -1)); ag(2300, () => cara(c, 'frente', 1)); }],
  };
  function accion() {
    const nombres = Object.keys(ACCIONES), a = ACCIONES[nombres[Math.floor(Math.random() * nombres.length)]];
    reproducir(a[0], a[1]);
  }
  function iniciarEscenas() {
    const tic = () => {
      setTimeout(tic, azar(7000, 13000));
      const globoVisible = ctrl.globo && ctrl.globo.g.classList.contains('visible');
      if (!ctrl.esq || !activa() || globoVisible) return;
      if (ESC[ctrl.vista] && Date.now() - ctrl.ultEsc > azar(20000, 40000)) { ctrl.ultEsc = Date.now(); escena(ctrl.vista); }
      else if (Math.random() < .55) accion();
    };
    setTimeout(tic, 12000);
  }

  /* CSS de las escenas y los giros (se inyecta aquí para no depender de la hoja de estilos). */
  function inyectarCSS() {
    const A = 'html[data-mascota="anim"] ';
    const css = `
.mascota .vf, .mascota .vp, .mascota .vb { opacity: 0; }
.mascota[data-cara="frente"] .vf, .mascota[data-cara="perfil"] .vp, .mascota[data-cara="espalda"] .vb { opacity: 1; }
.mascota .gira { transform-box: view-box; transform-origin: 8px 5px; }
.mascota .boca { opacity: 0; }
.mascota .escena.sale { opacity: 0; transition: opacity .4s; }
.mascota.esquina { transition: opacity .4s, transform var(--tw, 1s) linear; }
.mascota.en-escena .acc { opacity: 0; transition: opacity .2s; }
.mascota .salta { transition: transform .4s ease-out; }
.mascota.sentada .salta { transform: translateY(1.5px) scale(1, .92); }
.mascota.sentada .patasA, .mascota.sentada .patasB, .mascota.sentada .pl1, .mascota.sentada .pl2 { opacity: 0; }
.mascota .pa, .mascota .pa2, .mascota .bI, .mascota .bD, .mascota .pl1, .mascota .pl2, .mascota .llave, .mascota .camx, .mascota .pag, .mascota .rob, .mascota .rob-caja, .mascota .boca, .mascota .brazoI, .mascota .brazoD { transform-box: fill-box; transform-origin: 50% 50%; }
${A}.mascota .escena.entra { animation: e-aparece .4s ease-out 1 both; }
${A}.mascota .ln { opacity: 0; animation: e-aparece .3s ease-out forwards; }
${A}.mascota .cursor { animation: e-parp .6s steps(2) infinite; }
${A}.mascota .bt { opacity: 0; animation: e-pulsa 1.4s ease-in-out infinite; }
${A}.mascota.camina .vp .pl1 { animation: e-paso .28s ease-in-out infinite alternate; }
${A}.mascota.camina .vp .pl2 { animation: e-paso .28s ease-in-out -.14s infinite alternate; }
${A}.mascota.camina .salta { animation: e-bob .28s ease-in-out infinite alternate; }
${A}.mascota.teclea .pa { animation: e-tec .22s ease-in-out infinite alternate; }
${A}.mascota.teclea .pa2 { animation: e-tec .22s ease-in-out -.11s infinite alternate; }
${A}.mascota.escribe .pa { animation: e-escribe .32s ease-in-out infinite alternate; }
${A}.mascota.pulsa .pa { animation: e-poke .55s ease-in-out infinite; }
${A}.mascota.escribeb .bD { animation: e-escb .3s ease-in-out infinite alternate; }
${A}.mascota.escribeb .bI { transform: translateY(-.4px); }
${A}.mascota.orbita-e .salta { animation: orbita 2.2s ease-in-out infinite; }
${A}.mascota .rob-caja { opacity: 0; animation: e-aparece .4s ease-out forwards; }
${A}.mascota .rob { animation: e-spin 1.8s ease-in-out infinite; }
${A}.mascota.ajusta .llave { animation: e-llave .5s ease-in-out infinite alternate; transform-origin: 90% 50%; }
${A}.mascota.ajusta .camx { animation: e-camt 1s ease-in-out infinite alternate; transform-origin: 80% 80%; }
${A}.mascota .pag { transform-origin: 0% 50%; animation: e-pag .7s ease-in-out 1 both; }
${A}.mascota.r-estira .salta { animation: e-estira 1.8s ease-in-out 1; }
${A}.mascota.r-estira .brazoI { animation: e-brI 1.8s ease-in-out 1; }
${A}.mascota.r-estira .brazoD { animation: e-brD 1.8s ease-in-out 1; }
${A}.mascota.r-bosteza .boca { animation: e-boca 2s ease-in-out 1; }
${A}.mascota.r-bosteza .ojos { animation: e-ojos 2s ease-in-out 1; }
${A}.mascota.r-bosteza .salta { animation: e-bost 2s ease-in-out 1; }
@keyframes e-aparece { from { opacity: 0; } to { opacity: 1; } }
@keyframes e-parp { 50% { opacity: 0; } }
@keyframes e-pulsa { 0%, 55%, 100% { opacity: 0; } 15%, 40% { opacity: 1; } }
@keyframes e-paso { from { transform: translateY(0); } to { transform: translateY(-1.1px); } }
@keyframes e-bob { from { transform: translateY(0); } to { transform: translateY(-.5px); } }
@keyframes e-tec { from { transform: translateY(1.5px); } to { transform: translateY(.3px); } }
@keyframes e-escribe { from { transform: translate(0, 0); } to { transform: translate(-.9px, -.9px) rotate(-3deg); } }
@keyframes e-poke { 0%, 100% { transform: translateX(0); } 40% { transform: translateX(1.4px); } }
@keyframes e-escb { from { transform: translate(-.3px, -2px) rotate(-10deg); } to { transform: translate(-1.2px, -2.8px) rotate(8deg); } }
@keyframes e-spin { 0%, 100% { transform: scaleX(1); } 50% { transform: scaleX(-1); } }
@keyframes e-llave { from { transform: rotate(-22deg); } to { transform: rotate(22deg); } }
@keyframes e-camt { from { transform: rotate(-5deg); } to { transform: rotate(5deg); } }
@keyframes e-pag { from { transform: scaleX(1); } to { transform: scaleX(-1); } }
@keyframes e-estira { 0%, 100% { transform: none; } 35%, 70% { transform: translateY(-.8px) scale(.92, 1.14); } }
@keyframes e-brI { 0%, 100% { transform: none; } 35%, 70% { transform: translate(.4px, -3px) rotate(-30deg); } }
@keyframes e-brD { 0%, 100% { transform: none; } 35%, 70% { transform: translate(-.4px, -3px) rotate(30deg); } }
@keyframes e-boca { 0%, 100% { opacity: 0; transform: scale(.6); } 30%, 70% { opacity: 1; transform: scale(1.1, 1.3); } }
@keyframes e-ojos { 0%, 100% { transform: scaleY(1); } 30%, 70% { transform: scaleY(.2); } }
@keyframes e-bost { 0%, 100% { transform: none; } 40%, 65% { transform: translateY(-.3px) scale(1.02, 1.07); } }
`;
    const st = document.createElement('style'); st.textContent = css; document.head.appendChild(st);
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
    conectarBotones(); iniciarVida(); inyectarCSS(); iniciarEscenas();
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
      cancelarTodo();
      reaccion('salto', 800);
      const col = { negro: TINTA, blanco: CREMA, no_seguro: '#C98A2E' }[cam.decision] || CUERPO;
      for (const e of ctrl.el) e.querySelectorAll('.ch').forEach((r) => { r.setAttribute('fill', col); r.setAttribute('stroke', cam.decision === 'blanco' ? TINTA : 'none'); r.setAttribute('stroke-width', .3); });
      reaccion('chispa', 900);
    }
    ctrl.idVisto = id;
    const mueve = !!robot.ocupado;
    if (mueve && !ctrl.ocupadoVisto && !falla && !duerme) { cancelarTodo(); mirar(-1.2, -.35, 2200); reaccion('saludo', 950); }
    ctrl.ocupadoVisto = mueve;
  }
  window.Mascotas = { iniciar, actualizar, consejos: CONSEJOS };
})();
