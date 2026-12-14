/* Mascota pixel-art original (criaturita coral al estilo de Claude Code). SVG de rectángulos nítidos.
   Dos ejemplares discretos: el logo de la barra superior y uno en la esquina inferior derecha.
   Reposo casi quieto; las reacciones son breves (≤ 1 s) y de una sola vez. */
(function () {
  'use strict';
  const NS = 'http://www.w3.org/2000/svg';
  const CUERPO = '#D97757', LUZ = '#E58F6F', SOMBRA = '#B9573B', TINTA = '#141413';
  // Cuadrícula 16 × 11: cuerpo ancho (x 2–13, y 1–6), bracitos a los lados (y 3–4), cuatro patitas (y 7–8).
  const PIEZAS = {
    cuerpo: [[2, 1, 12, 1, LUZ], [2, 2, 12, 5, CUERPO], [2, 6, 12, 1, SOMBRA]],
    brazoI: [[0, 3, 2, 2, CUERPO]],
    brazoD: [[14, 3, 2, 2, CUERPO]],
    patasA: [[3, 7, 1, 2, SOMBRA], [10, 7, 1, 2, SOMBRA]],
    patasB: [[5, 7, 1, 2, SOMBRA], [12, 7, 1, 2, SOMBRA]],
    ojos: [[5, 2, 1, 3, TINTA], [10, 2, 1, 3, TINTA]],
    ojosX: [[4, 2, 1, 1], [6, 2, 1, 1], [5, 3, 1, 1], [4, 4, 1, 1], [6, 4, 1, 1], [9, 2, 1, 1], [11, 2, 1, 1], [10, 3, 1, 1], [9, 4, 1, 1], [11, 4, 1, 1]],
  };
  function rect(x, y, w, h, fill) {
    const r = document.createElementNS(NS, 'rect');
    r.setAttribute('x', x); r.setAttribute('y', y); r.setAttribute('width', w); r.setAttribute('height', h);
    if (fill) r.setAttribute('fill', fill);
    return r;
  }
  function grupo(padre, clase, piezas) {
    const g = document.createElementNS(NS, 'g'); g.setAttribute('class', clase);
    (piezas || []).forEach((p) => g.appendChild(rect(p[0], p[1], p[2], p[3], p[4])));
    padre.appendChild(g); return g;
  }
  function crear(clase) {
    const caja = document.createElement('span');
    caja.className = 'mascota ' + clase; caja.dataset.estado = 'reposo';
    const svg = document.createElementNS(NS, 'svg');
    svg.setAttribute('viewBox', '0 0 16 11'); svg.setAttribute('aria-hidden', 'true'); svg.setAttribute('focusable', 'false');
    const sombra = document.createElementNS(NS, 'ellipse');                       // sombra suave bajo las patas
    sombra.setAttribute('class', 'suelo'); sombra.setAttribute('cx', 8); sombra.setAttribute('cy', 9.7); sombra.setAttribute('rx', 6.2); sombra.setAttribute('ry', .7);
    svg.appendChild(sombra);
    const m = document.createElementNS(NS, 'g'); m.setAttribute('class', 'm'); svg.appendChild(m);
    grupo(m, 'patasA', PIEZAS.patasA); grupo(m, 'patasB', PIEZAS.patasB);
    grupo(m, 'brazoI', PIEZAS.brazoI); grupo(m, 'brazoD', PIEZAS.brazoD);
    grupo(m, 'cuerpo', PIEZAS.cuerpo);
    const ojos = grupo(m, 'ojos', PIEZAS.ojos);
    const x = grupo(m, 'ojos-x', PIEZAS.ojosX.map((p) => [p[0], p[1], p[2], p[3], TINTA]));
    ojos.setAttribute('data-parte', 'ojos'); x.setAttribute('data-parte', 'x');
    caja.appendChild(svg);
    const z = document.createElement('span'); z.className = 'zzz'; z.textContent = 'z'; caja.appendChild(z);
    return caja;
  }

  const ctrl = { el: [], idVisto: null, ocupadoVisto: false, base: 'reposo', hasta: new Map() };

  function iniciar(destinos) {
    // destinos: {logo: Element, pie: Element}
    for (const [clave, clase] of [['logo', 'logo'], ['pie', 'esquina']]) {
      const d = destinos && destinos[clave]; if (!d) continue;
      const e = crear(clase); d.appendChild(e); ctrl.el.push(e);
    }
  }
  // Reacción de una sola vez: se pone la clase, se quita sola y no se repite hasta el próximo evento.
  function reaccion(nombre, ms) {
    for (const e of ctrl.el) {
      e.classList.remove('r-' + nombre); void e.getBoundingClientRect();
      e.classList.add('r-' + nombre);
      clearTimeout(e._t && e._t[nombre]); e._t = e._t || {};
      e._t[nombre] = setTimeout(() => e.classList.remove('r-' + nombre), ms);
    }
  }
  function base(estado) {
    if (ctrl.base === estado) return;
    ctrl.base = estado;
    for (const e of ctrl.el) e.dataset.estado = estado;
  }
  function actualizar(est) {
    if (!ctrl.el.length) return;
    const celda = est.celda || {}, plc = est.plc || {}, cam = est.camara, robot = est.robot || {};
    const fase = celda.fase;
    const falla = ['falla', 'emergencia', 'sin_enlace'].includes(fase) || plc.enlace === false || !!(plc.senales && plc.senales.PLC_Emergencia === 1);
    const duerme = fase === 'deshabilitada';
    const estado = falla ? 'falla' : duerme ? 'duerme' : (cam && cam.pose && !cam.decision ? 'mira' : 'reposo');
    if (estado === 'falla' && ctrl.base !== 'falla') reaccion('temblor', 700);
    base(estado);
    const id = cam && cam.decision ? cam.id : null;
    if (id != null && id !== ctrl.idVisto && !falla) reaccion('salto', 800);
    ctrl.idVisto = id;
    const mueve = !!robot.ocupado;
    if (mueve && !ctrl.ocupadoVisto && !falla && !duerme) reaccion('saludo', 950);
    ctrl.ocupadoVisto = mueve;
  }
  window.Mascotas = { iniciar, actualizar };
})();
