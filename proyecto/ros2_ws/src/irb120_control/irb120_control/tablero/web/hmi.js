/* Vista «HMI»: réplica de SOLO LECTURA de las pantallas de la HMI del PLC con datos vivos del estado.
   Mismo contenido que la HMI (Principal, Proceso, Robot, Alarmas, Ajustes, Usuarios) con el sistema visual del tablero. */
(function () {
  'use strict';
  if (!window.Tablero) return;
  const T = window.Tablero, el = T.el, NS = 'http://www.w3.org/2000/svg';
  const svg24 = (d) => '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="' + d + '"/></svg>';
  const IC = {
    menu: svg24('M4 6h16M4 12h16M4 18h16'),
    principal: svg24('M3 11l9-7 9 7M5.5 9.5V20h13V9.5M10 20v-5h4v5'),
    proceso: svg24('M3 14h18M3 18h18M6 14V8h4v6M14 14V5h4v9'),
    robot: svg24('M6 20h6M9 20v-6l5-5M14 9l4 1M14 9V4M17 3.5l3 1.5'),
    alarmas: svg24('M12 3.5l9.5 16.5h-19zM12 10v4.5M12 17v.3'),
    ajustes: svg24('M4 7h10M18 7h2M4 17h2M10 17h10M16 4v6M8 14v6'),
    usuarios: svg24('M12 12a4 4 0 1 0 .01 0M4 20c.8-3.6 4-5.5 8-5.5s7.2 1.9 8 5.5'),
  };
  const PANTALLAS = [
    ['principal', 'Principal', 'Estado de la celda, marcha o paro, modo y resultado'],
    ['proceso', 'Proceso', 'Esquema de la mesa: cinta, cilindros, sensores y la caja'],
    ['robot', 'Robot', 'Señales RB_* y PLC_* entre el robot y el PLC'],
    ['alarmas', 'Alarmas', 'Fallas, emergencia y enlace perdido, con su historial'],
    ['ajustes', 'Ajustes', 'Tiempos de la secuencia (valores de la HMI, solo lectura)'],
    ['usuarios', 'Usuarios', 'Roles y permisos de operación'],
  ];
  const TIEMPOS = [['Centrar en CW', 500], ['Empuje de CW', 1500], ['Centrar en CZ', 500], ['Empuje de CZ', 1500], ['Parar en MA', 500],
    ['Empuje de CX', 1500], ['Retorno cilindro', 1000], ['Falla sin caja', 10000], ['Falla sin lectura', 15000], ['Falla sin retiro', 60000]];
  const FASE_TXT = { deshabilitada: 'Deshabilitada', espera_caja: 'Espera de caja', lectura: 'Lectura', resultado: 'Resultado enviado', borrado: 'Borrado del resultado',
    retiro: 'Retiro de la caja', emergencia: 'Emergencia', falla: 'Falla', sin_enlace: 'Sin enlace con el PLC' };
  const COLOR = { negro: '#141413', blanco: '#FAF9F5', no_seguro: '#C98A2E' };

  /* ---------- derivados del estado ---------- */
  function derivar(est) {
    const celda = (est && est.celda) || {}, plc = (est && est.plc) || {}, sen = plc.senales || {}, env = plc.enviado || {};
    const emergencia = sen.PLC_Emergencia === 1 || celda.fase === 'emergencia';
    const sinEnlace = plc.enlace === false || celda.fase === 'sin_enlace';
    const falla = celda.falla || (celda.fase === 'falla' ? (celda.detalle || 'falla de la celda') : null);
    const marcha = !!est && celda.habilitada !== false && !emergencia && !sinEnlace && !falla && celda.fase !== 'deshabilitada' && !!celda.fase;
    return { celda, plc, sen, env, emergencia, sinEnlace, falla, marcha, fuera: env.RB_FueraDeZona === 1 };
  }
  function alarmasActivas(d) {
    const a = [];
    if (d.emergencia) a.push(['emergencia', 'Emergencia del PLC activa (PLC_Emergencia = 1)']);
    if (d.sinEnlace) a.push(['sin_enlace', 'Sin enlace con el PLC' + (d.plc.error ? ': ' + d.plc.error : '')]);
    if (d.falla) a.push(['falla', 'Falla de la celda: ' + d.falla]);
    if (d.fuera) a.push(['fuera', 'Caja fuera de zona (RB_FueraDeZona = 1)']);
    return a;
  }
  /* historial de alarmas: se alimenta siempre, aunque la vista no esté abierta */
  const historial = []; const activasPorClave = new Map(); let contadorNo = 0;
  const f2 = (n) => String(n).padStart(2, '0');
  const hora = (t) => { const d = new Date(t * 1000); return f2(d.getHours()) + ':' + f2(d.getMinutes()) + ':' + f2(d.getSeconds()); };
  const fecha = (t) => { const d = new Date(t * 1000); return f2(d.getDate()) + '/' + f2(d.getMonth() + 1) + '/' + d.getFullYear(); };
  T.suscribir((est) => {
    const ahora = est.t || Date.now() / 1000, vivas = new Map(alarmasActivas(derivar(est)));
    for (const [k, txt] of vivas) {
      if (!activasPorClave.has(k)) { const r = { no: ++contadorNo, t: ahora, clave: k, texto: txt, activa: true, tFin: null }; activasPorClave.set(k, r); historial.unshift(r); if (historial.length > 60) historial.pop(); }
      else activasPorClave.get(k).texto = txt;
    }
    for (const [k, r] of [...activasPorClave]) if (!vivas.has(k)) { r.activa = false; r.tFin = ahora; activasPorClave.delete(k); }
    if (actual && actual.avisos) actual.avisos(vivas.size);
  });

  /* ---------- utilidades de interfaz ---------- */
  const lampara = (clase) => el('span', 'lampara' + (clase ? ' ' + clase : ''));
  function panel(titulo, nota) {
    const p = el('section', 'panel'); const t = el('div', 'panel-t', titulo); if (nota) t.appendChild(el('span', 'nota', nota)); p.appendChild(t); return p;
  }
  function filas(pares) {
    const dl = el('dl', 'hmi-filas'), refs = {};
    for (const [k, nombre] of pares) { const f = el('div'), dd = el('dd'); f.append(el('dt', '', nombre), dd); dl.appendChild(f); refs[k] = dd; }
    return { dl, refs };
  }
  function ponerLamparas(dd, clase, texto) { dd.replaceChildren(lampara(clase), document.createTextNode(texto)); }

  /* ---------- pantallas ---------- */
  const construir = {
    menu(irA) {
      const raiz = el('div', 'hmi-menu'), vivos = {};
      for (const [id, nombre, desc] of PANTALLAS) {
        const b = el('button'); b.type = 'button';
        const ic = el('span'); ic.style.display = 'contents'; ic.insertAdjacentHTML('afterbegin', IC[id]);
        const vivo = el('em', '', '—'); vivos[id] = vivo;
        b.append(ic.firstChild, el('b', '', nombre), vivo, el('span', '', desc));
        b.addEventListener('click', () => irA(id)); raiz.appendChild(b);
      }
      return { raiz, actualizar(est) {
        const d = derivar(est), n = alarmasActivas(d).length;
        vivos.principal.textContent = d.marcha ? 'MARCHA' : 'PARO'; vivos.proceso.textContent = FASE_TXT[d.celda.fase] || '—';
        vivos.robot.textContent = (est.robot && est.robot.ocupado) ? 'en movimiento' : 'quieto'; vivos.alarmas.textContent = n ? n + ' activa' + (n > 1 ? 's' : '') : 'sin alarmas';
        vivos.ajustes.textContent = TIEMPOS.length + ' tiempos'; vivos.usuarios.textContent = '3 roles';
      } };
    },
    principal() {
      const raiz = el('div', 'hmi-dos');
      const a = panel('Estado de la celda'), cab = el('div', 'hmi-estado'), lamp = lampara(), grande = el('div', 'grande', '—');
      cab.append(lamp, grande); const f = filas([['marcha', 'Marcha / paro'], ['modo', 'Modo'], ['detalle', 'Detalle'], ['plc', 'Enlace con el PLC'], ['hab', 'Celda habilitada']]);
      a.append(cab, f.dl);
      const b = panel('Resultado y producción'), g = el('div', 'hmi-estado'), chip = el('span', 'chip-color'), cifra = el('div', 'cifra', '—');
      g.append(cifra, chip);
      const nombres = [['negras', 'Cajas negras'], ['blancas', 'Cajas blancas'], ['no_seguras', 'No seguras'], ['retiros', 'Retiros completos']];
      const c = filas([['ultimo', 'Último resultado']].concat(nombres)); b.append(g, c.dl);
      b.appendChild(el('p', 'pie-nota', 'La HMI distingue «automático» y «forzado»; aquí «forzado» = PLC_ModoCiclico activo. Solo lectura.'));
      raiz.append(a, b);
      return { raiz, actualizar(est) {
        const d = derivar(est), k = d.celda.contadores || {};
        lamp.className = 'lampara ' + (d.marcha ? 'on' : (d.emergencia || d.falla || d.sinEnlace) ? 'rojo' : 'amarillo');
        grande.textContent = FASE_TXT[d.celda.fase] || 'Sin datos';
        ponerLamparas(f.refs.marcha, d.marcha ? 'on' : 'rojo', d.marcha ? 'MARCHA' : 'PARO');
        f.refs.modo.textContent = d.sen.PLC_ModoCiclico === 1 || d.celda.ciclico ? 'FORZADO (cíclico)' : 'AUTOMÁTICO';
        f.refs.detalle.textContent = d.falla || d.celda.detalle || '—';
        ponerLamparas(f.refs.plc, d.plc.enlace === true ? 'on' : d.plc.enlace === false ? 'rojo' : '', d.plc.enlace === true ? 'enlace ok' : d.plc.enlace === false ? 'sin enlace' : 'sin datos');
        f.refs.hab.textContent = d.celda.habilitada === false ? 'no' : d.celda.habilitada ? 'sí' : '—';
        const u = d.celda.ultimo_resultado; cifra.textContent = u ? u.replace('_', ' ') : '—'; cifra.style.fontSize = '30px';
        chip.className = 'chip-color ' + (u ? 'chip-' + u : ''); chip.textContent = u ? 'resultado' : '';
        c.refs.ultimo.textContent = u ? u.replace('_', ' ') : '—';
        for (const [n] of nombres) c.refs[n].textContent = k[n] != null ? k[n] : '—';
      } };
    },
    proceso() {
      const raiz = el('div'); const p = panel('Esquema de la mesa', 'vista en planta · ilustrativo');
      const s = document.createElementNS(NS, 'svg'); s.setAttribute('viewBox', '0 0 920 300'); s.setAttribute('class', 'proceso-svg'); s.setAttribute('role', 'img');
      s.setAttribute('aria-label', 'Esquema de la mesa: cinta, cilindros CW, CZ, CX, tope MA, sensores y robot');
      const X = { ent: 90, CW: 270, CZ: 450, MA: 630, CX: 770 };
      const mk = (tag, atr, padre) => { const e = document.createElementNS(NS, tag); for (const k in atr) e.setAttribute(k, atr[k]); (padre || s).appendChild(e); return e; };
      mk('rect', { class: 'banda', x: 30, y: 150, width: 800, height: 56, rx: 4 });
      mk('line', { class: 'banda-r', x1: 36, y1: 178, x2: 824, y2: 178 });
      const est = {};
      for (const [k, titulo, sub] of [['CW', 'CW', 'centrar · empuje'], ['CZ', 'CZ', 'centrar · empuje'], ['CX', 'CX', 'empuje de salida']]) {
        mk('rect', { class: 'estacion', x: X[k] - 46, y: 140, width: 92, height: 76, rx: 6, id: 'e-' + k }, s); est[k] = s.lastChild;
        mk('rect', { class: 'cil', x: X[k] - 18, y: 34, width: 36, height: 56, rx: 4 });
        const v = mk('g', { class: 'vastago' }); mk('rect', { x: X[k] - 5, y: 90, width: 10, height: 44 }, v); mk('rect', { x: X[k] - 18, y: 134, width: 36, height: 8, rx: 2 }, v); est[k + 'v'] = v;
        const t = mk('text', { class: 'rot', x: X[k], y: 24, 'text-anchor': 'middle' }); t.textContent = titulo;
        const u = mk('text', { x: X[k], y: 236, 'text-anchor': 'middle' }); u.textContent = sub;
      }
      mk('rect', { class: 'estacion', x: X.MA - 46, y: 140, width: 92, height: 76, rx: 6 }); est.MA = s.lastChild;
      const tope = mk('rect', { class: 'vastago', x: X.MA + 30, y: 208, width: 8, height: 30, rx: 2 }); est.tope = tope;
      const tm = mk('text', { class: 'rot', x: X.MA, y: 24, 'text-anchor': 'middle' }); tm.textContent = 'MA';
      const tu = mk('text', { x: X.MA, y: 258, 'text-anchor': 'middle' }); tu.textContent = 'parar (tope)';
      const te = mk('text', { x: 40, y: 236 }); te.textContent = 'entrada';
      est.sCW = mk('circle', { class: 'sensor', cx: X.CW - 30, cy: 128, r: 7 }); est.sMA = mk('circle', { class: 'sensor', cx: X.MA - 30, cy: 128, r: 7 });
      const l1 = mk('text', { x: X.CW - 30, y: 112, 'text-anchor': 'middle' }); l1.textContent = 'sensor';
      const l2 = mk('text', { x: X.MA - 30, y: 112, 'text-anchor': 'middle' }); l2.textContent = 'sensor';
      const rob = mk('g', { transform: 'translate(868 178)' }); mk('circle', { r: 20, fill: 'none', stroke: 'currentColor', 'stroke-width': 2, class: 'robot-ic', opacity: .5 }, rob);
      const brazo = mk('line', { class: 'robot-ic', x1: 0, y1: 0, x2: -18, y2: 0 }, rob); est.brazo = brazo;
      const tr = mk('text', { x: 868, y: 226, 'text-anchor': 'middle' }); tr.textContent = 'IRB 120';
      const caja = mk('g', { class: 'caja' }); mk('rect', { x: -24, y: 154, width: 48, height: 48, rx: 4, fill: '#9A978D' }, caja); est.caja = caja; est.cajaR = caja.firstChild;
      caja.style.transform = 'translateX(' + X.ent + 'px)'; caja.style.opacity = '0'; caja.style.transition = 'transform 1.2s cubic-bezier(.4,0,.2,1), opacity .3s';
      const ley = el('div', 'leyenda'); ley.append(el('span', '', 'Caja: posición deducida de la fase y de PLC_CajaEnLectura.'), el('span', '', 'Cilindros: salida durante su paso de la secuencia.'));
      p.append(s, ley); raiz.appendChild(p);
      p.appendChild(el('p', 'pie-nota', 'Esquema ilustrativo para seguir la secuencia: no representa sensores individuales de la mesa real.'));
      let xPrev = X.ent;
      return { raiz, actualizar(e) {
        const d = derivar(e), fase = d.celda.fase, cam = e.camara, pose = cam && cam.pose, enLectura = d.sen.PLC_CajaEnLectura === 1;
        let x = null;
        if (fase === 'retiro') x = X.MA; else if (fase === 'borrado') x = X.CZ; else if (fase === 'lectura' || fase === 'resultado' || enLectura) x = X.CW;
        else if (fase === 'espera_caja' && pose) x = X.ent;
        if (x === null) { est.caja.style.opacity = '0'; } else {
          if (x < xPrev) { est.caja.style.transition = 'none'; est.caja.style.transform = 'translateX(' + x + 'px)'; void est.caja.getBoundingClientRect(); est.caja.style.transition = 'transform 1.2s cubic-bezier(.4,0,.2,1), opacity .3s'; }
          else est.caja.style.transform = 'translateX(' + x + 'px)';
          est.caja.style.opacity = '1'; xPrev = x;
        }
        const col = (cam && cam.decision) || d.celda.ultimo_resultado; est.cajaR.setAttribute('fill', COLOR[col] || '#9A978D');
        const act = { CW: fase === 'lectura', CZ: fase === 'borrado', CX: fase === 'retiro' && !d.celda.espera_confirmacion, MA: fase === 'retiro' };
        for (const k of ['CW', 'CZ', 'CX']) { est[k].setAttribute('class', 'estacion' + (act[k] ? ' activa' : '')); est[k + 'v'].style.transform = act[k] ? 'translateY(34px)' : 'none'; est[k + 'v'].setAttribute('class', 'vastago' + (act[k] ? ' sale' : '')); }
        est.MA.setAttribute('class', 'estacion' + (act.MA ? ' activa' : '')); est.tope.style.transform = act.MA ? 'translateY(-26px)' : 'none'; est.tope.setAttribute('class', 'vastago' + (act.MA ? ' sale' : ''));
        est.sCW.setAttribute('class', 'sensor' + (enLectura ? ' on' : '')); est.sMA.setAttribute('class', 'sensor' + (fase === 'retiro' ? ' on' : ''));
        const q = e.robot && e.robot.q_deg; est.brazo.style.transform = 'rotate(' + (q ? -q[0] * 2 : 0) + 'deg)';
      } };
    },
    robot() {
      const raiz = el('div', 'hmi-dos');
      const a = panel('Robot → PLC (RB_*)', 'lo que el PLC recibió realmente'), la = el('ul', 'hmi-lamparas'); a.appendChild(la);
      const b = panel('PLC → Robot (PLC_*)'), lb = el('ul', 'hmi-lamparas'); b.appendChild(lb);
      const c = panel('Fase y pinza'), fc = filas([['codigo', 'fase_codigo'], ['etapa', 'Etapa del PLC'], ['pinza', 'Pinza (DO7)'], ['mov', 'Movimiento']]); c.appendChild(fc.dl);
      let hechas = false; const filaL = {}; 
      function construirLista(ul, nombres) { for (const n of nombres) { const li = el('li'), l = lampara(), v = el('span', 'valor', '—'); li.append(l, el('span', 'nombre', n), v); ul.appendChild(li); filaL[n] = { l, v }; } }
      raiz.append(a, b, c);
      return { raiz, actualizar(e) {
        const p = e.plc || {};
        if (!hechas && p.rb && p.rb.length) { construirLista(la, p.rb); construirLista(lb, p.plc_nombres); hechas = true; }
        const pend = new Set(p.pendientes || []);
        for (const n of p.rb || []) { const v = (p.enviado || {})[n], f = filaL[n]; f.l.className = 'lampara' + (v === 1 ? (n === 'RB_FueraDeZona' ? ' rojo' : ' on') : '') + (pend.has(n) ? ' amarillo' : ''); f.v.textContent = pend.has(n) ? 'pendiente → ' + (p.quiere || {})[n] : (v == null ? '—' : v); }
        for (const n of p.plc_nombres || []) { const v = (p.senales || {})[n], f = filaL[n]; f.l.className = 'lampara' + (v === 1 ? (n === 'PLC_Emergencia' ? ' rojo' : ' on') : ''); f.v.textContent = v == null ? '—' : v; }
        const env = p.enviado || {}, r = e.robot || {}, pz = r.pinza;
        fc.refs.codigo.textContent = env.fase_codigo != null ? env.fase_codigo : '—'; fc.refs.etapa.textContent = p.etapa != null ? p.etapa : '—';
        fc.refs.pinza.textContent = !pz ? '—' : ((pz.leida === 1 || (pz.leida == null && pz.pedida === 1)) ? 'cerrada' : 'abierta');
        fc.refs.mov.textContent = r.ocupado ? 'en movimiento' : 'quieto';
      } };
    },
    alarmas() {
      const raiz = el('div'); const p = panel('Alarmas', 'derivadas de falla, emergencia, fuera de zona y enlace'); raiz.appendChild(p);
      const tabla = el('table', 'tabla'), th = el('thead'), tr = el('tr'); ['No.', 'Hora', 'Fecha', 'Estado', 'Texto'].forEach((t) => tr.appendChild(el('th', '', t))); th.appendChild(tr);
      const cuerpo = el('tbody'); tabla.append(th, cuerpo);
      const vacio = el('div', 'vacio'); vacio.style.margin = '14px'; vacio.append(el('b', '', 'Sin alarmas'), el('p', '', 'La celda funciona con normalidad. Cuando haya una falla, una emergencia o se pierda el enlace con el PLC, aparecerá aquí con su hora.'));
      p.append(tabla, vacio);
      let firma = '';
      return { raiz, actualizar() {
        const f = historial.map((r) => r.no + r.activa + r.texto).join('|'); if (f === firma) return; firma = f;
        vacio.hidden = historial.length > 0; tabla.hidden = historial.length === 0; cuerpo.replaceChildren();
        for (const r of historial) {
          const row = el('tr'), est = el('td'); est.appendChild(el('span', 'estado-alarma ' + (r.activa ? 'activa' : 'resuelta'), r.activa ? 'Activa' : 'Resuelta ' + hora(r.tFin)));
          row.append(el('td', 't', r.no), el('td', 't', hora(r.t)), el('td', 't', fecha(r.t)), est, el('td', '', r.texto)); cuerpo.appendChild(row);
        }
      }, avisos(n) { return n; } };
    },
    ajustes() {
      const raiz = el('div'); const p = panel('Tiempos de la secuencia', 'valores de la HMI del 8/12, solo lectura');
      const tabla = el('table', 'tabla tabla-ajustes'), cu = el('tbody');
      for (const [n, v] of TIEMPOS) { const tr = el('tr'); tr.append(el('td', '', n), el('td', 'valor', v.toLocaleString('es')), el('td', 'unidad', 'ms')); cu.appendChild(tr); }
      tabla.appendChild(cu); p.append(tabla, el('p', 'pie-nota', 'Estos tiempos son los registrados en la HMI del PLC; el tablero no los puede cambiar ni los lee en vivo.'));
      raiz.appendChild(p); return { raiz, actualizar() {} };
    },
    usuarios() {
      const raiz = el('div'); const p = panel('Roles y permisos', 'sin cuentas ni contraseñas');
      const P = [['Ver las pantallas de proceso', 1, 1, 1], ['Reconocer alarmas', 1, 1, 1], ['Marcha y paro de la celda', 1, 1, 1], ['Modificar tiempos de la secuencia', 0, 1, 1], ['Gestionar usuarios y roles', 0, 0, 1]];
      const tabla = el('table', 'tabla'), th = el('thead'), tr = el('tr'); ['Permiso', 'Operador', 'Supervisor', 'Administrador'].forEach((t, i) => { const h = el('th', i ? 'perm' : '', t); tr.appendChild(h); });
      th.appendChild(tr); const cu = el('tbody');
      for (const [n, ...v] of P) { const r = el('tr'); r.appendChild(el('td', '', n)); v.forEach((x) => r.appendChild(el('td', 'perm ' + (x ? 'si' : 'no'), x ? '✓' : '—'))); cu.appendChild(r); }
      tabla.append(th, cu); p.append(tabla, el('p', 'pie-nota', 'Matriz de referencia por rol; confirmar los permisos exactos contra la HMI. Este tablero es de solo lectura y no tiene inicio de sesión.'));
      raiz.appendChild(p); return { raiz, actualizar() {} };
    },
  };

  /* ---------- vista ---------- */
  let actual = null;
  const vista = { id: 'hmi', titulo: 'HMI', icono: svg24('M3 5h18v11H3zM8 20h8M12 16v4M7 12l3-3 2.5 2L17 8'),
    montar(cont) {
      const raiz = el('div', 'hmi'); cont.appendChild(raiz);
      const nav = el('nav', 'hmi-nav'); nav.setAttribute('aria-label', 'Pantallas de la HMI'); nav.append(el('h2', '', 'HMI del PLC'), el('p', 'nota', 'Réplica de solo lectura'));
      const pantalla = el('div', 'hmi-pantalla'); raiz.append(nav, pantalla);
      const botones = {}, hechas = {}; let idActual = 'menu';
      const todos = [['menu', 'Menú']].concat(PANTALLAS.map((x) => [x[0], x[1]]));
      let insignia = null;
      function irA(id) {
        idActual = id;
        for (const k in botones) { if (k === id) botones[k].setAttribute('aria-current', 'true'); else botones[k].removeAttribute('aria-current'); }
        if (!hechas[id]) hechas[id] = construir[id](irA);
        const cab = el('div', 'hmi-cab'); cab.append(el('h2', '', id === 'menu' ? 'Menú' : todos.find((x) => x[0] === id)[1]), el('span', 'sello', 'Solo lectura'));
        const desc = id === 'menu' ? 'Elige una pantalla' : PANTALLAS.find((x) => x[0] === id)[2]; cab.appendChild(el('p', '', desc));
        pantalla.replaceChildren(cab, hechas[id].raiz); actual = hechas[id]; if (id === 'alarmas') actual.avisos = (n) => ponerInsignia(n);
        if (T.estado) hechas[id].actualizar(T.estado);
      }
      function ponerInsignia(n) { if (!insignia) return; insignia.hidden = !n; insignia.textContent = n; }
      for (const [id, nombre] of todos) {
        const b = el('button'); b.type = 'button'; b.insertAdjacentHTML('afterbegin', id === 'menu' ? IC.menu : IC[id]); b.appendChild(el('span', '', nombre));
        if (id === 'alarmas') { insignia = el('span', 'ins', '0'); insignia.hidden = true; b.appendChild(insignia); }
        b.addEventListener('click', () => irA(id)); nav.appendChild(b); botones[id] = b;
      }
      vista._act = (est) => { if (hechas[idActual]) hechas[idActual].actualizar(est); ponerInsignia(activasPorClave.size); };
      irA('menu');
    },
    actualizar(est) { if (vista._act) vista._act(est); },
  };
  T.registrarVista(vista);
})();
