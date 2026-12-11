"""Vista web en vivo del detector CW: video anotado, panel de medidas, recuadro y área de referencia."""
from collections import deque
import os
from pathlib import Path
import shutil
import time

import cv2
import numpy as np
import yaml

from .detector_cw import DetectorCW, ParametrosCW, VotoCW
from .encuadre import Sesion, servir

NOMBRE_RECUADRO = 'recuadro_cw.yaml'
MUESTRAS_AREA = 25
COLORES = {'negro': ((20, 20, 20), (255, 255, 255)), 'blanco': ((255, 255, 255), (20, 20, 20)),
           'no_seguro': ((0, 140, 255), (0, 0, 0)), 'parcial': ((0, 220, 255), (0, 0, 0)),
           'nada': ((170, 170, 170), (0, 0, 0))}


# --- Archivo del recuadro ---------------------------------------------------

def leer_recuadro(base):
    ruta = Path(base) / NOMBRE_RECUADRO
    if not ruta.is_file():
        return {}
    datos = yaml.safe_load(ruta.read_text(encoding='utf-8')) or {}
    if not isinstance(datos, dict):
        raise ValueError(f'{ruta} debe ser un mapa YAML')
    return datos


def guardar_recuadro(base, cambios):
    """Mezcla `cambios` en recuadro_cw.yaml (escritura atómica; el anterior queda como .bak)."""
    ruta = Path(base) / NOMBRE_RECUADRO
    datos = leer_recuadro(base)
    datos.update(cambios, fecha=time.strftime('%Y-%m-%dT%H:%M:%S'))
    if ruta.exists():
        shutil.copy2(ruta, ruta.with_name(NOMBRE_RECUADRO + '.bak'))
    tmp = ruta.with_name(NOMBRE_RECUADRO + '.tmp')
    tmp.write_text(yaml.safe_dump(datos, allow_unicode=True, default_flow_style=None), encoding='utf-8')
    os.replace(tmp, ruta)
    return ruta


def parametros_con_recuadro(perfil, base, balance=None):
    r = leer_recuadro(base)
    p = ParametrosCW.desde_perfil(perfil, r.get('poligono_px'))
    extra = {k: r[k] for k in ('area_min_px', 'area_max_px') if k in r}
    if balance is not None:
        extra['balance_bgr'] = list(balance)
    return p.con(**extra) if extra else p


# --- Fuentes de archivo ------------------------------------------------------

class FuenteArchivo:
    """Reproduce un video o una carpeta de PNG en bucle al fps del perfil (misma interfaz que la cámara)."""

    def __init__(self, ruta, fps, rafaga=False):
        self.ruta, self.paso, self.indice, self.proximo = Path(ruta), 1. / fps, 0, None
        self.efectivos, self.cap, self.archivos = {}, None, None
        if rafaga:
            self.archivos = sorted(self.ruta.glob('*.png'))
            if not self.archivos:
                raise ValueError(f'no hay PNG en {self.ruta}')
        elif not self.ruta.is_file():
            raise ValueError(f'no existe el video {self.ruta}')

    def siguiente(self):
        ahora = time.monotonic()
        if self.proximo is not None and self.proximo > ahora:
            time.sleep(self.proximo - ahora)
        self.proximo = max(ahora, self.proximo or ahora) + self.paso
        if self.archivos is not None:
            img = cv2.imread(str(self.archivos[self.indice % len(self.archivos)]), cv2.IMREAD_COLOR)
            self.indice += 1
        else:
            if self.cap is None:
                self.cap = cv2.VideoCapture(str(self.ruta))
            ok, img = self.cap.read()
            if not ok:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, img = self.cap.read()
            img = img if ok else None
        if img is None:
            raise RuntimeError(f'no se pudo leer un cuadro de {self.ruta}')
        return img

    def cerrar(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


# --- Anotación y sesión -------------------------------------------------------

def anotar(bgr, pol, res, estado):
    v = bgr.copy()
    if pol is not None:
        cv2.polylines(v, [np.rint(np.array(pol)).astype(np.int32)], True, (200, 120, 0), 2)
    if res is not None:
        if res.contorno is not None:
            cv2.drawContours(v, [res.contorno], -1, (0, 255, 0), 1)
            cv2.drawContours(v, [np.rint(cv2.boxPoints(res.rect)).astype(np.int32)], -1, (255, 0, 255), 1)
        if res.centro is not None:
            cv2.drawMarker(v, tuple(int(round(c)) for c in res.centro), (0, 0, 255), cv2.MARKER_CROSS, 14, 2)
    clase = estado.get('decision') or (res.clase if res else 'nada')
    texto = clase.upper() if pol is not None else 'DIBUJA EL RECUADRO'
    fg, bg = COLORES.get(clase, COLORES['nada'])
    esc = max(0.8, v.shape[1] / 640 * 1.2)
    pos = (10, int(36 * esc))
    cv2.putText(v, texto, pos, cv2.FONT_HERSHEY_SIMPLEX, esc, bg, 6, cv2.LINE_AA)
    cv2.putText(v, texto, pos, cv2.FONT_HERSHEY_SIMPLEX, esc, fg, 2, cv2.LINE_AA)
    return v


class SesionCW(Sesion):
    def __init__(self, fuente, params, base):
        super().__init__(fuente, {}, base)
        self.params, self.base = params, Path(base)
        self.detector, self.voto = DetectorCW(params), VotoCW(params)
        self.pagina = PAGINA_CW
        self.res, self.info, self.ms, self.areas, self.dim, self.error_poligono = None, {}, 0., None, None, None

    def _aplicar(self, params):
        with self.cond:
            self.params, self.detector, self.voto = params, DetectorCW(params), VotoCW(params)
            self.res, self.info = None, {}

    def bucle(self):
        tiempos = deque(maxlen=30)
        try:
            while not self.parar.is_set():
                crudo = self.camara.siguiente()
                tiempos.append(time.monotonic())
                res, info, ms, err = None, {}, 0., None
                with self.cond:
                    det, voto = self.detector, self.voto
                if det.pol is None:
                    err = 'Sin recuadro: pulsa «Dibujar recuadro» y haz 4 clics'
                else:
                    t0 = time.perf_counter()
                    try:
                        res = det.procesar(crudo)
                        ms = (time.perf_counter() - t0) * 1e3
                        info = voto.actualizar(res)
                    except ValueError as exc:
                        err = str(exc)
                ok, jpg = cv2.imencode('.jpg', anotar(crudo, self.params.poligono_px, res, info), [cv2.IMWRITE_JPEG_QUALITY, 80])
                with self.cond:
                    if det is self.detector:
                        self.res, self.info, self.ms, self.error_poligono = res, info, ms, err
                        self._muestrear(res)
                    self.crudo, self.dim = crudo, crudo.shape[1::-1]
                    self.fps = (len(tiempos) - 1) / (tiempos[-1] - tiempos[0]) if len(tiempos) > 1 else 0.
                    if ok:
                        self.jpeg = jpg.tobytes()
                    self.numero += 1
                    self.cond.notify_all()
        except Exception as exc:
            self.error = exc
        finally:
            self.parar.set()
            with self.cond:
                self.cond.notify_all()

    def _muestrear(self, res):
        if self.areas is None or res is None or res.clase not in ('negro', 'blanco'):
            return
        self.areas.append(res.area_px)
        if len(self.areas) >= MUESTRAS_AREA:
            a = float(np.median(self.areas))
            self.areas = None
            try:
                params = self.params.con(area_min_px=round(0.6 * a), area_max_px=round(1.6 * a))
                guardar_recuadro(self.base, {'area_referencia_px': round(a), 'area_min_px': params.area_min_px,
                                             'area_max_px': params.area_max_px})
                self.params, self.detector, self.voto = params, DetectorCW(params), VotoCW(params)
                self._msg(f'Área de referencia {a:.0f} px: area_min {params.area_min_px}, area_max {params.area_max_px}')
            except (ValueError, OSError) as exc:
                self._msg(f'No se guardó el área: {exc}')

    def manejar(self, ruta, q):
        if ruta == '/recuadro':
            v = [float(x) for x in q['p'][0].split(',')]
            pts = [[v[i], v[i + 1]] for i in range(0, len(v), 2)]
            try:
                if self.dim is not None and any(not (0 <= x < self.dim[0] and 0 <= y < self.dim[1]) for x, y in pts):
                    raise ValueError('hay puntos fuera de la imagen')
                params = self.params.con(poligono_px=[[round(x), round(y)] for x, y in pts])
                guardar_recuadro(self.base, {'poligono_px': params.poligono_px})
            except (ValueError, OSError) as exc:
                return self._msg(f'No se guardó el recuadro: {exc}')
            self._aplicar(params)
            return self._msg(f'Recuadro guardado en {self.base / NOMBRE_RECUADRO}')
        if ruta == '/area_ref':
            with self.cond:
                self.areas = [] if self.areas is None else None
                return self._msg('Midiendo el área de referencia...' if self.areas is not None else 'Medición cancelada')
        return None

    def estado(self):
        with self.cond:
            r, i = self.res, self.info
            return {'clase': r.clase if r else None, 'motivo': r.motivo if r else None,
                    'area_px': r.area_px if r else None, 'relleno': round(r.relleno, 3) if r else None,
                    'L': None if not r or r.L_mediana is None else round(r.L_mediana, 1),
                    'croma': None if not r or r.croma_mediana is None else round(r.croma_mediana, 1),
                    'decision': i.get('decision'), 'id': i.get('id'), 'detenido': i.get('detenido'),
                    'posicion': i.get('posicion'), 'fps': round(self.fps, 1), 'ms': round(self.ms, 2),
                    'poligono': self.params.poligono_px, 'area_min': self.params.area_min_px,
                    'area_max': self.params.area_max_px, 'error': self.error_poligono,
                    'midiendo': None if self.areas is None else len(self.areas),
                    'mensaje': self.mensaje, 'activo': not self.parar.is_set()}


PAGINA_CW = """<!doctype html><html lang="es"><meta charset="utf-8"><title>Detector CW</title>
<style>body{font:14px sans-serif;background:#222;color:#eee;margin:8px}#v{position:relative;display:inline-block}
#img{display:block;max-width:100%}#cv{position:absolute;left:0;top:0;pointer-events:none}
button{margin:2px;padding:6px 10px}pre{background:#111;padding:8px;min-height:12em;font-size:16px}</style>
<h3>Detector CW (negro / blanco)</h3>
<div id="v"><img id="img" src="/flujo" draggable="false"><canvas id="cv"></canvas></div><div>
<button onclick="dib()">Dibujar recuadro</button><button onclick="a('/area_ref')">Área de referencia</button>
<button onclick="a('/salir')">Salir (q)</button></div><pre id="t"></pre>
<script>
const im=document.getElementById('img'),cv=document.getElementById('cv'),t=document.getElementById('t');
let pts=null;
function a(u){return fetch(u,{method:'POST'}).then(r=>r.text());}
function dib(){pts=[];im.style.cursor='crosshair';pintar();}
function pintar(){cv.width=im.clientWidth;cv.height=im.clientHeight;const c=cv.getContext('2d'),k=im.clientWidth/im.naturalWidth;
 c.fillStyle='#3f6';(pts||[]).forEach(p=>{c.beginPath();c.arc(p[0]*k,p[1]*k,5,0,7);c.fill();});}
im.addEventListener('click',e=>{if(!pts)return;const r=im.getBoundingClientRect(),k=im.naturalWidth/r.width;
 pts.push([Math.round((e.clientX-r.left)*k),Math.round((e.clientY-r.top)*k)]);pintar();
 if(pts.length==4){const u='/recuadro?p='+pts.map(p=>p.join(',')).join(',');pts=null;im.style.cursor='';a(u).then(pintar);}});
document.addEventListener('keydown',e=>{if(e.key=='q'||e.key=='Escape')a('/salir');});
function f(v,d){return v===null||v===undefined?'-':(typeof v=='number'?v.toFixed(d):v);}
setInterval(()=>fetch('/estado').then(r=>r.json()).then(s=>{
 t.textContent='clase '+f(s.clase)+'  decisión '+f(s.decision)+'  id '+f(s.id)+'\\nárea '+f(s.area_px)+' px  relleno '+f(s.relleno,2)+
 '  L* '+f(s.L,1)+'  croma '+f(s.croma,1)+'\\nmotivo '+f(s.motivo)+'  detenido '+f(s.detenido)+'  posición '+
 (s.posicion?s.posicion.map(v=>v.toFixed(1)).join(', '):'-')+'\\nfps '+s.fps+'  cómputo '+s.ms+' ms  área '+s.area_min+'..'+s.area_max+
 (s.midiendo!==null?'\\nmidiendo área: '+s.midiendo+'/25':'')+(s.error?'\\n'+s.error:'')+'\\n'+s.mensaje+(s.activo?'':'\\n[sesión terminada]');
 }).catch(()=>{}),400);
</script></html>"""


def vista_cw(args):
    from .camara import CamaraV4L2
    from .perfil import cargar
    perfil, base = cargar(args.perfil)
    captura = dict(perfil['captura'])
    if args.video and args.rafaga:
        raise ValueError('usa --video o --rafaga, no ambos')
    if args.balance and not (args.video or args.rafaga):
        raise ValueError('--balance solo se usa con --video o --rafaga')
    params = parametros_con_recuadro(perfil, base, args.balance)
    if args.video or args.rafaga:
        fuente = FuenteArchivo(args.video or args.rafaga, captura['fps'], rafaga=bool(args.rafaga))
    elif captura['origen'] == 'v4l2':
        fuente = CamaraV4L2(captura)
    else:
        raise ValueError('el perfil no es v4l2: usa --video o --rafaga')
    res = captura.get('resolucion_px')
    if params.poligono_px and res and any(not (0 <= x < res[0] and 0 <= y < res[1]) for x, y in params.poligono_px):
        print(f'Aviso: el polígono sale de la imagen {res[0]}x{res[1]}; vuelve a dibujar el recuadro')
    servir(SesionCW(fuente, params, base), args.puerto)
    return 0
