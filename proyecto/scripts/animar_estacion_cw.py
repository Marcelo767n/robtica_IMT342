"""Genera el esquema animado de montaje en CW. Requiere Pillow, fuentes Inter y ffmpeg."""
import argparse
import math
import subprocess
from functools import lru_cache
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 1440, 810, 15
FONDO = '#102327'
PANEL = '#173237'
BORDE = '#345356'
BLANCO = '#f3f5e9'
TENUE = '#b6c9c5'
VERDE = '#68e2b0'
AMBAR = '#ffd080'
AZUL = '#8ccfe6'
NARANJA = '#ec9e77'

# Puntos de la figura 1 del enunciado. Las coordenadas son del dibujo, sin escala física.
ENTRADA, CW, SOBRE_CW, CZ, REINGRESO, MA = (170, 462), (720, 462), (720, 320), (491, 320), (491, 462), (170, 320)

ESCENAS = [
    (6, 'Montaje', 'Cámara fija sobre el punto de lectura', 'Orientar el objetivo hacia la tapa de la caja detenida frente a CW.'),
    (5, 'Posicionamiento', 'La caja llega al extremo B', 'P6 inicia el temporizador. La cinta 2 se detiene antes de pedir la lectura.'),
    (4, 'Lectura', 'Una solicitud, varios fotogramas', 'La región de lectura debe incluir toda la tapa en las paradas habituales.'),
    (5, 'Negra', 'El robot retira la caja negra', 'En modo normal, el ABB confirma el retiro. La cámara permanece fija.'),
    (7, 'No segura', 'CW y CZ devuelven la caja para otra lectura', 'Con el brazo fuera de zona, CW transfiere a cinta 3. CZ devuelve a cinta 2.'),
    (7, 'Blanca', 'La caja blanca llega al punto de retiro', 'CW transfiere a cinta 3. Las cintas 3 y 1 conducen la caja hasta MA.'),
    (5, 'Modo cíclico', 'CX devuelve la caja al inicio', 'En el recorrido blanco cíclico, CX devuelve la caja a cinta 2 y el ciclo se repite.'),
    (6, 'Instalación', 'Comprobar la vista y el despeje en la mesa', 'Fijar altura y lateral del soporte después de medir encuadre, reflejos y barrido del brazo.'),
]


@lru_cache(maxsize=64)
def fuente(tam, negrita=False):
    nombre = 'Bold' if negrita else 'Regular'
    ruta = Path(f'/usr/share/fonts/opentype/inter/Inter-{nombre}.otf')
    if not ruta.exists():
        ruta = Path('/usr/share/fonts/truetype/dejavu') / ('DejaVuSans-Bold.ttf' if negrita else 'DejaVuSans.ttf')
    return ImageFont.truetype(str(ruta), tam)


def texto(d, x, y, s, tam=20, color=BLANCO, bold=False, anchor='la'):
    d.text((x, y), s, font=fuente(tam, bold), fill=color, anchor=anchor)


def caja(d, xy, relleno, borde=None, radio=14, ancho=2):
    d.rounded_rectangle(xy, radius=radio, fill=relleno, outline=borde, width=ancho)


def flecha(d, a, b, color=TENUE, ancho=3, punta=9):
    d.line([a, b], fill=color, width=ancho)
    ang = math.atan2(b[1]-a[1], b[0]-a[0])
    d.polygon([b, *(tuple(b[i] - punta*f(ang+delta) for i, f in enumerate((math.cos, math.sin)))
                       for delta in (-0.52, 0.52))], fill=color)


def trayecto(puntos, u):
    largos = [math.dist(a, b) for a, b in zip(puntos, puntos[1:])]
    dist = max(0, min(1, u)) * sum(largos)
    for a, b, largo in zip(puntos, puntos[1:], largos):
        if dist <= largo:
            return tuple(round(x+(y-x)*dist/largo) for x, y in zip(a,b))
        dist -= largo
    return puntos[-1]


def cinta(d, rect, rotulo, derecha):
    x,y,X,Y = rect
    caja(d, rect, '#29474a', '#648285', 18)
    for xx in range(x+17, X-12, 22):
        d.line((xx,y+7,xx,Y-7), fill='#365457', width=2)
    texto(d,x+72,y-31,rotulo,17,TENUE,True)
    for xx in range(x+38, X-32, 84):
        a,b=(xx-10,(y+Y)//2),(xx+10,(y+Y)//2)
        flecha(d, a if derecha else b, b if derecha else a, '#799697', 2, 8)


def sensor(d,x,y,n):
    d.ellipse((x-4,y-4,x+4,y+4),fill=AZUL)
    texto(d,x,y+9,n,14,AZUL,False,'ma')


def pieza(d,p,tipo):
    x,y=p
    colores={'negra':'#242a2d','blanca':'#e9ecdf','incierta':'#929799'}
    caja(d,(x-23,y-16,x+23,y+16),colores[tipo],BLANCO,5)
    d.line((x-13,y-10,x+12,y-10),fill='#afb9b4',width=2)


def camara_frontal(d,x,y,k=1):
    caja(d,(x-21*k,y-16*k,x+21*k,y+9*k),'#253f43',VERDE,4)
    caja(d,(x-11*k,y+9*k,x+11*k,y+17*k),'#264b46',VERDE,3)


def dibujar(ind, u, tiempo):
    dur, nombre, titulo, detalle = ESCENAS[ind]
    im=Image.new('RGB',(W,H),FONDO)
    d=ImageDraw.Draw(im)
    texto(d,48,27,'IMT–343   /   VISIÓN ARTIFICIAL',18,VERDE,True)
    texto(d,46,56,'Estación de lectura de cajas',44,BLANCO,True)
    texto(d,1390,68,'Figura 1 del enunciado  ·  esquema sin escala',18,TENUE,False,'ra')
    caja(d,(44,133,945,600),PANEL,BORDE)
    texto(d,70,151,'Vista superior de la mesa',25,BLANCO,True)
    texto(d,69,210,'Extremo A',17,TENUE)
    texto(d,900,210,'Extremo B',17,TENUE,False,'ra')
    cinta(d,(140,290,475,350),'Cinta 1 · MA',False)
    cinta(d,(502,290,757,350),'Cinta 3 · MC',False)
    cinta(d,(140,432,757,492),'Cinta 2 · MB',True)
    # Cilindros y paso entre los carriles
    for x,y,label,dy in [(170,259,'CX',35),(491,261,'CZ',30),(720,514,'CW',-22)]:
        caja(d,(x-18,y-12,x+18,y+12),'#294e5a',AZUL,4)
        texto(d,x,y,label,14,AZUL,True,'mm')
        d.line((x,y+(12 if dy>0 else -12),x,y+dy),fill=AZUL,width=2)
    for x,y,n in [(208,352,'P1'),(417,352,'P2'),(594,352,'P3'),(435,496,'P4'),(584,496,'P5'),(651,496,'P6')]:
        sensor(d,x,y,n)
    for x,dy in [(170,1),(491,1),(720,-1)]:
        a,b=(x,368),(x,420)
        flecha(d,a if dy==1 else b,b if dy==1 else a,AZUL,3,10)
    # Zona que ve la cámara; el soporte se identifica en la vista lateral.
    caja(d,(668,422,768,502),None,VERDE,6,3)
    d.line([(765,421),(779,405),(819,405)],fill=VERDE,width=2)
    texto(d,785,377,'Encuadre',16,VERDE,True)
    # Ubicación del robot como en el plano. Gesto de retiro ilustrativo.
    base=(865,458)
    punta=(798,442)
    if ind==3:
        avance=min(1,u*4) if u<0.4 else max(0,1-(u-.4)*2.6)
        punta=trayecto([(798,442),CW],avance)
    codo=(831,414)
    d.ellipse((base[0]-24,base[1]-12,base[0]+24,base[1]+12),fill='#815b48')
    d.line([base,codo,punta],fill=NARANJA,width=10)
    for x,y in [base,codo]:
        d.ellipse((x-8,y-8,x+8,y+8),fill='#af7156',outline=NARANJA,width=2)
    texto(d,858,489,'ABB',17,NARANJA,True,'ma')
    p,tipo=CW,'blanca'
    if ind==1: p=trayecto([ENTRADA,CW],min(1,u*1.25))
    if ind in (2,3): tipo='negra'
    if ind==3 and u>.4: p=punta
    if ind==4: p,tipo=trayecto([CW,SOBRE_CW,CZ,REINGRESO,CW],(u-.1)/.83),'incierta'
    if ind==5: p=trayecto([CW,SOBRE_CW,MA],(u-.1)/.78)
    if ind==6: p=trayecto([MA,ENTRADA,CW],(u-.1)/.8)
    if ind!=3 or u<.91: pieza(d,p,tipo)
    texto(d,70,552,'●  Sensores',16,AZUL)
    texto(d,232,552,'▢  Campo de cámara',16,VERDE)
    texto(d,491,552,'ABB a la derecha de la lectura',16,TENUE)
    caja(d,(960,133,1396,600),PANEL,BORDE)
    texto(d,989,151,'Montaje propuesto',25,BLANCO,True)
    texto(d,989,192,'Vista lateral en CW',17,TENUE)
    # Elevación del soporte y cono óptico, representados con planos separados.
    d.polygon([(1193,312),(1097,438),(1290,438)],fill='#20473f')
    d.line([(1193,312),(1097,438)],fill=VERDE,width=2)
    d.line([(1193,312),(1290,438)],fill=VERDE,width=2)
    d.line([(1020,465),(1020,242),(1193,242),(1193,267)],fill='#8ea5a4',width=7)
    camara_frontal(d,1193,286,1.3)
    texto(d,1232,273,'Fija',16,VERDE,True)
    d.line((1072,453,1330,453),fill='#8aa0a0',width=8)
    caja(d,(1157,421,1229,448),'#e1e6d8',BLANCO,4)
    texto(d,1000,481,'Soporte lateral independiente',17,TENUE)
    texto(d,990,524,'Eje óptico hacia la tapa.',19,VERDE,True)
    texto(d,990,552,'Verificar el volumen barrido del ABB.',16,TENUE)
    texto(d,49,621,f'{ind+1:02d} / 08    {nombre.upper()}',17,VERDE,True)
    texto(d,47,650,titulo,34,BLANCO,True)
    texto(d,49,702,detalle,22,TENUE)
    largo=1344/sum(s[0] for s in ESCENAS)
    x=48
    for j, (secs,*_) in enumerate(ESCENAS):
        x2=x+secs*largo
        caja(d,(x,762,x2-4,767),BORDE,None,2)
        if j<ind or j==ind and u>.02:
            caja(d,(x,762,x2-4 if j<ind else x+(x2-x-4)*u,767),VERDE,None,2)
        x=x2
    return im


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('video',type=Path)
    args=parser.parse_args()
    args.video.parent.mkdir(parents=True, exist_ok=True)
    cmd=['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24',
         '-s',f'{W}x{H}','-r',str(FPS),'-i','-','-an','-c:v','libx264','-threads','2',
         '-preset','veryfast','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',str(args.video)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as ff:
        tiempo=0
        for i,(dur,*_) in enumerate(ESCENAS):
            for f in range(dur*FPS):
                im=dibujar(i,f/(dur*FPS-1),tiempo)
                ff.stdin.write(im.tobytes())
                tiempo+=1/FPS
        ff.stdin.close()
        if ff.wait():
            raise SystemExit('ffmpeg no pudo terminar el video')


if __name__=='__main__':
    main()
