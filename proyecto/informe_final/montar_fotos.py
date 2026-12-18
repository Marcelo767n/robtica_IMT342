#!/usr/bin/env python3
"""Figura de la celda: robot y cinta, cámara cenital y lo que ve la cámara durante un agarre (con su balance de blancos)."""
from pathlib import Path

import numpy as np
from PIL import Image

P = Path(__file__).resolve().parent.parent
H = 900
a = Image.open(P / 'fotos/celda/celda_01_robot_y_cinta.jpeg').convert('RGB')
b = Image.open(P / 'fotos/celda/celda_03_robot_y_camara.jpeg').convert('RGB')
c = np.asarray(Image.open(P / 'salidas/vision/sesion_cw/apertura_cerrada.png').convert('RGB'), float)
c = Image.fromarray(np.clip(c * [1.136, 1., 1.603] * .85, 0, 255).astype(np.uint8))
a, b = a.crop((0, 100, 900, 1560)), b.crop((0, 0, 900, 1460))
ims = [i.resize((round(i.width * H / i.height), H), Image.LANCZOS) for i in (a, b, c)]
o = Image.new('RGB', (sum(i.width for i in ims) + 30, H), 'white')
x = 0
for i in ims:
    o.paste(i, (x, 0))
    x += i.width + 15
o.save(P / 'informe_final/figuras/celda.jpg', quality=88)
print([i.width for i in ims], o.size)
