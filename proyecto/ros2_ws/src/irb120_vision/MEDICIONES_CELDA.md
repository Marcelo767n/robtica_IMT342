# Mediciones y decisiones de la celda para visión

Registro con fecha de lo medido y de lo decidido. Lo que no se midió queda como **PENDIENTE**.
Las cifras dicen de dónde salen: *medido* (instrumento y quién), *leído de foto* o *catálogo*.

## 9 de diciembre de 2026

### Objetivo de visión (corregido por el usuario)

- Detectar objetos de **cualquier forma**, negros o blancos, que **se mueven** por la cinta. Lo fijo
  (partes negras de la mesa, cables, soportes) no se detecta.
- El color (`negro`, `blanco`, `no_seguro`) se decide **mientras el objeto avanza**, antes de que la
  cinta se detenga en el sensor de CW.
- Negro: el robot lo recoge y, al terminar, se avisa al PLC. Blanco: se avisa al PLC.
- Lo que importa: el color, las coordenadas en `base_link` y cómo puede agarrarlo la pinza.
- **Todas las posiciones salen de la cámara calibrada.** El escaneo 3D del iPhone
  (`proyecto/archivo/escaneo_3d/`) queda solo como referencia visual.

### Cámara

- Sony PlayStation Eye (driver ov534), montada en el **aro de luz sobre trípode**, junto a la mesa.
  Ruta: `/dev/v4l/by-id/usb-OmniVision_Technologies__Inc._USB_Camera-B4.09.24.1-video-index0`.

### Cámara: etapa 2 (primer encuadre, antes de ajustar altura y luz)

Comprobado leyendo el driver por ioctl (sin `v4l2-ctl`):

- Modos: YUYV y Bayer GRBG; **640×480 a 60/50/40/30/15 fps** y **320×240 de 30 a 187 fps**.
- Controles: exposición 0–255, ganancia 0–63, exposición automática (menú: 0 auto, 1 manual),
  ganancia automática, balance de blancos automático (solo encendido/apagado; **no hay ganancias
  rojo/azul manuales**), frecuencia de red (0 apagado, 1 = 50 Hz), brillo, contraste, saturación,
  nitidez, volteo.
- Con `controles_v4l2` (exposición manual 100, ganancia 20, ganancia y balance automáticos
  apagados) los valores leídos coinciden con los pedidos. A 640×480 y 60 fps pedidos se midieron
  **54,2 fps** en 120 cuadros.
- Dominante verde-amarilla: el blanco de la mesa da BGR ≈ (110, 188, 165). Dejar el balance
  automático encendido 3 s y bloquearlo no la corrige (dos repeticiones, BGR medio ≈ 35/112/97).
  Con balance por software (`fotometria.balance_bgr`) a partir de ese blanco, las ganancias son
  **(1,72; 1,00; 1,14)**. Hay que recalcularlas con el encuadre y la luz definitivos.
- L* del cuadro: p5 = 3, p50 = 52, p95 = 71; sin píxeles saturados. Imágenes en
  `proyecto/salidas/vision/2026-12-09/encuadre_0*.png`.

### Cámara: exposición y ganancia elegidas (luz de la sala, que no se puede cambiar)

Escena: cubo blanco y cubo negro quietos sobre la cinta inferior; cámara subida (ve toda la celda).
Barrido a través de `brazo vision encuadre` (dueño único de la cámara): exposición
{40, 60, 80, 100, 130, 160, 200, 255} × ganancia {0, 10, 20, 32, 45, 63}, un cuadro crudo por
combinación; L* calculado con el balance (1,72; 1,00; 1,14).

| exp | gan | blanco: canal máx. p99 | L* blanco | L* cinta | L* negro | % píxeles saturados |
| --- | --- | --- | --- | --- | --- | --- |
| 60 | 32 | 182 | 70,7 | 60,5 | 0,4 | 0,05 |
| 100 | 20 | 216 | 82,1 | 72,8 | 0,7 | 0,02 |
| 130 | 20 | 244 | 91,2 | 80,2 | 1,3 | 0,28 |
| 80 | 32 | 253 | 95,5 | 84,2 | 1,5 | 0,21 |
| 60 | 45 | 237 | 92,2 | 82,6 | 0,5 | 0,66 |

Estabilidad (12 cuadros seguidos con la escena quieta, media ± desviación):

| exp | gan | L* blanco | L* cinta | L* negro | blanco p99 máx. |
| --- | --- | --- | --- | --- | --- |
| 60 | 45 | 97,7 ± 2,6 | 91,2 ± 5,1 | 1,3 ± 0,7 | 255 (recorta) |
| **100** | **20** | **83,1 ± 3,0** | **72,3 ± 2,8** | **0,8 ± 0,1** | **230** |
| 60 | 32 | 80,8 ± 4,4 | 69,3 ± 4,1 | 0,5 ± 0,1 | 222 |

**Elegido: exposición 100, ganancia 20.** El blanco queda unos 25 niveles por debajo del recorte
en el peor cuadro; la variación entre cuadros es la menor de las tres (la luz parpadea: ±3 a ±4 L*
con exposiciones cortas); el negro queda en L* ≈ 1. Limitación medida: el blanco está solo unos
11 L* por encima de la cinta amarilla, así que la segmentación no puede depender solo de L*
(usará la diferencia de color contra el fondo y el movimiento). Desenfoque por movimiento: PENDIENTE
medir con la cinta en marcha. Con este encuadre un cubo de ≈ 5 cm ocupa ≈ 27 px (≈ 1,9 mm/px,
estimado; se medirá con la calibración).

### Cámara: ajuste final de la etapa 2 (lente en 56°)

El usuario giró el aro de la lente de la PS Eye al punto azul (56°, antes 75°) y reapuntó la cámara
a la cinta inferior. Un cubo de ≈ 5 cm pasa de ≈ 27 px a ≈ 45 px (≈ 1,1 mm/px, estimado; la escala
real sale de la calibración). Mismo barrido (exposición {60…160} × ganancia {10, 20, 32, 45}),
descartando los primeros cuadros, tomados mientras se movía la cámara.

Estabilidad (12 cuadros seguidos, escena quieta):

| exp | gan | L* blanco | L* cinta | L* negro | blanco p99 máx. |
| --- | --- | --- | --- | --- | --- |
| 100 | 20 | 72,4 ± 2,8 | 63,0 ± 2,7 | 0,8 ± 0,1 | 206 |
| **130** | **20** | **82,3 ± 1,2** | **72,2 ± 1,0** | **1,5 ± 0,1** | **227** |
| 80 | 32 | 79,1 ± 4,0 | 68,9 ± 3,5 | 1,0 ± 0,3 | 223 |
| 60 | 45 | 92,4 ± 4,9 | 83,0 ± 5,1 | 1,7 ± 0,7 | 255 (recorta) |

**Elegido y guardado en el perfil de la sesión: exposición 130, ganancia 20, 640×480 a 60 fps,
`balance_bgr: [1.603, 1.0, 1.136]`** (tapa del cubo blanco: 1,586/1/1,135; mesa blanca:
1,620/1/1,137). Es la combinación con menor parpadeo entre cuadros (±1 L*) y sin recorte (28 niveles
de margen). Sigue la limitación blanco–cinta: unos 10 L*. Cuadro de referencia:
`proyecto/salidas/vision/2026-12-09/etapa2_final_lente56_e130_g20.png`.

### Cámara: fps reales (etapa 3, ráfagas)

- A 640×480 y 60 fps pedidos, los fps reales varían entre **24 y 58** de una apertura a otra, con
  cualquier exposición (80 a 130). No depende de la exposición: se repitió con 80, 90 y 100.
  La PS Eye comparte el bus USB 1 con la cámara interna y el Bluetooth (`lsusb -t`); YUYV
  640×480×60 son ≈ 37 MB/s.
- Estables, medidos dos veces: **640×480 a 30 fps → 30,0**; **a 50 fps → 49,2 y 48,8** (también con
  exposición 130 y 150); 320×240 a 60 → 60,0; 320×240 a 120 → 99,9.
- **Elegido: 640×480 a 50 fps.** Ráfaga real de 4 s con `brazo vision capturar --segundos 4`:
  200 cuadros, **47,8 fps** de media, intervalo mediano 20 ms, 8 de 199 intervalos de ≈ 40 ms (un
  cuadro perdido), máximo 60 ms. Memoria máxima del proceso: ≈ 264 MB (240 cuadros).
- Pendiente probar: conectar la PS Eye a otro puerto USB (otro bus) para ver si 60 fps se vuelve
  estable.

### Decisión de método (usuario)

- Se usa **solo visión clásica** (OpenCV); no se entrena YOLO por falta de tiempo. La
  cinta **se detiene sola** cuando el objeto pasa por el sensor de CW.
- Las dos primeras ráfagas en movimiento se apartaron como `descartado_*_previo` y se
  recapturan desde cero. En ellas el objeto paró en x ≈ 452 y x ≈ 558 px: hay que comprobar con
  las nuevas tomas si el punto de parada del sensor es repetible.

### Ráfagas en movimiento con disparo automático

- `capturar --disparo` (espera a que el objeto entre a la ROI de la cinta inferior, con 1 s
  previo) probado: con la cinta vacía no se dispara en 10 s; con un objeto se dispara al entrar.
  Primer falso disparo causado por un cambio en la mesa (se retiró un cable): se recapturó el
  fondo (`cinta_vacia.png`); el de las paradas quietas quedó como `cinta_vacia_paradas_quietas.png`.
- `mov_negro_01`: el cubo entra en t = 1,08 s y avanza ≈ 210 px/s (≈ 210 mm/s estimado).
  **La cinta NO se detuvo en el sensor de CW**: el cubo siguió hasta el final y se cayó
  (confirmado por el usuario). PENDIENTE revisar el sensor/la lógica de parada del lado del PLC.

### Conjunto de datos de la etapa 3 (`proyecto/salidas/vision/dataset_2026-12-09/`, sin versionar)

Perfil `sesion_cw/perfil.yaml` (640×480 a 50 fps, exp 130, gan 20). Cada carpeta tiene PNG,
`etiqueta.txt`, `nota.txt`, `tiempos.csv` y `meta.json` (salvo las paradas quietas antiguas, sin meta).
Prefijo `res`/`resmov` = **reservada**: no se usa para ajustar, solo para la prueba final.

| Grupo | Ajuste | Reservadas | Cuadros | Fondo de referencia |
| --- | --- | --- | --- | --- |
| Paradas quietas negras | est_negro_01, 02, 04, 06, 07, 08, 09 | res_negro_03, 05, 10 | 50 c/u | `cinta_vacia_paradas_quietas.png` |
| Paradas quietas blancas | est_blanco_01, 02, 04, 06, 07, 08, 09 | res_blanco_03, 05, 10 | 50 c/u | `cinta_vacia_paradas_quietas.png` |
| Movimiento negro | mov_negro_01–04 | resmov_negro_05, 06 | 400 c/u | `cinta_vacia.png` |
| Movimiento blanco | mov_blanco_01–04 | resmov_blanco_05, 06 | 400 c/u | `cinta_vacia.png` |
| Cinta vacía | neg_vacia_03 | — | 100 | `cinta_vacia_paradas_quietas.png` |
| Negativos en secuencia | neg_mixto_01–06 | — | 400 c/u | `cinta_vacia.png` |

Objetos: cubo negro y cubo blanco de 50 mm; prisma negro 150 × 25 × 90 mm (est_negro_09,
res_negro_10; no agarrable); base blanca de la pinza (est_blanco_09, res_blanco_10; medidas
PENDIENTE, ≈ 75 mm de lado estimado, no agarrable).

Movimiento (vistazo con la diferencia contra el fondo, no el detector final): entrada por el borde
izquierdo, avance a ≈ 190–220 px/s (≈ mm/s estimado), unos 100 cuadros en movimiento antes de la
parada; detenido el centro tiembla 0,2–0,6 px. En mov_blanco_02 el centro salta entre x = 438 y 457
porque la máscara del blanco se parte: caso a resolver en la etapa 4.

Negativos en secuencia (6 ráfagas de 8 s, con pausas de ≈ 11 s sin grabar entre ráfagas): 01 cinta
vacía; 02 mano y un objeto gris pequeño; 03 lata con etiqueta de colores; 04 disco rojo, cubo
verde y mano; 05–06 pelota roja. **Faltan**: cable, negro y blanco juntos, objeto a medio entrar,
sombra sin objeto, reflejo.

Descartadas (cámara movida, encuadre anterior, cubo previo en la cinta,
toma vacía y pruebas del disparo): borradas el 9/12 con permiso del usuario para liberar 1,2 GB de disco.

### Pinza

| Dato | Valor | Fuente |
| --- | --- | --- |
| Modelo | SMC MHZ2-20S (paralela, simple efecto) | placa del cuerpo |
| Separación interna de los dedos, cerrada | 49 mm | medido por el usuario |
| Separación interna de los dedos, abierta | 60 mm | medido por el usuario |
| Largo de los dedos desde el bloque de mordazas | ≈ 90 mm | leído de foto con regla (±3 mm) |
| Largo total cuerpo + dedos | ≈ 155 mm | leído de foto con regla (±3 mm) |

Consecuencia: un objeto se puede agarrar solo si su ancho en la dirección de cierre está entre
**49 mm y 60 mm** (con margen práctico: unos 51 a 58 mm). La visión debe medir ese ancho y descartar
el agarre si no cabe.

### Objetos

- Altura prevista: entre **60 y 100 mm** (indicada por el usuario; PENDIENTE medir cada objeto).
- Se intentará estimar la altura con la cámara (paralaje del objeto en movimiento); hasta validarla
  con objetos de altura conocida, el agarre usa una altura fija sobre la cinta.

### Robot y mesa

- Eje X de la base en posición 0: apunta desde el soporte azul **hacia la mesa, a lo largo de las
  cintas** (leído de 3 fotos del robot en posición 0). Aproximado: el ángulo exacto sale de la
  calibración cámara–base.
- El robot levanta los objetos de la cinta; **nunca baja por debajo de la superficie de la cinta**.
  Altura mínima del TCP sobre la mesa: PENDIENTE (sale de la calibración, más un margen).
- Zona prohibida de `celda_profinet.yaml`: sigue PENDIENTE de medir.

## 11 de diciembre de 2026

### Etapa 4: color por recuadro en CW (OpenCV) frente a YOLO

Método (`detector_cw.py`, `brazo vision cw`): recuadro de 4 puntos frente a CW, balance, GaussianBlur
5×5, máscaras en Lab (negro: L* < 25; blanco: L* > 60 y croma < 15), área 1800–14000 px, relleno del
rectángulo ≥ 0,6, croma mediano del negro ≤ 25, centro por `cv2.moments` y voto de 5 cuadros. No usa
resta de fondo: dentro del recuadro la cinta vacía da 0 px de ambas máscaras.

| Prueba | Resultado |
| --- | --- |
| Reservadas del 9/12, prueba ciega (umbrales congelados) | 10/10 colores; de 2 negativos, 1 falso «negro» (cubo verde oscuro) |
| Las mismas con la regla de croma, añadida **después** de ver ese fallo | 10/10 y 2/2 |
| Conjunto completo del 9/12 con el código final y el voto | 38/39; falta `est_blanco_08` (no detectado: el recuadro de prueba lo corta); 0 confusiones negro/blanco |
| Video `lab-20261210-180818` (otro día, encuadre y balance), cuadro a cuadro | 104/105 marcas; la otra, no detectada |
| El mismo video con el voto | 103/105; las otras, sin decisión y `no_seguro` |
| 33 imágenes de prueba de YOLO (ChatGPT, 10/12) | OpenCV 33/33; YOLO nano + color 23/33; YOLO small + color 26/33 |

Los aciertos de YOLO salen de sus `metricas.json`; sus fallos son de color (10 y 7 rechazos llamados
negro o blanco). Tiempo en esta CPU: OpenCV ≈ 1–2,4 ms por cuadro; YOLO nano 28 ms y small 64 ms, solo
segmentación. Brillo simulado sobre 13 cuadros: ×0,8 a ×1,0 sin fallos; fuera de ahí deja de ver algún
blanco, sin confundir colores. **Decisión propuesta: OpenCV solo.**

Límites: la cámara se movió entre el 9 y el 10, y 7 px dentro del video del 10/12: hay que volver a
dibujar el recuadro si se mueve. Sin probar en vivo con la PS Eye (el 11/12 no estaba conectada).

### Etapas 5 y 6: coordenadas y RViz (sin cámara, con grabaciones)

- `cinta_base.py` (píxel → base, con paralaje), `pose_caja.py` (encaja el cubo en la silueta, da el
  objetivo de la pinza y los motivos de bloqueo), `marcadores_cw.py` y `puente_rviz.py` (RViz).
- 12 tomas quietas del cubo de 50 mm: IoU media 0,90 del modelo con lo visto; con el cubo quieto la
  posición varía normalmente 0,05–0,15 mm (hasta 1,7 mm en dos tomas; un cuadro malo por ráfaga dio un
  salto que la mediana descarta). Es **repetibilidad**, no exactitud: falta calibrar.
- `cinta_base.provisional.yaml` es **ESTIMADA** de fotos y escaneo. Con ella no se envía al robot real.
- Alcance con la cinemática del proyecto y pinza vertical: TCP a Z 300 → X ≤ 520–530; Z 350 → 490–500;
  Z 420 → 450–460 (Y 0–100). CW está estimado en X 560–590: **puede quedar fuera**. Inclinando la pinza
  hacia afuera 15/30/45° llega a X 490/550/580 (Z 430, Y 90).
- Visto en RViz simulado: caja negra y blanca en 3D, celda, imagen de la cámara y el punto en el buzón
  del panel (origen `vision`), sin movimiento. La blanca queda bloqueada.

#### Pasos para la prueba en la mesa

1. Medir con cinta métrica: base del robot → CW (X, Y), altura de la cinta sobre la base (Z) y altura
   de la lente sobre la base. Copiar el perfil de `salidas/vision/sesion_cw/` si cambia la luz.
2. `brazo vision cw --perfil F.yaml`: dibujar el recuadro y marcar al menos 6 «Puntos de calibración»
   repartidos (4 de ajuste y 2 de reserva), con su X, Y medidos en la base del robot.
3. `brazo vision calibrar-cinta --perfil F.yaml --puntos puntos_cinta.csv --z-cinta-mm Z
   --altura-camara-mm H --imagen cuadro.png`: solo queda «medida» si las reservas fallan ≤ 5 mm.
4. `brazo sesion --simulado` y `brazo vision cw --perfil F.yaml --rviz --simulado`: comprobar en RViz.
5. Con el robot real: solo con el sí del usuario en el momento, el docente presente y la zona libre.

### Pinza del equipo (CAD `proyecto/archivo/escaneo_3d/Gripper.rar`, 11/12)

- Piezas y posiciones extraídas de los archivos de SolidWorks: acople de 8 lóbulos (Ø 72 mm), soporte en
  U, SMC MHZ2-20S (50 × 27,6 × 62,3 mm), dedos y garras (24 × 89 × 20 mm). Malla en
  `irb120_control/meshes/pinza_mhz2_20s.stl` (marco tool0), usada en RViz.
- Del CAD: puntas a **167,9 mm** de la cara del acople y **57 mm** de hueco entre garras (el usuario
  midió 49 mm cerrada y 60 mm abierta). El TCP del proyecto está a 150 mm: el agarre ahora calcula la
  altura de las PUNTAS (`agarre.punta_desde_brida_mm: 168`); antes los dedos habrían bajado 18 mm de más.
  PENDIENTE: medir en el robot la distancia brida → puntas y el giro del montaje (`desfase_yaw_deg`).

### Lazo visión → PLC → retiro (simulado, 11/12)

`brazo celda-prueba`: 43/43 escenarios con cuadros reales (21 tomas de color, prisma que no cabe,
9 casos de no seguro y 12 de fallos). Color en 0,7 s tras `PLC_CajaEnLectura`; no seguro en 4,3 s.
Lazo con los nodos ROS reales (`brazo celda --simulado --color camara`, PLC simulado por TCP, panel
simulado y `brazo vision demo --rviz`), 190 s: negro 2/2 retiradas (≈ 46 s cada retiro, 13 órdenes al
brazo), blanco 5/5 a CW, pelota roja 6/6 `no_seguro` (sin_objeto), sin cámara → `no_seguro` (sin_camara).
El PLC real debe esperar el retiro más de 45 s + el movimiento (`t_retiro`).

## 12 de diciembre de 2026 (mesa real: robot + cámara, sin el programa del PLC)

### Enlace y herramientas nuevas
- IRC5 en 192.168.125.1 (RWS 80) tras conectar el cable; PC por DHCP en .203; PLC .30 y HMI .67 visibles.
  Módulo cargado: `servidor_v4_auto` (AUTO). En AUTO el FlexPendant no deja «PP a rutina»: lo hace la PC
  (`start_server`) y el operador pulsa «Iniciar». `pcVelPct` estaba en 55 %: la cola lo fija en 10 % (25 mm/s).
- `brazo vision-cola` (`mover_cola.py`): movimientos propuestos por archivo, confirmados con «si» en la terminal
  (una contraseña por sesión). Secuencias con un solo «si», validadas antes (salto ≤ 30° por paso, piso de Z
  de la punta en todo el recorrido articular). También escribe DO de pinza con «si».
- `brazo vision-toque` (`toque_robot.py`): lectura de la punta por RWS (solo lectura).
- `brazo vision calibrar-robot capturar|redetectar|resolver` (`calib_robot.py`): calibración cámara–base con
  el propio robot como patrón. Marca = las dos puntas azules de la pinza inclinada 35° (`--color puntas`);
  ajuste solvePnP RANSAC con focal buscada y punto principal al centro (el DLT de 11 parámetros daba 2–19 mm).
- `brazo vision aruco registrar|recalibrar` (`aruco_cw.py`) y `brazo vision-aruco-vivo` (vista web 8092).

### Medido (con el robot, sin cinta métrica)
- FK del proyecto = robtarget del IRC5 (brida z 451,7 mm en ambos; w3: punta prevista 493 / leída 493,1).
- **Altura de la cinta: Z = 295 mm** en base_link. Bajando la punta (168 mm, inclinada 30°) sobre el cubo negro
  de 50 mm: a Z = 350 quedó ≈ 5 mm sobre la tapa (operador, a ojo) → tapa 345. La visión, ya calibrada, dio
  z_tapa = 345,0 con el modelo de catálogo (IoU 0,89).
- Brida → puntas: 168 mm (CAD; el usuario lo confirmó).
- Alcance: pinza vertical no llega al cubo en X ≈ 516–526; inclinada 30° sí (perfil: `agarre.inclinaciones_deg`).

### Calibración cámara–base (válida solo mientras la cámara no se mueva)
| intento | puntos (ajuste/reserva) | reserva medio / máx | nota |
| --- | --- | --- | --- |
| cal_c | 18 / 7 | 0,71 / 1,74 mm | luego la cámara se movió 11 px al pegar ArUco |
| cal_d | 17 / 6 | 0,72 / 1,74 mm | luego la reubicaron |
| cal_e | 17 / 4 | 0,57 / 1,01 mm | luego se movió sola (soporte flojo) |
| **cal_f** | **20 / 6** | **0,50 / 0,82 mm** | **vigente** (`sesion_cw/cinta_base.yaml`, `camara_robot.yaml`, f = 740 px) |

Comprobación independiente con cal_f: las puntas vistas por la cámara sobre el cubo quedaron a 0,7 / 1,7 mm
de la punta que da el robot.

### Visión → robot (real)
- `brazo vision cw` con cal_f: cubo negro detenido en X = 525,8, Y = 108,2, tapa 345; agarre alcanzable a 30°;
  `listo = True` (sin bloqueos). Recuadro con el sensor blanco de CW al lado: `area_contraria_px: 1500`.
- v_aprox1 / v_aprox2 / v_baja: la pinza fue sola a la aproximación calculada por la visión y bajó hasta
  1 cm sobre la tapa sin tocar. **El operador vio las puntas centradas sobre el cubo.**

### ArUco (DICT_4X4_50, 50 mm; PDF en `salidas/vision/aruco/`)
- Pegados 3 (IDs 1, 3, 5). Registrados con cal_e y otra vez con cal_f: alturas 148/254/129 y 146/261/126 mm
  (coinciden desde dos vistas: placas a distinta altura). Recalibrando **solo con los ArUco** las fotos de la
  posición cal_e: 1,5–2,8 mm frente a la calibración con robot en la zona del cubo.
- Limitación: el brazo tapa el ID 3 cuando está sobre el cubo → quedan 2 (se exigen 3). PENDIENTE: un 4.º
  marcador donde el brazo no pase y recalibrar con el robot apartado.

### PENDIENTE
- **Pinza: ninguna DO0–DO15 (DeviceNet d652) cambia el aire.** DO0–DO7 y DO8–DO15 escritas y leídas de vuelta;
  la electroválvula de entrada (a AIR 2) da aire continuo → pinza siempre cerrada (49 mm < cubo 50: no puede
  bajar a agarrar). DO2 era la pinza en el programa de ajedrez (respaldo 16/11) pero no mueve esta. Revisar a
  qué está cableada la electroválvula (¿24 V de salidas de la d652? ¿PLC?).
- Soporte de la cámara firme (se movió 4 veces) y 4.º ArUco; verificar alturas de los ArUco tocándolos.
- Postura `dejar`, zona prohibida, PLC (sin cambios hoy).

### 12/12 (continuación): bajada hasta la altura de agarre
- La pinza «abierta» de hoy deja ~1 mm por lado con el cubo de 50 mm: centros de las puntas a ~59 mm.
- Roces: b1/c1 (punta en Y = cubo + 1,6) y a3 (cubo empujado a X 531,6, Y 110,9, yaw +3°; punta en el centro)
  tocaron por un lado; c3 (centro − 3,1) por el otro. **En el medio (centro − 1,7 en Y) bajó sin tocar hasta
  Z = 320** (25 mm bajo la tapa: altura de agarre del cálculo).
- Ese desvío va a `agarre.desfase_dedos_mm: [-0,03, 1,71]` (ejes x, y de la herramienta, con la orientación
  usada hoy). Con la orientación girada 180° el desfase se invierte en la base, como corresponde si es de la
  pinza. PENDIENTE: comprobar con el cubo en otra posición y girado si es de la pinza o un sesgo de la visión.
- La medida de las puntas por «extremo izquierdo» se engaña con los dedos inclinados (dio el signo al revés):
  para holguras de 1–2 mm hace falta mirar las caras interiores; una cámara frontal en CW lo resolvería.
- Fallo corregido en `mover_cola`: un id repetido se saltaba en silencio (g1/g8); ahora se rechaza y se avisa.

### 12/12 (continuación): posición 2 y ArUco en uso real
- Cubo corrido 31 mm hacia el robot (X 500,4, Y 107,5, yaw 3°, calibración con robot cal_f).
- La cámara se movió (108 px) al mover el cubo: **recalibración solo con los 3 ArUco** (`brazo vision aruco
  recalibrar --escribir`, sin robot): rms 0,55 px, error de cada marcador dejándolo fuera 2,8–4,1 mm. Con ella
  el cubo quedó en X 499,7, Y 106,3, yaw 2°: **0,7 / 1,2 mm del valor de antes**.
- Con `agarre.desfase_dedos_mm` del perfil (sin tocarlo), **la pinza bajó a la altura de agarre (esquina más
  baja de los dedos a Z = 320) sin tocar**. El desfase sirvió en otra posición y con otra calibración, lo que
  apunta a que es de la pinza. Falta probar con el cubo girado (yaw ≠ 0–3°).
- `area_contraria_px` va en la sección `cw:` del perfil (el recuadro_cw.yaml no lo lee).

### 12/12 (tarde): sistema final, solo simulación
- Agarre girado: con `inclinar_sobre_dedos: true` los dedos quedan horizontales y a 0,0° de las caras para cualquier
  giro (antes, a −44°: 4,0° fuera y un dedo ~20 mm más bajo, lo que vio el usuario en la posición 3).
- `brazo sistema` / `sistema.sh`: comprobaciones → cámara (real o simulada) → ventana de calibración ArUco (8092) →
  celda (RViz + panel + nodos + PLC) → visión CW (8091) con autocalibración ArUco y escena en RViz.
- Cámara simulada (`brazo vision-simular-camara`): cubos proyectados con la cámara calibrada sobre la foto real.
  Ciclo simulado completo: negra −44° y negra 3° retiradas, blanca 20° al PLC; poses a ≤ 1 mm / 1°.
- Detector: lo blanco pequeño del fondo (sensor de CW) se excluye; una caja blanca junto al sensor ya no sale «parcial».
- Incidente corregido: la autocalibración en simulación sobrescribió la calibración real (0,8 mm y la foto de
  referencia); se restauró desde git y ahora con video/ráfaga/--imagen solo recalibra en memoria.

## 13 de diciembre de 2026

### 13/12: detector CW robusto
Quejas del operador en la mesa: (1) hay posiciones del cubo negro que no detecta, (2) una caja o un objeto de color sale
«nada» en vez de «no_seguro», (3) se confunde con partes de la propia CW (sensor, etiqueta, guarda, sombras), (4) con el
objeto quieto la decisión/«detenido» parpadea. El algoritmo completo y todos los parámetros están en el bloque al inicio de
`detector_cw.py`; resumen:

- **Presencia por sustracción de fondo** contra la foto de CW vacía (`referencia_camara.png`): ΔE en Lab con peso 0,5 en L,
  compensación de la mediana de ΔL (±12), descarte de sombras (L/L_fondo 0,55–0,97 sin cambio de matiz > 20), apertura 5×5,
  cierre 7×7 y componente mayor. Lo que está en el fondo no cuenta. Todo lo que no sea claramente negro o blanco es
  `no_seguro/color_desconocido`.
- **Clasificación por fracciones** del interior erosionado: negro si ≥ 0,75 de píxeles (L < 25, croma < 25) y croma mediana
  ≤ 25; blanco si ≥ 0,55 (L > 60, croma < 25: el cubo blanco real mide croma ≈ 17). Área de análisis = recuadro + 30 px de margen: una caja que asoma del recuadro
  se mide entera y solo es `parcial` si toca el borde del margen o su centroide queda fuera del recuadro.
- **Fondo adaptable** solo con la CW vacía (30 cuadros «nada» seguidos, α = 0,02, solo píxeles que coinciden con el fondo).
- **Fondo con caja**: si la foto de referencia ya trae algo del tamaño de una caja dentro del recuadro, se descarta con un
  aviso y se usa el modo antiguo (solo negro/blanco). **La `referencia_camara.png` actual (13/12 13:18) tiene el cubo negro
  dentro del recuadro (7264 px en (436, 272)) y todas sus copias .bak de hoy también: hay que recalibrar con la CW VACÍA.**
- **VotoCW**: VACIO → LLEGANDO → DETENIDO → DECIDIDO. Detenido = rango de las últimas 10 posiciones (sin el extremo de cada
  lado) ≤ 3 px, con histéresis (sigue detenido hasta 6 px). Decisión por mayoría ≥ 80 % de la ventana de 10 cuadros
  detenidos; sin acuerdo → `no_seguro`; con «parcial» en más del 20 % no se decide. La decisión queda enganchada hasta
  `cuadros_ausente` (5) cuadros «nada» seguidos, o hasta que otro objeto aparezca a > 40 px sostenidamente. Salida nueva:
  clave `estado` además de `decision`, `id`, `detenido`, `posicion`. Se decide a los 10 cuadros detenidos (antes a los 5).

Cifras medidas:

| Medida | Valor |
|---|---|
| Ruido ΔE de la CW vacía (dataset 9/12, vacía contra vacía) | mediana 2,2; p99 7,1–7,3; p99,9 ≈ 9–10 (umbral 14) |
| Halo de sombra del cubo negro (dataset 9/12) | ΔE 14,6–20, L/L_fondo ≈ 0,79, Δ(a,b) 12–18 → por eso `sombra_croma_max` = 20 |
| Tiempo del detector por cuadro (portátil, 640×480) | ≈ 6,5 ms |
| Barrido sintético sobre `sim_fondo.png` (cubo 80 px, 160 posiciones/ángulos con el centro dentro del recuadro 134×166) | negro detectado 99/160 (antes 33/160); blanco 97/160 (antes 19); rojo, azul y verde `no_seguro` 97/160 (antes `nada` 160/160); el resto `parcial` (el cubo asoma > 30 px) |
| Ráfagas sintéticas (ruido σ 2, exposición ±3 %): vacía, negro centro/borde, blanco, rojo, azul, mano, gris | 8/8 correctas, 0 cambios de decisión, decisión a los 10 cuadros |

Dataset 9/12 (otro encuadre y exposición: se usó como regresión de la lógica, recuadro 200,290–540,440, fondo = primer cuadro de
`neg_vacia_03`, `./brazo.sh vision-evaluar-cw`): 39 ráfagas, **0 cambios de decisión en todas**; negro 13/16 correctas,
blanco 14/16, no_seguro 3/6 (rojo, mano y bola), vacía 1/1. Los fallos son objetos que quedan fuera o cortados por el recuadro
de prueba (`est_*_06`, `res_negro_10`), ráfagas con la cámara movida respecto del fondo (`mov_*`, `neg_mixto_01/03`)
y una mano que entra y sale; ninguno publicó una clase equivocada negro↔blanco.

Pendiente en la mesa: recalibrar con la CW vacía (renueva el fondo), grabar ráfagas con el botón «Grabar 10 s»
(`rafagas/<fecha>_<etiqueta>/`) y pasar `./brazo.sh vision-evaluar-cw --perfil P --rafagas DIR` para ajustar `dE_umbral`
y las fracciones con la mesa real.

Ráfagas reales del 13/12 (15 ráfagas × 100 cuadros, etiquetas por rangos en `rafagas/etiquetas_13-12.yaml`, fondo = mesa_03
cuadro 0, área 3000–16000 px). `./brazo.sh vision-evaluar-cw --perfil P --rafagas DIR --etiquetas Y --fondo auto [--poligono ...]`.

| etiqueta | recuadro actual (362–496 × 226–392): acierto | recuadro ampliado 290,200–500,395: acierto |
|---|---|---|
| vacia (348 cuadros) | 98,9 % (1,1 % parcial), 0 falsos | 98,6 %, 0 falsos |
| negro quieto (211) | 96,2 % | 96,7 % |
| blanco (292) | 38,7 % (el cubo está fuera o a medio entrar en mesa_01/02/10) | **100 %** |
| color, caja marrón (71) | 100 % no_seguro/parcial, 0 negro/blanco falsos | 100 % |
| objeto (25) | 100 % | 100 % |
| mano (395) | 0 decisiones falsas; 17 cuadros «negro» | 35 cuadros negro/blanco, 0 decisiones falsas |

0 cambios de decisión en todas las etiquetas. Los cuadros negro/blanco en «mano» son cuadros en que el cubo ya está en la CW
y la mano llega o se va (cubo visible, 9–9,7 kpx y fracción negra 0,89), no la mano; la decisión enganchada no se altera.
Recomendación: usar el recuadro ampliado 290,200, 500,200, 500,395, 290,395. Retoques hechos con estos datos:
croma_blanco_max 15 → 25 (el cubo blanco real mide croma ≈ 17), frac_negra_min 0,75, frac_blanca_min 0,55 (las caras
laterales sombreadas del cubo blanco salen amarillentas), relleno medido sobre la envolvente convexa, y los componentes
pegados (< 25 px) al principal no cuentan como «otro objeto». Límite conocido: la silueta del cubo blanco solo incluye la
cara superior y parte de las laterales (las sombreadas se confunden con la sombra de la cinta).

### 13/12: visión en vivo, pinza y robot (mesa real)
- **Cámara:** con exposición 130 el 47 % de los píxeles saturaba el rojo (imagen amarilla, negro como «mezcla»):
  `perfil.yaml` → `exposicion: 70` (7,6 % saturado; tapa negra L ≈ 12). Copia: `perfil_20261213_antes_exposicion.yaml.bak`.
- **Recuadro CW ampliado** a x 290–500, y 200–395 (+ margen 30 px), área 3000–16000 px (`recuadro_cw.yaml`; copia
  `recuadro_cw_20261213_antes_ampliar.yaml.bak`). Con el anterior el cubo blanco quedaba fuera (38,7 % → 100 %).
- **Fondo propio de la CW vacía** `fondo_cw.png` (botón «Fondo: CW vacía»). La autocalibración ArUco ya no lo reemplaza
  (antes lo hacía con el cubo o una mano dentro); si la cámara se mueve ≤ 15 px se traslada, si no se invalida y avisa.
- **Geometría para el robot** (contorno, centro, rectángulo) solo con los píxeles del color de la caja: sin sombra, sensor
  ni cables. **Cubo negro girado** (caras laterales iluminadas, L 25–40, fracción negra 0,57): se acepta por su núcleo
  negro macizo ≥ 2500 px sin color vivo pegado → ráfaga real girada 100 % negro, 0 cambios.
- **Recalibraciones ArUco** que mueven la CW < 1 mm ya no se aplican (el soporte vibra ~3 px y cada una borraba la pose).
- **Ráfagas reales etiquetadas** (`salidas/vision/sesion_cw/rafagas/`, 16 × 100 cuadros; etiquetas en
  `etiquetas_13-12.yaml`): vacía 98,6 %, negro 96,7 %, blanco 100 %, color/objeto 100 % no_seguro, 0 negro/blanco falsos
  fuera de «mano» y 0 cambios de decisión con el objeto quieto. Pose en vivo con el cubo quieto: X 532,5 ± 0,3,
  Y 93,2 ± 0,1 mm, yaw −15°.
- **Pinza: DO7 (DeviceNet/d652, dirección 10).** Diagnóstico: `not simulated`, `phstate=valid`, unidad `running`. Con la
  cola: **DO7 = 1 CIERRA, DO7 = 0 ABRE** (piloto apagado). Fijado en `celda_profinet.yaml` (`pinza.senal: DO7`,
  `valor_cerrar: 1`).
- **Robot: cuentarrevoluciones perdidos.** Registro del IRC5: 20032 «Cuentarrevoluciones no actualizado» y, al
  actualizar, 38215 «Fallo de supervisión de batería» en los 6 ejes → **batería del SMB agotada o desconectada**: hay
  que cambiarla (encargado del laboratorio); mientras tanto, no apagar el controlador. La primera actualización se hizo
  con la base girada ~90° (la pinza apareció fuera de la imagen). Tras corregir el eje 1, la verificación en alto
  (punta FK en X 533, Y 95, Z 410) se vio con la cámara en X ≈ 450–470, Y ≈ −70…+15 mm (según la altura): ~80 mm hacia el
  robot y ~12–15° de giro → **siguen mal contados el eje 1 y probablemente el 2 o el 3**. PENDIENTE (14/12): alinear
  exactamente las marcas de los 6 ejes (margen ≈ ½ vuelta de motor) y actualizar; luego verificación en alto.
- **Cola:** un «si» tecleado con la cola en espera confirmó la propuesta siguiente; ahora `mover_cola.preguntar` descarta
  lo tecleado antes de cada pregunta (una respuesta «sisi» no mueve nada).

### 15/12: revisión del generador de agarre (sin robot)
- `proponer_retiro.cargar_celda` buscaba mal la ruta de `celda_profinet.yaml` y devolvía vacío en silencio: las propuestas salían
  sin abrir ni cerrar la pinza. Corregido: sin configuración se rechaza, y una prueba exige DO7 en la secuencia.
- `--solo-aprox` para la verificación en alto (antes `--escribir` agregaba también las bajadas). Sin postura `dejar` ya no se
  propone `fuera_de_zona` con la caja agarrada.
- `brazo diagnostico-irc5`: el diagnóstico de solo lectura que el 13/12 encontró el evento 20032.

### 15/12 (continuación): mejoras antes de volver a la mesa (sin robot ni cámara)
- **Salto entre verificación y agarre:** con el cubo en X 532,5 Y 93,2 yaw −15 la verificación salía a 30° y el agarre a 15°: 32,2° en
  un eje, que la cola rechaza. Ahora las dos órdenes usan la primera inclinación que sirve para ambas (30°, la del 12/12).
- **`vision-verificar-cuentas`:** compara la punta vista con la del controlador en 6 posturas altas. Con las fotos del 12/12:

| Fotos del 12/12 (cuentas buenas) | Mediana | Máximo |
|---|---|---|
| `calib_robot`, con la calibración cal_f que salió de ellas (no independiente) | 0,7 mm | 1,4 mm |
| `calib_robot_intento5`: cámara en otro sitio, calibrada solo con ArUco | 2,0 mm | 2,3 mm (5 de 6; cal22 es mala detección y se descarta) |

  Restando un error al controlador en las del intento 5, la mediana da 25 / 17 / 11 mm con 3° en J1 / J2 / J3 y 7 / 4 / 3 mm con 1°. Umbral:
  mediana ≤ 4 y máximo ≤ 8 mm. **1° en J3 pasa inadvertido.** PENDIENTE: usarlo en la mesa.
- **PENDIENTE medir la abertura con DO7 = 0:** el 9/12 se midieron 60 mm (5 mm por lado); el 12/12 se anotó ~1 mm por lado, pero ese día la
  pinza no respondía a las salidas. No se sabe cuál vale.
- Cola: `partida` (±1°), llegada (0,5°), DO7 física y Ctrl-C sin reofrecer. Agarre: `--devolver`, `--desde-ultima`. Pruebas: 1019 en verde.

### 15/12 (mesa, sin mover el robot): altura de la cinta corregida, cajas de 90 mm y luz nueva
- **La cinta está a Z ≈ 255, no 295.** El 295 salió de «tapa 345 − 50 mm» suponiendo un cubo. Las fotos del 13/12, con la cinta a 255, dan
  cajas de 88–90 mm de alto y 50–51 mm de lado; con 295 dan lados de 47. El ArUco 3, pegado en el cartón de la CW, medía 260. La **tapa a 345** la
  tocó el robot el 12/12. PENDIENTE confirmar la cinta con la pinza. `perfil.yaml: cinta_z_mm: 255`.
- **Cajas de trabajo:** 50 × 50 × 90 mm (usuario). La negra nueva con marco blanco midió 51 × 52 mm (escala del ArUco 5).
- **Luz nueva:** con exposición 70 se quemaba el 66 % de la imagen; con exposición 20 y ganancia 20, el 4 %.
- **`tapa_marco.py`:** mide los bordes interior y exterior del marco de la tapa. Ráfaga real `nueva_negra_borde_blanco`: 100 de 100 cuadros
  válidos, rango 0,06 mm y 0,1° con la caja quieta (repetibilidad, no exactitud). Con la calibración vieja la rechaza: las esquinas no dan 90°.
- **Color con el fondo nuevo:** negro 100/100 y vacía 100/100. Falta probar blanca y no segura con esta luz. Caja negra **sin marco**: la posición
  todavía no se confirma (PENDIENTE).
- **La calibración cámara–base no vale:** cámara y ArUco cambiaron de sitio. Solo se lee el ID 5; el de la izquierda lo cruza una varilla y el de
  abajo está arrugado.
- **Agarre C:** 75° siempre, dedos paralelos a dos caras. Solo simulación. La altura de la varilla (288) es estimada: medirla antes de bajar.

### 15/12 (tarde): detector CW con cajas de 90 mm y marco blanco (ráfagas reales, sin robot)
- **Caja con marco salía 100 % «parcial»:** la tapa de una caja de 90 mm asoma ~60 px por encima del recuadro. `perfil.yaml: cw.margen_px: 70`.
- **El marco blanco partía la mancha negra** (tapa por un lado, caras por otro): con margen 70 salía 64 % «área pequeña». Nuevo
  `cw.marco_cierre_px: 15` (`detector_cw._con_marco`): une los trozos negros y suma el marco claro pegado a ellos, dentro del objeto.
- Resultado (fondo `fondo_cw.png`): caja con marco **0 % → 100 % NEGRO**, decide a los 10 cuadros, 0 cambios; negra lisa 59 % NEGRO
  (el resto: la caja se retira al final de la ráfaga); CW vacía 100/100 nada en dos ráfagas. La ráfaga «toma» 030904 es la CW vacía.
- **Recuadro más grande hacia arriba: peor.** Probado 112,130–447,342: la negra lisa cae a 3 % NEGRO (se une al ArUco 3 y la varilla,
  «área grande»); con y = 100–110 todo sale «parcial» (toca el borde de la imagen). Se deja el recuadro y se agranda solo el margen.
- Pose: la caja con marco ya llega a medirse (50 de 50 cuadros, antes 0), pero se rechaza por IoU: la calibración del 13/12 no vale
  con la cámara movida. PENDIENTE: calibrar con el robot; entonces el marco (`tapa_marco.py`) da el centro y el giro de la tapa.
- Pruebas de visión: 462 en verde. `test_tablero` (2) falla desde el cambio de la cinta a 255: el gemelo aún usa 295 (pendiente aparte).

### 15/12 (madrugada, mesa real): calibración con el robot y PRIMER AGARRE REAL con la cámara
- **Robot:** `estado` → `servidor_v4_auto`, AUTO, motores ON, ejes a ±0,006° del cero. Las 6 marcas a la vista: coinciden (usuario).
  Los «FALTA instalar la v5 / permitirAuto» de `estado` son falsas alarmas: sin `--modulo` compara con el v5.
- **Calibración cámara–robot:** 27 posturas `cal01`–`cal27` del 12/12 con la cola (CW vacía, puntas a Z 380/430/480). El detector de
  «puntas» tomaba el azul fijo de la mesa (pinza «NO SACAR», manguera) y las 27 salieron mal. Corregido en `calib_robot.detectar_puntas_pinza`:
  solo el azul que no está en `fondo_cw.png`, sobre la imagen SIN balance, y punta en el borde = rechazo. Resultado (`redetectar` + `resolver`):
  21 puntos, RANSAC descarta 2; **ajuste 0,62 / 1,12 mm, reserva 0,96 / 1,19 mm** (medio / máx), f = 715 px, cámara en (533, 217, 725) mm.
  Datos viejos (12/12 y la calibración del 13/12) en `sesion_cw/calib_robot_archivo_20261212/`.
- **Cinta a Z 295, no 255 (tapa de las cajas de 90 mm a 385).** Sin regla: con la calibración nueva la tapa con marco mide 57 × 55 mm si se
  supone a 345 y **50,1 × 49,8 mm** a 385; la caja mide 50. Confirmado con el robot: puntas a Z 384,7 (`bajar07`) a la altura de la tapa,
  aire a los dos lados. La varilla estimada pasa de 288 a **328** (33 sobre la cinta; sigue sin medir). `perfil.yaml: cinta_z_mm: 295`.
- **La cámara se movió dos veces** (16 px a las ~03:30, 10 px a las 04:15, al pulsar Iniciar cerca del soporte): se corrigió moviendo H,
  recuadro y fondo (`*_antes_corr10px_*.bak`). Tras la corrección, la pose volvió a ±2,6 mm de la anterior. **Fijar el soporte.**
- **Visión en vivo** (`brazo vision cw --sin-autocalib`: la autocalibración ArUco usa el registro viejo y pisaría la calibración): caja con
  marco NEGRO, pose por el marco, consenso 10/10, **X 552,0 · Y 101,5 · yaw −1,2°**, σ 0,03 mm.
- **Verificación en alto** (`ret_15042628_aprox`, punta a Z 455): «centrada sobre la caja, errores mínimos» (usuario).
- **Agarre C con `--devolver`** (`ret_15042856_*`, 16 propuestas, cada una con «si»): aprox Z 420, 10 bajadas de 5 mm hasta **Z 369,7**,
  cerrar (DO7 = 1), subir a 419,7, devolver a 371,7, soltar, subir. Todas «llegada», puntas en X 552,0 · Y 103,2 en todo el recorrido.
  **Primer agarre real guiado por la cámara: la caja se levantó y volvió a su sitio.** El usuario dice que podría haber bajado un poco más.
- **Pendiente:** el traslado gira la muñeca casi 180° (J4 0 → −104°, J6 0 → −70° y en el agarre J4 −135°): funciona pero no es lo óptimo
  (`objetivo_agarre` no elige el giro equivalente que menos mueve). `dejar` en el recipiente sin definir.
- **Giro de muñeca corregido (sin robot):** `proponer_retiro._comun` prueba todos los giros equivalentes válidos y, entre los que entran por
  la misma dirección (±5°), elige el de menor recorrido desde el reposo. Caja de la mesa: yaw TCP −1,2° → **178,8°**, verificación
  J4 −104 / J6 −70 (muñeca ~174°) → **J4 +76 / J6 −70 (~6°)**, recorrido 233° → 204°, 4 tramos en vez de 5; agarre completo igual
  (16 propuestas, mismas alturas). PENDIENTE probarlo en la mesa.
- **`./brazo.sh vision-recalibrar --perfil P`**: la recalibración en un comando (fondo nuevo + desplazamiento de la cámara + recuadro,
  archivo de la anterior, lectura de la postura y 5 propuestas a la cola, detección de puntas, resolver con `cinta_z_mm`). Con
  `--solo-resolver` sobre los datos de hoy reproduce 0,96 / 1,19 mm. PENDIENTE usarlo en la mesa.
- **`./brazo.sh vision-guardar-postura dejar --perfil P`**: lee los ejes con la cola y los escribe en `celda_profinet.yaml`.
- **04:34, colisión (no fue la cola):** `eventos` → 04:33:49 un cliente externo arrancó `Imt342JointServer.ServeJointOrders` (otro
  compañero llevó el brazo a [23, −10, 7,6, 0, 0, 0]); 04:34:00 **50204 supervisión de movimiento eje 5 → 10024 colisión**, retracción
  correcta. La cola, cuyo último movimiento fue 04:30, se quedó sin servidor (pcSeq ≠ rbSeq). La propuesta `pr15_a_reposo` se rechazó sola
  por la `partida` (J4 previsto −119°, real 0°). Después de eso la cámara se movió/giró (ArUco ~20 px) y la desconectaron.
- **La cámara no se puede fijar → autocalibración con ArUco** (sin robot): `vision-recalibrar` ahora termina registrando los ArUco que ve en
  el fondo (paso 6) y, si ve < 3, aparta el registro viejo para que no se use. Nuevo `./brazo.sh vision-preparar --perfil P` para cada
  uso: `aruco recalibrar --escribir` con la cámara y, si sale bien, abre la visión; si no, pide `vision-recalibrar`. **Hoy solo se lee el
  ArUco 5** (el de la izquierda lo cruza la varilla): PENDIENTE pegar 3–4 marcadores (ids 0, 2, 4; 50 mm) en partes fijas y planas,
  repartidos, y correr una vez `vision-recalibrar`.
- **ArUco nuevos pegados (usuario, 15/12)**: sin ver todavía (cámara y robot desconectados). Nuevo `./brazo.sh vision-inicio --perfil P`:
  red del robot, cámara, ArUco vistos (tamaño, reparto, `revision_aruco.png` anotada) y decide: registrados ≥ 3 → `vision-preparar`;
  sin registro + cola abierta → `vision-recalibrar`; si no, dice qué falta. Solo se aceptan ids 0–5 (DICT_4X4_50).
- **~05:40, cámara remontada → `vision-recalibrar` en la mesa (primer uso real):** RAPID estaba en `ServeJointOrders` (otro programa):
  Stop, cola relanzada con «Iniciar». 27 posturas, 21 detectadas (cal16–21: un dedo fuera del cuadro), RANSAC descarta cal01 y cal23.
  **Ajuste 0,70 / 1,42 mm, reserva 1,06 / 2,11 mm**, f 710 px, cámara en (537, 224, 723) mm. Recuadro llevado por base_link:
  [[130,183],[441,176],[457,320],[141,338]]. **ArUco registrados: 0 (Z 149), 3 (Z 179), 5 (Z 291)**, lado 50,0 mm.
  Comprobación solo con ArUco (`vision aruco recalibrar`, sin escribir): mismo centro de cámara, rms 0,22 px, error dejando fuera cada
  marcador 1,1 / 0,4 / 0,9 mm. La pieza verde (sensor) ya no está junto a la cinta. PENDIENTE: comprobar `vision-preparar` tras mover
  la cámara y la verificación en alto con la caja.
- **`vision-inicio` con la cámara movida otra vez (~05:50):** los 3 ArUco ubicaron la cámara sola (centro 537,224 → 526,213 mm, rms 0,34 px,
  dejando fuera cada marcador 2,7 / 0,6 / 1,3 mm). Faltaba llevar recuadro y fondo: `vision-preparar` ahora los arrastra
  (`recalibrar_camara.seguir_camara`: recuadro por base_link, fondo por la homografía de la cinta). Volvieron a poner la pieza verde del
  sensor: el fondo (sin ella) da «no_seguro» → hay que tomar «Fondo: CW vacía» de nuevo cada vez que cambie algo fijo en la CW.
- **~05:50–06:00, PRIMER CICLO REAL COMPLETO (mesa):** caja con marco en X 531,0 · Y 107,6 · yaw 2,7° (51,0 × 49,9 mm, σ 0,01 mm, fondo nuevo
  con la pieza verde). Verificación en alto con la muñeca corregida (yaw TCP −177,3°, 3 tramos, J4 + J6 ≈ 6°): «casi centrada». Agarre C
  sin devolver (13 propuestas): 10 bajadas hasta Z 369,6, cerrar (DO7 = 1 leída), subir a Z 419,6. RViz con `brazo sesion --v4` (sin
  `--v4` pediría instalar la v5) llevó la caja al recipiente; **`dejar` = [−69,93, 12,26, 41,85, 14,92, −34,46, 176,00]** (puntas en
  X 143 · Y −494 · Z 267, leída con la cola) y abrir (DO7 = 0): **la caja cayó dentro del recipiente.**
- **`sobre_dejar` calculada** (no llevada a mano): dejar + 180 mm en Z con la misma orientación, subiendo de a 10 mm con la IK (peor salto
  12,8°/paso, J5 pasa cerca de 0 y J4/J6 se reparten, J4 + J6 ≈ 188° constante): [−69,93, −3,725, 22,182, 103,996, −8,635, 84,241], punta Z 447.
  El recipiente está MÁS BAJO que la cinta: ir directo del agarre a `dejar` interpolando ejes baja la punta a Z 292–300 (rechazado por el
  piso 305) y la caja cuelga 75 mm más abajo. PENDIENTE en el generador: subir alto → `sobre_dejar` → bajada vertical a `dejar` → soltar →
  subir → reposo, con el piso de la caja (punta − 75 mm) y no solo el de la punta.
- **Presentación automática (decisión del usuario, 15/12):** `./brazo.sh presentacion` = una terminal, una contraseña, una confirmación
  (AUTO) y SIN «si»: cámara (ArUco o calibración rápida de 21 posturas), vista CW, fondo y ciclo automático (`ciclo_demo` + cola
  `--presentacion`/`--automatico`). Las comprobaciones de la cola siguen; cualquier fallo detiene el ciclo. Ruta al recipiente
  (`ruta_recipiente.py`): subir si hace falta → `sobre_dejar` (punta >= cinta + 75 + 20) → vertical a `dejar` → soltar → subir → reposo.
  Ensayo simulado: 2 cajas seguidas sin preguntas. Retiro del PLC: pasa por `sobre_dejar`. **PENDIENTE probar el modo automático en la mesa.**
- **16/12 (sin robot): soltar con la MUÑECA QUIETA y 15 mm más abajo** (pedido del usuario). `celda_profinet.yaml → recipiente:
  {punta_mm: [143.3, −494.2, 251.8], alto_sobre_mm: 180}`; `ruta_recipiente.proponer_punto` deja J4..J6 como al agarrar y calcula J1..J3
  (Newton con la FK) para ir alto, bajar en vertical (XY ±0,3 mm) y subir. Probado con cajas a yaw −40/0/2,7/20/40: muñeca idéntica.
  (yaw −20: la verificación desde el reposo rechaza por 2 mm de piso de traslado; ya pasaba antes.) Las posturas fijas dejar/sobre_dejar
  quedan como respaldo de la secuencia del PLC.
- **16/12, botón INICIAR del tablero** (vista Control): verifica IP, pings IRC5/PLC, cámara, RAM, procesos, RWS (módulo v4, AUTO, motores,
  RAPID) y la casilla del operador; lanza el servicio `presentacion` con la contraseña por stdin (no se guarda). Probado sin robot ni
  cámara: no deja iniciar y explica cada punto. Traspaso: `docs/historico/TRASPASO_2026-12-16.md` (incluye el plan LSPB por EGM).
- **16/12 (sin robot ni PLC): celda con PLC** (decisión del usuario: el PLC avisa «caja detenida» y recién entonces actúa el robot).
  `puente_plc.py`: servidor TCP 2000 con el telegrama de 4 B del 8/12 (reusa `plc.transporte` y `celda_profinet.telegrama`), color de
  la vista CW (negra solo con pose confirmada y agarre posible; sin decisión en 10 s → no segura) y retiro con `ciclo_demo.retirar`.
  Prueba por TCP con `LogicaPlc`: caja 1 negra retirada (`RB_RetiroCompleto`), caja 2 blanca sin mover, 0 fallas. `--plc` en
  `presentacion`, casilla «con PLC» en INICIAR (PLC obligatorio y puerto 2000 libre). PENDIENTE: PLC real y su T_Retiro ≥ 180 s.
- **16/12, cuadre con `proyectoPLC`:** ninguna rama (local ni GitHub) tiene commits del PLC que no estén en `vision`. Proyecto TIA vigente:
  `comunicacion_SIM_2026-12-08/comunicacion_SIM.ap20`. `DB_Receta`: T_Vigilancia 10 s (solo cintas), T_Robot 15 s (el puente contesta
  < 10 s), **T_Retiro 60 s: no alcanza** → 300000 ms en Ajustes. Retiro acortado: bajada al agarre de a 10 mm y recipiente de a 20 mm
  (37 movimientos por caja, antes ~60); el puente registra cuánto tarda cada retiro. Plan de pruebas: `docs/historico/PRUEBAS_FINALES_2026-12-16.md`.
- **16/12, primera prueba con el PLC real conectado (sin mover el robot):** enlace TCP ACTIVO al primer intento; 13 cajas leídas
  (blancas y no seguras) con respuesta y acuse correctos. Pero el PLC estaba en **MODO CÍCLICO** (`PLC_ModoCiclico = 1`: el robot no
  retira nunca, CX/CW devuelven la caja) y RAPID corría **otro programa** (`ServidorAutomatico`) mientras el puente daba `RB_Listo = 1`.
  Corregido: `RB_Listo` sigue al robot real (RWS cada 2 s; durante un retiro no cae), aviso de modo cíclico, y la decisión de color
  cuenta solo después de `PLC_CajaEnLectura` y repetida igual 1,5 s seguidos. La negra lisa sale «sin confirmar 0/10» → usar la de marco.
- **16/12:** el HMI llama «Falla: sin retiro» a `T_Retiro` y solo admite hasta **99999 ms**. El puente ahora envía `RB_RetiroCompleto` y
  `RB_FueraDeZona` apenas la caja queda en el recipiente y el brazo sube (etapa «salir», fuera de la zona de la CW); la vuelta al reposo
  sigue después y la caja siguiente espera a que termine. El tiempo hasta «soltada» queda en el registro. Con el HMI en FORZADO el PLC
  usa «Resultado manual» (Blanca) y en modo cíclico la negra sale por la ruta blanca: por eso CW se activaba; no es un fallo del PLC.
- **Incidente 16/12:** un ensayo simulado con `--plc` escuchaba en 0.0.0.0:2000 y el PLC real se conectó a él (~80 s, resultados
  simulados). Corregido: el ensayo escucha en 127.0.0.1:2001.
- **16/12, «blanco» sin caja:** con la luz de la mesa la cinta clara (L > 60, croma < 25) pasaba por blanca; al tomar el fondo con la CW
  vacía, `_revisar_fondo` lo descartaba («el fondo ya contiene un objeto de 16700 px») y el detector seguía con el fondo viejo → «blanco»
  sin nada. Ahora el fondo confirmado por el operador (`fondo_cw.png`, botón o INICIAR) se usa siempre (`DetectorCW(..., confiado=True)`);
  la comprobación queda solo para `referencia_camara.png`. El PLC seguía en MODO CÍCLICO.
- **16/12, caja negra LISA con la luz de la mesa (solo cámara):** salía «no_seguro/color_oscuro» (croma 26,6 > 25) → `perfil.yaml cw.croma_negro_max: 35`.
  Luego NEGRO pero el consenso se reiniciaba por «hay algo más que la caja» (primer plano 11,6 kpx / caja 9,2 kpx = 1,26 > 1,25: sus caras
  laterales) → `ConfigRobusta.primer_plano_max` 1,6. Con eso se confirma 10/10 en X 530,7 · Y 116,2 · yaw 80–83° (σ < 0,2 mm). El ciclo
  tolera parpadeos de la confirmación de hasta 1 s y 3° de giro (`ciclo_demo.HUECO_S`, `TOL_DEG`).
- **15/12 19:30–19:33, calibración con el brazo (mesa, 27 posturas, sin fallas):** aceptada con 10 puntos de ajuste y 2 de reserva (reserva 1,03 / 1,36 mm);
  RANSAC descartó 13 de 25: la varilla o la manguera cortan un dedo en la imagen (~27 px de error repetido). Comprobación aparte: coincide a
  ≤ 0,6 mm con la ubicación anterior por ArUco en la zona de la caja (Z 385). ArUco 0, 3, 4 y 5 registrados de nuevo.
- **15/12 19:38, agarre con CHOQUE (caja negra lisa, X 527,0 · Y 109,2 · yaw −68,8°, girada ~21°, junto a la pieza verde):** verificación y bajada hasta
  Z 369,4 con todas las llegadas bien, pero el dedo de abajo empujó la caja (no se cerró la pinza). En la foto a 75° los dedos están ~5 mm
  corridos en el eje y de la herramienta; a 35° (cal14) estaban centrados. Holgura real ~1–3 mm por lado.
- **19:43, vuelta a cero** deshaciendo la bajada y **foto de control en cal14**: los dedos no se corrieron de lado (~0,5 mm) pero el de abajo
  sobresale ~4–5 mm más a lo largo que a las 19:33. PENDIENTE: revisar ese dedo en su soporte, si la pinza toca la varilla al
  bajar, y medir el desfase a 75° en alto (sin contacto) antes de repetir. **El agarre automático sigue sin lograrse.**
- **19:46–19:52, desfase de los dedos a 75° medido con fotos en alto** (sin contacto, la varilla no tiene que ver): se corrigió por pasos sobre la caja
  (Z 455 → 410 → 400) hasta dejarla entre los dedos. `perfil.yaml agarre.desfase_dedos_mm: [-0,03, 1,71]` → **[-0,03, −5,4]**. Vale para la
  calibración de las 19:33 y la pinza a 75°; volver a medir si se recalibra o se toca la pinza.
- **19:52:56, AGARRE REAL LOGRADO (caja negra lisa, X 543,3 · Y 105,7 · yaw 3°):** bajada a Z 369,7 sin chocar, pinza cerrada (DO7 = 1 leída) y caja levantada
  a Z 419,6, con un «si» por etapa. **No llegó al recipiente:** el operador pulsó Stop en el viaje (punta en X 489 · Y −223 · Z 426, fondo de la caja
  ~Z 351) porque casi choca con un motor. Desde entonces: `recipiente.z_viaje_mm: 560` (sube recta, viaja alto y recién ahí baja; mínimo 500 o rechaza) y
  `agarre.profundidad_mm: 40` (antes 25: la agarraba muy arriba). Las dos solo en cálculo; PENDIENTE probarlas en la mesa y medir la altura del motor.
- **15/12 noche, ciclo rápido sin permisos (solo simulación):** subir, viajar y bajar al recipiente con la MUÑECA QUIETA (a Z 560 la pinza queda a ~89°);
  `ciclo_demo.aligerar` quita paradas si ir directo se aparta <= 1 mm junto a la caja o <= 6 mm por el aire: 62 → 22 órdenes; `--velocidad-viaje`
  (30 %) en los tramos por el aire. Estimado con los tiempos de la calibración (~1,5 s fijos por orden): 180 → 69 s por caja, 59 s hasta salir del
  recipiente (T_Retiro del PLC 99,999 s). El automático lee la pinza real (DO7) y **no empieza si el brazo no está en cero**. Con el PLC simulado: negras
  retiradas y blancas sin mover, 0 fallas. La ubicación por ArUco coincide a 0,2 mm con la calibración de las 19:33. PENDIENTE: mesa.
- **15/12 20:30, viaje más alto (usuario: «a 20 cm»):** `z_viaje_mm` 560 → **620**; el fondo de la caja pasa a >= 258 mm sobre la cinta (cálculo, caja rígida). Si el brazo no llega a 600 se rechaza. `--pinza-vacia` abre la pinza al empezar.
- **15/12 20:21–20:23, PRIMER CICLO AUTOMÁTICO REAL COMPLETO, sin «si»** (`presentacion --velocidad 15 --velocidad-viaje 30 --pinza-vacia`): caja negra en
  X 542,6 · Y 106,2 · yaw 4,9° → agarre a Z 354,6 (40 mm bajo la tapa) → viaje a Z 620 sin tocar el motor → caja DENTRO del recipiente (usuario) → vuelta a cero.
  El registro tiene UNA caja. Tiempos: verificar 15 s, bajar 18, agarrar 9, viaje 48, soltar 1, salir 15, volver 21 = **128 s** (107 s hasta salir).
- **Más lento que lo estimado (72 s):** los tiempos cuadran con el selector de velocidad del FlexPendant a ~40 % (deducido, no leído; otra persona usó el
  robot antes). La cola ahora lo lee (`/rw/panel/speedratio`) y lo avisa; con `--plc` no empieza por debajo de 70 %. PENDIENTE comprobar esa lectura.
- **15/12 20:29–20:31, primera caja negra con el PLC real: el PLC la EMPUJÓ** porque el puente contestó «no_seguro» (pose sin confirmar en 10 s). El brazo no se
  movió. Selector del FlexPendant leído: **30 %** (explica los 128 s de las 20:23). Causas y arreglos (solo en cálculo e imágenes; PENDIENTE mesa):
  1. Protocolo: negra segura por color → se contesta «negro» y la pose se mide después (hasta 25 s, el PLC espera); si no hay pose, falla, nunca «no_seguro».
  2. `cw.L_negro_max` 25 → **42**: la segunda caja negra mide L 25–35 (mediana 28). Con su imagen real: antes nunca confirmaba, ahora en 10 medidas.
  3. La cinta AVANZA con el PLC y el tramo que queda tiene otro tono, más el brillo de la lámpara: salía como objeto. `cw.cinta_croma_min: 30`,
     `cw.piston_verde_a: 25` (la pieza verde ES el pistón que empuja) y el brillo irregular junto a una negra no cuenta.
  4. `python -m mover_cola` duplicaba el módulo: el puente nunca veía al robot real (RB_Listo siempre 1) ni el selector. Con PLC exige >= 50 %.
- **Hay DOS cajas negras:** la de ~90 mm de alto (agarrada a las 19:52) y otra, en la foto de las 20:20, que encaja como **cubo de 50 × 50 × ~50** (bordes 51 × 47, cobertura
  1,00; como caja de 90 daría 44 × 40). El programa supone 90 mm: con el cubo la pinza cerraría en el aire. Ahora lo avisa y no mueve el brazo.
- **15/12 20:51, PRIMER AGARRE MANDADO POR EL PLC REAL** (selector 100 %): caja detenida → «negro» → el PLC esperó sin empujar → pose X 518,2 · Y 113,7 · yaw 88,7°
  en < 1 s → bajada, pinza cerrada y caja levantada en ~22 s. Cortado con Ctrl-C en la PC durante el viaje a Z 620 (punta hacia X 318 · Y −410): no llegó a soltar.
  El automático ahora anula las órdenes que hubieran quedado pendientes de otra sesión.
- **15/12 ~20:52, CHOQUE: HERRAMIENTA ROTA** (aviso del usuario; ciclo con el PLC, selector 100 %, 15/30 %). El registro no marca el golpe: todas las órdenes dan «llegada»
  hasta el Ctrl-C en el viaje (Z 620, J1 ≈ −37°). Lugar y momento SIN CONFIRMAR. Lo más probable por geometría: la BAJADA. La caja quedó en Y 113,7 y el dedo de abajo
  bajó a Z 345 ocupando X 451–522 · Y 144–152, justo en la esquina del pistón verde (frente en X ≥ 521 · Y 144) y junto al codo de la varilla: holgura 0.
  En el agarre bueno de las 20:22 (caja en Y 106,2) ese dedo estaba en Y 130–143. Imagen: `sesion_cw/choque_20261215_2052_dedos.png` (verde: 20:22; rojo: 20:52).
  El generador NO comprueba pistón, varilla ni motor, y desde esta noche bajaba 15 mm más. Ciclo con robot real BLOQUEADO (`sesion_cw/CICLO_BLOQUEADO.txt`).
  PENDIENTE: confirmar el punto del golpe; reparar; medir altura de pistón, varilla y motor; zonas prohibidas en el generador; recalibrar y medir el desfase.
- **15/12 ~21:10, frenos nuevos (solo cálculo e imágenes):** `seguridad_pinza.py`. (1) Zonas prohibidas para los dedos (`celda_profinet.yaml → obstaculos`): rechaza la bajada
  del choque y también la de las 20:22, que pasó a 1–2 mm del pistón. Con la caja derecha hace falta **Y <= 100**; la cinta la viene dejando en Y 106–114.
  (2) Antes de bajar, en alto: cierra, abre y la cámara exige que los dedos se separen >= 3 mm (DO7 = 0 no prueba que abran; el usuario cree que bajó cerrada).
  Alturas de pistón y varilla SIN MEDIR; el cuerpo de la pinza y el motor no se modelan. El usuario avisa que la herramienta ya está reparada: falta medirla.
- **15/12 21:05, pinza REPARADA, medida en alto a 75°:** caras interiores en el mismo sitio que antes del choque (±0,4 mm), abertura ~53 mm, cierra y abre 9,7 mm (repetibilidad
  0,1 mm), dedos 160 / 163 mm. El desfase guardado (−5,4) sigue, pero el usuario ve la pinza corrida a la IZQUIERDA mirando desde atrás del brazo (+Y, lado del
  pistón): PENDIENTE medirlo sobre la caja antes de desbloquear.
- **Caja de 90 mm con tapa negra y costados claros:** «marco» tomaba el costado por un marco (58 × 54 mm). `pose_robusta._por_tapa` mide la tapa: ráfaga real 10/10, ±0,1 mm.
- **21:10, pistón EXTENDIDO sobre toda la cinta** (visto en la cámara). Freno nuevo: si la cabeza verde no está en su sitio, no sale ni baja.
- **15/12 21:40, bajada y agarre lentos (usuario: «cuando esté llegando a la caja y quiera agarrar, lento»):** tercera velocidad. Las etapas `bajar` y
  `agarrar` van marcadas `lento` y la cola usa `--velocidad-agarre` (presentación y tablero: **5 %**, nunca más que `--velocidad`). Ensayo con PLC
  simulado: negras retiradas, blanca sin mover, 0 fallas. Hace más largo el retiro: vigilar «Falla: sin retiro» (99 999 ms). PENDIENTE: mesa.
- **15/12 21:45, bloqueo quitado por decisión del usuario** («vamos directo con el plc»), sin medir el desfase de los dedos sobre la caja
  (`sesion_cw/CICLO_BLOQUEADO_quitado_20261215_2145.txt`).
- **15/12 21:47–21:48, PRIMER CICLO COMPLETO CON EL PLC REAL:** caja negra detenida por el PLC → «negro» → X 541,3 · Y 92,6 · yaw −4,4° → prueba
  de apertura en alto ✔ → bajada al 5 % → agarre a Z 354,6 → recipiente con la muñeca quieta → soltada a los **76 s** → `RB_RetiroCompleto`
  → reposo en 10 s → el PLC siguió con la siguiente. Selector del FlexPendant 100 %.
- **21:50 y 21:52, dos negras RECHAZADAS sin mover** por la zona del pistón: quedaron en Y 106,9 y Y 110,0 (un dedo pasaba a < 5 mm del frente
  del pistón, Y 143). Probado sin robot: los cuatro giros de la tapa cuadrada dan la misma entrada (el generador ya elige el mejor), así que
  girar no ayuda. Con la entrada actual hace falta **Y <= ~100**. **21:53:** una negra sin posición confirmada en 25 s (sin diagnosticar; la vista se cerró).
- **15/12 22:00, «no seguro» con la caja negra (causa encontrada):** al relanzar, el fondo de la CW se tomó con la caja rechazada TODAVÍA en la
  cinta: la caja pasó a ser «fondo» (no se veía) y el hueco salía como objeto claro (L 92, croma 24) → `no_seguro/color_desconocido`. Muy
  probablemente también la «sin posición confirmada» de las 21:53. Arreglo: `presentacion.esperar_cw_vacia` no toma el fondo mientras el
  recuadro tenga > 10 % oscuro (CW vacía 3,5 %, con una caja 22 %) y avisa «HAY ALGO EN LA CW». Fondo retomado a mano con la CW vacía → «sin objeto».
- **15/12 22:15, cajas junto al pistón (sin robot):** con la pinza a 75° (entrada radial) los dedos quedan a los costados ±Y de la caja; el
  límite calculado es **Y ≈ 100** (Y 99 pasa, Y 102 no, X 520–545). La entrada de costado (dedos a lo largo de la cinta) agarra, pero desde
  esa postura (J2 54, J5 99) el brazo solo sube la caja a Z ~470–520 y el viaje exige 600: no sirve sin reconfigurar la muñeca con la caja
  colgando (no probado). El rechazo ahora dice la Y de la caja y el límite. PENDIENTE (mesa/celda): que la caja pare en Y <= 100 (guía de la cinta).
- **15/12 22:30, panel (usuario: «todo desde el HTML, intuitivo» y «se va un poco a la derecha mirando de frente al brazo»):** la tarjeta de INICIAR
  pasa a tres pasos (Preparar · Elegir cómo: velocidad, cámara con ArUco o calibración completa con el brazo, conectar con el PLC · Iniciar con la
  contraseña), con indicadores en vivo de Cámara, Robot, PLC y Caja. **Corrección del agarre** con flechas, mirando DE FRENTE al brazo
  (`sesion_cw/correccion_agarre.yaml`, ±15 mm, se suma a la posición medida antes de planear y de los frenos). Queda en 0: el corrimiento no se midió;
  ajustarlo tras ver una caja. `presentacion --calibrar-robot` = calibración completa (sin ArUco). PENDIENTE: probar en la mesa.
- **15/12 22:45, ¿agarre desde arriba? (usuario):** simulado con las cajas rechazadas: con la pinza VERTICAL el brazo no alcanza (hombro–muñeca
  0,66–0,69 m; máximo 0,58 m: la caja está al borde del alcance y la pinza mide 168 mm); a 30° no alcanza o el dedo vuelve a quedar junto al
  pistón. La pinza en C (75°) es la única que llega. Para cajas en Y > 100 falta MEDIR la altura de la cabeza verde del pistón: la zona
  prohibida la supone hasta Z 420 y el dedo de abajo baja a ~Z 345; si la cabeza es más baja, la zona se achica y entran más cajas.
- **Tiempo (ciclo real 21:47, 85 s hasta el reposo):** verificar 13 s, prueba de apertura ~3 s, bajada 17 s (toda al 5 %), agarre 9, viaje 25,
  salir 7, volver 10. Cambios: solo el tramo que llega a la caja al 5 % (el de 60 → 25 mm sobre la tapa, a la normal); prueba de apertura con
  fotos en la 1.ª caja y cada 10 (DO7 físico se lee siempre); panel por defecto a 15 % (30 % por el aire). PENDIENTE: medir en la mesa.
- **15/12 23:00, pistón MEDIDO (usuario, regla):** la cabeza verde va de 1 a 5 cm sobre la cinta → zona `z: [300, 345]` (antes [0, 420] supuesta).
  El dedo pasa por encima en todo el recorrido; solo al agarrar a 40 mm bajo la tapa baja a Z 349. Si la caja está junto al pistón se agarra a
  **30 mm** (`ciclo_demo.PROFUNDIDAD_JUNTO_PISTON`, `--profundidad-mm`): simulado, libra hasta Y 114 (antes el límite era Y 100).
- **Movimiento más fluido (usuario: «sin saltos de 40°, que no acelere en la aproximación»):** entre cajas el brazo espera con la muñeca ya como
  en el agarre en C (`ruta_recipiente.Q_ESPERA` = [0, 0, 0, 70, -25, -60], punta X 520 · Y -95 · Z 665): la ida y la vuelta mueven casi solo J1–J3
  (antes J4 ~80° y J6 ~70° de ida y otra vez de vuelta). La primera caja sale de cero; el inicio acepta cero o la espera. La ida hasta encima
  de la caja va a la velocidad normal, no a la de viaje.
- **Calibración de la herramienta (una vez por sesión, desde el panel):** `ajuste_agarre.py`. Con una caja negra quieta, el brazo se pone encima
  (60 mm); el operador corrige con las flechas mirando DE FRENTE (cada flecha suma 1 mm y el brazo se recoloca), «Más cerca» baja a 25 mm,
  «Terminar ajuste» guarda y lleva el brazo a la espera. Con PLC, después pide sacar la caja. Probado con el robot simulado. PENDIENTE: mesa.
- **16/12 00:07–01:05, cámara movida (más lejos) y calibraciones malas:** solo se veían 2–3 ArUco → calibración RÁPIDA con el brazo (14 posturas,
  9 útiles, todas a Z 380/480). La focal queda indeterminada con tan poca profundidad: salió 450 (límite inferior de la búsqueda) y luego 1060;
  el recuadro de la CW cayó del otro lado del pistón y los límites de área eran los de la cámara vieja → «no seguro / área pequeña».
  Arreglos: la zona de la CW se guarda en mm (`recuadro_cw.yaml → zona_base_mm`, X 429–631 · Y 44–164, sacada de la calibración buena del
  15/12 21:59) y se proyecta con la calibración vigente; los límites de área salen de proyectar la caja con la cámara (0,6–2,0 veces);
  búsqueda de focal desde 300 px; sin ArUco suficientes se hace la calibración COMPLETA, no la rápida. Registro de ArUco malo apartado.
  Con el registro bueno (0, 3, 5) y K 695 la caja sale NEGRO 10/10 pero mide 67 × 55 mm (escala floja con 3 marcadores): no se mueve.
  PENDIENTE: calibración COMPLETA con el brazo (27 posturas) desde el panel.
- **16/12 00:35–01:10, ajuste y primer agarre con la cámara nueva:** la calibración COMPLETA (27 posturas, f 505, 1,7 mm) igual deja todo
  corrido 3–5 cm y la caja mide 47 × 43: `calib_robot.detectar_puntas_pinza` toma como punta el píxel MÁS A LA IZQUIERDA de cada dedo, lo que
  valía con la cámara de ayer; ahora los dedos se ven en diagonal (en cal14 ni ve los dos). PENDIENTE: punta = extremo a lo largo del dedo.
  Con el ajuste en alto el operador centró la pinza (corrección hasta 50 mm). «Agarrar esta caja»: ciclo completo, pero bajó solo a Z 365
  (30 mm bajo la tapa) porque la regla del pistón saltó (caja en Y 127 en las coordenadas de hoy) y la caja quedó en la CW. Los ArUco comunes
  con ayer (3 y 5) aparecen girados +2,2° / +2,9° alrededor de la base: las coordenadas del robot pueden haber cambiado («el brazo se
  recalibró»); zonas prohibidas y recipiente siguen en las de ayer. Nuevo: profundidad del agarre ajustable (20–55 mm) y «Guardar ajustes».
- **16/12 01:15, pistón en las coordenadas de HOY:** entre la caja y la cabeza verde hay 2–3 cm (usuario) con la pinza centrada en Y ≈ 127 →
  frente del pistón Y 172 (antes 143), X 514–571; varilla ±5 mm. Simulado: hasta Y 127 se agarra a 40–45 mm bajo la tapa; más cerca del
  pistón, a 30 mm (pasa por encima). El recipiente (X 143 · Y −494) sigue en las coordenadas de ayer: mirar dónde suelta.
- **16/12 ~01:30, AGARRE REAL con la cámara nueva** (ajuste con flechas, corrección x −18 · y −17, profundidad 50, guardado): agarró la caja
  pero solo de la esquina; el operador alineó a ojo porque en el ajuste no se puede bajar más que a 25 mm sobre la tapa. Lento. Con varias cajas
  del mismo tamaño la visión dice «fuera de rango» (sin diagnosticar). Siguiente sesión: `docs/historico/PROMPT_SESION_SIGUIENTE.md`.
- **16/12 01:45–02:35 (sin mover el robot; fotos de la mesa):** calibración rehecha con las 27 fotos de las 00:34. `puntas_pinza.py`: punta = extremo a lo
  largo de cada dedo, las dos por separado. 46 de 52 puntas, ajuste 1,02 mm, reserva 1,22 mm (máx. 3,16), f 515,5, cámara en (559, 205, 776). La caja real
  de la cinta mide 50,8 × 50,1 mm, bordes a 0,56 px (antes 47 × 43). «Fuera de medida» era esa calibración; además el área mínima (3979 px) rozaba la de la
  caja (4684 px). Zona de la CW, pistón (frente Y 175,5 · X 523–560) y varilla (X 466–469, altura 328 SIN medir) vueltos a ubicar.
- **Desfase de dedos:** con la cámara del 15/12 rehecha igual, la foto de las 19:39 a 75° da −1,4 mm (±1), no −5,4. Flechas en 0. Respaldo: `sesion_cw/respaldo_20261216_0220`.
- **Varias cajas iguales** (imagen compuesta con la caja real): separadas, pegadas y tres en fila → toma la primera. PENDIENTE con cajas reales.
- **Agarre junto al pistón** (cálculo): 210 de 210 combinaciones X 515–590 · Y 115–150 · giro ±40° libran el pistón a 60 o 32 mm.
- **Celda en ROS 2** (`docs/CELDA_ROS2.md`), solo simulada: 10 cajas seguidas con el PLC simulado por TCP, 0 cortes. Tiempo estimado por caja ~60 s
  (15/30/5 %) o ~50 s (`--rapido`, 20/45/8 %); el último real fue 76 s. PENDIENTE: todo con el robot real, incluido el autocentrado.
- **16/12 03:13–03:52, celda ROS 2 con robot, cámara y PLC reales:** blanco y no seguro bien (confirmado por el usuario). Negra: 4 intentos frenados sin bajar
  por comprobaciones falsas, corregidas con fotos de la mesa (medida con una marca pegada al borde → cuadrado de 50 × 50 encajado en la tapa, 100/100 cuadros;
  dedos a 75° → `dedos_imagen.py`, apertura real 10,4 mm; lazo de centrado que medía un desvío fijo). Pistón encontrado girado y 10 mm más adentro:
  ahora se mide en cada arranque.
- **03:43, primera bajada:** centrada a 0,1 mm, pero a 32 mm bajo la tapa el agarre quedó flojo (usuario: «casi la agarraste, baja 1 o 1,5 cm más»); el reintento
  automático funcionó. Total 130 s hasta soltar: pasa de los 99,999 s de T_Retiro.
- **03:50–03:52, CICLO COMPLETO al primer intento:** caja contra el pistón (X 537,9 · Y 144,4 · giro 7,8°) → centrado 0,1 mm → apartada 16 mm → agarre a Z 348
  (47 mm bajo la tapa) → recipiente → soltada a los **82 s** → `RB_RetiroCompleto` → cero en 6 s. La cámara ya no vio la caja en la CW al terminar.
  PENDIENTE: que el operador confirme que cayó dentro del recipiente; repetir con tres cajas seguidas; medir la altura de la varilla.
- **16/12 03:50–03:55, TRES CAJAS NEGRAS SEGUIDAS al primer intento** (registro y usuario: «éxito total todos los agarres»), todas contra el pistón:
  agarradas a Z 348 tras apartarlas. Recipiente en su sitio.
- **16/12 tarde (solo cálculo y simulación; pedido del usuario):** primera bajada 32 → 37 mm y segunda 47 → 57 mm. En 45 posiciones (X 515–565 · Y 135–148 ·
  giro 0/8/−30°) la primera siempre cabe a 37 (el dedo pasa ~2 mm sobre la cabeza verde) y la segunda a 57, salvo giro −30° con X ≤ 525 (52). La pinza pasa a
  11–17 mm de la varilla, cuya altura (328) sigue ESTIMADA. Tiempos del modelo contra el registro: recipiente 16,0/16 s, salir 5,0/5, volver 6,8/7.
  Velocidades nuevas, módulo v6 y baile en `docs/CELDA_ROS2.md`. PENDIENTE: todo en la mesa.

## 17/12: cámara movida durante la presentación (fotos del 16/12, sin mesa)

- Marcadores en 11 posiciones de cámara, error en fotos reservadas: 0,85 → 0,29 px (peor 1,12 → 0,60). Lente: focal 529,8 px, k1 −0,062. El papel del
  marcador 3 está doblado (esquinas hasta 1 px corridas, siempre igual).
- Puntas de la pinza de la calibración con el brazo (52): 2,18 → 2,15 px. Foto de las 19:40 (no usada): corrimiento de los dedos −1,32 → −1,19 mm. Sin
  distorsión de lente los ArUco cuadran igual pero los dedos salen 6 mm corridos: por eso k1 va libre y se comprueba con las puntas.
- Cinta vacía que pasa por «blanca» con el balance fijo: 14–69 % según la vista. Menos azul que el papel: cinta 0,20–0,40 (mediana), papel 0,02–0,11.
- CW vacía con un fondo de otra posición de la cámara (132 pares de fotos reales, trasladado): 42 → 118 «nada», ninguna «blanco» (antes 12). Los 14 restantes salen
  «no seguro» o «parcial» hasta que el fondo se renueva.
- Repetición de las 9 posiciones con cajas dibujadas en perspectiva: color correcto 0/27 con el código de la presentación, 27/27 con el nuevo;
  posición de la negra: media 0,8 mm, máximo 1,8 mm. La caja es un dibujo: falta repetirlo con cajas de verdad.
- Ráfagas etiquetadas del 13/12: sin cambios (blanco 99/99, cartón nunca negro ni blanco).
- Apertura vista por la cámara (19:40): abierta −6,1 mm, cerrada sin caja −16,6 mm.

## 18/12: qué falló el 17/12 (leído de los registros, antes de ir a la mesa)

- **`IndexError` de las 19:14:** el cálculo vuelve copiado de otro proceso y se comparaba con `is not`. Solo con la caja lejos del pistón. Corregido, con prueba.
- **Pinza cerrada sin la caja:** 4 de 4 intentos a velocidad normal (30/70/10) y 0 de 2 a lenta (15/30/5), todos con la caja contra el pistón. El 16/12 19:39 una
  salió bien a normal. La caja no se movía al arrastrarla; por qué, sin demostrar. Desde 39d8544 la cámara mira dónde quedó: PENDIENTE en la mesa.
- **18/12 10:13–10:16, mesa (velocidad normal, con PLC), dos cajas contra el pistón.** La primera: los dedos se cerraron 5,6 mm y el programa la dio por entregada en
  64 s (sin confirmar por el operador: él dice que no la agarró). La segunda: **video de la cámara** — la pinza sujeta la caja de arriba y, al arrastrarla, la caja SE
  INCLINA en vez de deslizar; al abrir vuelve a su sitio. Después bajó «donde debía quedar» y un dedo cayó sobre la caja; el robot se detuvo solo (faltaban 0,023°).
  Subido recto y llevado a cero con `/celda/mover`. Esto explica los cierres en el aire del 17/12.
- Cambios (simulado; PENDIENTE mesa): se alza 12 mm antes de correrla y se apoya; tras apartarla se mide aunque el dedo tape parte de la tapa; si no se ve, vuelve a
  cero en vez de bajar; un ArUco tapado por el brazo ya no dispara la recalibración a mitad del agarre.
- **18/12 10:47, con el alzado de 12 mm:** la caja (Y 143,8) tampoco se movió (Y 145,4 después). La cámara lo vio, la agarró donde estaba a 37 mm, la perdió (dedos 7,1 mm) y
  el brazo volvió solo a cero. No hay video. Sujetando a 37 mm los dedos sí aprietan (cierre igual al de los agarres buenos), pero la caja no acompaña.
- **10:49:** caja girada 43° contra el pistón: la pose no se confirma en 25 s; el brazo no se movió. Silueta: caja de 80–90 mm de alto, no un cubo de 50.
- Calculado (X 520–555, giro 0 y 8°): hasta Y 134 se agarra a 57–60 mm de una vez, sin apartarla. Son ~1,6 cm o más entre la caja y la cabeza verde.
- **18/12 10:56, CAJA AGARRADA (video y usuario), pegada al pistón (Y 152,6), velocidad normal:** apartarla no la movió (0 de 25 mm); la cámara lo vio y se levantó directo desde ahí
  a 37 mm bajo la tapa (dedos 5,6 mm). Soltada a los 64 s. El usuario pide tomarla más abajo: con la caja contra el pistón el dedo ya pasa a ~2 mm de la cabeza verde.
- Cambio (simulado; PENDIENTE mesa): `ciclo_demo.APARTAR = False`: no se aparta, se levanta directo, y así da el tiempo para un segundo intento.
- 18/12 (tarde, simulado; PENDIENTE mesa): modo **solo robot** (`./brazo.sh solo-robot [--rapido]`, en el panel «Solo robot (sin PLC)»). Con la caja a 2 cm o más del pistón
  se agarra honda sin apartarla. En un ensayo se perdió la respuesta de una orden entre nodos y la celda quedó esperando con la caja agarrada: ahora sigue con el resultado del registro.
- **18/12 18:50–19:07, mesa, solo robot a velocidad NORMAL:** la caja junto al pistón (Y 137–143) no se dejó alejar ninguna vez; se tomó a 37 mm: una se cayó al alzarla (18:53, dada por
  entregada; corregido) y cuatro cierres en el aire. A las 19:05, separada a mano, RAPID se detuvo 2 mm antes de terminar la bajada (error de TORQUE en el FlexPendant: contacto; probable con la varilla, la base de los dedos estaba sobre ella por los 15 mm extra, sin confirmar). El usuario: «bajó muy rápido».
- **Comparación de registros:** los agarres seguidos sin fallas (3 el 16/12 03:51–03:55 y 2 el 17/12 19:07–19:08) fueron TODOS en Lenta (15/30/5) y arrastrando la caja; en Normal, 4 de 4 fallaron el 17/12.
  Se vuelve a eso (Lenta por defecto en el panel, arrastre sin alzar, punta al centro). PENDIENTE mesa.
- **18/12 19:20–19:27, video, la causa de los cierres en el aire:** el dedo que se ve ARRIBA en la imagen (lado -Y) se montaba sobre el borde de la tapa; el de abajo pasaba con espacio de sobra.
  En el agarre bueno (19:23:24, Y 121,6, 37 s, velocidad normal) ese dedo baja por detrás de la caja y la tapa lo tapa. Al cruzar la altura de la tapa: falló = pisa 3 mm / sobran ~11; agarró = 0 / ~7.
  Corrección `ciclo_demo.LATERAL_MM = 5` hacia -Y después del centrado (simulado; PENDIENTE mesa). Explica también el torque de las 19:05 mejor que la varilla, sin confirmar.
- **18/12 19:29, MESA, con LATERAL_MM = 5 (solo robot, velocidad NORMAL 30/70/10):** caja en Y 130,8, al primer intento, 45 s. En el video los dos dedos pasan libres, el de arriba por detrás de la
  tapa, y la caja sube derecha (dedos 3,6 mm, el cierre más apretado del día). Salió en Normal: la causa de las fallas era el corrimiento, no la velocidad.
- **18/12 19:29–19:37, última tanda (solo robot, normal, LATERAL_MM = 5), del registro:** 5 cajas entregadas. Las 3 primeras al primer intento (45, 43 y 41 s; Y 130,8 / 129,0 / 139,7). La 4.ª
  (Y 148,0, junto al pistón) y la 5.ª (girada -30°) necesitaron un segundo intento. PENDIENTE: caja pegada al pistón, cajas muy giradas y repetir con el PLC.
