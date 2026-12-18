# Visión de color en CW

Este paquete ensaya la clasificación negro/blanco de una caja detenida mediante imágenes y devuelve `no_seguro` cuando falta evidencia. La demo incluida es sintética. La comprobación offline realizada con los ejemplos dio 3/3; un ajuste y ensayo en otros cuadros sintéticos dio 2/2. Estos cuadros no representan paradas físicas independientes. El perfil de mesa es una plantilla que debe calibrarse con las cámaras, cajas y luz reales. La animación muestra el punto de lectura frente al cilindro CW, el extremo de la cinta 2 y la posición del ABB. [Ver montaje y ciclo CW](../../../docs/celda_profinet/montaje_y_ciclo_CW.mp4)

## Demo sin ROS ni cámara

Desde `ros2_ws`, con el entorno preparado por `brazo.sh`:

```bash
./brazo.sh vision ensayar --perfil src/irb120_vision/config/vision_demo.yaml --evidencia /tmp/cw-demo
```

Para la demostración integrada ROS con PLC simulado y sin RViz, desde `ros2_ws`:

```bash
./brazo.sh celda --simulado --sin-rviz --dominio-simulado 119 --panel-port 22771 --puerto 22137 --vision-perfil src/irb120_vision/config/vision_demo.yaml
```

El PLC simulado inicia los ciclos automáticamente; consulta los registros en `proyecto/salidas/demo/dominio_119/`. Para pruebas unitarias sin ROS usa el Python de esta laptop:

```bash
PYTHONPATH="$PWD/src/irb120_vision" /home/marcelo767/ros_py312/bin/python -m unittest discover -s src/irb120_vision/test -v
```
El directorio de evidencia debe ser nuevo. La salida esperada para las tres secuencias sintéticas es negro, blanco y `no_seguro`; guarda las imágenes anotadas y `resultados.jsonl`. Los ejemplos prueban el circuito de software, no la precisión de la cámara ni el tiempo de ciclo físico.

## Preparar la mesa sin robot

Empieza con una cámara fija sobre el extremo B de la cinta 2, mirando hacia abajo a la tapa de la caja detenida frente a CW. Coloca el mástil del soporte desde el lateral opuesto al ABB si el espacio lo permite. Ajusta la altura hasta ver la caja completa en ambos extremos de su variación de parada y dejar una franja de cinta alrededor. Comprueba el despeje respecto al volumen barrido por el brazo y CW antes de fijar el soporte. Usa iluminación difusa y registra el fondo una vez bloqueados el encuadre y los controles de cámara.

Descubre identificadores con `ls -l /dev/v4l/by-id/` y `ls /dev/video*`. Conecta la cámara solo cuando el operador esté preparado y consulta, desde `ros2_ws`, las propiedades que OpenCV puede leer:

```bash
./brazo.sh vision sondear --dispositivo /dev/v4l/by-id/IDENTIFICADOR --fotograma /ruta/carpeta_existente/encuadre.png
```

`--fotograma` es opcional; requiere carpeta existente y no sobrescribe el archivo. Valores cero pueden indicar control no soportado: las unidades y el soporte dependen del driver. Si está instalado `v4l2-ctl`, `v4l2-ctl -d /dev/videoN --list-ctrls-menus` aporta nombres y rangos adicionales. Elige un identificador persistente y verifica los controles de esa cámara. El paquete necesita un único proceso dueño de ella.

Crea una carpeta para la sesión, copia `config/mesa.ejemplo.yaml` y completa `captura.dispositivo`, resolución, FPS, modo manual de exposición, exposición, ganancia y balance de blancos. Usa `segmentacion.gaussiano_px: 5` para reducir el ruido antes de comparar con el fondo. Se aplica el mismo filtro al cuadro y a la referencia; la clasificación Lab usa los píxeles originales. Ajusta la ROI normalizada `[x0,y0,x1,y1]` a la zona de lectura y conserva la misma cámara y posición para el fondo y las paradas. Con ROS disponible en el entorno, puedes comprobar los controles realmente aplicados con:

```bash
source /opt/ros/jazzy/setup.bash
PYTHONPATH="$PWD/src/irb120_vision:${PYTHONPATH:-}" /home/marcelo767/ros_py312/bin/python -m irb120_vision.captura --perfil /ruta/sesion/mesa.yaml --comprobar-v4l2
```

Ese comando abre la cámara; ejecútalo solo cuando la mesa esté preparada. Para las imágenes siguientes, el programa crea los destinos y rechaza sobrescribir archivos o carpetas existentes:

```bash
./brazo.sh vision fondo --perfil /ruta/sesion/mesa.yaml --cuadros 15
./brazo.sh vision capturar --perfil /ruta/sesion/mesa.yaml --salida /ruta/sesion/ajuste_negra_01 --etiqueta negro --cuadros 15
./brazo.sh vision capturar --perfil /ruta/sesion/mesa.yaml --salida /ruta/sesion/ajuste_blanca_01 --etiqueta blanco --cuadros 15
```

Repite la captura en paradas independientes con ambos acabados y distintos lugares de parada. Reserva otras paradas completas para ensayo: repartir cuadros de una misma ráfaga entre ajuste y prueba no constituye una prueba independiente. Recoge también casos de ausencia, borde parcial, varias cajas, sombra y reflejo; etiquétalos `no_seguro` cuando corresponda.

Para el conjunto de datos, `capturar` también registra objetos en movimiento por la cinta. Los cuadros se guardan en memoria durante la ráfaga y se escriben al final, de modo que no bajan los fps. Se admiten hasta 400 cuadros por ráfaga, `--segundos` en lugar de `--cuadros`, `--nota` y etiquetas de escena (`vacia, mano, cable, dos_objetos, parcial, sombra, reflejo, otro_objeto, movimiento_negro, movimiento_blanco`). La carpeta incluye `tiempos.csv` (`indice,t_monotonic_s,dt_ms`), `meta.json` y, si hay nota, `nota.txt`; al final se imprimen los fps medidos y el dt máximo. `ajustar` y `ensayar` solo aceptan carpetas `negro`, `blanco` o `no_seguro`. Con `--disparo` (p. ej. `--disparo --segundos 8`) la cámara espera sin guardar a que un objeto aparezca sobre la cinta respecto a `referencia_cinta` (en la ROI, 3 cuadros seguidos con área ≥ `--disparo-area-px`, 1500) y la ráfaga incluye `--previo-s` (1.0) segundos anteriores; si no ocurre en `--espera-max-s` (60) termina con error sin crear la carpeta. `meta.json` añade `disparo`, `t_disparo_s`, `cuadros_previos`, `disparo_area_px` y `espera_max_s`.

```bash
./brazo.sh vision capturar --perfil /ruta/sesion/mesa.yaml --salida /ruta/sesion/mov_negro_01 --segundos 4 --etiqueta movimiento_negro --nota "cubo 50 mm, para en CW"
```

## Ajustar y ensayar

El ajuste recibe una o más carpetas por color y escribe un perfil nuevo junto al original, para mantener válidas las rutas relativas del fondo. Es necesario contar con suficientes cuadros válidos en cada parada y separación entre colores.

```bash
./brazo.sh vision ajustar --perfil /ruta/sesion/mesa.yaml --negras /ruta/sesion/ajuste_negra_01 /ruta/sesion/ajuste_negra_02 --blancas /ruta/sesion/ajuste_blanca_01 /ruta/sesion/ajuste_blanca_02 --salida /ruta/sesion/ajustada.yaml
./brazo.sh vision ensayar --perfil /ruta/sesion/ajustada.yaml --rafaga /ruta/sesion/ensayo_negra_01 /ruta/sesion/ensayo_blanca_01 /ruta/sesion/ensayo_ambiguo_01 --evidencia /ruta/sesion/resultados_01
```

Cada carpeta de ensayo debe contener PNG y `etiqueta.txt` con `negro`, `blanco` o `no_seguro`. Examina la máscara y los motivos, cuenta confusiones y rechazos, y registra resultados por parada y sesión. Una separación offline satisfactoria no valida cambios de iluminación, recirculación ni la integración con el PLC.

## Ensayo con la cámara del laboratorio

Con el perfil ajustado, coloca una caja detenida frente a CW y mide una lectura con la cámara conectada a la laptop.

```bash
./brazo.sh vision probar-camara --perfil /ruta/sesion/ajustada.yaml --etiqueta negro --evidencia /ruta/sesion/camara_negra_01
```

Repite con la caja blanca y con una escena de baja certeza. Usa un directorio nuevo por parada. Conserva las capturas y el resultado para comparar errores de color, lecturas rechazadas y tiempos. El comando toma una sola lectura y opera desde la laptop sin ROS ni PLC. Al terminar libera el dispositivo.

`probar-camara` y `ensayar` devuelven juntos el color y `centro_px` (`u, v` en la imagen original). El centro corresponde al último cuadro que votó por el color aceptado. `sello_cuadro_s` usa el reloj monotónico local en cámara y el tiempo relativo de la ráfaga en reproducción. Una lectura `no_seguro` devuelve ambas posiciones vacías.

Para añadir posición métrica al mismo resultado, usa el YAML de calibración cámara–base y las medidas de la tapa. Puedes medir una caja en vivo o ensayar el mismo caso a partir de una ráfaga guardada con `ensayar --rafaga`. Los valores del ejemplo se sustituyen por los medidos.

```bash
./brazo.sh vision probar-camara --perfil /ruta/sesion/ajustada.yaml \
  --evidencia /ruta/sesion/camara_con_posicion_01 \
  --calibracion /ruta/sesion/camara_base.yaml --z-tapa-mm 120 --tapa-mm 140 90
```

`posicion_base` contiene el centro XYZ en mm y el ángulo del eje largo en grados, módulo 180°. Si la tapa es casi cuadrada, el ángulo queda vacío. Una proyección rechazada conserva la evidencia de color y píxeles, devuelve `posicion_base: null`, registra la causa y hace que el comando termine con código 1. Sin el YAML de calibración, la lectura entrega el centro en píxeles y marca `sin_calibracion`.

### Posición desde el perfil (`geometria`)

Una lectura con una caja estable incluye `centroide_px = [u, v]` de la máscara de la tapa.
El origen está en la esquina superior izquierda de la imagen. Los colores cromáticos que
superan el límite Lab y los grises intermedios se informan como `no_seguro`. Usa muestras
de esos casos con la iluminación de la mesa al ajustar los umbrales.

Si la luz deja una dominante, mide una zona neutra sin saturación y añade las tres
ganancias de canal en orden BGR como `fotometria.balance_bgr` al perfil. El valor
por defecto conserva los canales originales. La comprobación de recorte usa el cuadro
adquirido para que la corrección de color no oculte una saturación real.
`segmentacion.sombra_similitud_max` activa el rechazo de zonas que pierden intensidad
pero se parecen cromáticamente a la cinta. Déjalo en cero si la cinta y las cajas
tienen cromaticidad similar. Repite el ajuste al cambiar la luz o la exposición.

Después de calibrar, agrega la sección opcional `geometria` del perfil de ejemplo y completa
la Z de la tapa en Base ABB, sus dos lados y la tolerancia, en milímetros. Verifica que
`base_link` coincida con Base ABB. El ensayo con cámara y el resultado ROS de cada caja
incluyen entonces `tapa.centro_tapa_mm`, los lados, el ángulo del eje largo si se distingue,
y la matriz homogénea `tapa.T_base_camara` que lleva puntos de cámara óptica a base, con
traslación en metros. La proyección usa los intrínsecos y el plano de la tapa a Z medida.
Si se rechaza la geometría, el resultado conserva el color e indica `motivo_geometria`;
la medida de la tapa se usa como dato de percepción.

## Encuadre y luz de la cámara cenital

`./brazo.sh vision encuadre --perfil F.yaml [--guardar DIR] [--exposicion N] [--ganancia N] [--puerto 8090]` abre la cámara del perfil (v4l2 con `controles_v4l2`) y sirve la vista solo en `127.0.0.1`: abre http://127.0.0.1:8090 en el navegador (no requiere ventana OpenCV). Se ve la imagen en vivo con tercios, cruz central, ROI del perfil, fps, exposición, ganancia, L* p5/p50/p95 y % saturado. Botones y teclas: `s` guarda el cuadro crudo (PNG y JSON con controles y estadísticas, sin sobrescribir) en `--guardar` (por defecto `proyecto/salidas/vision/encuadre`); `+`/`-` exposición ±10 (0–255); `]`/`[` ganancia ±2 (0–63); `q`/Esc salir. Para el balance de blancos, arrastra un rectángulo sobre un parche blanco: se calcula `balance_bgr: [b, g, r]`, se aplica a la vista y se muestra para pegarlo en el perfil. Ctrl+C también termina; al salir se imprimen los valores finales.

## Detector CW en vivo (cubo negro/blanco)

`./brazo.sh vision cw --perfil F.yaml [--puerto 8091] [--video X.avi | --rafaga DIR_PNG] [--balance B G R]` abre http://127.0.0.1:8091 con el video anotado (recuadro, contorno, centro, rectángulo y la clase en grande) y el panel de clase, área, relleno, L*, croma, motivo, id, detenido, posición, fps y ms. El detector (`detector_cw.py`) usa la sección opcional `cw:` del perfil y `fotometria.balance_bgr`. «Dibujar recuadro»: 4 clics sobre la imagen, se guarda en `recuadro_cw.yaml` junto al perfil (el anterior queda como `.bak`) y tiene prioridad sobre `cw.poligono_px`. «Área de referencia»: con un objeto bueno a la vista toma la mediana de 25 cuadros y fija `area_min = 0.6·A`, `area_max = 1.6·A` en el mismo yaml. Con `--video`/`--rafaga` reproduce en bucle al fps del perfil (`--balance 1 1 1` si ya está balanceado).

### Pose de la caja en base_link (calibración de cinta)

`./brazo.sh vision calibrar-cinta --perfil F.yaml --puntos puntos_cinta.csv --z-cinta-mm Z --altura-camara-mm H [--camara-xy-mm X Y] [--max-mm 5] [--imagen cinta.png]` ajusta por mínimos cuadrados la homografía píxel → (X, Y) de base_link sobre el plano de la cinta y guarda `cinta_base.yaml` junto al perfil (con `.bak`). Hacen falta ≥ 4 puntos de ajuste no colineales y ≥ 2 de reserva; solo queda `medida` si el peor error de reserva es ≤ 5 mm. Los puntos se añaden en `puntos_cinta.csv` (`u,v,X,Y,uso`) con el botón «Puntos de calibración» de `vision cw` (clic en la imagen, X e Y en mm y uso ajuste/reserva). Sin medidas, `--provisional prov.yaml` (ancla, mm/px, ángulo de la cinta, alturas) da una calibración `provisional` que bloquea el envío al robot real. `--imagen` guarda `referencia_camara.png`, con la que se vigila (1 Hz) que la cámara no se haya movido más de 3 px. Con `cinta_base.yaml` presente, `vision cw` estima la pose por silueta (`pose_caja.py`: cajas del perfil `cajas:`, por defecto cubo de 50 mm), dibuja el cuboide proyectado y muestra X, Y, Z, yaw, IoU, objetivo de agarre (`agarre:` en el perfil) y la lista de motivos de bloqueo; `SesionCW.instantanea()` entrega todo en un dict inmutable. El IK se importa solo si `irb120_control` está disponible. Pendiente de medir: Z de la cinta, altura y XY de la cámara, eje de cierre de la pinza.

`./brazo.sh vision cw ... --rviz [--dominio 121] [--simulado]` (módulos `marcadores_cw.py` y `puente_rviz.py`) lleva la sesión a RViz con un nodo rclpy en un hilo propio (10 Hz; sin `--rviz` no se importa ROS). Publica `/irb120/vision/objeto` (la caja como cubo con sus dimensiones y pose reales, color por decisión: negro, blanco, amarillo si no_seguro, gris translúcido si la medida tiene > 0,5 s; aristas de contraste, texto con X/Y/Z/giro, «PROVISIONAL» / «FUERA DE ALCANCE», flecha aproximación → agarre y una pinza esquemática verde si alcanzable y cabe, roja si no; todo con `lifetime` de 1 s y DELETEALL cuando no hay objeto), `/irb120/vision/escena` (una vez, TRANSIENT_LOCAL: cinta, mesa, CW, recuadro de detección, cámara con su campo de visión y el rótulo rojo «CALIBRACIÓN PROVISIONAL · NO USAR CON EL ROBOT» o verde con fecha y error), `/irb120/vision/imagen_anotada` (la misma imagen anotada de la web, ≤ 8 Hz, BEST_EFFORT) y la TF estática `base_link → camara_cw` en `/irb120/control/tf_static` (eje óptico hacia abajo, x según +u de la homografía). La cinta y CW se dibujan con los puntos px de la sección opcional `celda:` del perfil (`cinta_px` 4 esquinas, `cw_px`); sin ella solo recuadro + cámara + rótulo. El dominio 121 (simulado) es el predeterminado; el 120 hay que pedirlo y exige calibración `medida` para enviar. El botón web «Enviar al buzón» (`POST /enviar`) solo actúa con `motivos` vacío: publica UNA `PoseStamped` (base_link, metros, convención de `publicar_punto.mensaje_pose`) con la pose de APROXIMACIÓN en `/irb120/trayectoria/punto_externo`; el panel la verifica y la pone en su buzón, no mueve el robot. Sin suscriptor o bloqueado muestra el motivo; nunca es automático; 2 s anti doble clic. En RViz del panel (`brazo sesion --simulado`) hay dos Displays nuevos: «Visión · caja detectada» e «Visión · cámara» (el panel de imagen lo acopla RViz: si sale flotante, arrástralo al lateral y guarda la configuración).

`./brazo.sh vision demo [--toma mov_negro_02] [--rviz] [--dataset DIR] [--puerto 8091]` reproduce en bucle una toma de `proyecto/salidas/vision/dataset_2026-12-09/` con `config/demo_cw.yaml` (captura como `mesa.cw.2026-12-09.yaml`, recuadro, `cajas:` y `celda:` ESTIMADOS de fotos) y `config/cinta_base.provisional.yaml` (ancla [528,372] px = [430,110] mm, 1,10 mm/px, 3,2°, `z_cinta_mm` 300, `altura_camara_mm` 900 = Z del centro óptico en base_link; ESTIMADO, NO MEDIDO), siempre simulado. Al reiniciar la ráfaga se reinician el voto y el suavizado. Para verlo: terminal 1 `./brazo.sh sesion --simulado`, terminal 2 `./brazo.sh vision demo --rviz`. La pila de arriba sirve también con la cámara real: `./brazo.sh vision cw --perfil F.yaml --rviz --simulado`.

## Detector de objetos en movimiento (negro/blanco)

`irb120_vision/detector_movil.py` (sin ROS ni cámara) segmenta contra una cinta vacía balanceada, descarta la sombra, mide L* y croma en el interior erosionado y sigue el objeto cuadro a cuadro (`entrando → en_movimiento → detenido`), decidiendo el color antes de la parada y dando posición, ángulo y ancho de agarre al detenerse. Sus parámetros van en la sección opcional `detector:` del perfil (valores por defecto en `DEFECTOS`; `detector.fondos` asigna el fondo por prefijo de carpeta). `./brazo.sh vision estadisticas --perfil F.yaml --dataset DIR --salida X.json` resume el conjunto de ajuste y propone umbrales sin tocar el perfil; `./brazo.sh vision evaluar --perfil F.yaml --dataset DIR --conjunto {ajuste,reservado,todo} --salida DIRNUEVO` genera `resultados.jsonl`, `resumen.md` e imágenes anotadas (usa `--cada N` para saltar cuadros). El conjunto reservado solo se evalúa al final.

## Seguimiento y alineación del TCP en laboratorio

`seguir` busca una sola tapa dentro de la ROI en cada cuadro. Mantiene su ID mientras haya detecciones consecutivas con solapamiento y el salto entre centros quede dentro de `--salto-max-px`. Si se pierde la máscara, aparece otra candidata o se interrumpe la secuencia, la siguiente detección empieza con otro ID. La posición en píxeles se actualiza aunque la caja se mueva. El color se decide con la ventana de votos del perfil y `estable` indica que el centro y la máscara se mantuvieron dentro de las tolerancias. Con calibración, la estabilidad incluye la posición y el ángulo en Base. El resultado se emite como JSON por cuadro. Con `--evidencia` también se guardan `seguimiento.jsonl` y `ultimo_cuadro.png` en un directorio nuevo.

**1. Ensaya el encuadre y el seguimiento.** Monta la cámara rígida sobre CW, encuadra el recorrido de una caja completa con margen y ajusta la ROI. Registra el fondo vacío y ajusta los umbrales con ambos colores según las secciones anteriores. Con ese perfil puedes mover una pieza a mano y ver su centro en vivo desde `ros2_ws`. `q` o `Esc` cierran la vista. Para repetir una prueba sustituye `--directo` por `--video archivo.mp4` o `--rafaga carpeta_de_png`. La resolución de las imágenes debe coincidir con la del fondo.

```bash
./brazo.sh vision seguir --directo --vista \
  --perfil /ruta/cw/ajustada.yaml --evidencia /ruta/cw/seguimiento_01
```

**2. Registra cámara y ABB en el mismo marco.** Calibra los intrínsecos con el [AprilGrid imprimible](../../../docs/imagenes/aprilgrid_cw_a4.pdf) a la resolución y enfoque de trabajo. Con la cámara ya fijada, mide en Base ABB puntos repartidos por toda la ROI y reserva otros para verificar la transformación. Mide también la Z de la tapa en Base, su largo y su ancho. Para señalar referencias con la herramienta, configura primero el TCP físico de la pinza en el controlador y registra las coordenadas de ese punto. [Procedimiento y comandos de calibración](CALIBRACION_CAMARA_BASE.md) · [Correspondencias con AprilGrid](MONTAJE_Y_OBJETIVOS_CW.md)

**3. Haz coincidir el objetivo y la herramienta.** Pasa el perfil calibrado, las dimensiones de la tapa y el desfase del TCP deseado respecto al centro de la tapa. Los tres componentes del desfase están expresados en ejes de Base. Configura los ángulos roll, pitch y yaw del TCP en Base. Si la pinza debe girar con la caja, añade `--yaw-relativo-caja-grados` con el desfase deseado respecto al eje largo de la tapa. La solución se toma módulo 180° cerca del yaw de referencia. Ante una tapa casi cuadrada, el código necesita una orientación fija o una referencia que permita distinguir el giro.

Cuando tengas un TCP medido en Base en una comprobación estática, pásalo con `--tcp-medido-mm`. La ventana dibuja la cruz amarilla del objetivo y la cruz azul del TCP medido si ambos se proyectan dentro de la imagen. El JSON da el desplazamiento desde el TCP medido al objetivo y la magnitud del error. Define el límite con la tolerancia real de la pinza. Con `--rpy-tcp-medido-grados` también calcula la diferencia angular. Introduce ambos RPY con la convención `Rz(yaw) · Ry(pitch) · Rx(roll)`. La lectura medida es fija y debe actualizarse si cambia la postura. Para comprobar la proyección de forma independiente, contrasta la cruz azul con la punta real visible de la herramienta. Repite la comprobación en varios puntos de la ROI y registra el error.

```bash
# Ejemplo de formato. Reemplaza cotas, pose, desfase y límite con tus medidas.
./brazo.sh vision seguir --directo --vista --perfil /ruta/cw/ajustada.yaml \
  --calibracion /ruta/cw/camara_base.yaml --z-tapa-mm 120 --tapa-mm 140 90 \
  --desfase-tcp-mm 0 0 20 --rpy-tcp-grados 180 0 0 \
  --tcp-medido-mm 310 -125 142 --limite-alineacion-mm 3 \
  --evidencia /ruta/cw/alineacion_01
```

El JSON contiene `tcp_objetivo` cuando hay color confirmado, proyección válida y una caja estable. Los cuadros en movimiento siguen produciendo observaciones de posición. Conserva la misma calibración y verifica el error tras cualquier cambio de soporte, resolución o enfoque. Este banco prepara y muestra la pose del TCP en `base_link`.

## Calibración de la cámara respecto al ABB

`brazo vision calibrar` estima los intrínsecos, calcula la transformada cámara–base y convierte puntos a `base_link`. El flujo usa una cámara fija y archivos de medidas con puntos reservados para verificar el ajuste. [Guía de calibración y plantillas CSV](CALIBRACION_CAMARA_BASE.md)

[Montaje cenital, AprilGrid y ensayo de pose con IK](MONTAJE_Y_OBJETIVOS_CW.md)

[Escena de RViz, levantamiento del laboratorio y dos cámaras](ESCENA_Y_CAMARAS.md)

## Límites

La referencia de cinta vacía y los umbrales dependen de la posición, exposición y luz. El método clásico puede perder una caja oscura sobre una cinta similar; máscaras parciales, formas incompatibles, recorte del sensor, color saturado y ventanas inestables se rechazan. El backend ONNX es opcional, requiere archivo local y SHA-256, y debe verificarse contra su exportación real antes de usarlo. La lectura local entrega el color y la posición observada de la tapa. El ensayo con celda y tiempos reales requiere validación independiente.
