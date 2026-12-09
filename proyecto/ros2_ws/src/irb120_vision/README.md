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

Crea una carpeta para la sesión, copia `config/mesa.ejemplo.yaml` y completa `captura.dispositivo`, resolución, FPS, modo manual de exposición, exposición, ganancia y balance de blancos. Ajusta la ROI normalizada `[x0,y0,x1,y1]` a la zona de lectura y conserva la misma cámara y posición para el fondo y las paradas. Con ROS disponible en el entorno, puedes comprobar los controles realmente aplicados con:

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

Una lectura con una caja estable incluye `centroide_px = [u, v]` de la máscara de la tapa.
El origen está en la esquina superior izquierda de la imagen. Los colores cromáticos que
superan el límite Lab y los grises intermedios se informan como `no_seguro`. Usa muestras
de esos casos con la iluminación de la mesa al ajustar los umbrales.

Después de calibrar, agrega la sección opcional `geometria` del perfil de ejemplo y completa
la Z de la tapa en Base ABB, sus dos lados y la tolerancia, en milímetros. Verifica que
`base_link` coincida con Base ABB. El ensayo con cámara y el resultado ROS de cada caja
incluyen entonces `tapa.centro_tapa_mm`, los lados, el ángulo del eje largo si se distingue,
y la matriz homogénea `tapa.T_base_camara` que lleva puntos de cámara óptica a base, con
traslación en metros. La proyección usa los intrínsecos y el plano de la tapa a Z medida.
Si se rechaza la geometría, el resultado conserva el color e indica `motivo_geometria`;
la medida de la tapa se usa como dato de percepción.

## Calibración de la cámara respecto al ABB

`brazo vision calibrar` estima los intrínsecos, calcula la transformada cámara–base y convierte puntos a `base_link`. El flujo usa una cámara fija y archivos de medidas con puntos reservados para verificar el ajuste. [Guía de calibración y plantillas CSV](CALIBRACION_CAMARA_BASE.md)

[Montaje cenital, AprilGrid y ensayo de pose con IK](MONTAJE_Y_OBJETIVOS_CW.md)

[Escena de RViz, levantamiento del laboratorio y dos cámaras](ESCENA_Y_CAMARAS.md)

## Límites

La referencia de cinta vacía y los umbrales dependen de la posición, exposición y luz. El método clásico puede perder una caja oscura sobre una cinta similar; máscaras parciales, formas incompatibles, recorte del sensor, color saturado y ventanas inestables se rechazan. El backend ONNX es opcional, requiere archivo local y SHA-256, y debe verificarse contra su exportación real antes de usarlo. La salida es una observación de color; no es una pose ni una orden de movimiento. El ensayo con celda y tiempos reales requiere validación independiente.
