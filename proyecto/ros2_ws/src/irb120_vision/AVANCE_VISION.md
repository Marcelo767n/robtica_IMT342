# Avance de visión artificial del ABB IRB 120

**Fecha:** 5 de diciembre de 2026  
**Paquete ROS 2:** `proyecto/ros2_ws/src/irb120_vision`

## Qué está listo

- La visión local usa OpenCV. Compara la imagen con el fondo de la cinta vacía dentro de la región de interés, segmenta una tapa y clasifica su claridad en Lab como `negro`, `blanco` o `no_seguro`.
- `probar-camara` y `ensayar` devuelven color y centro en píxeles de la misma lectura. Con una calibración cámara–base y las medidas de la tapa, también devuelven el centro XYZ en milímetros y el ángulo del eje largo cuando se puede determinar.
- `seguir` procesa una caja a la vez desde la cámara, un video o una carpeta de imágenes. Registra su ID y posición por cuadro, y descarta la posición si pierde la detección o la escena resulta ambigua. La posición de una caja en movimiento sigue disponible mientras se detecta.
- Con una caja estable, color confirmado y geometría válida, `seguir` calcula una pose objetivo del TCP aplicando el desfase de agarre configurado. Con un TCP medido en Base, compara ambos puntos y puede mostrar sus proyecciones sobre la imagen. El resultado registra el error de posición y, cuando se aporta la orientación medida, el error angular. El banco opera localmente y deja la pose disponible en JSON.

## Archivos escritos o actualizados en este trabajo

Las rutas de esta tabla parten de `ros2_ws/src/irb120_vision`.

| Archivo | Contenido |
| --- | --- |
| [irb120_vision/seguimiento.py](irb120_vision/seguimiento.py) | Seguimiento cuadro a cuadro, estabilidad, pose objetivo del TCP, comparación con el TCP medido y vista anotada. |
| [irb120_vision/banco.py](irb120_vision/banco.py) | Comandos `seguir`, `probar-camara` y `ensayar`, y salida conjunta de color y posición. |
| [irb120_vision/lectura.py](irb120_vision/lectura.py) | Votación por ráfaga y conservación de las máscaras que respaldan el resultado aceptado. |
| [irb120_vision/objetivo.py](irb120_vision/objetivo.py) | Proyección de la tapa a `base_link` y comprobación de estabilidad geométrica. |
| [test/test_seguimiento.py](test/test_seguimiento.py) | Pruebas de movimiento, parada, pérdida, múltiples cajas, pose del TCP y entradas local y simulada. |
| [test/test_probar_camara.py](test/test_probar_camara.py) | Pruebas de color y posición con y sin calibración, geometría incompatible y cuadros tardíos. |
| [README.md](README.md#seguimiento-y-alineación-del-tcp-en-laboratorio) | Comandos de seguimiento y procedimiento de ajuste y alineación en el laboratorio. |
| [AVANCE_VISION.md](AVANCE_VISION.md) | Este registro de avance, ubicaciones y pendientes. |

## Archivos del proyecto que se reutilizan

- [camara.py](irb120_vision/camara.py) maneja la captura V4L2. [mesa.omnivision.ejemplo.yaml](config/mesa.omnivision.ejemplo.yaml) es el perfil de ejemplo de la cámara conectada, y [mesa.ejemplo.yaml](config/mesa.ejemplo.yaml) es la plantilla genérica. Ambos se copian a una carpeta de sesión para ajustarlos con el fondo, la región de interés y los umbrales del puesto.
- [segmentacion.py](irb120_vision/segmentacion.py) y [fotometria.py](irb120_vision/fotometria.py) contienen la segmentación clásica y la clasificación de color. [vision_demo.yaml](config/vision_demo.yaml) y [fixtures/demo](fixtures/demo/) contienen la demostración sintética.
- [banco_calibracion.py](irb120_vision/banco_calibracion.py), [intrinsecos.py](irb120_vision/intrinsecos.py) y [calibracion.py](irb120_vision/calibracion.py) implementan la calibración óptica, la estimación cámara–base y la conversión geométrica. Las referencias se registran con [referencias_aprilgrid.csv](config/referencias_aprilgrid.csv) o [correspondencias_rgb.csv](config/correspondencias_rgb.csv).
- La [guía de calibración](CALIBRACION_CAMARA_BASE.md), la [guía de montaje y objetivos](MONTAJE_Y_OBJETIVOS_CW.md) y el [AprilGrid imprimible](../../../docs/imagenes/aprilgrid_cw_a4.pdf) están preparados para la toma de datos en el laboratorio.

## Verificación realizada

- La USB OmniVision `1415:2000` entregó un fotograma a **640 × 480 y 30 FPS**. El controlador confirmó exposición `100`, ganancia `20` y los tres automatismos desactivados al aplicar el perfil de ejemplo. La primera toma sirvió para verificar la captura.
- Pasaron **55 pruebas de visión** con el entorno Python del proyecto y ROS 2 Jazzy disponible. La demo de lectura acertó **3 de 3** casos sintéticos. También se reprodujo un MP4 de ensayo y se verificó la salida de seguimiento y la imagen anotada.
- Evidencia temporal de la demo local en `/tmp/irb120_cw_vision_local_20261205/`. Evidencia de seguimiento en `/tmp/irb120_vision_seguimiento_20261205/`. Registro de pruebas en `/tmp/irb120-salida-pruebas-seguimiento-20261205.log`. El primer fotograma de encuadre quedó en `/tmp/irb120_encuadre_cw_20261205.png`.

Desde `proyecto/ros2_ws` se puede repetir la demo sin cámara:

```bash
./brazo.sh vision ensayar --perfil src/irb120_vision/config/vision_demo.yaml
./brazo.sh vision seguir --perfil src/irb120_vision/config/vision_demo.yaml \
  --rafaga src/irb120_vision/fixtures/demo --max-cuadros 8
```

## Pendiente para calibrar y verificar en el laboratorio

1. Fijar la cámara sobre la zona de lectura de CW, encuadrar la caja completa durante el recorrido y dejar fijos el enfoque, la luz y los controles. Capturar el fondo vacío y paradas independientes de ambos colores. Ajustar la región de interés y los umbrales con el perfil de sesión.
2. Tomar al menos ocho vistas útiles del AprilGrid con inclinación en ambos ejes. Medir el patrón impreso y ejecutar `brazo.sh vision calibrar intrinsecos` para guardar `intrinsecos.yaml` a la resolución de trabajo.
3. Medir el TCP físico y las referencias en Base ABB. Distribuir los puntos por la zona útil y preferentemente en dos alturas. Reservar al menos tres puntos independientes. Ejecutar `brazo.sh vision calibrar referencias` y `brazo.sh vision calibrar extrinsecos` para generar `camara_base.yaml` y comprobar el error de ajuste con esos puntos.
4. Medir el alto de la superficie de la tapa en Base, el largo y ancho, y el desfase de agarre del TCP. Seguir ambas cajas con `brazo.sh vision seguir --directo --vista`. En varias posiciones estáticas, comparar el objetivo visual con el TCP medido y registrar el error en milímetros.

La validación con cajas reales y la calibración métrica de la celda quedan pendientes de esas capturas y medidas físicas.
