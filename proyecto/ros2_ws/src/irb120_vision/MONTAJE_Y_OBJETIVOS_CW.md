# Cámara cenital y objetivos del ABB en CW

El primer ensayo cubre cajas detenidas en la zona frente a CW. El flujo es cámara → segmentación de una tapa → proyección a `base_link` → pose del TCP → IK de Pieper → buzón del panel simulado. Una cámara RGB entrega rayos. Para convertirlos en posiciones se necesita el plano de la tapa o profundidad medida. El TCP exige además una orientación y la compensación entre la tapa y la herramienta.

## Calibrar con AprilGrid

Imprime [AprilGrid CW para A4](../../../docs/imagenes/aprilgrid_cw_a4.pdf) al 100 %, mide ambas barras de 100 mm, el lado negro de un marcador y su separación. Fija la hoja sobre un respaldo plano. El patrón tiene 5 × 4 AprilTag 36h11, IDs 0–19, lados negros de 24 mm y separación libre de 8 mm. Cada etiqueta tiene identidad y orden propios. Esto permite usar vistas parciales con varias etiquetas, además de tomas completas. En las fotos de intrínsecos varía el tamaño y la inclinación en los dos ejes y conserva resolución y enfoque. El RMS por vista ayuda a detectar fotos borrosas y problemas de ajuste. [Guía de patrones de Kalibr](https://github.com/ethz-asl/kalibr/wiki/Calibration-targets)

Desde `proyecto/ros2_ws`:

```bash
./brazo.sh vision calibrar intrinsecos --rejilla 5 4 --lado-mm 24 --separacion-mm 8 \
  --imagenes /ruta/intrinsecos/*.png --salida /ruta/cw/intrinsecos.yaml
```

Fija la cámara apuntando hacia abajo antes de obtener la transformada. Usa puntos materializados en esquinas identificables de los tags, mide sus XYZ en Base ABB con la herramienta verificada y captura una imagen por colocación del patrón. En el CSV coloca el ID y la esquina según la orientación del patrón impreso. `SI` es superior izquierda, `SD` superior derecha, `ID` inferior derecha e `II` inferior izquierda. Cada foto debe acompañar las medidas de esa misma colocación. El comando extrae sus píxeles automáticamente. [Plantilla de medidas AprilGrid](config/referencias_aprilgrid.csv)

```bash
./brazo.sh vision calibrar referencias \
  --par /ruta/mesa/a.png /ruta/mesa/medidas_a.csv \
  --par /ruta/mesa/b.png /ruta/mesa/medidas_b.csv \
  --salida /ruta/mesa/ajuste_rgb.csv
```

Repite para generar `reserva_rgb.csv` con al menos tres puntos distintos de los del ajuste. Distribuye los puntos por todo el encuadre útil y coloca parte del patrón en otra altura medida para resolver la ambigüedad de una vista cenital. Ejecuta `brazo vision calibrar extrinsecos` con ambos CSV y un límite de verificación acordado. Si el soporte se mueve, recalibra la relación cámara–base. [Comandos de extrínsecos y marcos de referencia](CALIBRACION_CAMARA_BASE.md)

## Elegir altura

Mide la ventana que debe verse en CW con la caja de mayor tamaño, su variación de parada y el giro que quieras cubrir. Añade margen por lado y usa el campo de visión horizontal y vertical de la cámara en la resolución elegida. Si el fabricante solo informa el FOV diagonal, usa los intrínsecos medidos. Para un eje óptico cenital y centrado, la distancia mínima lente–tapa es el mayor valor entre ancho requerido dividido por `2·tan(FOV_h/2)` y largo requerido dividido por `2·tan(FOV_v/2)`.

```bash
./brazo.sh vision montaje --zona-mm 300 220 --margen-mm 20 \
  --fov-grados 60 45 --alto-caja-mm 80
```

El ejemplo da **314 mm de lente a tapa y 394 mm de lente a cinta**. Usa `--intrinsecos /ruta/cw/intrinsecos.yaml` en lugar de `--fov-grados` cuando tengas la matriz óptica. Con ella se estima el campo centrado alrededor del eje óptico a partir de la geometría pinhole. Comprueba físicamente los bordes del encuadre, el enfoque y la sombra de la pinza. El montaje debe mantener el soporte y el cable fuera del volumen barrido por el brazo y CW. El esquema PDF de la mesa carece de escala y el archivo de ejemplo de cámara carece de FOV medido. [Animación del montaje](../../../docs/celda_profinet/montaje_y_ciclo_CW.mp4)

## Pasar de la imagen a la IK

Define el perfil de visión y registra una referencia de la cinta vacía. Mide el largo, ancho y Z de la tapa en **Base**. Con una imagen guardada:

```bash
./brazo.sh vision objetivo --imagen /ruta/cw/caja.png \
  --perfil /ruta/cw/mesa.yaml --calibracion /ruta/cw/camara_base.yaml \
  --tapa-mm 140 90 --z-tapa-mm 120
```

Los tamaños son de ejemplo. `--directo` reemplaza `--imagen` para abrir la cámara V4L2 y medir tres cuadros consecutivos. La lectura da centro XYZ, lados estimados y yaw del eje largo módulo 180°. En cajas casi cuadradas deja ese ángulo sin valor. La geometría parte de una máscara de tapa, por lo que hay que contrastar las esquinas físicas con las detectadas. Si la silueta incluye paredes, cambia el ángulo de cámara o entrena con máscaras de tapa. El filtro geométrico compara las dimensiones, la estabilidad y la posición respecto de la zona medida.

Para evaluar el TCP, añade `--rpy-grados R P Y --desfase-z-mm D --referencia-grados J1 J2 J3 J4 J5 J6`, con la orientación de la herramienta y la referencia de juntas del ensayo. La salida incluye la rama de IK elegida si existe. Si el panel está abierto con `brazo sesion --simulado`, añade `--buzon-simulado` para poner allí una pose alcanzable. La validación de trayectoria entre aproximación y agarre exige comprobar límites, singularidades, despeje y TCP físico. Usa un patrón asimétrico cuando el frente de la caja deba distinguirse a 180°.

## Algoritmos de visión y pruebas necesarias

| Función | Cómo se usa y cómo se verifica |
|---|---|
| Segmentación clásica y color | Calibra la referencia de cinta vacía con cámara fija y luz difusa. La máscara entrega la región útil y Lab decide negro, blanco o `no_seguro`. Mide errores por parada y distintos acabados. |
| YOLO26n-seg en ONNX | El perfil ya admite un modelo local con hash. Entrena con máscaras de la **tapa**, exporta y verifica el mismo fotograma contra Ultralytics antes de aceptar el modelo. Compara error de centro/yaw, cobertura y latencia con el método clásico en las mismas paradas reservadas. |
| Estabilidad temporal | Con una caja detenida por solicitud, comprueba desplazamiento en mm y variación angular entre cuadros. ByteTrack tiene sentido si después necesitas identificar cajas en tránsito. |
| Detección de defectos | Después de estabilizar luz y pose, registra cajas sanas y defectos conocidos. EfficientAD puede devolver un mapa de anomalía para revisión. Mide falsas alarmas por color y sensibilidad por defecto antes de vincularlo a recirculación. |
| Profundidad | Si varía la altura o hay cajas volcadas, mide Z con profundidad registrada o con un patrón de geometría conocida. Contrasta sombras y superficies metálicas con medición física. La altura conocida sigue siendo la entrada del ensayo RGB. |
| RF-DETR, manos y lenguaje | Usa RF-DETR como comparación de segmentación cuando existan capturas etiquetadas. Una detección de mano sirve como aviso visual y la protección queda a cargo de los dispositivos de seguridad de la celda. La interfaz por voz o texto puede seleccionar puntos para previsualizar en el gemelo una vez verificada la conversión. |

Para aceptar el puesto, compara centro y ángulo con posiciones medidas que quedaron fuera del ajuste. Reporta error de posición y yaw, discrepancias por zona, lecturas rechazadas y latencia por parada antes de pasar de la simulación a una prueba física.
