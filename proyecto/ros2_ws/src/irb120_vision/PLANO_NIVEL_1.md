# Plano de visión para la clasificación de cajas en CW

Propuesta para la rama `vision`. Una caja metálica llega al final de la cinta 2 y se detiene frente a CW tras P6 y el temporizador de posicionamiento. El producto de visión es una lectura automática por paso de caja, identificada y emitida a tiempo. Una caja que recircula inicia una lectura nueva. El clasificador comunica el color observado también en modo cíclico. La máquina de estados del robot traduce ese resultado a un único bit y gestiona el acuse del PLC. [Enunciado, §§3–5](../../../plc_s7_1200/Proyecto_Final_Clasificacion_Cajas.pdf) · [Contrato de la celda](../../../docs/CELDA_PROFINET.md)

## Decisiones de implementación

| Entrega | Implementación propuesta | Evidencia para aceptarla |
|---|---|---|
| Primera lectura reproducible | Cámara fija, iluminación difusa, exposición, ganancia y balance de blancos fijados y comprobados al abrir. Grabar secuencias con la caja detenida y con la cinta vacía. Implementar reproducción local de las mismas imágenes. | Apertura en frío, reconexión y lectura efectiva de controles. Blancas con detalle y negras separables del fondo en distintos puntos de parada. |
| Clasificación de referencia | Delimitar la región de lectura y aprender una referencia de la cinta vacía. Obtener componentes con área y forma compatibles. Medir color solo dentro del candidato. Conservar el clasificador HSV existente como referencia experimental. | Comparar errores y rechazos en las mismas paradas, incluidas cajas negras sobre fondo oscuro. El parecido con el fondo puede hacer fallar el método clásico. |
| Segmentación aprendida | Entrenar YOLO26n-seg con una clase `caja`; SAM 3 puede proponer máscaras para revisión humana. Exportar a ONNX y verificar paridad sobre casos locales, incluida la reconstrucción de máscara tras reescalado y relleno. Cargar una vez al inicio, con pesos locales versionados. | Comparar método clásico y aprendido sobre sesiones reservadas. Activar el método con mejor compromiso de confusiones, cobertura y latencia en la laptop. Si se selecciona ONNX y falla, informar el fallo y rechazar la lectura. |
| Evidencia por lectura | Una instancia completa y estable dentro de la zona. Medir la claridad CIE L* en la parte interior de la máscara. Excluir reflejos localizados y saturación del sensor, comprobar área útil y votar entre cuadros recientes distintos. | Matriz negro/blanco/no seguro por parada, cobertura sobre cajas legibles y rechazo correcto ante ambigüedad. Imagen anotada con región, máscara, píxeles utilizados y motivo. |

YOLO localiza la caja. Con esta etiqueta única, la decisión cromática la aporta la fotometría. La salida de segmentación contiene una máscara estimada. Ultralytics publica a 640 píxeles 53,3 ± 0,5 ms en CPU ONNX para YOLO26n-seg y 38,9 ± 0,7 ms para YOLO26n de detección. La latencia de la celda incluye además captura, espera de estabilidad, procesamiento de los cuadros y comunicación. [Tabla oficial de Ultralytics](https://docs.ultralytics.com/models/yolo26) · [SAM 3](https://docs.ultralytics.com/models/sam-3)

## Estructura propuesta del paquete

| Ruta bajo `irb120_vision/` | Responsabilidad |
|---|---|
| `package.xml`, `setup.py`, `setup.cfg`, `resource/irb120_vision`, `irb120_vision/__init__.py` | Paquete ROS 2 Jazzy de tipo ament_python. Instalar YAML y ficheros de lanzamiento en el directorio share y resolverlos con ament_index_python. |
| `config/vision_params.yaml` | Perfil del puesto, método elegido, unidades, umbrales medidos y versión del modelo y de la calibración. |
| `launch/captura.launch.py`, `irb120_vision/reproductor.py` | Elegir exactamente un productor, cámara V4L2 o secuencia grabada. Publicar el mismo tipo de imagen con instante de adquisición. |
| `irb120_vision/segmentacion.py` | Método clásico y sesión ONNX opcional, confinados a la región de lectura. Devolver instancias, máscaras y calidad geométrica. |
| `irb120_vision/fotometria.py` | Convertir BGR a Lab, extraer la región útil y calcular mediana de L*, dispersión y fracción válida. Expresar L* en 0–100 también cuando OpenCV entregue Lab de 8 bits. |
| `irb120_vision/lectura.py` | Una operación por ID, estabilidad espacial, voto temporal, motivos de rechazo y presupuesto de tiempo. Núcleo invocable desde pruebas sin ROS. |
| `irb120_vision/fuente_ros.py` | Adaptar imágenes a la interfaz solicitar/consultar que ya consume el nodo de color. Pasar el trabajo costoso a un trabajador con cola acotada. |
| `test/` | Pruebas de máscaras, fotometría, votación, tiempo, reintentos, reproducción e integración del contrato. |

En `irb120_control`, conectar el adaptador al selector existente `camara` mediante un perfil explícito. Los perfiles actuales siguen permitiendo manual, simulado y cámara HSV. En el perfil nuevo el driver mantiene la cámara abierta y el nodo de color consume sus imágenes. El cambio de fuente cancela el trabajo pendiente y libera la suscripción o captura anterior antes de activar la nueva. En `brazo.sh`, añadir el paquete a la ruta de Python para ejecución desde el árbol, a la compilación aplicable y al descubrimiento de pruebas. Verificar tanto la ejecución desde fuentes como desde el paquete instalado. [Nodo actual](../irb120_control/irb120_control/celda_profinet/color/nodo_color.py) · [Arranque y pruebas](../../brazo.sh)

## Tópicos y tiempos

| Tópico | Tipo | Uso |
|---|---|---|
| `/irb120/vision/image_raw` (nuevo) | sensor_msgs/Image | Imagen BGR o transformada explícitamente a BGR. QoS de sensor compatible en productor y consumidor. |
| `/irb120/celda/color_solicitud` (existente) | std_msgs/String con JSON | Entrada del nodo de color, por ejemplo `{"id":42}`. |
| `/irb120/celda/color` (existente) | std_msgs/String con JSON | Único emisor `irb120_color`. Ejemplo de forma: `{"id":42,"resultado":"blanco","confianza":0.86,"fuente":"camara"}`. La confianza es un índice de calidad que debe documentarse. |
| `/irb120/vision/imagen_anotada` (nuevo) | sensor_msgs/Image | Máscara y región fotométrica con el sello de la imagen original para revisión en RViz. |
| `/irb120/vision/diagnostico` (nuevo) | diagnostic_msgs/DiagnosticArray | ID, método, número de instancias, cuadros válidos, motivo, fracción útil, L*, versión de perfil y latencia. |

Conservar el protocolo por tópicos. La máquina reenvía la solicitud aproximadamente cada segundo. Un duplicado conserva la ventana en curso y puede obtener el mismo resultado ya calculado durante ese ciclo. Un ID nuevo invalida el trabajo anterior. Acotar la caché a la sesión y vaciarla al reiniciar la celda, desconectar o cancelar. Ignorar resultados tardíos tras vencimiento, emergencia o cambio de fuente. Probar en particular el reinicio de la celda, que vuelve a numerar solicitudes desde 1. [Máquina de estados](../irb120_control/irb120_control/celda_profinet/maquina.py)

El sello de adquisición distingue cuadros actuales de cuadros encolados o duplicados. Comparar los sellos con el reloj ROS correspondiente. Usar tiempo monotónico para plazos locales. Tras una solicitud, consumir únicamente cuadros nuevos de esa lectura. Si falta material válido al vencer el plazo propio, devolver `no_seguro`. La máquina también tiene su propio vencimiento a 10 s desde que entra a lectura, incluidos los pasos previos a solicitar el color. El PLC tiene un T_Robot referencial de 15 s. Medir ambos intervalos en integración. [Configuración de la celda](../irb120_control/config/celda_profinet.yaml)

## Parámetros iniciales

Esquema YAML propuesto para cargar como perfil de aplicación. Los valores nulos representan mediciones pendientes. En modo físico, un perfil incompleto deja el clasificador sin habilitar y produce un diagnóstico. La reproducción usa un perfil de ensayo explícito.

```yaml
captura:
  origen: reproduccion             # reproduccion | v4l2
  dispositivo: null                # identificador persistente en el puesto
  resolucion_px: null
  fps: null
  exposicion_manual: null          # unidades y rango informados por el driver
  ganancia: null
  balance_blancos_k: null
segmentacion:
  metodo: clasico                  # clasico | yolo26n_seg_onnx
  roi_xyxy_relativa: null
  referencia_cinta: null
  modelo_onnx: null
  sha256_modelo: null
fotometria:
  negro_L_max: null                # escala L* de 0 a 100
  blanco_L_min: null
  erosion_relativa_lado_menor: null
  fraccion_util_min: null
lectura:
  cuadros: 7                       # hipótesis para comparar con 1 y 3
  votos_minimos: 5                 # hipótesis sobre 7 cuadros distintos
  desplazamiento_max_px: null
  iou_estabilidad_min: null
  edad_cuadro_max_ms: null
  plazo_local_s: 3.0               # propuesta, con lectura previa vacía
```

Validar unidades, tamaño y límites de región, orden de los umbrales de color y mayoría requerida al cargar el perfil. Ajustar erosión y filtro de reflejos con muestras de ambos colores. Un blanco uniformemente claro debe conservar área útil. Una zona con valores recortados por sobreexposición debe bajar la calidad de la lectura. La ausencia de caja, dos instancias, máscara parcial, movimiento persistente, color intermedio o votos de ambos colores incompatibles llevan a `no_seguro`. [Convenciones de Lab en OpenCV](https://docs.opencv.org/4.11.0/de/d25/imgproc_color_conversions.html)

## Pruebas y criterio de aceptación

1. **Pruebas automáticas.** Extender `brazo pruebas` con imágenes sintéticas, reloj inyectado, fallos de cámara y modelo, ID duplicado o antiguo, reinicio, cambio de fuente y vencimiento. Verificar que una respuesta válida corresponde a su caja y activa exactamente uno de los tres bits. Probar el adaptador ONNX real cuando se disponga de pesos exportados. La batería básica debe ejecutarse sin dispositivo ni descarga.
2. **Simulación ROS.** `brazo sesion --simulado` valida panel y gemelo. Para el recorrido completo, extender `brazo celda --simulado` con un perfil de reproducción de imágenes en dominio 121. Este comando ya inicia su propio panel. Probar negro, blanco, ambiguo, pérdida de cámara, recuperación, emergencia durante la lectura y modo cíclico. Verificar fuentes y número de publicadores, latencia, acuse, recirculación simulada y ausencia de retiro en modo cíclico. La reproducción debe procesar píxeles de extremo a extremo.
3. **Datos del puesto.** Registrar múltiples paradas independientes con ambas cajas, fondo vacío, dos cajas, borde parcial, reflejo móvil, luz lateral, sombra y caja en movimiento. Guardar ID de pieza, parada y sesión. Separar entrenamiento, ajuste y prueba por sesiones y por pieza cuando haya ejemplares suficientes. Las ráfagas completas permanecen en una única partición. Las 150–250 fotos son un lote inicial de anotación cuya suficiencia se evaluará sobre material reservado.
4. **Comparación ciega.** Medir por parada matriz de confusión de las tres salidas, cobertura de cajas legibles, rechazo de escenas inválidas, p50/p95/máximo solicitud–respuesta, vencimientos y tiempo total de la fase. Para los métodos con máscara, medir también IoU con anotación humana. Publicar denominadores y condiciones. Una sola respuesta de color en una escena inválida crítica o una confusión negro↔blanco en el conjunto acordado obliga a revisar el perfil y repetir con otro conjunto reservado. Fijar previamente con el equipo la cobertura mínima útil y el tamaño del ensayo para impedir que rechazar todas las cajas compute como éxito.
5. **Meta de tiempo propuesta.** p95 de solicitud a respuesta ≤1,35 s como objetivo de optimización en esta laptop. Aceptar el plazo de celda solo cuando los ensayos completos y la ruta de vencimiento dejen margen dentro de los 10 s configurados. Registrar arranque en frío, operación estable y carga con RViz abierto.

## Ampliaciones después de la validación del color

| Prioridad propuesta | Módulo | Primer resultado demostrable |
|---|---|---|
| 1 | ArUco y homografía | Superponer centro y orientación del eje largo en RViz. Usar cámara fija, intrínsecos y distorsión, referencias coplanares con la tapa y puntos distribuidos en toda la zona. Cuatro puntos en posición general determinan H; usar puntos adicionales para el ajuste y otros independientes para medir error en mm y grados. La altura de agarre requiere geometría medida. Calcular yaw en el plano rectificado y tratar la ambigüedad de 180° del rectángulo o 90° del cuadrado. El eje 6 depende de la pose completa y la IK. [OpenCV](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html) |
| 2 | EfficientAD | Comparar un mapa de anomalías con defectos visibles conocidos y contra cambios de iluminación. Entrenar con material normal representativo de ambos acabados. Medir sensibilidad por defecto y falsas alarmas en cajas sanas antes de proponer recirculación. [Anomalib](https://github.com/open-edge-platform/anomalib) |
| 3 | RF-DETR-Seg Nano | Comparar contra YOLO y la referencia clásica con las mismas particiones, resolución, CPU y condiciones de medida. Decidir por error de operación, cobertura y tiempo, además de IoU. [RF-DETR](https://github.com/roboflow/rf-detr) |
| 4 | MediaPipe Hands y profundidad monocular | Mostrar detección de mano como aviso visual o motivo de lectura inválida. La protección de personas sigue a cargo de los dispositivos de seguridad de la celda. Ensayar el mapa de profundidad contra alturas medidas y casos de sombras, antes de usarlo para inspección. [Hand Landmarker](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker) · [YOLO Depth](https://docs.ultralytics.com/tasks/depth) |
| 5 | Gemini Robotics ER 2 | Demostración voluntaria con imágenes de ensayo y conexión a su API. Convertir explícitamente coordenadas normalizadas al tamaño de imagen original y visualizar el punto en el gemelo. Mantener su salida en un tópico de visualización. [Gemini Robotics](https://aistudio.google.com/docs/robotics-overview) |

ByteTrack queda para una ampliación que necesite seguir identidades durante el transporte. En CW, la estabilidad se comprueba por desplazamiento y solapamiento de la máscara durante la misma parada. Cada ampliación incorporará su bandera YAML, dependencias opcionales y prueba de arranque con la bandera en falso al implementarse. La propuesta de pose se visualizará primero en un tópico independiente del buzón de trayectorias.
