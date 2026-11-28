# Calibración de cámara fija respecto al ABB IRB 120

La matriz `T_base_camara` representa la pose del **marco óptico de la cámara** en `base_link`. El marco óptico de OpenCV tiene X hacia la derecha de la imagen, Y hacia abajo y Z hacia delante. La matriz usa vectores columna y guarda la traslación en metros. Los comandos reciben y devuelven coordenadas de posición en milímetros.

```text
P_base = T_base_camara · [x_camara, y_camara, z_camara, 1]ᵀ
```

Si se mide la posición de un punto con el ABB, comprueba que las coordenadas estén expresadas en **Base** y correspondan al extremo físico con el que se señala el punto. El marco `tool0` está en la brida. El TCP de pinza de 150 mm es un valor de diseño pendiente de medición. Verifica también la correspondencia de Base ABB con `base_link` antes de mezclar mediciones del controlador y del modelo. Un workobject desplazado exige expresar antes los puntos en Base. [Validación del marco y la herramienta](../../../docs/conexion_abb/VALIDACION_FK_EN_VIVO.md)

## 1. Calibrar la óptica

Con la cámara que se instalará frente a CW, captura fotos de un tablero de ajedrez plano. Mide el lado real de un cuadrado y cuenta las **esquinas interiores** en horizontal y vertical. Captura por defecto al menos ocho vistas útiles. Inclina el tablero en dos direcciones, varía la distancia y distribúyelo por el centro y los bordes del encuadre. Mantén la resolución y el enfoque que usarás para medir cajas. Puedes guardar imágenes con `brazo vision sondear --dispositivo … --fotograma …` o `brazo vision capturar` con el perfil de cámara.

Ejemplo desde `proyecto/ros2_ws` para un patrón de 9 × 6 esquinas interiores y cuadrados de 25 mm:

```bash
./brazo.sh vision calibrar intrinsecos \
  --esquinas 9 6 --lado-mm 25 --imagenes /ruta/optica/*.png \
  --salida /ruta/optica/intrinsecos.yaml
```

El YAML guarda la matriz de cámara, la distorsión, la resolución y el error en píxeles, global y por vista. El ajuste rechaza imágenes de tamaños mezclados y series con inclinaciones insuficientes. El RMS describe el ajuste de esas fotos. [Modelo de cámara de OpenCV](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)

## 2. Hallar la transformada cámara–base

Fija la cámara en su soporte en CW antes de registrar correspondencias. El píxel de cada fila debe representar **el mismo punto físico** cuya posición se anotó en Base. Puedes medir puntos materializados en un patrón inmóvil y señalarlos en su imagen original. Si utilizas un marcador montado en el TCP, aplica primero su desplazamiento conocido para registrar el centro del marcador en Base. Anota cada píxel en la imagen completa, en orden `u, v` y con origen arriba a la izquierda. Usa los puntos del centro del marcador o las esquinas precisas, según qué se haya medido físicamente.

### Cámara RGB con píxeles y puntos en Base

Usa al menos cuatro correspondencias distintas y no colineales. Para CW, reparte seis o más puntos por la zona visible y, si puedes, en dos alturas medidas. La vista casi frontal de un único plano puede dar dos poses plausibles. El comando rechaza esa ambigüedad y te permite repetir con puntos a otra altura. Reserva **al menos tres puntos independientes**, distribuidos por el área y cercanos a la altura que usarás. [Plantilla CSV RGB](config/correspondencias_rgb.csv) · [Métodos PnP de OpenCV](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)

Llena un CSV de ajuste y otro de verificación con las columnas de la plantilla. Elige el límite admisible en mm según la tarea. Los 3 mm de este ejemplo son un valor de ensayo.

```bash
./brazo.sh vision calibrar extrinsecos \
  --intrinsecos /ruta/optica/intrinsecos.yaml \
  --ajuste /ruta/mesa/ajuste_rgb.csv --verificacion /ruta/mesa/reserva_rgb.csv \
  --limite-mm 3 --salida /ruta/mesa/camara_base.yaml
```

PnP devuelve la pose de Base vista desde la cámara. El comando la invierte para guardar `T_base_camara`. La comprobación independiente mide el error de reproyección en píxeles y el error XY en mm al cortar cada rayo con la altura conocida de su punto. Ese error XY mide la precisión sobre la superficie ensayada. Si el máximo excede el límite elegido, se rechaza el ajuste.

### Puntos 3D en los dos marcos

Si tienes una cámara RGB-D o la posición 3D de cada punto se obtuvo con un patrón de geometría conocida, usa `rigida`. Lee pares XYZ de cámara y Base en mm, ajusta por Kabsch sin escala y mide el error tridimensional sobre los puntos reservados. Mantén la convención óptica y comprueba que color y profundidad estén registrados en el mismo marco. [Plantilla CSV 3D](config/correspondencias_3d.csv)

```bash
./brazo.sh vision calibrar rigida \
  --ajuste /ruta/mesa/ajuste_3d.csv --verificacion /ruta/mesa/reserva_3d.csv \
  --limite-mm 3 --salida /ruta/mesa/camara_base.yaml
```

## 3. Convertir una detección a Base

Con RGB indica el píxel y la altura **en Base** de la superficie detectada. Si mides el centro de la tapa, usa la altura de la tapa. Con un punto XYZ expresado en el marco óptico, usa la transformada directa.

```bash
./brazo.sh vision calibrar punto --calibracion /ruta/mesa/camara_base.yaml \
  --pixel 350 220 --z-base-mm 120

./brazo.sh vision calibrar punto --calibracion /ruta/mesa/camara_base.yaml \
  --camara-mm 10 -20 610
```

Los números son ilustrativos. La salida JSON declara `base_link` y contiene `punto_mm`. Si mueves la cámara, repite el ajuste cámara–base. Si cambias óptica, enfoque o resolución, repite también la calibración intrínseca.

## 4. Verificar un objetivo en simulación

El punto describe una posición. Para proponer una pose del TCP para la IK de Pieper, elige también roll, pitch y yaw y aplica la compensación de agarre que corresponda a la herramienta medida. El comando del panel existente admite XYZ en mm y RPY en grados. Abre `./brazo.sh sesion --simulado` y añade el punto al panel simulado con `./brazo.sh punto X Y Z ROLL PITCH YAW --simulado`. La calibración nueva calcula y guarda observaciones fuera del ciclo de movimiento del ABB. [Contrato de poses externas](../irb120_control/irb120_control/vision/__init__.py)
