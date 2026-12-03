# Escena del laboratorio y cámaras del IRB 120

La escena de RViz añade la mesa, las cintas, CW/CX/CZ, P1–P6, la zona de lectura y la cámara cenital al modelo existente del ABB. El perfil de demostración sigue la distribución del plano de la mesa y usa medidas ilustrativas. Cuando se carga la calibración cámara–base, aparecen los ejes ópticos y el cuadrilátero aproximado del encuadre sobre la altura medida.

Desde `proyecto/ros2_ws`, abre el panel en una terminal y publica la escena en otra:

```bash
./brazo.sh sesion --simulado
./brazo.sh vision escena
```

El display **Celda CW · escena** recibe `/irb120/vision/escena` en `base_link`. El proceso mantiene disponible la geometría para RViz aunque se abra después. Puedes verificar los perfiles sin una sesión de simulación.

```bash
./brazo.sh vision escena --validar
./brazo.sh vision escena --config /ruta/mesa.yaml \
  --calibracion /ruta/camara_base.yaml --plano-mm 120
```

En el ejemplo, 120 mm es la Z de la superficie vista en Base, que debes sustituir por la medida de la cinta o de la tapa. El dominio predeterminado corresponde al panel simulado. Elige `--dominio` si necesitas mostrar la misma escena en otra sesión de RViz.

## Levantar la geometría del laboratorio

1. **Fija la referencia.** Identifica el origen y los ejes de Base ABB y contrástalos con `base_link`. Usa AprilGrid de la cámara cenital para poner las observaciones en esa referencia. [Calibración de CW](MONTAJE_Y_OBJETIVOS_CW.md)
2. **Mide la mesa y sus obstáculos.** Anota esquinas de la mesa, alturas de las tres cintas, límites de CW y cilindros, barreras y cualquier elemento fijo cercano. Dibuja el área de lectura con el recorrido de la caja en sus posiciones extremas de parada. Levanta al menos tres puntos por plano y conserva puntos independientes para verificar el registro. Una foto RGB puede situar puntos sobre un plano medido. Para profundidad libre y elementos fuera de vista, usa escaneo RGB-D o LiDAR desde varias vistas y regístralo respecto de referencias medidas en Base.
3. **Carga el levantamiento.** Copia el perfil demo y sustituye centros, dimensiones y orientación en `base_link`. Usa metros y RPY en grados. `centro_m` sitúa el centro de la primitiva. `dimensiones_m` contiene su medida completa en cada eje local. Para un cilindro, los dos primeros valores son diámetros y el tercero su altura. Añade paredes, soportes o racks como objetos adicionales y marca `medida: true` al contrastar el perfil con el levantamiento. [Perfil de ejemplo](config/escena_demo.yaml)
4. **Contrasta antes de planificar.** Comprueba visualmente que la huella de cámara y los puntos medidos coinciden con la mesa y la base. El YAML se publica como marcadores de RViz. Para comprobar colisiones en trayectorias se requiere representar estos objetos como cuerpos de colisión en una escena de planificación, con la herramienta y la cámara montada incluidas. [Escena de planificación MoveIt](https://moveit.picknik.ai/main/doc/examples/planning_scene/planning_scene_tutorial.html)

## Dos cámaras y las ampliaciones de visión

La cámara cenital aporta cobertura global, color y posición de cosas detenidas. Una cámara en la brida puede confirmar la pose cuando la pinza se acerca o cuando la vista cenital queda tapada. Mantén intrínsecos, resolución y sello de adquisición por cámara. El árbol geométrico propuesto es:

```text
base_link
├── camara_cenital_optica
└── tool0                 (cinemática directa de las juntas medidas)
    ├── gripper_tcp
    └── camara_tcp_optica  (transformada fija respecto de la brida)
```

Para la cámara móvil, usa calibración mano–ojo con un AprilGrid fijo y observaciones sincronizadas de `base → tool0` y `cámara → patrón`. Al validar, el mismo patrón debe quedar en la misma posición de Base desde posturas reservadas. Usa la postura medida a la hora de la imagen. Registra también oclusión por la pinza, masa, cableado y fijación antes de modelar la herramienta. [Calibración mano–ojo OpenCV](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) · [Convención de marcos ROS](https://www.ros.org/reps/rep-0103.html)

| Ampliación | Primer ensayo |
|---|---|
| Cajas en CW | Verificar cámara cenital y gemelo medido. Medir error de centro y ángulo y comparar máscara clásica con YOLO26n-seg sobre las mismas paradas reservadas. |
| Agarre de otros objetos | Empezar en el gemelo con objetos estáticos de geometría y agarre conocidos. La cenital genera una hipótesis y la cámara de la brida puede refinarla. Un objeto fuera de alcance, sin altura fiable o sin agarre compatible se descarta. |
| Seguimiento e imitación | Reproducir una grabación o un objetivo virtual, generar una trayectoria del TCP y revisar límites, singularidades y colisiones en simulación. |
| Intercepción | Ensayar solo con un objeto virtual y un controlador EGM simulado. Medir latencia total y comportamiento ante pérdida de observaciones. El periodo de EGM describe el intercambio con el controlador, y la detección añade su propio retardo. |
| Supervisión visual | Una cámara de uso general puede mostrar una alerta e invalidar una lectura. La protección de personas requiere las funciones de seguridad validadas de la celda. [ABB SafeMove](https://new.abb.com/products/robotics/controllers/safemove) |

El mapeo medido y una validación de colisiones son el paso entre visualizar la celda y planificar agarres en ella.
