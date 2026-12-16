# Celda en nodos ROS 2 (16/12/2026)

`./brazo.sh celda-ros --plc` (o el botón INICIAR del panel). Reemplaza a `presentacion`. Todo simulado: `./brazo.sh celda-ros --ensayo --plc`
(`--launch` lo hace con `ros2 launch`, sin probar todavía). La acción se compila una vez: `./brazo.sh compilar-celda`.

| Nodo | Publica | Recibe |
|---|---|---|
| `celda_vision` | `/celda/vision/estado`, `/celda/caja` (PoseStamped), `/celda/vision/imagen` | `/celda/vision/abrir`; servicios `/celda/vision/fondo`, `/celda/vision/aruco` |
| `celda_robot` (+ `celda_robot_mover`) | `/joint_states`, `/irb120/control/medido/joint_states`, `/celda/robot/estado` | acción `/celda/mover` (`irb120_celda_msgs/Secuencia`) |
| `celda_plc` | `/plc/entrada` | `/plc/salida` (TCP 2000 con el S7-1200; sin `/plc/salida` 1 s → `RB_Listo = 0`) |
| `celda_ciclo` | `/celda/estado`, `/plc/salida`, `/celda/vision/abrir` | todo lo anterior; servicio `/celda/parar` |

Dominio 120 con el equipo real, 121 en ensayo. Código: `ros2_ws/src/irb120_vision/irb120_vision/celda_ros/`. La lógica de la mesa sigue en
`mover_cola`, `ciclo_demo`, `puente_plc` y `vista_cw`: los nodos la envuelven, con las mismas comprobaciones antes de mover.

**No usar `MultiThreadedExecutor`**: en Python gira en vacío y dejó sin turno a los demás hilos hasta 1,7 s (el enlace con el PLC se caía). Un
ejecutor simple por nodo; lo largo, en un hilo (robot) o proceso (cálculo) aparte.

## Una caja negra, paso a paso

1. El PLC avisa «caja en lectura»; la cámara decide el color. Con varias cajas iguales vale la primera de la fila (`cw.avance_px`).
2. Posición con la caja de 50 × 50 y, al final, solo con los bordes de la cara de arriba (`centrar_por_tapa`).
3. Profundidad del agarre: 60 mm bajo la tapa; si un dedo toca el pistón o la pinza pasa a < 20 mm de la varilla, 44 y luego 32.
4. El brazo se pone 60 mm encima. **Autocentrado** (`centrado.py`): la cámara mira las dos puntas, corrige corrimiento y giro hasta 2 veces y
   no baja si queda a más de 1,6 mm. Si no logra ver las puntas, sigue con la calibración. Referencia: `docs/imagenes/centrado_pinza_referencia.png`.
5. Baja, cierra, recipiente, suelta, `RB_RetiroCompleto`, vuelve a **cero**. Si la cámara ve la caja todavía en la CW, reintenta una vez.

Al arrancar no se calibra nada si los ArUco están donde los dejó la última calibración (≤ 1,5 px). Si la cámara se movió, se ubica con 3 ArUco.
La calibración con el brazo solo se hace si se pide (`--calibrar-robot`).
