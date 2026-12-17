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
3. Profundidad del agarre: 60 mm bajo la tapa; si no cabe, 57, 52 o 47. Contra el pistón hay **dos bajadas**: la primera a 37 mm (por encima de la
   cabeza verde, ~2 mm; respaldo 32) sujeta la caja y la aparta; la segunda, a 57 mm, se la lleva. Se cambian en `perfil.yaml → ciclo`.
4. El brazo se pone 60 mm encima. **Autocentrado** (`centrado.py`): la cámara mira las dos puntas, corrige corrimiento y giro hasta 2 veces y
   no baja si queda a más de 1,6 mm. Si no logra ver las puntas, sigue con la calibración. Referencia: `docs/imagenes/centrado_pinza_referencia.png`.
5. Baja, cierra, recipiente, suelta, `RB_RetiroCompleto`, vuelve a **cero**. Si la cámara ve la caja todavía en la CW, reintenta una vez.

Al arrancar no se calibra nada si los ArUco están donde los dejó la última calibración (≤ 1,5 px). Si la cámara se movió, se ubica con 3 ArUco.
La calibración con el brazo solo se hace si se pide (`--calibrar-robot`).

## Velocidad, movimiento continuo y baile (16/12, tarde; solo simulado)

| | cerca | por el aire | llegando a la caja | movimientos por caja (calculado) |
|---|---|---|---|---|
| `--lento` (los agarres reales del 16/12) | 15 % | 30 % | 5 % | 62 s |
| normal | 30 % | 70 % | 10 % | 39 s |
| `--rapido` | 40 % | 100 % | 12 % | 34 s |

100 % = 250 mm/s y 60°/s. A esos segundos se suman fotos y cálculo (~20 s el 16/12). Cada `MoveAbsJ` acelera, viaja a velocidad constante y frena
(perfil trapezoidal, LSPB) en el controlador; los últimos milímetros sobre la caja van a la velocidad más baja.

**Módulo v6** (`rapid/rws_mover/LabJointRws_v6.mod`, SIN PROBAR en el IRC5): la v4 más una ruta de hasta 12 puntos en una orden, sin parar en los
intermedios. Con la v4 el brazo se detiene en cada punto. Instalar: celda cerrada, llave AUTO, motores APAGADOS, RAPID detenido,
`./brazo.sh instalar-v6`, y «Verificar programa» en el FlexPendant. La celda detecta sola cuál hay. Volver: `./brazo.sh instalar-auto --modulo v4`.

**Baile** (`--baile` o la casilla del panel; `baile.py`): con la caja ya en alto, una o dos rutinas al azar (balanceo, saludo, reverencia, ola, ocho)
antes de seguir al recipiente. Revisa todo el recorrido (caja, dedos y muñeca: altura mínima, lejos de la cámara, inclinación ≤ 45°) y el tiempo: si la
caja se soltaría pasados 85 s, va directo. No toca la pinza. Lo que cuelgue por encima (cables, estructura) no está medido: mirarlo la primera vez.

## Cámara que se mueve, color y agarre que insiste (17/12, tras la presentación; SIN probar en la mesa)

**Qué pasó el 16/12 a las 19:41–19:45.** La primera caja salió bien. Después la cámara se movió de verdad (hasta 60 mm en la CW para el mismo
píxel) y la visión se recalibró 10 veces. Cada vez: el recuadro seguía en los píxeles viejos, el fondo de la CW vacía se tiraba y el tamaño máximo
era el de una cámara 80 mm más alta. Sin fondo, la cinta iluminada pasaba por «blanco»: `mezcla`, `area_grande`, `relleno`.

| Antes | Ahora |
|---|---|
| ArUco medidos desde una sola vista, papel plano, lente sin distorsión: 0,6–1,1 px con la cámara en otro sitio | `vision-refinar-aruco`: ajuste con todas las fotos guardadas (lente, marcador doblado): 0,29 px en fotos que no se usaron |
| Homografía ajustada a toda la imagen (1,2 mm en la CW) | Ajustada en la CW (0,3 mm) |
| Recuadro, áreas y margen fijos en píxeles | Se calculan con la perspectiva desde `zona_base_mm` y la caja de 50 × 50 × 90 (`zona_cw.py`) |
| Fondo descartado si la cámara se corre > 15 px | Se lleva a la cámara nueva y se renueva solo en cuanto la CW se ve vacía 1 s |
| «Blanco» con límites fijos | Se compara con el papel de los ArUco (`luz_aruco.py`): la cinta con brillo nunca es blanca |
| «¿Se movió?» por correlación de imagen (la confundían manos y el brazo) | Por los propios ArUco; un marcador despegado se descarta solo (con 4 a la vista) |
| Mientras se ubicaba podía contestar un color | No contesta hasta quedar ubicada |
| Un intento y FALLA | Hasta 6 intentos: no centrada, cerró en el aire o la caja sigue en la CW → a cero, mide otra vez y repite |

**La pinza cerró en el aire** se ve con la cámara apenas levanta (`agarre_visto.py`): sin caja los dedos se acercan 10,5 mm (medido el 16/12); con
caja deberían ser 2–3 (calculado, **PENDIENTE de medir**). Si no ve los dedos, sigue como antes y lo comprueba en el recipiente.

**Con PLC** no se empieza otro intento pasados 50 s (el PLC espera 100) ni con emergencia o sin enlace: queda en FALLA, como antes. No se reintentan
los errores del robot, la pinza que no abre ni las paradas.

**En la mesa, en este orden:** 1) sujetar bien la cámara: el programa la sigue, pero un soporte flojo cuesta segundos en cada movimiento;
2) `celda-ros --plc` y una negra; anotar «los dedos se cerraron … mm»; 3) mover la cámara 2–3 cm a propósito, esperar 3 s y repetir con negra y blanca;
4) sacar la caja mientras baja (manos fuera del alcance: con una varilla) para ver el segundo intento. Si se calibra con el brazo, después de mover la
cámara a 4 sitios correr `./brazo.sh vision-refinar-aruco --perfil … --escribir`.
