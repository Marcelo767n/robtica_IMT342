# Proyecto ABB IRB 120 · IMT-342 — instrucciones para Claude

> 18/12: todo vive en `main`. Informe final en `informe_final/`; traspasos y planes viejos en `docs/historico/`; fotos de la pinza y la celda en `fotos/`.

Proyecto de curso (UCB, 2-2026): control del ABB IRB 120 real desde ROS 2 Jazzy. Equipo: Dayana Andrade, Mirko Ayala
y Marcelo Navarro. Estado y entregables: [README.md](README.md); contexto detallado:
[docs/CONTEXTO_Y_OBJETIVOS.md](docs/CONTEXTO_Y_OBJETIVOS.md); guía para el docente: [COMO_REVISAR.md](COMO_REVISAR.md).

## Reglas de trabajo

- Para la **celda de clasificación IMT-343** y TIA Portal, consulta el [traspaso PLC–Ubuntu](plc_s7_1200/TRASPASO_CLAUDE.md). La celda con visión y robot se trabaja en la rama **`vision`** hasta probarla en la mesa; después se fusiona en `proyectoPLC`/`proyectoRobot` y luego en `main` (lo decide el usuario). La indicación de `main` del proyecto de robótica general no se aplica a ese trabajo.
- Idioma: español en código, comentarios, documentos y mensajes de commit.
- Git: repositorio `~/Documentos/robtica_IMT342` (GitHub `Marcelo767n/robtica_IMT342`), rama `main`; este proyecto vive en
  `proyecto/` (historial importado del repositorio anterior `robotica-IMT342`). No dejar trabajo en ramas `claude/*`. Sin línea de
  coautoría de Claude en commits ni informes. No hacer push sin que lo pida el usuario.
- Código modular (módulos pequeños, una responsabilidad). Todo comando nuevo se expone en `ros2_ws/brazo.sh`
  (atajo `brazo`) y en `brazo ayuda`.
- El control del robot se hace dentro de RViz (panel «IRB 120», pestañas «Mover» y «Trayectorias»); el Estudio
  (CustomTkinter) es para análisis.
- Nunca inventar datos, firmas ni autorizaciones; lo no medido se marca como pendiente.

## Rutas que NO se mueven (el código depende de ellas)

- `model_manifest.yaml` y `ros2_ws/` juntos en esta carpeta (`irb120_conexion/rutas.py` busca la raíz así).
- `~/.local/bin/brazo` ejecuta `/home/marcelo767/Documentos/robtica_IMT342/proyecto/ros2_ws/brazo.sh` por ruta absoluta.
- `hito2/` (cinemática importada por el control, `hito3/` y las pruebas).
- `docs/conexion_abb/evidencias/` (pruebas y validación del Hito 3) y `salidas/trayectorias/` (biblioteca de
  trayectorias del panel: `NN_nombre.json`; 10–19 = movimientos vistosos, ≥ 20 = grabadas).

## Comprobar antes de dar algo por terminado

```bash
cd ros2_ws && bash brazo.sh pruebas          # ≈300 pruebas offline (sin robot ni red)
python3 -m hito3.validacion                  # desde esta carpeta: validación del Hito 3 (regenera hito3/resultados)
make -C hito3/informe entregar               # informe LaTeX → entregables/hito3_4/informe_hito3_4.pdf
bash ros2_ws/brazo.sh compilar               # si se toca el panel C++ de RViz
```

Sin robot, la sesión completa se prueba con `brazo sesion --simulado`.

## Seguridad con el robot real

- Nunca conectarse al robot (192.168.125.x) ni escribir en el controlador sin que el usuario lo pida.
- El PC no sustituye la seguridad: habilitador, Stop y paro de emergencia son la única parada inmediata;
  «pausar» y «cancelar» actúan al terminar el tramo en curso.
- Módulo RAPID `LabJointRws`: v4 probado en el IRC5; v5 (una orden por tramo, `MoveL`) sin probar en el robot.
  Respaldo: `brazo sesion --v4`. Módulo ≤ 4900 caracteres (RWS corta a 5000).

## Estado de la celda IMT-343 y fase actual (9 de diciembre de 2026)

- **Comunicación PLC ↔ PC probada con el equipo real** (8/12, sección 9 de
  [plc_s7_1200/CONSTANCIA_2026-12-08.md](plc_s7_1200/CONSTANCIA_2026-12-08.md)): en los dos sentidos, sin cortes,
  5 de 5 intercambios de color y un ciclo completo de caja blanca, con `pc_robot_simulado.py` como robot.
- Red /24: PLC 192.168.125.30, PC 192.168.125.69, panel .67, IRC5 .1. El DHCP da otra IP a la PC: la .69 se agrega a
  mano y se pierde al reiniciar (`sudo ip addr add 192.168.125.69/24 dev enx00e04c36006d`).
- Arrancar la mesa: panel en AUTO (no FORZADO), «Falla: sin caja» ≥ 20000 ms, soltar la emergencia, **después**
  RESET y luego marcha. Sin probar: negra, no segura, cíclico (CX), `brazo celda` con ROS y el robot. La tabla de
  E/S exportada en `plc_s7_1200/bloques_tia_2026-12-08` tiene direcciones viejas: no cargarla al PLC.
## Estado al 16 de diciembre de 2026 (empezar por aquí)

- **La celda corre en nodos ROS 2** (02:35): [docs/CELDA_ROS2.md](docs/CELDA_ROS2.md). `./brazo.sh celda-ros --plc` o INICIAR en
  `./brazo.sh tablero --real` (ya sin `--sin-ros`). Probada solo en simulación. `presentacion` queda como respaldo.

- Traspaso: [docs/historico/TRASPASO_2026-12-16.md](docs/historico/TRASPASO_2026-12-16.md). Uso: [docs/historico/PRESENTACION_2026-12-16.md](docs/historico/PRESENTACION_2026-12-16.md).
- **Decisión del usuario (16/12): la celda corre automática, sin «si»**, con una sola confirmación al iniciar (botón INICIAR del
  tablero o `./brazo.sh presentacion`). Las comprobaciones de la cola siguen y cualquier fallo detiene el ciclo.
- Primer ciclo real con cámara hecho el 15/12 (con «si»). El modo automático, la ruta al recipiente con la muñeca quieta y la
  calibración rápida solo se probaron en simulación. Pendiente: LSPB por EGM.

## Estado al 15 de diciembre de 2026

- **Próxima sesión: probar el brazo con la cámara.** Guion, qué está probado y dónde está cada cosa:
  [docs/historico/PROMPT_NUEVA_SESION_BRAZO.md](docs/historico/PROMPT_NUEVA_SESION_BRAZO.md). El robot aún no agarró nunca el cubo.
- **Bloqueo del robot (13/12) sin confirmar que esté resuelto:** cuentarrevoluciones mal contados. Primero
  `./brazo.sh diagnostico-irc5` (solo lectura), marcas de los 6 ejes a la vista y verificación en alto con `--solo-aprox`.
- **Mejoras del 15/12, solo probadas en simulación:** verificación y agarre con la misma inclinación, `--devolver` (la caja vuelve a su
  sitio; no hace falta `dejar`), `--desde-ultima`, cola que comprueba `partida`, llegada y DO7 física, y
  `./brazo.sh vision-verificar-cuentas` (punta vista por la cámara frente al controlador). Los comandos del guion sustituyen a los del 13/12.
- **Tablero web = centro de control** (`./brazo.sh tablero --demo --sin-ros` | `--real`, http://127.0.0.1:8095): Celda, Control
  (servicios y calibración de la cámara), Gemelo, Transformadas, Hito 2, Estudio, HMI y Diario. No mueve el robot. Probado en demo
  y con la visión simulada; falta con robot, PLC y cámara reales. Código: `ros2_ws/src/irb120_control/irb120_control/tablero/`.

## Estado al 13 de diciembre de 2026 (el 12/12 sigue abajo)

- **Visión CW industrial (en vivo, mesa real):** presencia contra la CW vacía (`fondo_cw.png`, botón «Fondo: CW vacía»),
  lo que no es negro ni blanco = `no_seguro`, decisión enganchada hasta que se vacía, geometría solo con el color de la
  caja, cubo negro girado por núcleo negro, recalibraciones ArUco < 1 mm ignoradas. Exposición 70, recuadro x 290–500 ×
  y 200–395. Evaluador con ráfagas reales: `./brazo.sh vision-evaluar-cw` (cifras en MEDICIONES_CELDA.md, 13/12).
- **Pinza = DO7** (DeviceNet/d652): 1 cierra, 0 abre; ya en `celda_profinet.yaml`.
- **Robot: BLOQUEADO por cuentarrevoluciones mal contados** (batería del SMB con fallo 38215; no apagar el controlador).
  Mañana: alinear las marcas de los 6 ejes con precisión, actualizar, y verificar con la cámara:
  `./brazo.sh vision-proponer-retiro --x X --y Y --yaw G --aprox-mm 60 --solo-aprox --desde 0 0 0 0 0 0 --escribir
  ../salidas/vision/sesion_cw/cola_movimientos.jsonl` (sin `--solo-aprox` escribe también todas las bajadas): la pinza debe
  quedar 60 mm sobre el cubo, a la vista. Recién entonces las bajadas de 5 mm, DO7 = 1 y subir. Faltan también `dejar` y
  `fuera_de_zona`/espera visible en la cámara.

## Estado al 12 de diciembre de 2026: visión + robot probados en la mesa; sistema final listo en simulación

Rama: **`vision`** (no fusionada; sin push). Prompt listo para una sesión nueva centrada en el brazo:
[docs/historico/PROMPT_NUEVA_SESION_BRAZO.md](docs/historico/PROMPT_NUEVA_SESION_BRAZO.md). Leer primero, en este orden:
[docs/SISTEMA_CELDA_VISION.md](docs/SISTEMA_CELDA_VISION.md) (cómo se arranca todo),
[docs/TRANSFORMADAS_CAMARA_BASE.md](docs/TRANSFORMADAS_CAMARA_BASE.md) (calibración y cadena cámara → base → caja →
TCP → IK, con números) y la bitácora con cifras
[ros2_ws/src/irb120_vision/MEDICIONES_CELDA.md](ros2_ws/src/irb120_vision/MEDICIONES_CELDA.md) (secciones 12/12).

- **Arranque único:** `./brazo.sh sistema` (simulado por defecto: cámara simulada, robot y PLC simulados) o
  `./brazo.sh sistema --real` (IRC5 + PLC + PS Eye; termina abriendo `brazo sesion --v4`). Hace comprobaciones, abre la
  ventana de calibración ArUco (http://127.0.0.1:8092), la celda (RViz + panel + nodos + PLC) y la visión CW
  (http://127.0.0.1:8091) con `--rviz`. Script: `ros2_ws/sistema.sh`.
- **Calibración cámara–base (medida en la mesa, 12/12):** el robot es el patrón. La pinza inclinada 35° recorre
  ~27 posturas (`brazo vision-cola`, cada secuencia con un «si» del operador); la cámara ve las dos puntas azules;
  solvePnP RANSAC con focal buscada (`brazo vision calibrar-robot capturar|resolver`). Reserva 0,50 / 0,82 mm.
  Archivos de la sesión en `salidas/vision/sesion_cw/`: `camara_robot.yaml` (K, rvec, tvec = ᶜT_b),
  `cinta_base.yaml` (homografía equivalente, la usa el pipeline), `marcadores_aruco.yaml`, `referencia_camara.png`,
  `recuadro_cw.yaml`, `perfil.yaml`. Matrices homogéneas e IK: `brazo vision-transformadas` → `transformadas.md`.
- **ArUco (IDs 1, 3, 5, DICT_4X4_50, 50 mm; PDF en `salidas/vision/aruco/`):** registrados con la calibración del
  robot. Si la cámara se mueve, la visión se recalibra sola con 3 marcadores (`autocalib_aruco.py`; validado en la mesa:
  1,2 mm frente a la calibración con robot); mientras tanto bloquea el robot («cámara movida»). En simulación
  (ráfaga, video o `--imagen`) SOLO recalibra en memoria: nunca sobrescribir la calibración real.
- **Medido con el robot:** cinta a **Z = 295 mm** en base_link; tapa del cubo 345; brida → puntas 168 mm (CAD,
  confirmado por el usuario); CW queda en X ≈ 500–530: la pinza vertical no llega, inclinada 30–35° sí.
- **Agarre (`perfil.yaml`, sección `agarre`):** `inclinaciones_deg [0, 15, 30, 35, 45]`, `inclinar_sobre_dedos: true`
  (dedos horizontales y paralelos a las caras con la caja girada; probado solo en simulación),
  `desfase_dedos_mm [-0.03, 1.71]` (medido entre dos roces). La pinza deja ~1 mm por lado con el cubo de 50 mm.
- **Probado en el robot real (12/12):** con la cámara calibrada, la pinza bajó guiada por la visión hasta la altura de
  agarre (puntas a Z = 320) sin tocar el cubo, en dos posiciones; la segunda tras mover la cámara y recalibrar solo con
  ArUco. En AUTO la PC pone el PP en `ServidorPC` (el FlexPendant no deja) y el operador pulsa «Iniciar»; el IRC5 tiene
  `servidor_v4_auto` (usar `--modulo v4` / `brazo sesion --v4`); la cola fija `pcVelPct` en 10 %.
- **Probado en simulación:** ciclo completo con `brazo sistema` (4 cajas: negra −44° y negra 3° retiradas por el
  robot simulado, blanca 20° al PLC); 279 pruebas del paquete `irb120_vision` en verde.
- **Visión:** OpenCV clásico (sin YOLO, decidido por el usuario), PS Eye 640×480 a 50 fps, `balance_bgr
  [1.603, 1, 1.136]`. El detector ignora lo blanco pequeño y fijo de la foto de referencia (sensor de CW). El soporte de la
  cámara se movió 4 veces el 12/12: los ArUco lo resuelven, pero hay que fijarlo.
- **PENDIENTE (mesa real; la pinza quedó RESUELTA el 13/12: es DO7):** la pinza no abre ni cierra desde el robot (DO0–DO15 de la d652 escritas sin efecto en el
  aire, pero solo se leyó el valor LÓGICO). Un documento compartido dice que es **DO7**: primero
  `brazo pinza diagnostico --senal DO7 --red DeviceNet --dispositivo d652` (valor físico y estado de la unidad); ver
  [docs/celda_profinet/REVISION_Integracion_ABB_TIA_Vision.md](docs/celda_profinet/REVISION_Integracion_ABB_TIA_Vision.md); postura `dejar` y zona prohibida; 4.º ArUco donde el
  brazo no tape (hoy tapa el ID 3 sobre la caja); probar el agarre girado nuevo; PLC con el programa real; segunda
  cámara frontal en CW (recomendada); `t_retiro` del PLC.
- Reglas: una coordenada de visión nunca mueve el robot sola; con robot real cada movimiento o secuencia lleva el «si» del
  operador y nadie dentro del alcance en AUTO. Ids únicos en `cola_movimientos.jsonl`. Fotos y ráfagas
  (`salidas/vision/*`, `sim_camara/`, `calib_robot*/`) solo en disco (gitignore). Antes de tocar `irb120_vision`,
  `celda_profinet` o `sesion_cw/`, mirar `git status`.

## Particularidades de esta laptop

- Tk/CustomTkinter se congela con ibus: el Estudio fija `XMODIFIERS=@im=none` (`estudio/__init__.py`); no quitarlo.
- `ros2` CLI no funciona con Python 3.14: ROS se usa con `~/ros_py312/bin/python` tras `source /opt/ros/jazzy/setup.bash`.
- ROS_DOMAIN_ID: 120 con el robot real, 121 en simulado.
