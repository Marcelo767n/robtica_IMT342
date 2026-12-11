# Proyecto ABB IRB 120 · IMT-342 — instrucciones para Claude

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
## Estado al 11 de diciembre de 2026: todo probado en simulación, falta la mesa real

Rama de trabajo: **`vision`** (contiene `proyectoPLC` hasta el 9/12). Bitácora con cifras y fechas:
[ros2_ws/src/irb120_vision/MEDICIONES_CELDA.md](ros2_ws/src/irb120_vision/MEDICIONES_CELDA.md). Guía para la próxima
sesión de laboratorio: [docs/PROMPT_LABORATORIO_CELDA.md](docs/PROMPT_LABORATORIO_CELDA.md).

- **Visión (OpenCV, sin YOLO; decidido por el usuario y medido):** recuadro de 4 clics frente a CW, máscaras Lab
  (negro L* < 25; blanco L* > 60 y croma < 15), área, relleno, croma del negro ≤ 25 y voto de 5 cuadros
  (`detector_cw.py`). Ganó a YOLO (de ChatGPT, en `~/Documentos/ChatGPT/proyectoFinal`) en las mismas 33 imágenes:
  33/33 frente a 23–26/33. Todo objeto es una caja; el cubo de prueba mide 50 mm.
  - Cámara: PS Eye por by-id, lente en 56° (punto azul), 640×480 a **50 fps** (60 es inestable aquí), exposición 130,
    ganancia 20, `balance_bgr [1.603, 1, 1.136]`. Perfil de sesión: `salidas/vision/sesion_cw/perfil.yaml` (copia en
    `config/mesa.cw.2026-12-09.yaml`). La cámara se movió entre días: **volver a dibujar el recuadro** si se mueve.
  - Coordenadas: `cinta_base.py` (píxel → base con paralaje) + `pose_caja.py` (encaja la caja en la silueta, IoU ≈ 0,9).
    La calibración actual es **PROVISIONAL** (`config/cinta_base.provisional.yaml`, estimada de fotos): con ella el
    robot real queda bloqueado. Calibrar con `brazo vision cw` (puntos) y `brazo vision calibrar-cinta`.
  - RViz: caja 3D, celda, cámara, imagen y la **pinza real** (SMC MHZ2-20S, malla del CAD en
    `irb120_control/meshes/pinza_mhz2_20s.stl`). Puntas a **168 mm** de la brida (CAD; TCP del proyecto 150 mm): el
    agarre calcula la altura de las puntas (`agarre.punta_desde_brida_mm`). Medir en el robot.
  - Alcance: con la pinza vertical, a la altura estimada de la cinta, el brazo llega a X ≈ 450–510 mm; CW se
    estimó en 560–590 mm. Inclinar 30–45° llega. **Medir base → CW antes de nada.**
- **Lazo con el PLC:** `/irb120/vision/lectura` → `FuenteCW` (fuente «camara» de `irb120_color`) → máquina de la
  celda → telegrama TCP de 4 B (contrato `docs/CELDA_PROFINET.md`, sin cambios). Retiro de la negra con la pose de la
  visión, **confirmación del operador por caja** (`brazo celda-orden confirmar_retiro`; obligatoria con robot real) y
  pinza verificada por RWS. Ante emergencia o falla la pinza no suelta sola.
  - `brazo celda-prueba`: 43/43 escenarios con cuadros reales. Lazo con nodos ROS (`brazo celda --simulado --color
    camara` + `brazo vision demo --rviz`): negro 2/2 retiradas, blanco 5/5, no seguro 6/6.
- **PENDIENTE en la mesa (nada de esto está medido):** postura `dejar` (dónde soltar la caja; sin ella el robot real se
  niega a retirar), DO de la pinza (`brazo pinza senales`, `pinza.senal`, `valor_cerrar`), calibración cámara–base,
  brida → puntas, base → CW y altura de la cinta, zona prohibida y postura fuera de zona, `t_retiro` del PLC > 45 s +
  movimiento, la cinta que no paró en el sensor de CW el 9/12.
- Una coordenada de visión nunca mueve el robot sola. Las fotos de ensayo (`salidas/vision/`) y el escaneo
  (`scaneo/*.zip`) viven solo en el disco (gitignore): no volver a agregarlos a git.
- Antes de tocar `irb120_vision` o `celda_profinet`, mirar `git status`: puede haber cambios de otra sesión.

## Particularidades de esta laptop

- Tk/CustomTkinter se congela con ibus: el Estudio fija `XMODIFIERS=@im=none` (`estudio/__init__.py`); no quitarlo.
- `ros2` CLI no funciona con Python 3.14: ROS se usa con `~/ros_py312/bin/python` tras `source /opt/ros/jazzy/setup.bash`.
- ROS_DOMAIN_ID: 120 con el robot real, 121 en simulado.
