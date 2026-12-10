# Proyecto ABB IRB 120 · IMT-342 — instrucciones para Claude

Proyecto de curso (UCB, 2-2026): control del ABB IRB 120 real desde ROS 2 Jazzy. Equipo: Dayana Andrade, Mirko Ayala
y Marcelo Navarro. Estado y entregables: [README.md](README.md); contexto detallado:
[docs/CONTEXTO_Y_OBJETIVOS.md](docs/CONTEXTO_Y_OBJETIVOS.md); guía para el docente: [COMO_REVISAR.md](COMO_REVISAR.md).

## Reglas de trabajo

- Para la **celda de clasificación IMT-343** y TIA Portal, trabaja en `proyectoPLC` y consulta el [traspaso PLC–Ubuntu](plc_s7_1200/TRASPASO_CLAUDE.md). La indicación de `main` del proyecto de robótica general no se aplica a ese trabajo.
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
- **Fase actual: visión artificial** (paquete `ros2_ws/src/irb120_vision`; plan en `PLANO_NIVEL_1.md`). Detectar
  solo la caja frente a CW, clasificarla en negro, blanco o `no_seguro`, dar sus coordenadas en `base_link` para el
  robot y mostrarla en RViz.
  - Cámara cenital: Sony PlayStation Eye, `/dev/v4l/by-id/usb-OmniVision_Technologies__Inc._USB_Camera-B4.09.24.1-video-index0`
    (hoy `/dev/video4`). La cámara interna de la laptop es `/dev/video0`: no usarla.
  - Sin GPU (Ryzen 5 5625U, 7 GB de RAM justos). OpenCV 4.13 y onnxruntime están en `~/ros_py312`; no hay torch ni
    ultralytics.
  - Una coordenada de visión nunca mueve el robot sola: entra al buzón del panel y el operador la envía.
  - Antes de tocar `irb120_vision`, mirar `git status`: puede haber cambios sin commitear del usuario o de otra sesión.

## Particularidades de esta laptop

- Tk/CustomTkinter se congela con ibus: el Estudio fija `XMODIFIERS=@im=none` (`estudio/__init__.py`); no quitarlo.
- `ros2` CLI no funciona con Python 3.14: ROS se usa con `~/ros_py312/bin/python` tras `source /opt/ros/jazzy/setup.bash`.
- ROS_DOMAIN_ID: 120 con el robot real, 121 en simulado.
