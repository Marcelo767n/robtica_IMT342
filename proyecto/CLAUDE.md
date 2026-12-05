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

## Particularidades de esta laptop

- Tk/CustomTkinter se congela con ibus: el Estudio fija `XMODIFIERS=@im=none` (`estudio/__init__.py`); no quitarlo.
- `ros2` CLI no funciona con Python 3.14: ROS se usa con `~/ros_py312/bin/python` tras `source /opt/ros/jazzy/setup.bash`.
- ROS_DOMAIN_ID: 120 con el robot real, 121 en simulado.
