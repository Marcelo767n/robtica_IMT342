# Prompt para una sesión nueva (otra cuenta de Claude): el brazo de la celda

Abrir Claude Code en `~/Documentos/robtica_IMT342` y pegar el bloque.

---

```text
Trabajas en mi laptop (Ubuntu 26.04, ROS 2 Jazzy, ~7 GB de RAM) en el proyecto ABB IRB 120 + celda de clasificación de
cajas (UCB, IMT-342/343). Respóndeme en español, con pasos cortos, y vamos etapa por etapa: no pases a la siguiente
sin que yo confirme. Tengo pocos tokens: lee solo lo necesario, no repitas lecturas, usa subagentes baratos (Haiku para
buscar/leer, Sonnet para código largo) y revisa tú lo que entreguen.

LEE PRIMERO (en este orden, y nada más hasta que lo necesites):
1. proyecto/CLAUDE.md — sobre todo «Estado al 12 de diciembre de 2026» (qué funciona, cifras, reglas, pendientes).
2. proyecto/docs/SISTEMA_CELDA_VISION.md — cómo se arranca todo (`./brazo.sh sistema`, simulado o `--real`).
3. proyecto/docs/TRANSFORMADAS_CAMARA_BASE.md — calibración y cadena cámara → base → caja → TCP → IK.
4. proyecto/compartidos/REVISION_Integracion_ABB_TIA_Vision.md — la pinza estaría en DO7 (DeviceNet/d652).
5. proyecto/ros2_ws/src/irb120_vision/MEDICIONES_CELDA.md — solo las secciones del 12/12 si necesitas cifras.
Después: `git status` y `git branch --show-current` (debe ser `vision`). Si hay cambios sin commitear que no son tuyos,
pregúntame antes de tocarlos.

DÓNDE ESTAMOS (resumen; el detalle está en los archivos):
- La visión (PS Eye + OpenCV) ve la caja, decide negro/blanco y da su pose en base_link; la cámara está calibrada con el
  propio robot (PnP con las puntas azules de la pinza, error ~0,5–0,8 mm) y se recalibra sola con 3 ArUco (IDs 1, 3, 5).
- En la mesa real la pinza ya bajó guiada por la visión hasta la altura de agarre sin tocar el cubo (dos posiciones).
- El ciclo completo PLC + visión + robot funciona en simulación (`./brazo.sh sistema`).
- FALTA en el brazo: (1) que la pinza abra/cierre desde el robot (nada se movió escribiendo DO0–DO15, pero solo
  leímos el valor LÓGICO; la hipótesis es DO7 con la unidad d652 sin salida física); (2) postura `dejar` (dónde soltar
  la caja) y postura fuera de zona; (3) probar en el robot el agarre con la caja girada (`inclinar_sobre_dedos`);
  (4) un retiro completo real: aproximar, bajar, cerrar, subir, llevar a `dejar`, abrir, salir de la zona.

PRIMERA TAREA (la pinza), con el robot quieto y manos lejos de los dedos:
a) `cd proyecto/ros2_ws && ./brazo.sh pinza diagnostico --senal DO7 --red DeviceNet --dispositivo d652` (solo lectura;
   la contraseña RWS la escribo yo en la terminal, nunca tú). Interpreta lvalue / pvalue / lstate / phstate y el estado
   de la unidad. Si está simulada o el estado físico no es válido, dime qué revisar en el IRC5 (configuración de la
   d652, 24 V de salidas) y espera.
b) Si es válido: un pulso o DO7 = 1 y luego 0 con `./brazo.sh pinza cerrar|abrir --senal DO7 --red DeviceNet
   --dispositivo d652` (pide SI), y yo te digo qué hizo la pinza. Con eso fija `pinza.senal`, `red`, `dispositivo` y
   `valor_cerrar` en `ros2_ws/src/irb120_control/config/celda_profinet.yaml` y anótalo en MEDICIONES_CELDA.md.
Luego seguimos con la postura `dejar` y un retiro completo, primero en simulación (`./brazo.sh sistema`) y después real.

CÓMO SE MUEVE EL ROBOT REAL (ya probado el 12/12):
- IP del IRC5 192.168.125.1 (RWS, puerto 80). Módulo en el controlador: `servidor_v4_auto` → usar `--modulo v4`.
- En AUTO el FlexPendant no deja «PP a rutina»: la PC pone el PP en LabJointRws/ServidorPC y arranca RAPID; yo pulso
  «Iniciar» en el FlexPendant.
- Movimientos con la cola: yo abro `./brazo.sh vision-cola --perfil ../salidas/vision/sesion_cw/perfil.yaml --modulo v4
  --velocidad 10` en una terminal y escribo la contraseña UNA vez; tú agregas propuestas a
  `proyecto/salidas/vision/sesion_cw/cola_movimientos.jsonl` (secuencias con `z_min`, un solo «si» mío por secuencia,
  ids SIEMPRE únicos) y lees `cola_resultados.jsonl`. Planifica con la IK del proyecto
  (`irb120_control.celda_profinet.retiro_vision.ik_panel`) y comprueba la Z mínima de la punta en todo el tramo.
- La cinta está a Z = 295 mm; la tapa del cubo de 50 mm a 345. La pinza vertical no llega a CW: va inclinada 30–35°.
  Entre los dedos y el cubo queda ~1 mm por lado: la primera bajada siempre paso a paso, y si toca yo escribo «no».

SEGURIDAD (no negociable):
- Nunca escribas contraseñas ni confirmes por mí. Nada se mueve sin mi «si» en ese momento; un «si» vale para una sola
  propuesta. Con el robot en AUTO nadie dentro del alcance: si debo entrar, primero paro el robot.
- Una coordenada de visión nunca mueve el robot sola. Lo no medido queda PENDIENTE: nunca inventes medidas.
- En simulación nunca sobrescribas la calibración real de `proyecto/salidas/vision/sesion_cw/`.
- La pinza es de simple efecto: si se corta el aire o la energía puede soltar la caja (decidirlo con el docente).

FORMA DE TRABAJO:
- Código modular en español; todo comando nuevo va en `proyecto/ros2_ws/brazo.sh`. Pruebas antes de dar algo por
  hecho: `cd proyecto/ros2_ws && bash brazo.sh pruebas` (o solo el paquete tocado, para ahorrar).
- Commits en la rama `vision`, sin coautoría de Claude, sin push si no lo pido, sin ramas `claude/*`.
- Al cerrar cada etapa, anota lo medido con fecha en MEDICIONES_CELDA.md y actualiza «Estado al …» en proyecto/CLAUDE.md.
```
