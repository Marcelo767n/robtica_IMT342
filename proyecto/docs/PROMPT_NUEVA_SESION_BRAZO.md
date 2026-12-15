# Prompt para la sesión nueva: probar el brazo con la cámara (traspaso del 15/12/2026)

Abrir Claude Code en `~/Documentos/robtica_IMT342` (rama `vision`) y pegar el bloque.

---

```text
Trabajas en mi laptop (Ubuntu 26.04, ROS 2 Jazzy, ~7 GB de RAM) en el proyecto ABB IRB 120 + celda de clasificación de cajas
(UCB, IMT-342/343). Respóndeme en español y con pasos cortos. Usa subagentes Haiku para leer y Sonnet para código largo, y
revisa tú lo que entreguen. No pases de etapa sin que yo confirme.

OBJETIVO DE HOY: que el robot real agarre el cubo negro guiado por la cámara y lo levante. Todavía NUNCA lo hizo.

LEE PRIMERO, y nada más hasta que lo necesites:
1. proyecto/CLAUDE.md: «Estado al 15 de diciembre» y «Seguridad con el robot real».
2. proyecto/docs/PROMPT_NUEVA_SESION_BRAZO.md: las tablas de abajo (dónde está cada cosa, qué está probado y qué no).
3. proyecto/ros2_ws/src/irb120_vision/MEDICIONES_CELDA.md: solo la sección «13 de diciembre».
Después `git status` y `git branch --show-current` (debe ser `vision`).

LO PRIMERO, ANTES DE MOVER NADA: el 13/12 los cuentarrevoluciones quedaron mal. El controlador creía estar sobre el cubo y la
pinza estaba a unos 80 mm y 12–15° de ahí. No sé si ya se corrigió: pregúntamelo. Hasta que la verificación en alto salga
bien, ninguna bajada.

SEGURIDAD (no negociable):
- Yo escribo las contraseñas y los «si»; tú nunca. Un «si» vale para una sola propuesta.
- En AUTO, nadie dentro del alcance. Si debo entrar a tocar el cubo, primero se para el robot.
- Una coordenada de la visión nunca mueve el robot sola. Lo no medido queda PENDIENTE; nunca inventes medidas.
- DO7 = 0 ABRE la pinza: si se corta la energía o la salida cae a 0, la caja se suelta.
- Los comandos se corren en ~/Documentos/robtica_IMT342/proyecto/ros2_ws. Ábremelos tú en una pestaña de terminal en esa
  carpeta: escritos con «!» en la caja de Claude corren en otra y no puedo poner la contraseña.

FORMA DE TRABAJO: código modular en español; comandos nuevos en brazo.sh; pruebas antes de dar algo por hecho; commits en
`vision`, sin coautoría de Claude y sin push si no lo pido; anota lo medido en MEDICIONES_CELDA.md.
```

---

## Guion de la sesión

Todo desde `proyecto/ros2_ws`.

| # | Paso | Comando o acción | Se sigue solo si… |
| --- | --- | --- | --- |
| 1 | Red | `./brazo.sh enlace` (si falta la IP: `sudo ip addr add 192.168.125.69/24 dev enx00e04c36006d`) | el IRC5 responde en 192.168.125.1 |
| 2 | Estado del IRC5 | `./brazo.sh diagnostico-irc5` (solo lectura, pide contraseña) | no sale 20032 y «ejes se pueden leer» |
| 3 | Marcas del robot | En MANUAL, los 6 ejes en su marca; el FlexPendant debe decir ≈ 0° en todos. Si un eje no coincide: alinearlo y actualizar **solo ese** cuentarrevoluciones | las 6 marcas coinciden **a la vista** |
| 4 | Tablero y visión | `./brazo.sh tablero --real` → http://127.0.0.1:8095 → **Control** → iniciar «Visión CW». Respaldo: `./brazo.sh vision cw --perfil ../salidas/vision/sesion_cw/perfil.yaml` (:8091) | hay imagen |
| 5 | Calibrar la cámara | Con la CW **vacía**: «Recalibrar con ArUco» (deben verse 1, 3 y 5) y «Fondo: CW vacía» | calibración «medida», sin «cámara movida» |
| 6 | Cubo negro en CW | Anotar X, Y, yaw (en :8091 o en el tablero) | decide NEGRO, detenido, pose estable |
| 7 | Cola del robot | AUTO + Motors ON; `./brazo.sh vision-cola --perfil ../salidas/vision/sesion_cw/perfil.yaml --modulo v4 --velocidad 10`; contraseña, `si`, «Iniciar» | dice «ServidorPC ACTIVO» |
| 8 | **Verificación en alto** | El comando de abajo, con `--solo-aprox` | la pinza está **a la vista** centrada 60 mm sobre el cubo |
| 9 | Abertura de la pinza | Con DO7 = 0, medir entre dedos con calibre. El cubo mide 50 mm | hay holgura; el 12/12 era ~1 mm por lado |
| 10 | Bajar y agarrar | El mismo comando con `--aprox-mm 25`, sin `--solo-aprox` ni `--desde`: aproximar, 10 bajadas de 5 mm, cerrar y subir, cada una con su `si` | nada roza; si roza, `no` |
| 11 | Dejar la caja | Elegir y medir `dejar` y la postura de espera → `celda_profinet.yaml` | — |

Verificación en alto, desde la posición inicial (todo en 0). Si el brazo está en otra postura, poner esos ángulos en `--desde`
(se leen agregando `{"id": "...", "leer": "..."}` a la cola):

```bash
./brazo.sh vision-proponer-retiro --x X --y Y --yaw YAW --aprox-mm 60 --solo-aprox --desde 0 0 0 0 0 0 --perfil ../salidas/vision/sesion_cw/perfil.yaml --escribir ../salidas/vision/sesion_cw/cola_movimientos.jsonl
```

Sin `--escribir` es un ensayo: solo imprime. Antes del paso 10, hacer el ensayo y comprobar que la lista empieza con
`DO7 = 0` (abrir) y termina con `cerrar` (`DO7 = 1`) y `subir`. Hasta el 15/12 el generador no encontraba la configuración y
**omitía la pinza sin avisar**; ya está corregido y probado sin robot.

Mientras `dejar` sea `null`, la secuencia termina **arriba, con la caja agarrada**. Para soltarla, proponer la bajada inversa
hasta la cinta y recién entonces DO7 = 0: abrir arriba la deja caer.

Detalles de la cola:

- Ids siempre únicos. Saltos de más de 30° por eje se rechazan: hay que partirlos (`--desde` lo hace).
- Un `no`, un rechazo o un error **descarta todo lo que quede en la cola**, incluida la subida. Después de un roce hay que
  proponer una subida nueva desde la postura actual.
- Escribir `si` una sola vez, cuando aparezca la pregunta.
- Si se cambia la llave a MANUAL, RAPID se detiene: hay que salir de la cola y relanzarla.
- Ctrl-C en la PC **no detiene el robot**: el tramo en curso termina. Para parar, Stop o paro de emergencia.

## Qué está probado y qué no

| Tema | Probado en la mesa real | Sin probar o pendiente |
| --- | --- | --- |
| Visión CW | Negro, blanco, cartón, objetos rojos, mano y vacía, con 16 ráfagas. Pose con el cubo quieto: ±0,3 mm de **repetibilidad** | Exactitud de la pose con el cubo girado ~45°; cubo blanco (su silueta toma sobre todo la tapa) |
| Pinza | DO7 = 1 cierra, DO7 = 0 abre (DeviceNet/d652) | Cerrar sobre el cubo, si sujeta, abertura exacta |
| Robot | 12/12: bajó hasta la altura de agarre sin tocar, en varias posiciones | 13/12: **cuenta de ejes mala**. Nada de lo movido ese día valida la posición |
| Batería del SMB | Evento 38215 en los 6 ejes | Cambiarla (encargado). Si se apaga el controlador, puede perderse la cuenta otra vez |
| Cámara | Recalibra sola con ArUco | El soporte se mueve; fijarlo. El brazo puede tapar el ArUco 3 |
| Tablero | Modo demo; visión simulada iniciada y parada desde la web; `--real` arranca con ROS, sin robot | Con datos reales de robot, PLC y cámara |
| Ciclo completo | Solo en simulación | `dejar: null` bloquea el retiro de la celda; PLC con el programa real |

Del error del 13/12: 80 mm y 12–15° son una **estimación** con una sola cámara (la altura de la pinza se supuso). Sirve para
saber que está mal, no para corregirlo por software. Que el culpable fuera el eje 1, 2 o 3 es una hipótesis.

## Dónde está cada cosa

| Qué | Dónde (desde `proyecto/`) |
| --- | --- |
| Detector de CW | `ros2_ws/src/irb120_vision/irb120_vision/detector_cw.py`; página en `vista_cw.py` |
| Evaluador con ráfagas reales | `evaluar_cw.py` · `./brazo.sh vision-evaluar-cw` (también en Control → Detector) |
| Generador de aproximación y agarre | `proponer_retiro.py` · `./brazo.sh vision-proponer-retiro` |
| Cola de movimientos con «si» | `mover_cola.py` · `./brazo.sh vision-cola` |
| Diagnóstico del IRC5 | `ros2_ws/src/irb120_control/irb120_control/diagnostico_irc5.py` · `./brazo.sh diagnostico-irc5` |
| Configuración de la celda (pinza, posturas, zona) | `ros2_ws/src/irb120_control/config/celda_profinet.yaml` |
| Datos de la sesión de cámara | `salidas/vision/sesion_cw/`: `perfil.yaml` (exposición 70), `camara_robot.yaml`, `cinta_base.yaml`, `marcadores_aruco.yaml`, `recuadro_cw.yaml`, `fondo_cw.png`, `cola_movimientos.jsonl`, `cola_resultados.jsonl`, `rafagas/` (imágenes solo en el disco; etiquetas en git) |
| Tablero web | `ros2_ws/src/irb120_control/irb120_control/tablero/` · `./brazo.sh tablero [--demo --sin-ros \| --real]` · :8095 |
| ↳ servicios y calibración desde la web | `tablero/servicios.py`, `tablero/api_control.py`, `tablero/web/vistas/control.js` |
| ↳ gemelo 3D | `tablero/modelo_mesa.py` (cada pieza dice si es medida o estimada), `tablero/modelo_robot.py`, `tablero/web/robot3d.js` |
| ↳ Hito 2 interactivo | `tablero/api_hito2.py`, `tablero/web/vistas/hito2.js` (usa `hito2/irb120/`) |
| Transformadas cámara → base → caja → TCP | `docs/TRANSFORMADAS_CAMARA_BASE.md` |
| Arranque de todo el sistema | `docs/SISTEMA_CELDA_VISION.md` · `./brazo.sh sistema [--real]` |
| Bitácora con cifras | `ros2_ws/src/irb120_vision/MEDICIONES_CELDA.md` |

El tablero **no mueve el robot**, no escribe DO7 ni carga nada al PLC: eso sigue en la cola y en el panel de RViz. Si el gemelo
sale en blanco o con un aviso de WebGL, activar la aceleración gráfica en `edge://settings/system` o usar otro navegador.
En la vista HMI hay dos datos supuestos, por confirmar con la HMI real: los permisos por rol y que «Forzado» sea
`PLC_ModoCiclico`.
