# Modo EGM: seguimiento en tiempo real (4 ms) con visión

Contrato del modo **EGM** (Externally Guided Motion, opción 689-1 del IRC5). Se **añade** al proyecto sin cambiar lo
que funciona: el modo RWS (`brazo sesion`, módulo `LabJointRws`, panel «Mover»/«Trayectorias», celda) sigue igual.

## 1. Por qué EGM

| | RWS (lo actual) | EGM (nuevo) |
|---|---|---|
| Canal | HTTP, órdenes punto a punto | UDP + Protobuf, ciclo cerrado |
| Periodo | ~100–300 ms por orden | **4 ms** (250 Hz) |
| Uso | posturas, trayectorias planificadas | **seguir un objetivo que se mueve** (visión) |

RWS se sigue usando en el modo EGM para lo que hace bien: leer estado, instalar módulos, mover el puntero de
programa y arrancar/detener RAPID.

## 2. Arquitectura

```
 cámara ─► irb120_vision_seguimiento ──/irb120/egm/objetivo_pose (PoseStamped, base_link)──┐
           (o fuente simulada)                                                             ▼
 RViz pestaña «EGM» ──/irb120/egm/orden──► irb120_egm ◄──UDP 4 ms (EgmRobot / EgmSensor)──► IRC5: LabEgm.mod
                                           IK Pieper + limitador          puerto 6510        EGMRunJoint
                                              │                                                ▲
                                              └─/irb120/panel/orden (egm_iniciar/egm_detener)─► irb120_panel_rws ─RWS─┘
```

- `irb120_egm`: servidor UDP. En cada paquete del robot (4 ms) responde con la siguiente consigna articular.
  Hace la IK (Pieper del Hito 2, rama más cercana a la postura medida), limita velocidad/aceleración por ciclo,
  aplica límites articulares con margen y la caja de trabajo del TCP, y **retiene** (manda la postura medida)
  si el objetivo tiene más de 0,3 s, si la IK falla o si un salto es excesivo.
- `irb120_vision_seguimiento`: fuente del objetivo. `simulado` (figura en el aire, sin cámara), `marcador`
  (cámara + ArUco, OpenCV opcional) y `manual` (marcador interactivo/clic). Publica la pose del TCP deseada.
- `irb120_panel_rws`: el mismo nodo de siempre; se le añaden solo las órdenes `egm_iniciar` / `egm_detener`
  (escriben `pcEgmPedir` y ponen el puntero en `ServidorEgm`), reutilizando su sesión RWS y su mastership.
- Módulo RAPID `LabEgm.mod` (≤ 4900 caracteres), instalado junto a `LabJointRws` (no lo reemplaza).

## 3. Tópicos

| Tópico | Tipo | Publica | Contenido |
|---|---|---|---|
| `/irb120/egm/objetivo_pose` | `geometry_msgs/PoseStamped` | visión | TCP deseado, `frame_id = base_link`, metros |
| `/irb120/egm/objetivo_q` | `sensor_msgs/JointState` | cualquiera | objetivo articular directo (rad), alternativa a la pose |
| `/irb120/egm/orden` | `std_msgs/String` JSON | RViz | `{"accion": "activar"\|"desactivar"\|"retener"\|"soltar"\|"velocidad"\|"fuente", "valor": …}` |
| `/irb120/egm/estado` | `std_msgs/String` JSON, 10 Hz | `irb120_egm` | `{"activo", "enlace", "hz", "latencia_ms", "paquetes", "perdidos", "retenido", "motivo_retencion", "error_seguimiento_deg", "velocidad_pct", "fuente", "objetivo_edad_s", "q_medido", "q_consigna", "rapid"}` |
| `/irb120/egm/medido/joint_states` | `sensor_msgs/JointState` | `irb120_egm` | postura medida por EGM a 50 Hz (rad) |
| `/irb120/vision/estado` | `std_msgs/String` JSON | visión | `{"fuente", "detectado", "hz", "pose", "mensaje"}` |
| `/irb120/vision/imagen` | `sensor_msgs/Image` | visión | imagen anotada (opcional, para RViz) |

## 4. Seguridad (no negociable)

- El PC no sustituye al habilitador, Stop ni paro de emergencia.
- Velocidad por defecto 10 % (tope configurable), aceleración limitada, consigna siempre dentro de límites
  articulares con margen ≥ 10° (regla del proyecto) y TCP ≥ 479 mm sobre la base salvo que la config lo cambie.
- Sin objetivo fresco (> 0,3 s), con IK fallida o salto > umbral: **retener** la postura medida.
- En RAPID: `MaxSpeedDeviation` bajo y `EGM_STOP_HOLD`; si el PC deja de enviar, el IRC5 corta EGM
  (`ERR_UDPUC_COMM`) y el módulo vuelve a esperar.
- Nunca conectarse al robot sin que el usuario lo pida. Probar primero `brazo egm --simulado`.

## 5. EGM «igual que RWS»: el panel de siempre, el movimiento por EGM

Con EGM activo el panel cambia su `mover` (RWS) por `egm/mover_egm.py` (`MoverEgm`), que tiene **la misma
interfaz**. Por eso todo lo del panel funciona igual y solo cambia el canal:

| En RViz | Con RWS | Con EGM activo |
|---|---|---|
| «Mover» → Enviar (ángulos o pose por IK, 4 verificaciones) | una orden a `LabJointRws` | una «zanahoria» a 50 Hz por `/irb120/egm/objetivo_q` que recorre la recta articular; el nodo la sigue a 4 ms |
| «Trayectorias» (guardadas y vistosas 10–14, bucle, pausar, cancelar, detener al final) | un tramo = una orden RWS | cada tramo igual, por EGM; los tramos lineales se muestrean en recta cartesiana con IK de Pieper |
| Cancelar | al terminar el tramo | **inmediato**: el objetivo pasa a la postura actual y el limitador frena |
| Gemelo «medido» | RWS a 10 Hz | medida EGM a 50 Hz |
| Velocidad del panel (%) | `pcVelPct` | 100 % del panel = 60 °/s → limitador EGM, tope 30 % (60 °/s) |

Sin EGM activo no cambia nada. Al desactivar EGM vuelve el mover RWS y el puntero de programa a
`LabJointRws/ServidorPC`.

## 6. Qué se hace en el IRC5 (todo desde la PC por RWS)

- **Módulo `LabEgm.mod`** (`rapid/egm/`): lo sube, carga y verifica la PC por RWS, igual que `LabJointRws`;
  si ya está y coincide, no se reinstala. Rutina `ServidorEgm`: espera `pcEgmPedir`, `EGMSetupUC … \Joint`,
  `EGMActJoint` (muestreo 4 ms, desviaciones máximas 20° y 20 °/s) y `EGMRunJoint … EGM_STOP_HOLD`.
- **Dispositivo UDPUC** (`brazo egm-configurar`): primero **solo lee** `/rw/cfg/SIO/COM_TRP`. Si falta el
  dispositivo (por defecto `ROB_1`) o no apunta a la IP de la PC (se detecta sola en 192.168.125.x) y al
  puerto 6510: respaldo automático → sube `SIOC_egm.cfg` → lo carga → **pide escribir `SI`** antes de reiniciar
  el controlador. Sin «SI» nunca reinicia.
- **En el FlexPendant solo queda lo mismo que con RWS:** llave en AUTO, Motors On e «Iniciar».
- PENDIENTE (sin probar en el IRC5 real): que el controlador tenga la opción 689-1; la sintaxis de
  `/rw/cfg?action=load` y `/ctrl?action=restart` en RobotWare 6; los argumentos opcionales de `LabEgm.mod`
  marcados como duda en el propio módulo («Comprobar programa» en el FlexPendant lo confirma).

## 7. Comandos

```bash
brazo egm --simulado        # TODO sin robot: IRC5 EGM simulado a 4 ms + nodo EGM + panel + RViz
brazo egm                   # con el robot: enlace, (1.ª vez) UDPUC + LabEgm por RWS, nodo EGM, sesión y RViz
brazo egm-prueba            # autoprueba sin ventanas (≈ 20 s): IRC5 simulado + nodo + verificación
brazo egm-verificar         # con EGM activo: J6 ±2° 10 s, evidencia JSON + PNG (--simulado sin robot)
brazo egm-configurar        # solo el paso del IRC5 (--solo-leer: diagnóstico sin escribir)
```

Opciones de `brazo egm`: `--sin-rviz`, `--configurar` (repite la revisión del IRC5), `--vision
simulado|marcador|manual` (seguimiento con visión, fase siguiente). Registros en `salidas/egm/*.log`.
Ctrl-C cierra todo; el nodo desactiva EGM antes de salir.

## 8. Cómo comprobar que se está usando EGM (y no RWS)

1. **Pestaña «EGM» de RViz:** frecuencia ≈ **250 Hz**, contador de paquetes subiendo y periodo medio ≈ 4 ms.
   Esos paquetes los manda el IRC5: con RWS no existen.
2. **Estado que informa el propio IRC5** en cada paquete (`/irb120/egm/estado` → `irc5`):
   `mciState = MCI_RUNNING` (EGM guiando el movimiento), `motorState = MOTORS_ON`,
   `rapidExecState = RAPID_RUNNING`, `utilizationRate`.
3. **Panel:** el estado dice `egm.modo = "egm"` y el registro «EGM activado: … Mover y Trayectorias salen
   por EGM». Cada llegada se sigue registrando con su error (como en el Hito 3).
4. **RAPID:** `rbEgmEstado = 1` (lo lee el panel por RWS) y, en el FlexPendant, el puntero de programa está
   en `EGMRunJoint` de `LabEgm` / `ServidorEgm` (no en `ServidorPC`).
5. **Evidencia objetiva:** `brazo egm-verificar` graba **cada paquete** durante una senoidal de ±2° en J6 y
   escribe `docs/conexion_abb/evidencias/egm_verificacion_<fecha>.json` + `.png` (consigna vs medida y
   histograma del periodo). Imprime, por ejemplo (simulado, 28/11):
   «EGM confirmado: 2005 paquetes a 250 Hz (periodo medio 4.00 ms, p99 4.81 ms), mciState=MCI_RUNNING,
   motorState=MOTORS_ON, rapidExecState=RAPID_RUNNING; J6 recorrió 3.99°, error de seguimiento máx 0.140°,
   perdidos 0.». Criterios: ≥ 200 Hz, p99 ≤ 8 ms, MCI_RUNNING ≥ 90 % de los paquetes, motores ON, el eje se
   movió y la consigna no estuvo retenida.
6. **Al desactivar** EGM: la frecuencia cae a 0, el panel vuelve a `modo = "rws"` y el puntero de programa a
   `ServidorPC`; desde ese momento Enviar vuelve a salir por RWS.

## 9. Prueba en el laboratorio, paso a paso (con el docente presente)

1. En casa: `brazo egm-prueba` (debe decir «AUTOPRUEBA EGM: BIEN») y `brazo egm --simulado` (activar EGM,
   Enviar, una vistosa, `brazo egm-verificar --simulado` en otra terminal).
2. En el robot: `brazo egm-configurar --solo-leer` (diagnóstico). Si dice que falta o difiere el UDPUC,
   `brazo egm` lo cargará (respaldo + «SI» para reiniciar).
3. `brazo egm`. FlexPendant: AUTO, Motors On, «Iniciar» (como siempre). Pestaña «EGM» → **Activar EGM** al
   10 %, con la mano en el paro.
4. `brazo egm-verificar` (J6 ±2°). Guardar la evidencia.
5. Pestaña «Mover»: un Enviar pequeño (J6 +5°), luego uno mayor; después «Trayectorias» → una vistosa al 10 %.
6. Pestaña «EGM» → Desactivar: comprobar que vuelve a RWS (Enviar pequeño por RWS).
