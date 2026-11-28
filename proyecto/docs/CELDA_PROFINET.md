# Celda de clasificación de cajas: contrato PLC S7-1200 ↔ PC (ROS 2) ↔ IRC5

Proyecto final IMT-343 «Clasificación de cajas por color con recirculación y robot ABB» (enunciado:
`plc_s7_1200/Proyecto_Final_Clasificacion_Cajas.pdf`, secciones 4, 5 y 7). Este documento es la **única fuente de
verdad** del intercambio de señales. Lo usan las dos ramas:

- `proyectoRobot` (Ubuntu): el PC intermediario (nodos ROS 2) y el robot.
- `proyectoPLC` (Windows, TIA Portal): el lado del PLC.

Si algo cambia aquí, se cambia en las dos ramas (lo ideal es fusionarlo primero en `develop`).

## 1. Arquitectura: el PC es el intermediario

```
 PLC S7-1200 1212C ──TCP (Open User Communication)──► PC Ubuntu · ROS 2 Jazzy ──RWS (HTTP)──► IRC5 ──► IRB 120
   cliente TSEND_C/TRCV_C                              servidor, puerto 2000         LabJointRws
   envía PLC_* · recibe RB_*                           traduce y decide              mueve el brazo

   irb120_profinet_io  ── solo transporte con el PLC: recibe PLC_*, envía RB_* (o simulado)
   irb120_celda_robot  ── traductor: máquina de estados del handshake 5.3, zona, retiro de la caja negra
   irb120_color        ── decide negro / blanco / no seguro (manual desde RViz, simulado o cámara)
   irb120_panel_rws    ── el brazo (ya existente): IK, verificaciones y órdenes al IRC5 por RWS
   rviz (panel IRB 120, pestaña «Celda») ── supervisión y mandos del lado robot
```

- El PLC envía y recibe **solo con el PC**; el PC traduce y manda al brazo. El IRC5 no tiene señales del PLC.
- Los **nombres y el significado** de las 10 señales y el **handshake** son los de las tablas 5.2 y 5.3 del
  enunciado, sin cambios; lo único que cambia es el medio (TCP por el PC en lugar de PROFINET directo).
- **Desviación respecto al enunciado:** el enunciado pide PROFINET entre el PLC (IO-Controller) y el robot
  (IO-Device). El equipo eligió el PC como intermediario. Hay que consultarlo con el docente (la rúbrica da 15 pts a
  «Comunicación PROFINET»). Entre el PLC y el switch el enlace sigue siendo la red PROFINET/Ethernet de la mesa.
- El PLC y el HMI siguen siendo dueños de la secuencia de la mesa (cintas, cilindros, temporizadores).
- La seguridad no depende del PC: la seta de la mesa actúa en el PLC; el robot conserva su paro, habilitador y
  Stop propios. `PLC_Emergencia` solo hace que el lado robot cancele y se quede en reposo.

## 2. Telegrama «celda» (TCP, big-endian, 4 B en cada sentido)

Conexión: el **PLC es cliente** (conexión activa, `TCON`/`TSEND_C`/`TRCV_C`) hacia la IP del PC, **puerto 2000**;
el PC es servidor. Ambos envían cada **100 ms**. Cada lado alterna su bit `vida` en cada envío.

### PLC → PC (4 B)

| Palabra | Bit | Señal                   | Significado                                           |
|---------|-----|-------------------------|-------------------------------------------------------|
| 0       | 0   | `PLC_CajaEnLectura`     | Hay una caja detenida en la posición de lectura       |
| 0       | 1   | `PLC_ModoCiclico`       | Modo cíclico activo: el robot no debe retirar la caja |
| 0       | 2   | `PLC_ResultadoRecibido` | El PLC ya tomó el resultado; el robot puede borrarlo  |
| 0       | 3   | `PLC_Emergencia`        | Parada de emergencia activa en la mesa                |
| 0       | 15  | `vida`                  | Alterna en cada envío del PLC                         |
| 1       | —   | `etapa`                 | Etapa GRAFCET activa del PLC (UInt16, diagnóstico)    |

### PC → PLC (4 B)

| Palabra | Bit | Señal               | Significado                                          |
|---------|-----|---------------------|------------------------------------------------------|
| 0       | 0   | `RB_Listo`          | Robot en automático y sin fallas                     |
| 0       | 1   | `RB_ResNegro`       | Resultado: caja negra                                |
| 0       | 2   | `RB_ResBlanco`      | Resultado: caja blanca                               |
| 0       | 3   | `RB_ResNoSeguro`    | Resultado: lectura no segura                         |
| 0       | 4   | `RB_RetiroCompleto` | El robot retiró la caja negra                        |
| 0       | 5   | `RB_FueraDeZona`    | El brazo está fuera de la zona de CW y de la cinta 2 |
| 0       | 15  | `vida`              | Alterna en cada envío del PC                         |
| 1       | —   | `fase`              | Fase del lado robot: 0 deshabilitada, 1 espera_caja, 2 lectura, 3 resultado, 4 borrado, 5 retiro, 10 emergencia, 11 falla, 12 sin_enlace |

Bits no listados: 0. **Enlace válido** (en cada lado) = trama de largo correcto recibida hace < 1 s **y** el bit
`vida` del otro lado cambió hace < 1 s. Sin enlace, el PLC lo trata como «Falla de comunicación con robot» (5.4).

Red: el PC necesita llegar al PLC (red de la mesa) y al IRC5 (red del robot, 192.168.125.x por el puerto de
servicio). IPs **PENDIENTES** (equipo, en la mesa). Guías: `docs/celda_profinet/IRC5_ROBOT.md` y
`docs/celda_profinet/LADO_PLC.md`.

## 3. Handshake (5.3 del enunciado) y reglas del lado robot

```
PLC_CajaEnLectura      ___/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\______________________
RB_Res* (uno solo)     ___________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_______________
PLC_ResultadoRecibido  ________________________/‾‾‾‾‾‾‾‾‾‾\__________
                          1        2           3       4  5
```

1. La caja se detiene en lectura y el PLC activa `PLC_CajaEnLectura`.
2. El robot lee el color y activa **solo uno** de los tres bits de resultado.
3. El PLC guarda el resultado, activa `PLC_ResultadoRecibido` y desactiva `PLC_CajaEnLectura`.
4. El robot borra el bit de resultado; el PLC desactiva `PLC_ResultadoRecibido`.
5. El PLC sigue por la rama A (negra: espera `RB_RetiroCompleto`), B (no segura) o C (blanca); en B y C solo
   acciona CW con `RB_FueraDeZona = 1`.

Reglas que cumple el lado robot (las prueban las pruebas offline):

- **Un solo bit de resultado** a la vez. El robot nunca activa dos; si el PLC llegara a verlos, lo trata como «no
  seguro» (5.4).
- **Plazo de lectura:** el robot responde antes de `t_lectura_max` (10 s por defecto, menor que `T_Robot` = 15 s del
  PLC). Si la fuente de color no contesta a tiempo, el resultado es `RB_ResNoSeguro`.
- **Modo cíclico:** se toma el valor de `PLC_ModoCiclico` en el instante de la lectura. Con modo cíclico el robot
  informa el color real pero **no retira** nunca la caja; `RB_RetiroCompleto` no se activa. La rama PLC decide qué
  hace con una caja negra en modo cíclico (recomendado: tratarla como blanca y recircularla por CX).
- **Retiro (negra, sin modo cíclico):** tras el paso 4, el robot pone `RB_FueraDeZona = 0` antes de moverse,
  ejecuta la secuencia de retiro (aproximar, cerrar pinza, levantar, dejar, abrir pinza, volver a la postura fuera
  de zona) y activa `RB_RetiroCompleto`, que **se mantiene hasta el siguiente flanco de subida de
  `PLC_CajaEnLectura`** o hasta una emergencia. El PLC debe usar el flanco de subida de `RB_RetiroCompleto`.
- **`RB_FueraDeZona`** se calcula con la cinemática directa de la postura **medida**: codo, centro de muñeca, brida
  y TCP deben estar fuera de las cajas prohibidas (zona de CW y de la cinta 2, con margen). Vale 0 si la medida
  tiene más de 1 s, si la celda está deshabilitada, durante la lectura con movimiento y durante el retiro.
- **`RB_Listo`** = celda habilitada desde RViz ∧ enlace con el PLC vivo ∧ robot conectado y sin error ∧ controlador
  en AUTO con motores ON y RAPID en marcha (si el estado del brazo lo informa) ∧ sin falla pendiente ∧
  `PLC_Emergencia = 0`.
- **`PLC_Emergencia = 1`:** el robot cancela cualquier movimiento, borra los bits de resultado y de retiro, pone
  `RB_Listo = 0` y vuelve a esperar caja cuando la emergencia se libera. Si la emergencia llega a mitad del retiro,
  queda en **falla** hasta que el operador la acuse en RViz (la caja se retira a mano).
- **Falla de comunicación con el PLC** (sin enlace > 1 s): el robot cancela el movimiento y pasa a `sin_enlace`;
  al volver el enlace, si no estaba retirando, vuelve a esperar caja; si estaba retirando, queda en falla.
- **Plazo del PLC:** si `PLC_ResultadoRecibido` no llega en `t_ack_max` (15 s) o no baja en otros 15 s, el lado
  robot pasa a falla.

## 4. Tópicos ROS 2 (todos `std_msgs/String` con JSON)

| Tópico                          | Publica              | Contenido |
|---------------------------------|----------------------|-----------|
| `/irb120/celda/plc_entradas`    | `irb120_profinet_io` | `{"t", "enlace", "fuente": "tcp"\|"simulado", "senales": {"PLC_CajaEnLectura": 0/1, …}, "etapa_plc", "salidas_leidas": {"RB_Listo": 0/1, …} (lo último enviado al PLC), "error"}` a 5 Hz y en cada cambio |
| `/irb120/celda/robot_salidas`   | `irb120_celda_robot` | `{"RB_Listo": 0/1, …, "fase_codigo", "Pinza": 0/1}` en cada cambio y a 1 Hz; el nodo IO lo pone en el telegrama |
| `/irb120/celda/color_solicitud` | `irb120_celda_robot` | `{"id": n}` |
| `/irb120/celda/color`           | `irb120_color`       | `{"id": n, "resultado": "negro"\|"blanco"\|"no_seguro", "confianza": 0..1, "fuente": "manual"\|"simulado"\|"camara"}` |
| `/irb120/celda/color_manual`    | panel RViz           | `{"resultado": "negro"\|"blanco"\|"no_seguro"}` (botones del operador) |
| `/irb120/celda/orden`           | panel RViz           | `{"accion": "habilitar"\|"deshabilitar"\|"acusar"\|"fuente_color", "valor": …}` |
| `/irb120/celda/estado`          | `irb120_celda_robot` | `{"fase", "detalle", "habilitada", "listo", "motivos_no_listo": [...], "fuera_de_zona", "plc": {...}, "robot": {...}, "ultimo_resultado", "ciclico", "contadores": {"negras", "blancas", "no_seguras", "retiros"}, "falla", "fuente_color", "enlace"}` a 4 Hz |
| `/irb120/sim/plc_a_robot`, `/irb120/sim/robot_a_plc` | simulación pura | solo pruebas sin red |

Órdenes al brazo: el lado robot usa las del panel (`/irb120/panel/orden`: `trayectoria_ejecutar`, `posicion`,
`cancelar`, `pausar`, …) y lee `/irb120/panel/estado` y `/irb120/control/medido/joint_states`. La pinza, si se
usa, es una DO del IRC5 escrita por RWS (`rapid/celda/`).

## 5. Fases del lado robot (`irb120_celda_robot`)

`deshabilitada` → `espera_caja` → `lectura` → `resultado` (bit puesto, espera `PLC_ResultadoRecibido`) →
`borrado` (espera que baje `PLC_ResultadoRecibido`) → `retiro` (solo negra sin modo cíclico) → `espera_caja`.
Además: `emergencia`, `falla` (requiere «acusar») y `sin_enlace`.

## 6. Pendiente (solo el equipo, en la mesa)

- IP del PLC y del PC en la red de la mesa; que el PC llegue a la vez al PLC y al IRC5.
- Validar la desviación (PC intermediario en vez de PROFINET directo) con el docente.
- Medir las cajas prohibidas de la zona (CW + cinta 2) y la postura «fuera de zona».
- Grabar en el panel las trayectorias de lectura y retiro (`salidas/trayectorias/3N_*.json`) y confirmar la señal
  de la pinza.
- Elegir la fuente de color (cámara, sensor o manual) con el docente.
- Pruebas con el docente presente (7.3 del enunciado).
