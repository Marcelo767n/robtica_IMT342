# Arranque para la presentación (una hoja)

## Qué hay que cargar: nada nuevo

| Equipo | Programa | Estado |
|---|---|---|
| Robot IRC5 | `LabJointRws` v4 (AUTO) | ya cargado; se usó el 16/12. No apagar el controlador |
| PLC S7-1200 | `comunicacion_SIM.ap20` | ya cargado; el proyecto está en la PC con TIA Portal, no en esta |
| Esta PC | rama `vision` | lista |

Solo si alguien los cambió:
- **Robot** (celda cerrada, llave AUTO, motores apagados, RAPID detenido): `./ros2_ws/brazo.sh instalar-auto --modulo v4`.
  Archivo: `ros2_ws/src/irb120_control/rapid/rws_mover/LabJointRws_v4.mod`.
- **PLC**: en la otra PC, cargar `comunicacion_SIM.ap20`; `DB_ConfigCom.IpPC = 192.168.125.69`, puerto 2000. Respaldo de bloques: `plc_s7_1200/tia_vci/PLC_1`.
- La v6 del robot (`LabJointRws_v6.mod`) NO está probada: no cargarla para presentar.

## Orden

1. Conectar la cámara USB y el adaptador de red. Terminal: `./ros2_ws/brazo.sh listo` (la IP .69 se pone sola; si no, pide la contraseña de Ubuntu).
2. Robot: llave AUTO, Motors ON, selector de velocidad 100 %, brazo en 0, pinza abierta y vacía. CW vacía, nadie dentro del alcance.
3. HMI: AUTO (no FORZADO), modo NORMAL, «Falla: sin retiro» 99999, «Falla: sin caja» 20000 o más.
4. Panel → Control: velocidad, casilla del PLC, casilla «Listo», contraseña RWS → **Verificar** → **INICIAR**.
5. «Iniciar» en el FlexPendant si lo pide. Esperar «enlace con el PLC ACTIVO» y «LISTO con PLC».
6. Recién ahí: RESET, poner una caja en la entrada de la cinta 2 y MARCHA. Una caja a la vez; MARCHA para cada una.

Primera caja: **Lenta**, sin baile, mano en el Stop. Después Normal; el baile al final.
Antes de bajar: medir la varilla. Si está a más de 38 mm sobre la cinta, volver a las profundidades ya probadas.

## Si algo falla

| Se ve | Hacer |
|---|---|
| La pinza va a tocar el cilindro o la varilla | **Stop**. Luego `salidas/vision/sesion_cw/perfil.yaml → ciclo`: 32 y 47 (las de los tres agarres reales), DETENER e INICIAR |
| «brazo no está en el reposo» | llevarlo a 0 con el FlexPendant, subiendo primero |
| «pinza CERRADA» | abrirla (DO7 = 0) e INICIAR otra vez |
| RAPID corre otra rutina | Stop en el FlexPendant, INICIAR y «Iniciar» |
| «sin enlace» con el PLC | HMI y cable; esperar ACTIVO y RESET |
| «no seguro» siempre | CW vacía, pistón atrás y DETENER + INICIAR (vuelve a tomar el fondo) |
| «MODO CÍCLICO» en el panel | poner NORMAL en el HMI: en cíclico el robot no retira (enunciado 4.7) |

Cerrar: DETENER en el panel, brazo en 0, Ctrl-C en la terminal. No apagar el controlador del robot (batería del SMB).
