# Ensayo y pruebas finales del sistema (PLC + PC + cámara + robot)

Todo desde `~/Documentos/robtica_IMT342/proyecto/ros2_ws`. Panel: `./brazo.sh tablero --real --sin-ros` → http://127.0.0.1:8095
→ **Control**. De menor a mayor riesgo: no pasar a la etapa siguiente sin cumplir la anterior. Anotar cada resultado en la tabla
final (o pegármelo y lo paso a `MEDICIONES_CELDA.md`).

## Próxima sesión en la mesa (actualizado el 15/12 noche)

Estado: agarre real logrado el 15/12 a las 19:52 (caja levantada); el viaje al recipiente se cortó porque casi choca con un motor. Corregido
**solo en simulación**: sube recta y viaja a Z 620 (fondo de la caja ~25 cm sobre la cinta), agarra 40 mm bajo la tapa, ~22 órdenes por caja (antes ~62), ~70 s estimados (antes ~180).

1. **Antes:** confirmar que nadie más usa el robot. Brazo en **cero** (si no, el programa no empieza), pinza **vacía y abierta**, CW vacía,
   llave AUTO, Motors ON. El motor no debe sobresalir más de ~20 cm sobre la cinta. Pinza cerrada y vacía: agregar `--pinza-vacia`.
2. **Primera caja, lenta:** `./brazo.sh presentacion --velocidad 10 --velocidad-viaje 10`. Automática, sin «si»: mano en el Stop. Mirar la bajada
   junto a la pieza verde y el viaje alto.
3. **Tres cajas a ritmo normal:** `./brazo.sh presentacion` (15 % cerca de la caja, 30 % por el aire). Anotar el tiempo de cada una.
4. **Con PLC** (HMI en AUTO, modo NORMAL, «Falla: sin retiro» = 99999): `./brazo.sh presentacion --plc`. Primero una negra, luego una blanca, luego tres seguidas.

Si alguien tocó la pinza o la cámara: `vision-recalibrar` y volver a medir `agarre.desfase_dedos_mm` (hoy −5,4) con fotos en alto.

## Etapa 0 · Sin equipos (5 min, cualquier momento)

| Prueba | Comando | Debe salir |
|---|---|---|
| Ciclo con cámara simulado | `./brazo.sh presentacion --ensayo` | «caja 1 EN EL RECIPIENTE ✔», «caja 2 …» |
| Ciclo con PLC simulado | `./brazo.sh presentacion --ensayo --plc` | negra: «retiro completo ✔»; blanca: «sin mover el brazo»; ninguna FALLA |

## Etapa 1 · Red y PLC solo (sin robot moviéndose)

Preparar: cable de red; en la laptop `sudo ip addr add 192.168.125.69/24 dev enx00e04c36006d`. En la otra PC (TIA Portal): cargar
`comunicacion_SIM_2026-12-08/comunicacion_SIM.ap20`, `DB_ConfigCom.IpPC = 192.168.125.69`, puerto 2000. HMI: **AUTO** (no FORZADO),
Ajustes (Supervisor): **«Falla: sin retiro» = 99999** (es `T_Retiro`; el HMI no admite más), «Falla: sin caja» (`T_Vigilancia`) = 25000.

| # | Prueba | Cómo | Pasa si |
|---|---|---|---|
| 1.1 | Pings | panel → Verificar (sin contraseña) | IP .69 ✔, ping IRC5 ✔, ping PLC ✔ |
| 1.2 | Telegrama | `python3 ../plc_s7_1200/herramientas/recibir_plc.py` (cerrarlo después: usa el puerto 2000) | tramas cada ~100 ms, la vida alterna; `80 00 00 00` en reposo |

## Etapa 2 · Robot + cámara, SIN PLC (velocidad 10)

Preparar: llave **AUTO**, **Motors ON**, CW vacía, nadie dentro, ArUco 0/3/5 a la vista, cámara conectada.

| # | Prueba | Cómo | Pasa si |
|---|---|---|---|
| 2.1 | Verificar | contraseña, velocidad 10, casilla → **Verificar** | todo ✔ o «!» (RAPID detenido es «!») |
| 2.2 | Arranque | **INICIAR** (sin «con PLC»); «Iniciar» en el FlexPendant si lo pide | «cámara ubicada con los ArUco ✔» (o calibración rápida aceptada), «LISTO» |
| 2.3 | Una caja negra con marco | ponerla en la CW y retirar la mano | verifica centrada, agarra, va ALTA, baja vertical con la muñeca quieta, cae DENTRO, vuelve al reposo, «EN EL RECIPIENTE ✔» |
| 2.4 | Caja blanca | ponerla | el robot NO se mueve (sigue esperando) |
| 2.5 | Caja girada ~30° | ponerla girada | agarra con los dedos paralelos a las caras |
| 2.6 | Parada | DETENER en el panel; luego Stop | el programa termina; el robot solo para con Stop |

Mirar con la mano en el Stop: que la caja no roce la cinta en el viaje, la bajada al recipiente, y que suelte dentro.
Si cae corta, larga o alta: `celda_profinet.yaml → recipiente.punta_mm` (X, Y, Z en mm).

## Etapa 3 · Sistema completo con PLC (velocidad 10)

Preparar como en 1 y 2. Panel: marcar **«con PLC»** → Verificar (PLC ✔, puerto 2000 libre) → **INICIAR**. Esperar «enlace con
el PLC ACTIVO ✔» y recién entonces RESET y marcha en el HMI (sin el puente, el PLC da alarma de comunicación: es lo esperado).

| # | Prueba | Pasa si |
|---|---|---|
| 3.1 | Caja negra, modo normal | etapa 3 → «negro» → acuse → retiro → «retiro completo ✔ en N s» (N < T_Retiro) → el PLC sigue |
| 3.2 | Caja blanca | «blanco», el brazo no se mueve, salida blanca (cintas 3 y 1) |
| 3.3 | Lectura no segura (objeto de color o mano) | «no seguro», recircula (CW + CZ) y se vuelve a leer |
| 3.4 | Modo cíclico con caja negra | «negro» pero SIN retiro; CX la devuelve al inicio |
| 3.5 | Emergencia del PLC en reposo | `[plc] emergencia`; tras soltar y RESET sigue |
| 3.6 | Pérdida de enlace (cable del PLC fuera 3 s, sin caja) | «SIN ENLACE» y al volver «ACTIVO»; alarma de comunicación en el HMI, RESET |
| 3.7 | Tres cajas seguidas (negra, blanca, negra) | sin fallas; anotar el tiempo de cada retiro |

## Etapa 4 · Ritmo de presentación

Repetir 3.7 a **velocidad 15** (y 20 si 15 va bien). Anotar tiempos. Si un retiro se acerca a `T_Retiro`, subirlo.

## Si algo falla

| Síntoma | Qué hacer |
|---|---|
| «FALTA: RAPID corre otra rutina» | Stop; la cola arranca ServidorPC; «Iniciar» en el FlexPendant |
| El robot no responde | `./brazo.sh eventos` (¿otro programa? ¿colisión?) |
| La caja sale «no_seguro» siempre | algo fijo cambió en la CW: «Fondo: CW vacía» con la CW vacía |
| Calibración rechazada | `./brazo.sh vision-recalibrar --perfil ../salidas/vision/sesion_cw/perfil.yaml` (completa, con la cola) |
| PLC: falla de retiro por tiempo | `T_Retiro` más alto en Ajustes |
| Caja agarrada y ciclo detenido | RViz `./brazo.sh sesion --v4`, llevarla a mano y abrir la pinza |

## Resultados (completar en la mesa)

| Prueba | Hora | Resultado | Tiempo | Notas |
|---|---|---|---|---|
| 0 | | | | |
| 1.1 / 1.2 | | | | |
| 2.1 … 2.6 | | | | |
| 3.1 … 3.7 | | | | |
| 4 | | | | |
