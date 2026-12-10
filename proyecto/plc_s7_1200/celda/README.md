# Celda de cajas: comunicación S7-1200 ↔ PC Ubuntu (ROS 2) · fuentes SCL para TIA Portal

Contrato (fuente de verdad): `docs/CELDA_PROFINET.md`. Guía lado PLC: `docs/celda_profinet/LADO_PLC.md`.
CPU 1212C AC/DC/Rly, TIA Portal V17 o superior (el equipo usa V20).
**Estado: PENDIENTE de compilar y probar.** La sintaxis se revisó a mano; nada se ha verificado en TIA ni con la CPU real.

Telegrama: TCP, el PLC es cliente, el PC es servidor en el puerto 2000. 4 bytes en cada sentido, big-endian.
Palabra 0 = bits (bit 15 = vida, alterna en cada envío), Palabra 1 = etapa GRAFCET (PLC→PC) o fase del robot (PC→PLC).

## Archivos (importar en este orden)

| # | Archivo | Qué es |
|---|---|---|
| 1 | `01_UDT_Celda.udt` | Telegrama: `Palabra0 : Word`, `Palabra1 : UInt` |
| 2 | `02_UDT_SenalesCelda.udt` | Señales con los nombres del contrato + derivadas + diagnóstico |
| 3 | `03_DB_Celda.db` | Buffers `tx` y `rx` (NO optimizado) |
| 4 | `04_DB_ConfigCom.db` | IP y puerto del PC (RETAIN), `Conectar`, `InterfaceId`, `ConnID` |
| 5 | `05_DB_SenalesCelda.db` | DB global de señales (la secuencia y el HMI usan solo este) |
| 6 | `06_FB_Celda_PC.scl` | Enlace TCP (TCON/TSEND/TRCV/TDISCON), vigilancia de vida, reconexión |
| 7 | `07_DB_CeldaPC.db` | DB de instancia de `FB_Celda_PC` (NO optimizado) |
| 8 | `08_FC_Comunicacion.scl` | Se llama una vez al inicio de `Main`: `"FC_Comunicacion"();` |

## Pasos en TIA Portal

1. **Hardware:** CPU 1212C AC/DC/Rly. Referencia exacta y firmware de la placa real: **PENDIENTE (equipo, en la mesa)**; deben coincidir con la CPU física.
2. **Interfaz PROFINET:** IP y máscara del PLC: **PENDIENTE (equipo, en la mesa)**. Misma subred que el PC Ubuntu. Anotar el **HW ID** de la interfaz (normalmente 64) y ponerlo en `"DB_ConfigCom".InterfaceId`.
3. **Protección y seguridad:** no se usa PUT/GET (es Open User Communication).
4. **Importar:** PLC → Fuentes externas → agregar los archivos → clic derecho en cada uno → *Generar bloques a partir de la fuente*, **en el orden 1 → 8**.
5. **Verificar** en Propiedades → Atributos que `FB_Celda_PC`, `DB_Celda` y `DB_CeldaPC` **NO** tienen «Acceso optimizado al bloque».
6. En `Main` (OB1), **al inicio**: `"FC_Comunicacion"();`. Luego la secuencia escribe `PLC_*` y `Etapa_GRAFCET` en `"DB_SenalesCelda"` y lee `RB_*`, `Resultado`, `FlancoRetiro`, `FallaComunicacion`.
7. **Compilar** hardware y software.

## Si cambia una IP

- **IP del PC Ubuntu:** escribir la nueva en `"DB_ConfigCom".IpPC[1..4]` en línea (tabla de observación o HMI). El FB detecta el cambio, desconecta y reconecta solo, sin compilar ni cargar. Es RETAIN: se conserva al apagar. El valor 192.168.0.100 es solo de partida (**PENDIENTE**).
- **Puerto:** igual, `"DB_ConfigCom".PuertoPC`.
- **IP del PLC:** el programa no la usa (la conexión sale por `InterfaceId`); se cambia solo en la configuración de hardware y se carga el hardware. Para cambiarla sin TIA, activar en la interfaz PROFINET la opción «Permitir ajustar la dirección IP directamente en el dispositivo» y asignarla desde Online → Accesos online → Asignar dirección IP.
- **Regla:** PLC y PC en la misma subred (mismos tres primeros números con máscara /24).

## Prueba con el emulador (sin robot)

PLCSIM normal no hace TCP con programas externos: usar la CPU real.

1. En el PC Windows: `python proyecto\plc_s7_1200\herramientas\pc_robot_simulado.py`.
2. `"DB_ConfigCom".IpPC` = IP de ese PC Windows. Firewall: permitir el puerto TCP 2000 entrante.
3. Cargar en la CPU → RUN y observar:

| Variable (tabla de observación) | Esperado |
|---|---|
| `"DB_SenalesCelda".ComEstado` | 2 |
| `"DB_SenalesCelda".Enlace_Robot` | TRUE |
| `"DB_Celda".tx.Palabra0` (hex) | alterna el bit 15: `16#8000` / `16#0000` (más los bits activos, p. ej. `16#0001` con caja en lectura) |
| `"DB_Celda".rx.Palabra0` (hex) | alterna el bit 15; `16#0001` = RB_Listo |
| `"DB_SenalesCelda".Fase_Robot` | fase del emulador (1 espera_caja en reposo) |
| `"DB_SenalesCelda".Resultado` | 0 → 1/2/3 durante el handshake |

Forzar `"DB_SenalesCelda".PLC_CajaEnLectura := TRUE`: el emulador responde un resultado; luego `PLC_ResultadoRecibido := TRUE` y el bit de resultado debe caer.

## Diagnóstico de `ComEstado`

| Valor / síntoma | Causa probable |
|---|---|
| 0 fijo | `Conectar = FALSE` |
| 1 fijo, o ciclo 1→3→4→0→1 | PC apagado, IP o puerto equivocados, firewall, otra subred, servidor sin arrancar |
| 2 con `Enlace_Robot = FALSE` | Conecta pero el PC no envía, o su bit de vida no alterna. A los 5 s sin enlace reconecta solo (2→3→4→0→1→2) |
| 3 | Desconectando (transitorio) |
| 4 | Espera de 3 s antes de reintentar |
| `ComStatusUltimo` ≠ 0 | Código de TCON/TSEND/TRCV/TDISCON: ayuda de TIA (F1 sobre la instrucción) |

## Puntos a verificar al compilar (PENDIENTE)

- `HW_ANY` y `CONN_OUC` en `DB_ConfigCom` y en las entradas del FB: si TIA no los acepta, cambiarlos a `Word`.
- Campos de `TCON_IP_v4` (`InterfaceId, ID, ConnectionType, ActiveEstablished, RemoteAddress.ADDR[1..4], RemotePort, LocalPort`): comparar con el editor de tipos según el firmware.
- `LEN := 4` en TSEND/TRCV: `UInt` en S7-1200.
- `DATA_BLOCK "DB_SenalesCelda"` tipado por UDT: si falla la importación, crear el DB a mano (Agregar bloque → DB global → tipo `UDT_SenalesCelda`).
- `DB_CeldaPC` como instancia: si se genera mal, borrarlo y crearlo a mano como instancia de `FB_Celda_PC`, sin acceso optimizado.
- Acceso `.%X` sobre `Word` (también en el DB `tx`/`rx` y en variable local).
- Que `HW_ANY := 64` y `CONN_OUC := 1` como valor inicial en el DB se acepten.
- Bytes en el cable: «solo CajaEnLectura» = `00 01`; «solo vida» = `80 00` (comprobar con el emulador).

## Notas de comportamiento

- Sin enlace: todas las `RB_*` pasan a FALSE. `Fase_Robot` conserva el último valor (solo diagnóstico).
- `FallaComunicacion = Conectar AND (NOT Enlace_Robot OR NOT RB_Listo)`.
- Si no hay enlace durante 5 s seguidos estando conectado, el FB desconecta y reconecta.

## Seguridad

El enlace TCP **no es una función de seguridad**. La parada real es la seta de la mesa (en el PLC, cableada) y el paro/habilitador del IRC5. `PLC_Emergencia` solo avisa al lado robot.
