# Lado PLC: comunicación con el robot a través del PC (TIA Portal)

Para la rama `proyectoPLC` (Windows, TIA Portal). Contrato de señales y reglas del robot:
[`../CELDA_PROFINET.md`](../CELDA_PROFINET.md) (fuente única de verdad). Lado robot: [`IRC5_ROBOT.md`](IRC5_ROBOT.md).
Enunciado: secciones 4, 5, 7 y 9 de `plc_s7_1200/Proyecto_Final_Clasificacion_Cajas.pdf`.

> **Estado:** guía sin compilar en TIA Portal ni probada con el PC o el robot. Lo no confirmado va como «PENDIENTE (equipo, en la mesa)».

## 0. Desviación respecto al enunciado

El enunciado (secciones 5.1 y 9.1-5) pide **PROFINET** entre el PLC (IO-Controller) y el controlador del robot (IO-Device). El equipo decidió
que el **PC Ubuntu sea el intermediario**: PLC ⇄ TCP ⇄ PC (ROS 2) ⇄ RWS ⇄ IRC5. Se conservan **íntegros** los nombres de las señales y el
handshake de las tablas 5.2 y 5.3, y las reglas de 5.4 y 7.2. Cambia solo el transporte. **Consultarlo con el docente antes de la entrega**:
la rúbrica da 15 pts a «Comunicación PROFINET» y el entregable 9.1-5 pide captura de configuración PROFINET. Estado de la consulta: **PENDIENTE (equipo, en la mesa)**.

## 1. Transporte: Open User Communication (TCP)

- El **PLC es cliente**, el **PC es servidor**, puerto **2000**. IP del PC: **PENDIENTE (equipo, en la mesa)** (ver `IRC5_ROBOT.md`, sección 3).
- Instrucciones: `TSEND_C` (abre la conexión con su parámetro `CONNECT` y envía) + `TRCV` sobre la misma conexión (`ID`), o `TCON` + `TSEND` + `TRCV`
  como hace `plc_s7_1200/FB_IRB120_PC.scl` (patrón que ya existe y se puede reutilizar; ahí también está el manejo de reintentos y de la conexión).
  `TRCV_C` y `TSEND_C` por separado abrirían dos conexiones: usar una sola.
- Telegrama «celda»: **4 bytes en cada sentido**, **big-endian** (orden nativo de S7), longitud fija. El PLC envía y recibe cada **100 ms**.
- Acceso **estándar (no optimizado)** en el DB de comunicación, para pasar la estructura directo a `DATA` sin `Serialize`.

### 1.1 Telegramas

PLC → PC (palabra 0 + palabra 1):

| Palabra | Contenido |
|---|---|
| 0, bits 0..3 | `PLC_CajaEnLectura`, `PLC_ModoCiclico`, `PLC_ResultadoRecibido`, `PLC_Emergencia` |
| 0, bits 4..14 | reservados (0) |
| 0, bit 15 | **vida del PLC**: alterna en cada envío |
| 1 (UInt) | etapa actual del GRAFCET (solo diagnóstico) |

PC → PLC:

| Palabra | Contenido |
|---|---|
| 0, bits 0..5 | `RB_Listo`, `RB_ResNegro`, `RB_ResBlanco`, `RB_ResNoSeguro`, `RB_RetiroCompleto`, `RB_FueraDeZona` |
| 0, bits 6..14 | reservados (0) |
| 0, bit 15 | **vida del PC**: alterna en cada envío |
| 1 (UInt) | fase del robot: 0 deshabilitada, 1 espera_caja, 2 lectura, 3 resultado, 4 borrado, 5 retiro, 10 emergencia, 11 falla, 12 sin_enlace |

Bytes en el cable (big-endian): byte 0 = bits 15..8 de la palabra 0 (aquí la vida), **byte 1 = bits 7..0** (aquí las señales), bytes 2–3 = palabra 1.

### 1.2 DB de comunicación

UDT `UDT_Celda` (dos palabras), `DB_Celda` no optimizado con `tx` (PLC → PC) y `rx` (PC → PLC). Alternativa equivalente: dos `Array[0..3] of Byte`.

```
UDT_Celda:  Palabra0 : Word;   Palabra1 : UInt;
DB_Celda:   tx : "UDT_Celda";  rx : "UDT_Celda";
```

### 1.3 Variables (nombres del contrato, sin prefijos)

| Variable | Origen | Palabra/bit |
|---|---|---|
| `PLC_CajaEnLectura` | PLC → PC | `tx.Palabra0.%X0` |
| `PLC_ModoCiclico` | PLC → PC | `tx.Palabra0.%X1` |
| `PLC_ResultadoRecibido` | PLC → PC | `tx.Palabra0.%X2` |
| `PLC_Emergencia` | PLC → PC | `tx.Palabra0.%X3` |
| vida PLC | PLC → PC | `tx.Palabra0.%X15` |
| `Etapa_GRAFCET` | PLC → PC | `tx.Palabra1` |
| `RB_Listo` | PC → PLC | `rx.Palabra0.%X0` |
| `RB_ResNegro` | PC → PLC | `rx.Palabra0.%X1` |
| `RB_ResBlanco` | PC → PLC | `rx.Palabra0.%X2` |
| `RB_ResNoSeguro` | PC → PLC | `rx.Palabra0.%X3` |
| `RB_RetiroCompleto` | PC → PLC | `rx.Palabra0.%X4` |
| `RB_FueraDeZona` | PC → PLC | `rx.Palabra0.%X5` |
| vida PC | PC → PLC | `rx.Palabra0.%X15` |
| `Fase_Robot` | PC → PLC | `rx.Palabra1` |

En la tabla de variables de TIA se pueden definir marcas con estos nombres y copiarlas a `tx`/`rx` en un segmento al principio y al final de OB1.
Antes de usar un bit con `.%X`, verificar la sintaxis en su versión de TIA Portal.

### 1.4 Vigilancia de la vida del PC

- El PLC compara el bit 15 de `rx.Palabra0` en cada ciclo; si cambia, reinicia un `TON` de 1 s. Si el `TON` vence → **enlace perdido**.
- Enlace perdido (o `TSEND_C`/`TRCV` con error, o conexión no establecida) ⇒ trata `RB_Listo` como 0, activa la alarma **«Falla de comunicación con robot»**, la mesa **no arranca** o **se detiene**.
- Al volver la vida: no reanuda sola; requiere reconocer la alarma y `RB_Listo = 1` (sección 6).
- Lo mismo hace el PC con la vida del PLC. Reconexión: el PLC reintenta `TCON`/`TSEND_C` cada pocos segundos (el FB existente usa 3 s).

## 2. Handshake desde el PLC (paso 2 del enunciado, 5.3)

1. La cinta 2 se detiene frente a CW (tras `T_Lectura`). Antes: enlace vivo y `RB_Listo` = 1; si no, no se pide lectura (sección 6).
2. Activar `PLC_CajaEnLectura` y arrancar `T_Robot` (15 s).
3. Esperar un resultado: exactamente **un** bit entre `RB_ResNegro`, `RB_ResBlanco`, `RB_ResNoSeguro`.
   - Dos o tres bits a 1 a la vez → tratar como **no seguro** (5.4).
   - Ningún bit antes de 15 s → falla («Falla de comunicación con robot»), secuencia detenida.
4. **Guardar** el resultado (marca o DB); no volver a leer `RB_Res*` después.
5. Activar `PLC_ResultadoRecibido` y desactivar `PLC_CajaEnLectura`.
6. Esperar que el robot borre sus tres bits de resultado; entonces desactivar `PLC_ResultadoRecibido`. Si no bajan en 15 s → falla.
7. Seguir según el resultado guardado (ramas A, B, C).

El robot controla sus plazos: si el PLC no da `PLC_ResultadoRecibido` en 15 s, o no lo baja en otros 15 s, el lado robot pasa a falla.
Como el PC lee y el PLC envía cada 100 ms, cada paso del handshake tarda hasta ~200 ms más que con PROFINET; no afecta a `T_Robot`.

## 3. Descripción para GRAFCET (parte de lectura del robot)

| Etapa | Acción | Transición de salida |
|---|---|---|
| E2 Lectura | `PLC_CajaEnLectura := 1`; arrancar `T_Robot` | un solo bit de resultado = 1 (guardarlo) → E3; dos o más bits → resultado = no seguro → E3; `T_Robot` vencido → Falla |
| E3 Acuse | `PLC_ResultadoRecibido := 1`; `PLC_CajaEnLectura := 0` | los tres `RB_Res*` = 0 → E4 (con `T_Robot` de 15 s; si vence → Falla) |
| E4 Borrado | `PLC_ResultadoRecibido := 0` | resultado negro → A · no seguro → B · blanco → C |

- **A (negra, modo normal):** esperar el **flanco de subida** de `RB_RetiroCompleto` (no el nivel: el robot lo mantiene hasta el siguiente flanco de
  `PLC_CajaEnLectura`). Al flanco, fin de ciclo. Vigilancia del retiro: tiempo propio, a definir en la mesa (el enunciado no lo fija).
- **B (no seguro):** esperar `RB_FueraDeZona = 1`; solo entonces CW. Recirculación (cinta 3, T_CZ, CZ, cinta 2, paso 1) y de vuelta a E2.
- **C (blanca):** esperar `RB_FueraDeZona = 1`; solo entonces CW. Cintas 3 y 1 juntas, etc. En modo cíclico, CX y vuelta al paso 1.
- **Interbloqueo (7.2):** CW solo con `RB_FueraDeZona = 1`, como condición de la acción de CW y no solo de la transición.
- **Negra en modo cíclico:** el robot informa «negro» pero **no retira** y no activa `RB_RetiroCompleto`; la rama A esperaría para siempre. Recomendado: con
  `PLC_ModoCiclico = 1` y resultado negro, **tratarla como blanca** (rama C con CX), de modo que la caja no salga de la mesa. Decisión final de la rama PLC.
- **Modo cíclico desactivado durante el recorrido:** el robot toma el valor en el instante de la lectura; según 4.7 la caja termina el ciclo en curso y se detiene en el punto de retiro.

## 4. Emergencia

- Seta NC en `I0.6`: sin accionar vale 1; accionada o cable cortado, 0.
- `PLC_Emergencia := NOT I0.6`, asignación directa en el primer segmento.
- La seta apaga motores y electroválvulas en el PLC (prioridad máxima). `PLC_Emergencia` solo avisa al robot, que cancela, borra resultados y retiro,
  y pone `RB_Listo = 0`. Si estaba retirando, queda en falla hasta que el operador la acuse en RViz y la caja se retira a mano.
- Reanudar (7.1): liberar la seta, retirar la caja si quedó a medio camino, reconocer la alarma y pulsar marcha. Esperar `RB_Listo = 1`.
- Con el enlace caído el robot no recibe `PLC_Emergencia`: la parada de la mesa sigue funcionando porque es del PLC; el brazo se detiene por el aviso perdido (> 1 s) y por su habilitador/paro.
- No sustituye un circuito de seguridad cableado (lo define el docente, 7.1).

## 5. Falla de comunicación (5.4)

- Falla = vida del PC sin cambiar > 1 s, conexión TCP caída, o `RB_Listo = 0` (incluye `Fase_Robot` 10, 11 o 12).
- Con falla: la mesa no arranca o se detiene; el HMI muestra «Falla de comunicación con robot».
- Si el robot no responde en `T_Robot` (15 s) tras `PLC_CajaEnLectura`: parada en falla y la misma alarma.
- `Fase_Robot` y `Etapa_GRAFCET` sirven para el diagnóstico en la tabla de observación y para el HMI.

## 6. Ejemplo SCL (ejemplo, no compilado en TIA Portal)

Referencia del transporte y de la vida; hay que adaptar nombres, tipos y la versión de TSEND_C/TRCV. Los parámetros de `TCON_IP_v4` varían con el firmware.

```scl
// EJEMPLO, NO COMPILADO EN TIA PORTAL. Armado/desarmado de las palabras y vida (1 s).
// Estáticos: tTick, tVida : TON_TIME; vidaTx, vidaRxAnt : Bool; enlace : Bool; conn : TCON_IP_v4.
// DB_Celda (no optimizado): tx, rx : "UDT_Celda" (Palabra0 : Word; Palabra1 : UInt).

// 1. Armar la palabra 0 del PLC antes de enviar
"DB_Celda".tx.Palabra0 := 16#0000;
"DB_Celda".tx.Palabra0.%X0 := "PLC_CajaEnLectura";
"DB_Celda".tx.Palabra0.%X1 := "PLC_ModoCiclico";
"DB_Celda".tx.Palabra0.%X2 := "PLC_ResultadoRecibido";
"DB_Celda".tx.Palabra0.%X3 := "PLC_Emergencia";          // = NOT I0.6
"DB_Celda".tx.Palabra1 := "Etapa_GRAFCET";

// 2. Cada 100 ms: alternar la vida y enviar
#tTick(IN := NOT #tTick.Q, PT := T#100ms);
IF #tTick.Q THEN
    #vidaTx := NOT #vidaTx;
    "DB_Celda".tx.Palabra0.%X15 := #vidaTx;
END_IF;

// Conexión activa hacia el PC (PLC = cliente), puerto 2000; IP del PC: PENDIENTE
#conn.InterfaceId := 64;
#conn.ID := 1;
#conn.ConnectionType := 16#0B;                           // TCP
#conn.ActiveEstablished := TRUE;
#conn.RemoteAddress.ADDR[1] := 192;  // PENDIENTE: IP del PC
#conn.RemoteAddress.ADDR[2] := 168;
#conn.RemoteAddress.ADDR[3] := 125;
#conn.RemoteAddress.ADDR[4] := 100;
#conn.RemotePort := 2000;
#conn.LocalPort := 0;

#tsend_c(REQ := #tTick.Q, CONT := TRUE, LEN := 4, CONNECT := #conn, DATA := "DB_Celda".tx);
#trcv(EN_R := TRUE, ID := 1, LEN := 4, ADHOC := FALSE, DATA := "DB_Celda".rx);

// 3. Desarmar lo recibido y vigilar la vida del PC
IF #trcv.NDR THEN
    "RB_Listo"          := "DB_Celda".rx.Palabra0.%X0;
    "RB_ResNegro"       := "DB_Celda".rx.Palabra0.%X1;
    "RB_ResBlanco"      := "DB_Celda".rx.Palabra0.%X2;
    "RB_ResNoSeguro"    := "DB_Celda".rx.Palabra0.%X3;
    "RB_RetiroCompleto" := "DB_Celda".rx.Palabra0.%X4;
    "RB_FueraDeZona"    := "DB_Celda".rx.Palabra0.%X5;
    "Fase_Robot"        := "DB_Celda".rx.Palabra1;
    IF "DB_Celda".rx.Palabra0.%X15 <> #vidaRxAnt THEN
        #vidaRxAnt := "DB_Celda".rx.Palabra0.%X15;
        #tVida(IN := FALSE, PT := T#1s);                  // reinicia el temporizador
    END_IF;
END_IF;
#tVida(IN := TRUE, PT := T#1s);                           // simplificado: reiniciar con una llamada IN := FALSE
#enlace := NOT #tVida.Q;                                  // FALSE = «Falla de comunicación con robot»

// 4. Sin enlace: se ignora lo recibido
IF NOT #enlace THEN
    "RB_Listo" := FALSE; "RB_ResNegro" := FALSE; "RB_ResBlanco" := FALSE;
    "RB_ResNoSeguro" := FALSE; "RB_RetiroCompleto" := FALSE; "RB_FueraDeZona" := FALSE;
END_IF;

// 5. Resultado válido: exactamente un bit (dos o más → no seguro, 5.4)
#nBits := BOOL_TO_INT("RB_ResNegro") + BOOL_TO_INT("RB_ResBlanco") + BOOL_TO_INT("RB_ResNoSeguro");
// Flanco de RB_RetiroCompleto (rama A)
#flancoRetiro := "RB_RetiroCompleto" AND NOT #retiroAnt;
#retiroAnt := "RB_RetiroCompleto";
```

Notas: `TSEND_C` y `TRCV` son instrucciones con DB de instancia (declararlas como multiinstancia o variables del FB); `TSEND_C` con `CONT := TRUE` mantiene la conexión; el reinicio del `TON`
de vida está simplificado (usar dos llamadas o un `TOF`); se debe verificar `.%X` sobre `Word` en el DB y `BOOL_TO_INT` en la versión de TIA Portal. El FB `plc_s7_1200/FB_IRB120_PC.scl` resuelve reintentos y errores de conexión.

## 7. Lista de pruebas (9.1, ítem 7) y qué hace el robot

Con el docente presente, brazo con su zona libre y robot en AUTO con la celda habilitada en RViz. Cada fila va al protocolo con «esperado / observado / conforme».

| Caso | Cómo provocarlo | El PLC debe | El robot hace |
|---|---|---|---|
| Negro | caja negra en lectura, modo normal | recibir `RB_ResNegro`, acusar, esperar el flanco de `RB_RetiroCompleto`, fin de ciclo | informa negro, borra el bit tras el acuse, pone `RB_FueraDeZona = 0`, retira y activa `RB_RetiroCompleto` (se mantiene hasta el siguiente flanco de `PLC_CajaEnLectura`) |
| Blanco | caja blanca, modo normal | recibir `RB_ResBlanco`, esperar `RB_FueraDeZona = 1`, CW, cintas 3 y 1, parar en P1 | informa blanco, no se mueve; `RB_FueraDeZona = 1` |
| No seguro | fuente de color en «no seguro» (panel) o sin respuesta antes de 10 s | recibir `RB_ResNoSeguro`, recircular (B), volver a lectura | informa no seguro; no se mueve |
| Cíclico | selector del HMI en cíclico, con negra y con blanca | `PLC_ModoCiclico = 1`; negra tratada como blanca; la caja no sale y repite | informa el color real, **no retira**, no activa `RB_RetiroCompleto` |
| Emergencia | accionar la seta en reposo, en lectura y a mitad del retiro | `PLC_Emergencia = 1`, todo parado, alarma en HMI | cancela el movimiento, borra resultados y retiro, `RB_Listo = 0` (fase 10); a mitad del retiro queda en falla (fase 11) hasta que el operador la acuse en RViz |
| Falla de comunicación | detener `brazo celda`, deshabilitar la celda en RViz o desconectar el cable al PC | vida del PC sin cambiar > 1 s o `RB_Listo = 0`: no arranca / se detiene, HMI «Falla de comunicación con robot» | si cae el enlace PLC–PC (> 1 s sin trama o sin cambio de vida) cancela el movimiento y pasa a fase 12 (`sin_enlace`); si se pierde el estado del brazo (RWS) pone `RB_Listo = 0`; si se apaga el PC, el brazo queda como esté (paro del habilitador) |
| Dos bits (opcional) | forzar dos `RB_Res*` en un envío de prueba | tratar como no seguro | no ocurre en operación normal |
| Plazo del PLC (opcional) | retrasar `PLC_ResultadoRecibido` más de 15 s | falla también en el PLC | pasa a falla tras `t_ack_max` |

Antes: telegramas verificados con `brazo celda-io` (bits y vida), E/S de la mesa verificadas (8.1 y 8.2) y `RB_Listo` visible en el PLC.
