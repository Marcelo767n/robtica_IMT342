# Traspaso a Claude en Windows · lado PLC (TIA Portal) de la celda de clasificación de cajas

> **Cómo usar este archivo:** en el PC con Windows y TIA Portal, abre Claude Code en la carpeta del repositorio
> y pega todo este documento como primer mensaje (o dile «lee `proyecto/docs/historico/TRASPASO_WINDOWS_TIA_PORTAL.md` y
> sigue sus instrucciones»). Está escrito para que una sesión nueva, sin memoria de lo anterior, pueda trabajar.

---

## 0. Prompt para Claude (Windows)

Eres Claude trabajando en **Windows con TIA Portal** para el lado **PLC** del proyecto final de IMT-343
(Universidad Católica Boliviana, 2-2026). Equipo: Dayana Andrade, Mirko Ayala y Marcelo Navarro.

**Tu objetivo:** dejar listo, compilado y probado el programa del **PLC Siemens S7-1200 CPU 1212C AC/DC/Relé**
que controla la mesa de clasificación de cajas y que **se comunica con un PC Ubuntu (ROS 2) por TCP**. El PC
traduce y mueve el robot ABB IRB 120. El lado robot/ROS ya está hecho y probado en Ubuntu; **tú no lo tocas**:
tu trabajo es que el PLC hable exactamente el contrato de la sección 3.

**Reglas de trabajo** (del usuario; respetarlas siempre):

- **Idioma:** español en el código, los comentarios, los documentos y los mensajes de commit.
- **Git:**
  - Repositorio GitHub `Marcelo767n/robtica_IMT342`, carpeta del proyecto `proyecto/`.
  - Trabajas en la rama **`proyectoPLC`**. Nunca uses ramas `claude/*`.
  - **Sin línea de coautoría de Claude** en commits ni en informes.
  - **No hagas push sin que el usuario lo pida.**
- **Subagentes:** el usuario quiere que actúes como director de orquesta (sección 9):
  - **Haiku** para leer y para tareas sencillas.
  - **Sonnet** para escribir código y documentos.
  - Tú (Opus) revisas y resuelves lo que Sonnet no logre.
  - Lanza **un subagente a la vez** o pocos, y pídeles informes cortos.
- **No inventes datos:** ni IPs, ni direcciones de E/S, ni firmas, ni resultados. Lo no medido se marca **PENDIENTE**.
- **Seguridad:**
  - La seta de emergencia y el habilitador del robot son la única parada real; el programa del PLC no sustituye un circuito de seguridad cableado.
  - Nadie energiza ni modifica cableado sin autorización del docente.
  - Las pruebas con el robot se hacen con el docente presente.
- **Comprobar antes de dar algo por terminado:** que el proyecto TIA compile sin errores, que las pruebas de la sección 7 pasen y que los documentos queden actualizados.

---

## 1. El proyecto en una página

Enunciado completo: `proyecto/plc_s7_1200/Proyecto_Final_Clasificacion_Cajas.pdf` (léelo con un subagente Haiku;
secciones 2 a 9).

- **Mesa:**
  - **Cintas:** tres en circuito cerrado. Cinta 2 (motor **MB**) lleva la caja hacia el robot; cinta 3 (**MC**) y cinta 1 (**MA**) la devuelven por el lado opuesto.
  - **Cilindros neumáticos** (monoestables, sin finales de carrera; se controlan por tiempo):
    - **CW**: cinta 2 → cinta 3.
    - **CZ**: pórtico, cinta 3 → cinta 2, entre P4 y P5.
    - **CX**: cinta 1 → inicio de cinta 2.
  - **Sensores PNP:** P4, P5 y P6 en cinta 2; P3 en cinta 3; P2 y P1 en cinta 1.
  - **Mandos:** pulsador verde de marcha (NA) y seta de emergencia (**NC**).
- **Entradas del PLC (8):** I0.0–I0.5 son los seis sensores, I0.6 la seta e I0.7 la marcha. **No está confirmado qué sensor va en cada dirección**: el grupo lo verifica en el tablero.
- **Salidas a relé (6):** Q0.0–Q0.5 manejan MA, MB, MC, CW, CZ y CX. **La correspondencia tampoco está confirmada** (PENDIENTE).
- **Secuencia** (una caja a la vez; cada parada es sensor + temporizador de posicionamiento ajustable):
  1. **Avance a lectura:** arranca MB; con P6 empieza `T_Lectura` y al vencer se detiene MB con la caja frente a CW.
  2. **Lectura del robot:** handshake de la sección 3. El robot responde negra, blanca o no segura.
  3. **Rama A (negra):** el robot retira la caja y el PLC espera `RB_RetiroCompleto`. Fin del ciclo.
  4. **Rama B (no segura):** con `RB_FueraDeZona`, CW empuja a la cinta 3. Arranca MC; con P3 empieza `T_CZ` y se detiene frente a CZ. CZ empuja a la cinta 2 y MB lleva la caja otra vez a lectura (vuelve al paso 2).
  5. **Rama C (blanca):** con `RB_FueraDeZona`, CW empuja a la cinta 3. MC y MA arrancan juntas (CZ no actúa); con P2 se detiene MC; con P1 empieza `T_Fin` y se detiene MA junto a MA. En **modo normal** el operador retira la caja; en **modo cíclico** CX la empuja al inicio de la cinta 2 y se repite desde el paso 1.
  6. **Modo cíclico** (selector del HMI): el robot **no retira** la caja. Si el modo se desactiva a mitad del ciclo, la caja termina el ciclo en curso y se detiene en el punto de retiro.
- **Temporizadores:**
  - `T_Lectura`, `T_CZ` y `T_Fin` se ajustan en la mesa y se configuran desde el HMI.
  - Empujes `T_CW`, `T_CZ_empuje` y `T_CX`: 1,5 s.
  - `T_Retorno`: 1 s.
  - `T_Vigilancia`: 10 s por cinta; si la caja no llega al sensor esperado, el sistema queda en falla.
  - **`T_Robot`: 15 s**; si el robot no responde, falla.
- **Enclavamientos:**
  - Ningún cilindro empuja si la cinta de origen o la de destino está en marcha.
  - Ninguna cinta arranca con un cilindro extendido.
  - **CW solo actúa con `RB_FueraDeZona`**.
  - Solo un bit de resultado es válido a la vez.
  - Cada cinta tiene su tiempo de vigilancia.
- **Emergencia:**
  - La seta es NC: entrada en 1 en reposo, y un cable cortado equivale a seta accionada.
  - Al accionarla se apaga todo, se avisa al robot (`PLC_Emergencia`) y la secuencia vuelve a reposo.
  - Para reanudar: desenclavar la seta, retirar la caja a mano si quedó a medio camino, reconocer la alarma en el HMI y pulsar marcha.
- **HMI:**
  - Sinóptico animado: cintas, cilindros con vástago que sale y entra, sensores, posición del robot, y la caja moviéndose según la etapa del GRAFCET.
  - Estados de sensores, motores y electroválvulas.
  - Etapa actual, último resultado y contadores de cajas negras, blancas y recirculaciones.
  - Selector normal/cíclico, reconocimiento de fallas y ajuste de los temporizadores.
  - Alarmas: emergencia, «**Falla de comunicación con robot**» y vigilancia excedida.
- **Entregables (9.1):**
  1. Tabla de componentes con fotos.
  2. Tablas de E/S verificadas.
  3. GRAFCET completo (con modo cíclico y emergencia).
  4. Programa exportado y comentado por segmentos.
  5. **Configuración de la comunicación** (capturas, IPs, tabla de señales).
  6. Pantallas del HMI.
  7. Protocolo de pruebas: negra, blanca, no segura, cíclico, emergencia y falla de comunicación.
  8. Video.
  9. Problemas encontrados y conclusiones.
- **Rúbrica (100 pts):** E/S 10 · GRAFCET 15 · programa 25 · **comunicación 15** · HMI 15 · seguridad 10 · informe y demostración 10.

### ⚠ Desviación respecto al enunciado (decisión del equipo)

El enunciado pide **PROFINET directo PLC (IO-Controller) ↔ robot (IO-Device)**. El equipo decidió que **el PC
Ubuntu sea el intermediario**: PLC ⇄ **TCP** ⇄ PC (ROS 2) ⇄ RWS ⇄ IRC5. Se conservan **intactos** los nombres de las
10 señales y el handshake de las tablas 5.2 y 5.3. **Hay que consultarlo con el docente**: la rúbrica da 15 pts a
la comunicación. Déjalo escrito en el informe como desviación justificada.

---

## 2. Arquitectura

```
 PLC S7-1200 1212C ──TCP (Open User Communication)──► PC Ubuntu · ROS 2 Jazzy ──RWS (HTTP)──► IRC5 ──► IRB 120
   CLIENTE (conexión activa)                         SERVIDOR, puerto 2000
   TSEND_C / TRCV_C (o TCON+TSEND+TRCV)              nodo irb120_profinet_io  (transporte)
   envía PLC_* cada 100 ms                           nodo irb120_celda_robot  (handshake, retiro de la negra)
   recibe RB_* cada 100 ms                           nodo irb120_color        (negro/blanco/no seguro)
                                                     nodo irb120_panel_rws    (mueve el brazo)
                                                     RViz pestaña «Celda»     (supervisión del lado robot)
```

**Red** (PENDIENTE: el equipo la define en la mesa):

- El PC Ubuntu habla con el robot por el puerto de servicio X2 del IRC5 (192.168.125.1, con el PC en 192.168.125.x).
- Para hablar con el PLC, el PC necesita además estar en la red de la mesa: el switch Allen-Bradley que une el PLC, el HMI y el PC de TIA Portal.
- Opciones: una segunda interfaz de red en el PC Ubuntu (un adaptador USB-Ethernet más), o poner el PLC en la misma subred.
- Anota en la sección 3.5 la IP del PLC, la del PC Ubuntu en la red de la mesa y la máscara.

---

## 3. CONTRATO DE COMUNICACIÓN (exacto; lo verifica el código de ROS)

Fuente de verdad en el repositorio:

- `proyecto/docs/CELDA_PROFINET.md`: el contrato.
- `proyecto/docs/celda_profinet/LADO_PLC.md`: la guía del lado PLC, con un ejemplo SCL.
- `proyecto/ros2_ws/src/irb120_control/irb120_control/celda_profinet/telegrama.py` y `senales.py`: la implementación en ROS.

**Si algo de este documento contradice esos archivos, mandan los archivos.** Avísalo.

### 3.1 Transporte

| Parámetro | Valor |
|---|---|
| Protocolo | TCP (Open User Communication del S7-1200) |
| Quién conecta | **el PLC es CLIENTE** (`ActiveEstablished = TRUE`); el PC Ubuntu es servidor |
| Puerto del PC | **2000** |
| Puerto local del PLC | 0 (dinámico) |
| Longitud de trama | **exactamente 4 bytes en cada sentido**, sin cabecera ni delimitador |
| Periodo | el PLC envía cada **100 ms**; el PC envía cada 100 ms **desde que el PLC conecta** (no espera a recibir) |
| Orden de bytes | **big-endian** (el nativo del S7: primero el byte alto de cada palabra) |
| Reconexión | si el PLC reconecta, la conexión nueva sustituye a la anterior. Un trozo de trama incompleto que no se completa en 0,5 s se descarta |

### 3.2 PLC → PC (4 bytes = 2 palabras)

| Byte | Bits | Contenido |
|---|---|---|
| 0 | bit 7 | **vida del PLC** (= bit 15 de la palabra 0): **alternar en cada envío** |
| 0 | bits 0–6 | 0 |
| 1 | bit 0 | `PLC_CajaEnLectura`: hay una caja detenida en la posición de lectura |
| 1 | bit 1 | `PLC_ModoCiclico`: modo cíclico activo (el robot no retira la caja) |
| 1 | bit 2 | `PLC_ResultadoRecibido`: el PLC ya tomó el resultado |
| 1 | bit 3 | `PLC_Emergencia`: seta accionada (= NOT I0.6) |
| 1 | bits 4–7 | 0 |
| 2–3 | UInt16 | **etapa GRAFCET activa** del PLC (solo diagnóstico; el PC la muestra) |

### 3.3 PC → PLC (4 bytes = 2 palabras)

| Byte | Bits | Contenido |
|---|---|---|
| 0 | bit 7 | **vida del PC** (alterna en cada envío): el PLC la vigila |
| 1 | bit 0 | `RB_Listo`: robot en automático, sin fallas, celda habilitada |
| 1 | bit 1 | `RB_ResNegro`: resultado, caja negra |
| 1 | bit 2 | `RB_ResBlanco`: resultado, caja blanca |
| 1 | bit 3 | `RB_ResNoSeguro`: resultado, lectura no segura |
| 1 | bit 4 | `RB_RetiroCompleto`: el robot retiró la caja negra |
| 1 | bit 5 | `RB_FueraDeZona`: el brazo está fuera de la zona de CW y de la cinta 2 |
| 2–3 | UInt16 | **fase del robot**: 0 deshabilitada, 1 espera_caja, 2 lectura, 3 resultado, 4 borrado, 5 retiro, 10 emergencia, 11 falla, 12 sin_enlace |

**Cómo se ve en TIA Portal** con un DB **no optimizado** (acceso estándar) y una `Word`:

- En una `Word` de un DB estándar, `.%X0` es el bit menos significativo. Ese bit cae en el **byte 1, bit 0** del telegrama, que es justo lo que espera el PC.
- Por eso `Palabra0.%X0` = `PLC_CajaEnLectura` y `Palabra0.%X15` = vida.
- **No uses un DB optimizado para el telegrama**: la disposición de bytes no está garantizada.
- Ejemplo verificado con el emulador: «solo `PLC_CajaEnLectura`, vida 0» = bytes `00 01`; «solo vida» = `80 00`.

### 3.4 Handshake (tabla 5.3 del enunciado) y reglas del lado robot

```
PLC_CajaEnLectura      ___/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\______________________
RB_Res* (uno solo)     ___________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_______________
PLC_ResultadoRecibido  ________________________/‾‾‾‾‾‾‾‾‾‾\__________
                          1        2           3       4  5
```

1. La caja se detiene en lectura y el PLC pone `PLC_CajaEnLectura = 1`.
2. El robot pone **uno solo** de `RB_ResNegro`, `RB_ResBlanco` o `RB_ResNoSeguro`. El PLC arranca `T_Robot = 15 s` al pedir la lectura; si vence, entra en falla.
3. El PLC **guarda el resultado**, pone `PLC_ResultadoRecibido = 1` y `PLC_CajaEnLectura = 0`.
4. El robot borra su bit de resultado; cuando el PLC lo ve en 0, pone `PLC_ResultadoRecibido = 0`.
5. El PLC sigue por la rama correspondiente:
   - **A (negra, sin modo cíclico):** espera el **flanco de subida** de `RB_RetiroCompleto`. El robot lo mantiene en 1 hasta la siguiente subida de `PLC_CajaEnLectura`.
   - **B (no segura) y C (blanca):** **CW solo con `RB_FueraDeZona = 1`**.
   - **Negra en modo cíclico:** el robot informa negra pero **no la retira**. Recomendado: tratarla como blanca y recircularla por CX.

**Lo que hace el robot** (para que el PLC lo espere así):

- Responde en menos de 10 s; si su fuente de color no contesta, responde «no seguro».
- Nunca activa dos resultados a la vez. Si el PLC viera dos, debe tratarlo como «no seguro» (5.4).
- Toma `PLC_ModoCiclico` en el instante de la lectura.
- Pone `RB_FueraDeZona = 0` antes de moverse para retirar la caja, y mientras la retira.
- `RB_Listo = 0` si: la celda no está habilitada en RViz, no hay enlace con el PLC, el robot tiene falla, no está en AUTO con motores ON, o `PLC_Emergencia = 1`.
- Con `PLC_Emergencia = 1` cancela su movimiento, borra los resultados y `RB_RetiroCompleto` y pone `RB_Listo = 0`. Vuelve a esperar caja cuando la emergencia se libera. Si la emergencia llega a mitad del retiro, queda en falla hasta que el operador la acuse en RViz.
- Si `PLC_ResultadoRecibido` no llega en 15 s, o no baja en otros 15 s, el robot entra en falla.

**Enlace en el PLC** (obligatorio, regla 5.4):

- Enlace válido = trama recibida hace menos de 1 s **y** el bit de vida del PC cambió hace menos de 1 s.
- Sin enlace, o con `RB_Listo = 0`:
  - la mesa **no arranca**;
  - si estaba en marcha, **se detiene**;
  - el HMI muestra «**Falla de comunicación con robot**».

### 3.5 Datos de la red (completar en la mesa)

| Dato | Valor | Verificado |
|---|---|---|
| IP del PLC (interfaz PROFINET) | PENDIENTE | ☐ |
| Máscara | PENDIENTE | ☐ |
| IP del PC Ubuntu en la red de la mesa (`RemoteAddress`) | PENDIENTE | ☐ |
| Puerto | 2000 | ✔ |

---

## 4. Configuración en TIA Portal (paso a paso)

Verifica cada paso compilando: la versión de TIA Portal y el firmware de la CPU cambian nombres y parámetros.
Anota la versión exacta (TIA Portal Vxx, firmware de la CPU) en el informe.

1. **Proyecto y dispositivo:** nuevo proyecto → Agregar dispositivo → CPU **1212C AC/DC/Rly**, con la referencia exacta de la placa (6ES7 212-1BE40-0XB0 u otra: **verificar en la CPU real**) y su firmware. Los módulos de ampliación montados **no se usan** en este proyecto.
2. **Interfaz PROFINET:** Propiedades → Interfaz PROFINET → Direcciones Ethernet → subred y la IP del PLC (sección 3.5). El HW-ID de la interfaz (normalmente **64**, «Local~PROFINET_interface_1») es el `InterfaceId` de la conexión.
3. **Protección y seguridad:** no hace falta PUT/GET; la comunicación es OUC. Deja el acceso completo solo si el docente lo pide.
4. **Marcas de sistema y de ciclo:** opcional. Si las activas (p. ej. `%MB0` de ciclo), no uses su bit de 10 Hz como vida: la vida debe alternar **en cada envío**. Es más claro un `TON` de 100 ms que dispare el envío y alterne la vida.
5. **Tabla de variables PLC** (nombres del contrato, sin prefijos). Las direcciones de E/S salen de la verificación en el tablero:
   - Entradas: I0.0–I0.5 son P1…P6 (orden PENDIENTE), I0.6 la seta (NC) e I0.7 la marcha.
   - Salidas: Q0.0–Q0.5 son MA, MB, MC, CW, CZ y CX (orden PENDIENTE).
   - Marcas o DB: `PLC_CajaEnLectura`, `PLC_ModoCiclico`, `PLC_ResultadoRecibido`, `PLC_Emergencia`, `RB_*`, `Etapa_GRAFCET` (UInt), `Fase_Robot` (UInt), `Enlace_Robot` (Bool), contadores y temporizadores ajustables.
6. **Tipos y DB de comunicación:**
   - `UDT_Celda`: `Palabra0 : Word; Palabra1 : UInt;`.
   - `DB_Celda`, **no optimizado** (Propiedades → Atributos → desmarcar «Acceso optimizado al bloque»): `tx : "UDT_Celda"` (PLC → PC) y `rx : "UDT_Celda"` (PC → PLC).
   - Alternativa equivalente: dos `Array[0..3] of Byte`, armando los bytes a mano según la sección 3.
7. **FB de comunicación** (`FB_Celda_PC`, en SCL; un ejemplo sin compilar está en `docs/celda_profinet/LADO_PLC.md` §6):
   - **Conexión** `TCON_IP_v4` (estático en el FB o en un DB):

     | Campo | Valor |
     |---|---|
     | `InterfaceId` | 64 |
     | `ID` | 1 |
     | `ConnectionType` | 16#0B (TCP) |
     | `ActiveEstablished` | TRUE |
     | `RemoteAddress` | IP del PC Ubuntu |
     | `RemotePort` | 2000 |
     | `LocalPort` | 0 |

   - **Envío** `TSEND_C`: `REQ` = pulso de 100 ms, `CONT := TRUE`, `LEN := 4`, `CONNECT := conexión`, `DATA := "DB_Celda".tx`. Alternar `tx.Palabra0.%X15` (vida) en cada envío.
   - **Recepción**: `TRCV_C` (o `TRCV` con el mismo `ID` si la conexión la abre `TSEND_C`) con `EN_R := TRUE`, `LEN := 4`, `ADHOC := FALSE`, `DATA := "DB_Celda".rx`. Al recibir (`NDR`): copiar los bits `RB_*` y `Fase_Robot`, y vigilar el cambio de vida.
   - **Vigilancia**: `TON` de 1 s que se reinicia cada vez que cambia la vida recibida. `Enlace_Robot := NOT vencido`.
   - **Errores** de `TSEND_C`/`TRCV_C`: guardar `STATUS` para diagnóstico (el HMI lo puede mostrar). Ante error, `TSEND_C` reintenta la conexión solo mientras `CONT = TRUE`.
   - **Dos bits de resultado a la vez** → tratar como «no seguro».
8. **OB1:** llamar al FB de comunicación en **cada ciclo**, antes de la secuencia; después, la secuencia (GRAFCET) y los enclavamientos.
9. **Secuencia (GRAFCET):**
   - Implementarla en SCL o LADDER con una variable de etapa (`Etapa_GRAFCET`) que se envía en `tx.Palabra1`.
   - Usar las mismas etapas en el HMI y en el informe.
   - En `PLC_Emergencia` y en falla, apagar salidas y volver a reposo según 7.1.
10. **HMI:** el panel o WinCC que defina el docente (puede ser simulado), con los elementos de la sección 1. Hay una skill disponible para diseñar HMI Siemens (`diseno-hmi-siemens`) si la sesión la tiene.
11. **Compilar** hardware y software sin errores ni advertencias relevantes, y **exportar** el programa comentado por segmentos (entregable 4).

---

## 5. Pruebas sin robot (en Windows, con la CPU real)

PLCSIM normal **no** hace comunicación TCP con un programa externo. Prueba con la **CPU real** conectada al PC con
Windows, en la misma subred:

1. En el PC con Windows: `python proyecto\plc_s7_1200\herramientas\pc_robot_simulado.py` (solo Python 3, sin instalar nada).
   - **Qué hace:** emula el lado robot con el mismo telegrama: servidor en el puerto 2000, envío cada 100 ms y vida; responde el handshake (lectura 1 s, colores en secuencia negro → blanco → no seguro, retiro de 4 s para la negra).
   - **Qué imprime:** cada cambio, con los bytes en binario.
   - **Opciones:** `--colores blanco`, `--lectura 1`, `--retiro 4`, `--puerto 2000`.
2. Pon temporalmente en `RemoteAddress` del PLC la IP del PC con Windows. Firewall de Windows: permitir Python o abrir el puerto TCP 2000 entrante.
3. **Comprobar:**
   - el emulador dice «PLC conectado»;
   - los bits que imprime coinciden con lo que pasa en la mesa o en el HMI;
   - la vida del PLC alterna (si no, el emulador marca «SIN ENLACE»);
   - el PLC ve `RB_Listo` y la fase del robot.
4. **Prueba de referencia ya hecha en Ubuntu** (3/12): el emulador contra el PLC simulado del repositorio hizo tres ciclos completos (negra con retiro, blanca, no segura). Los bytes observados confirman la sección 3: `PLC_CajaEnLectura` sola = `00000000 00000001`, solo vida = `10000000 00000000`.

## 6. Prueba con el PC Ubuntu (el día de la integración)

En el PC Ubuntu (lo maneja el usuario; tú no lo ejecutas):

- `brazo celda-io` (diagnóstico): escucha el puerto 2000, imprime lo que manda el PLC y responde con todo en 0 (`RB_Listo = 0`). Nunca mueve el robot.
- `brazo celda --simulado`: toda la celda sin robot ni PLC (demo).
- Con el robot: `brazo sesion` y, en otra terminal, `brazo celda`. En RViz → pestaña «Celda» → **Habilitar**.

## 7. Protocolo de pruebas (entregable 7)

Para cada caso: resultado esperado, resultado observado, conformidad, y una foto o video. Los casos mínimos:

| Caso | Qué hace el PLC | Qué hace el robot (ya implementado) |
|---|---|---|
| Caja negra (normal) | rama A; espera el flanco de `RB_RetiroCompleto` | lee negro, la retira y pone `RB_RetiroCompleto` |
| Caja blanca | rama C con `RB_FueraDeZona`; termina junto a MA | lee blanco; no se mueve |
| Lectura no segura | rama B; recircula por CZ y vuelve a lectura | responde no seguro |
| Modo cíclico | `PLC_ModoCiclico = 1`; la negra se recircula | no retira; informa el color |
| Emergencia | seta → todo apagado, `PLC_Emergencia = 1`, alarma | cancela, borra resultados, `RB_Listo = 0` |
| Falla de comunicación | desconectar el cable o parar `brazo celda` → la mesa se detiene y el HMI muestra «Falla de comunicación con robot» | fase 12 (sin enlace) |
| Robot no responde (`T_Robot`) | con el emulador `--lectura 20` → falla a los 15 s | — |
| Dos resultados a la vez | forzarlo (solo en prueba) → tratado como no seguro | el robot real nunca lo hace |

## 8. Archivos del repositorio que importan

| Archivo | Para qué |
|---|---|
| `proyecto/plc_s7_1200/Proyecto_Final_Clasificacion_Cajas.pdf` | enunciado completo |
| `proyecto/docs/CELDA_PROFINET.md` | contrato (fuente de verdad) |
| `proyecto/docs/celda_profinet/LADO_PLC.md` | guía del lado PLC, SCL de ejemplo, checklist |
| `proyecto/plc_s7_1200/herramientas/pc_robot_simulado.py` | emulador del lado robot (Windows/Linux) |
| `proyecto/plc_s7_1200/*.scl`, `*.udt` | diseño TCP **anterior** (otro telegrama, 36/68 B): solo como referencia de TCON/TSEND_C/TRCV; **no** usar su telegrama |
| `proyecto/ros2_ws/src/irb120_control/irb120_control/celda_profinet/` | implementación ROS (telegrama.py, senales.py, maquina.py, logica_plc.py = el PLC simplificado) |

**Cómo traer estos archivos a la rama `proyectoPLC`:**

- Los de la tabla están en la rama `proyectoRobot`. Cuando el usuario la suba:

  ```
  git fetch origin
  git checkout proyectoPLC
  git checkout origin/proyectoRobot -- proyecto/docs/CELDA_PROFINET.md proyecto/docs/celda_profinet proyecto/docs/historico/TRASPASO_WINDOWS_TIA_PORTAL.md proyecto/plc_s7_1200
  git commit -m "Contrato de la celda y herramientas traídos de proyectoRobot"
  ```

- Lo ideal es fusionarlos también en `develop`, para que las dos ramas compartan el contrato.

## 9. Plan de trabajo con subagentes (en Windows)

Trabaja por fases. Haz un commit en `proyectoPLC` al cerrar cada fase. Lanza **un subagente a la vez**.

1. **Lectura (Haiku):**
   - Leer el PDF, `CELDA_PROFINET.md` y `LADO_PLC.md`.
   - Resumir en 1 página: E/S, temporizadores, secuencia, ramas, enclavamientos y emergencia.
   - Listar qué falta verificar en el tablero.
2. **Diseño (tú, Opus):**
   - Tabla de variables (con direcciones PENDIENTES).
   - Lista de etapas GRAFCET con sus transiciones, incluidos modo cíclico, emergencia y fallas, y su número de etapa (lo que viaja en `tx.Palabra1`).
   - Revisar la tabla con el usuario antes de programar.
3. **Comunicación (Sonnet):**
   - `UDT_Celda`, `DB_Celda` no optimizado y `FB_Celda_PC` en SCL según la sección 4.7. Exportar las fuentes `.scl`/`.udt` a `proyecto/plc_s7_1200/celda/`.
   - El usuario lo importa en TIA Portal y lo compila; tú corriges los errores que te pegue.
   - Probar con el emulador (sección 5).
4. **Secuencia (Sonnet, con revisión tuya):**
   - FB de la secuencia en SCL: GRAFCET, temporizadores ajustables, enclavamientos, vigilancias, emergencia y contadores.
   - Comentarios por segmento.
5. **HMI (Sonnet o la skill `diseno-hmi-siemens`):**
   - Pantallas, animaciones, alarmas y ajustes de temporizadores.
   - Lista de las variables que conecta el HMI.
6. **Pruebas y documentos (Sonnet):**
   - Protocolo de la sección 7.
   - Capturas de la configuración de red y de la conexión.
   - Actualizar `LADO_PLC.md` con lo verificado: IPs, direcciones, versión de TIA y firmware.
7. **Revisión final (tú):**
   - Contrastar el programa con la sección 3, regla por regla.
   - Compilar sin errores.
   - Repasar los entregables 9.1.

**Cuidado con la memoria y los tiempos:** pide a los subagentes informes de ≤ 400 palabras, no les hagas correr
procesos largos en paralelo y guarda (commit) al final de cada fase.

## 10. Estado del lado robot (para tu contexto, no lo modifiques)

- **Nodos ROS listos y probados en simulación:** `irb120_profinet_io` (TCP), `irb120_celda_robot`, `irb120_color` y el PLC simulado. Pasan 71 pruebas offline de la celda.
- **Pestaña «Celda» en RViz:** LEDs de las 10 señales, fase, contadores, habilitar, acusar y botones de color manual (negra/blanca/no segura).
- **Pendiente en la mesa** (lado robot): medir la zona prohibida (CW + cinta 2) y la postura «fuera de zona», grabar las trayectorias de retiro y confirmar la señal de la pinza. La fuente de color por defecto es **manual** (botones en RViz); la cámara es opcional.
- **El robot también tiene ahora un modo EGM** (4 ms) además de RWS, para seguimiento con visión. No afecta al PLC.
