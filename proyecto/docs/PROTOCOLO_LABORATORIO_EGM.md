# Protocolo de laboratorio: primera prueba de EGM en el IRB 120 (lunes 30/11/2026)

Objetivo del día: **confirmar en el robot real que el modo EGM funciona igual que el modo RWS** (Mover y
Trayectorias por EGM a 4 ms) y dejar **evidencia**. Si sobra tiempo, cerrar los pendientes del modo RWS
(v5 con `MoveL`, trayectorias y movimientos vistosos en el robot).

Referencias: [EGM_SEGUIMIENTO.md](EGM_SEGUIMIENTO.md) (cómo funciona y cómo se comprueba EGM),
`brazo ayuda` (pasos del FlexPendant), [CELDA_PROFINET.md](CELDA_PROFINET.md) (el PLC no se prueba hoy).

> **Seguridad, antes que nada.** Docente presente. Nadie dentro del alcance del brazo. Las paradas reales son
> el **habilitador**, **Stop**, **Motors Off** y el **paro de emergencia**: Ctrl-C en la PC **no** detiene el
> robot. Todo empieza en **manual reducido con el habilitador**. AUTO solo con la autorización del docente
> (pendiente la firma GO/P7). Velocidad 10 %. Ante cualquier duda: soltar el habilitador.

## 0. La noche anterior (en casa, sin robot)

| ☐ | Qué | Cómo | Debe dar |
|---|---|---|---|
| ☐ | Chequeo completo | `brazo prelab` (≈ 5 min) | «Todo listo para el laboratorio» (todo BIEN) |
| ☐ | Ensayo con ventanas | `brazo egm --simulado` → pestaña «EGM» → Activar; Enviar J6 +20°; vistosa 10 al 30 % | 250 Hz, LLEGADA, trayectoria terminada |
| ☐ | Ensayo de la evidencia | con lo anterior abierto: `brazo egm-verificar --simulado` | «EGM confirmado: … 250 Hz …» + JSON y PNG |
| ☐ | Memoria libre | cerrar ChatGPT/Codex, `openclaw` y el bot de trading antes de la sesión | `free -h`: ≥ 3 GB disponibles |
| ☐ | Material | laptop cargada + cargador, adaptador USB-Ethernet, cable de red, esta hoja impresa | — |
| ☐ | Autorización | confirmar con el docente: hoy se usa manual reducido; AUTO solo si lo autoriza | — |

Repartir los papeles (anotar nombres): **FlexPendant** (habilitador y paro) ______ · **PC** ______ ·
**Registro y evidencia** ______.

## 1. Bloque A · Enlace y estado (solo lectura, ≈ 10 min)

Cable al puerto **X2 (Service)** del IRC5. Llave en **manual reducido**, motores OFF.

| ☐ | Paso | Comando | Debe dar | Si no |
|---|---|---|---|---|
| ☐ | A1 | `brazo enlace` | IP 192.168.125.x en la PC, ping OK, puerto 80 ABIERTO | reconectar el cable directo a la PC; esperar el DHCP |
| ☐ | A2 | `brazo estado` | modo, motores, RAPID y ángulos; lista de lo que FALTA | — |
| ☐ | A3 | `brazo respaldar` | copia de los módulos en `rapid/respaldo_controlador/<fecha>` | no seguir sin respaldo |

## 2. Bloque B · ¿El robot puede hacer EGM? (solo lectura, ≈ 5 min)

| ☐ | Paso | Comando | Debe dar |
|---|---|---|---|
| ☐ | B1 | `brazo egm-configurar --solo-leer` | RobotWare, **Opción EGM (689-1): si**, y el dispositivo UDPUC `ROB_1` |

Decisión:

- **Opción 689-1 = no** → el robot no tiene EGM: no se puede hacer EGM. Pasar al **Bloque F** (pendientes RWS)
  y avisar al docente.
- **= desconocido** → comprobar en el FlexPendant: ABB → Información del sistema → Opciones de software.
- **UDPUC `ok`** → saltar el Bloque C (hacer solo C3 y C4).
- **UDPUC `ausente` o `distinto`** → Bloque C.

## 3. Bloque C · Preparar el IRC5 desde la PC (≈ 15 min, una sola vez)

Requisitos: **llave en AUTO, motores OFF, RAPID parado** (esta parte no mueve el robot).

| ☐ | Paso | Qué | Debe dar | Si no |
|---|---|---|---|---|
| ☐ | C1 | `brazo egm-configurar` | respaldo previo → sube `SIOC_egm.cfg` → «Escriba SI» | anotar el mensaje (HTTP/endpoint) y cargar el `.cfg` a mano: FlexPendant → Panel de control → Configuración → Comunicación → Protocolo de transmisión (nombre `ROB_1`, tipo UDPUC, IP de la PC, puerto 6510) |
| ☐ | C2 | escribir `SI` (el controlador se reinicia, ≈ 2 min) | vuelve a responder; «Tras el reinicio: ok» | repetir `--solo-leer` |
| ☐ | C3 | se instala `LabEgm` (lo hace el mismo comando) | «LabEgm … instalado / ya está» | — |
| ☐ | C4 | FlexPendant: Editor de programas → módulo `LabEgm` → Depurar → **Comprobar programa** | **sin errores** | anotar línea y mensaje exactos → foto → no seguir con EGM (la sintaxis tiene dudas marcadas dentro del módulo) → Bloque F |

## 4. Bloque D · Primer EGM en manual reducido (≈ 20 min)

| ☐ | Paso | Qué | Debe dar |
|---|---|---|---|
| ☐ | D1 | Llave en **manual reducido**. PC: `brazo egm --manual` (una contraseña) | RViz con el panel; pestaña «EGM»: «sin datos»/0 Hz |
| ☐ | D2 | Pestaña «EGM» → **Activar EGM**; FlexPendant: **Conceder** el acceso remoto | registro: «EGM preparado en MANUAL: PP en LabEgm/ServidorEgm…» |
| ☐ | D3 | FlexPendant: habilitador a media posición → **Start** (mantenerlo) | pestaña «EGM»: **≈ 250 Hz**, paquetes subiendo, `MCI_RUNNING`, `MOTORS_ON`; el robot **no se mueve** (retiene) |
| ☐ | D4 | Otra terminal: `brazo egm-verificar --amplitud 1` (J6 ±1°, 10 s) | J6 oscila ±1°; «**EGM confirmado** … ≥ 200 Hz …»; JSON + PNG en `docs/conexion_abb/evidencias/` |
| ☐ | D5 | `brazo egm-verificar` (±2°) | igual; guardar la evidencia |

Si en D3 la frecuencia queda en 0: ver la tabla de la sección 8. Si el robot hace algo inesperado: **soltar el
habilitador**.

## 5. Bloque E · EGM igual que RWS (≈ 25 min, habilitador sostenido, 10 %)

| ☐ | Paso | Qué | Debe dar |
|---|---|---|---|
| ☐ | E1 | «Mover»: J6 +5° → Enviar | movimiento suave; «LLEGADA confirmada … error máximo ≤ 0,02°» |
| ☐ | E2 | «Mover»: J1 +10°, luego volver | igual |
| ☐ | E3 | «Mover»: pose por IK (subir 30 mm en z) → Enviar | llega; verificación tras la llegada dentro de tolerancia |
| ☐ | E4 | Cancelar a mitad de un movimiento largo (J1 +30°) | **frena al instante** (con RWS esperaba al final del tramo) |
| ☐ | E5 | «Trayectorias» → `10_saludo` al 10 % | todos los tramos con LLEGADA; «Trayectoria terminada» |
| ☐ | E6 | Pausar y Reanudar en una vistosa (`13_ocho`) | se detiene en el punto de paso y sigue |
| ☐ | E7 | Pestaña «EGM» → **Desactivar** | 0 Hz; panel en modo RWS; PP vuelve a `ServidorPC` |
| ☐ | E8 | Con RWS: «Mover» J6 −5° (Start de ServidorPC como siempre) | funciona por RWS: nada se rompió |

## 6. Bloque F · Pendientes del modo RWS (si queda tiempo)

| ☐ | Paso | Qué | Debe dar | Si no |
|---|---|---|---|---|
| ☐ | F1 | `brazo sesion` (instala la **v5**, nunca probada en el robot) | sesión abierta, módulo v5 | `brazo sesion --v4` (respaldo probado) |
| ☐ | F2 | Trayectoria con un tramo **lineal** (MoveL) al 10 % | recta del TCP; LLEGADA | anotar el error; seguir con v4 |
| ☐ | F3 | Vistosas 10–14 al 10 % | terminadas, TCP ≥ 479 mm | — |
| ☐ | F4 | Varias posturas cerca de los límites (lectura FK frente al controlador) | error mediano del orden de las pruebas anteriores | — |

## 7. AUTO (solo con autorización del docente)

Cerrar la sesión manual (Ctrl-C) y abrir `brazo egm` (sin `--manual`): guía la llave a AUTO y Motors On como
`brazo sesion`. Repetir D2–E5 (en AUTO la PC arranca `ServidorEgm` sola, sin habilitador). Nadie al alcance
del brazo; la mano sobre el paro.

## 8. Si algo falla

| Síntoma | Causa probable | Qué hacer |
|---|---|---|
| Pestaña «EGM» en 0 Hz tras Start | UDPUC con otra IP o puerto; la PC no está en 192.168.125.x; firewall | `brazo egm-configurar --solo-leer`; `brazo enlace`; `brazo prelab` (paso del firewall) |
| FlexPendant: error de comunicación UDPUC (`ERR_UDPUC_COMM`) | el nodo EGM no responde | revisar `salidas/egm/nodo_egm.log`; reiniciar `brazo egm` |
| «retenido: robot_no_listo» | motores OFF o RAPID parado | habilitador/Start; Motors On en AUTO |
| «retenido: seguimiento» o «salto» | la consigna se alejó > 15° de la medida, o un objetivo > 40° | bajar la velocidad; mandar destinos más cercanos |
| «retenido: altura» | el TCP bajaría de 479 mm | es la regla de seguridad: elegir otro destino |
| «Comprobar programa» marca error en `LabEgm` | argumento opcional no admitido en este RobotWare | foto del error; quitar el argumento marcado como DUDA en el módulo (con el docente) o seguir solo con RWS |
| `egm-configurar` falla al cargar o reiniciar | endpoint RWS distinto en este RobotWare | cargar el UDPUC a mano (C1) y reiniciar desde el FlexPendant |
| Lento o la app se cierra | poca memoria en la laptop | cerrar las otras aplicaciones; no abrir el Estudio |

## 9. Al terminar

| ☐ | Qué |
|---|---|
| ☐ | EGM desactivado; motores OFF; llave en manual |
| ☐ | Evidencias: `docs/conexion_abb/evidencias/egm_verificacion_*.json/.png` y `salidas/egm/*.log` |
| ☐ | Anotar en esta hoja los resultados y anomalías (con hora) |
| ☐ | `git add` de las evidencias y commit en `proyectoRobot` |

## Registro de resultados

| Paso | Resultado (✔/✘) | Hz / error / observación | Hora |
|---|---|---|---|
| B1 opción 689-1 | | | |
| C4 Comprobar programa | | | |
| D3 250 Hz | | | |
| D4/D5 EGM confirmado | | | |
| E1–E3 Mover por EGM | | | |
| E4 Cancelar | | | |
| E5–E6 Trayectorias por EGM | | | |
| E7–E8 Vuelta a RWS | | | |
| F1–F4 Pendientes RWS | | | |
