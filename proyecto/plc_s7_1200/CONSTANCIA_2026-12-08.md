# Constancia: comunicación PLC ↔ PC Ubuntu y HMI (8 de diciembre de 2026)

Qué se envían el PLC y la PC, qué se corrigió, qué se probó y cómo probarlo en Ubuntu. Si otro documento de esta carpeta dice algo distinto, vale este.

## 1. Conexión

| Equipo | IP | Papel |
|---|---|---|
| PLC S7-1212C | 192.168.125.30 | cliente TCP: es quien llama |
| PC Ubuntu | **192.168.125.69**, puerto **2000** | servidor TCP: espera al PLC |
| HMI KTP400 | 192.168.125.67 | lee y escribe en el PLC |
| Robot ABB (IRC5) | 192.168.125.1 | lo maneja Ubuntu con ROS |

Máscara 255.255.255.0 en todos. El destino se cambia en el bloque `DB_ConfigCom` del PLC.

Hay una sola conexión TCP y por ella van los dos sentidos. Cada lado envía **4 bytes cada 100 ms** (valor nominal): dos palabras de 16 bits, con el byte alto primero (big-endian).

| Bytes | Contenido |
|---|---|
| 0 y 1 | palabra de señales. El bit 15 es la **vida** |
| 2 y 3 | un número: etapa del PLC, o fase del robot |

La **vida** cambia entre 0 y 1 en cada envío. Si un lado no la ve cambiar durante 1 segundo, da el enlace por perdido. Por eso el primer byte alterna entre `80` y `00`, y es normal.

## 2. Qué envía el PLC a la PC

| Bit | Señal | Vale 1 cuando |
|---|---|---|
| 0 | `PLC_CajaEnLectura` | hay una caja en posición y el PLC pide el color (etapa 3) |
| 1 | `PLC_ModoCiclico` | el modo es cíclico: el robot no retira la caja |
| 2 | `PLC_ResultadoRecibido` | el PLC ya tomó el color (etapa 4) |
| 3 | `PLC_Emergencia` | la parada de emergencia está activa |
| 15 | vida | alterna en cada envío |

Etapas que viajan en la segunda palabra:

| Etapa | Qué hace la mesa |
|---|---|
| 0 | reposo |
| 1, 2 | lleva la caja a la posición de lectura |
| 3 | espera el color |
| 4 | color recibido, espera que la PC lo borre |
| 10 | caja negra: espera que el robot la retire |
| 20, 21, 22 | el cilindro CW empuja y retorna |
| 30, 31, 32, 33 | recircula por la cinta 3 y el cilindro CZ |
| 40, 41, 42 | salida blanca por las cintas 3 y 1 |
| 43, 44 | modo cíclico: CX devuelve la caja |
| 45 | espera que el operador retire la caja |
| 90 | falla: todo detenido |

## 3. Qué envía la PC al PLC

| Bit | Señal | Vale 1 cuando |
|---|---|---|
| 0 | `RB_Listo` | el robot puede trabajar |
| 1 | `RB_ResNegro` | la caja es negra |
| 2 | `RB_ResBlanco` | la caja es blanca |
| 3 | `RB_ResNoSeguro` | la lectura no es segura: la caja recircula |
| 4 | `RB_RetiroCompleto` | el robot terminó de retirar la caja. Se mantiene hasta la siguiente |
| 5 | `RB_FueraDeZona` | el brazo está fuera de la zona. Sin esto, CW no empuja |
| 15 | vida | alterna en cada envío |

Solo puede haber **un** bit de resultado a la vez. Si llegan dos, el PLC lo trata como no seguro. Sin enlace, el PLC pone todas estas señales en 0.

Fases que viajan en la segunda palabra: 0 deshabilitada, 1 espera caja, 2 lectura, 3 resultado, 4 borrado, 5 retiro, 10 emergencia, 11 falla, 12 sin enlace.

## 4. Conversación por cada caja

1. PLC: `PLC_CajaEnLectura = 1` (etapa 3).
2. PC: lee el color y pone un solo bit de resultado.
3. PLC: `PLC_ResultadoRecibido = 1` (etapa 4).
4. PC: borra el resultado.
5. PLC: sigue según el color.
   - **Negra, modo normal:** etapa 10. La PC pone `RB_FueraDeZona = 0`, el robot retira la caja y la PC responde `RB_FueraDeZona = 1` y `RB_RetiroCompleto = 1`.
   - **Blanca, o negra en modo cíclico:** salida blanca.
   - **No segura:** recircula y se vuelve a leer.

Ejemplos, con la vida en 1:

| Sentido | Bytes | Significado |
|---|---|---|
| PLC → PC | `80 00 00 00` | en reposo |
| PLC → PC | `80 01 00 03` | caja en lectura, etapa 3 |
| PLC → PC | `80 04 00 04` | resultado recibido, etapa 4 |
| PLC → PC | `80 08 00 00` | emergencia activa |
| PC → PLC | `80 21 00 01` | listo, fuera de zona, espera caja |
| PC → PLC | `80 25 00 03` | lo mismo, y la caja es blanca |
| PC → PLC | `80 23 00 03` | lo mismo, y la caja es negra |
| PC → PLC | `80 29 00 03` | lo mismo, y la lectura no es segura |
| PC → PLC | `80 31 00 01` | retiro completo |

**Hoy**, en las pruebas, las respuestas de la PC las genera un programa de Python. **Con el robot**, las mismas señales las enviará el nodo de ROS (`brazo.sh celda`): el color según la lectura, y el retiro y la zona según el movimiento del brazo. El telegrama no cambia. En el código está en [telegrama.py](../ros2_ws/src/irb120_control/irb120_control/celda_profinet/telegrama.py).

## 5. Cómo probarlo en Ubuntu

Los programas de prueba solo necesitan Python 3. Comandos desde la raíz del repositorio, en la rama `proyectoPLC`. Los tres servidores (los dos de abajo y `brazo.sh celda`) usan el puerto 2000, así que **solo uno a la vez**.

```bash
ip -br a                       # debe aparecer 192.168.125.69
ping -c 3 192.168.125.30       # el PLC responde
cd proyecto/plc_s7_1200/herramientas
```

**a) Solo ver lo que envía el PLC:**

```bash
python3 recibir_plc.py
```

Responde siempre `RB_Listo = 0`. Con el selector del HMI en AUTO habrá alarma de comunicación aunque el enlace funcione. Es lo esperado.

**b) Los dos sentidos, señal por señal, con la mesa quieta (no pulsar MARCHA):**

```bash
python3 pc_robot_simulado.py --manual
```

Se escribe un número y Enter: `1` Listo, `2` Negro, `3` Blanco, `4` No seguro, `5` Retiro completo, `6` Fuera de zona. Repetirlo la apaga. La señal debe verse en la pantalla Robot del HMI, columna ROBOT → PLC. `f 7` manda la fase 7, `0` apaga todo y `q` sale con un resumen.

**c) Ciclo completo automático (se mueven cintas y cilindros):**

```bash
python3 pc_robot_simulado.py --colores blanco
```

Selector en AUTO, RESET, MARCHA y una caja. Al salir con Ctrl+C, el resumen debe decir FUNCIONA en los dos sentidos.

> **Cuidado con b) y c):** el programa no mueve el robot, pero le dice al PLC que está listo y fuera de zona. El robot real debe estar parado y lejos de la mesa.

**d) Sin PLC, en una sola computadora.** Dos terminales en `herramientas`:

```bash
python3 pc_robot_simulado.py --host 127.0.0.1
```
```bash
python3 plc_virtual.py
```

`plc_virtual.py` ejecuta los bloques ladder exportados de TIA y envía el telegrama por TCP. Debe terminar en `TODO OK`.

**e) Con ROS y el robot.** Desde `proyecto/ros2_ws`, en dos terminales: `bash brazo.sh sesion` y `bash brazo.sh celda`. Requisitos en [IRC5_ROBOT.md](../docs/celda_profinet/IRC5_ROBOT.md).

### Si no conecta

| Qué se ve | Qué revisar |
|---|---|
| El ping falla | cable, switch, IP y máscara de Ubuntu |
| Hay ping pero no conecta | PLC en RUN, IP .69 en Ubuntu, y `sudo ufw status`. Si está activo: `sudo ufw allow from 192.168.125.30 to any port 2000 proto tcp` |
| El puerto está ocupado | `ss -ltnp 'sport = :2000'` |
| Conecta y se corta | anotar "Estado com." en la pantalla Robot del HMI |

## 6. Qué se hizo

**PLC**
- **Pulsos de tiempo:** los temporizadores que se reiniciaban con su propia salida casi nunca daban el pulso. En el emulador, eso impedía establecer el enlace. Ahora la salida pasa por una marca, en el envío, el reinicio y las animaciones.
- **Conexión que se cortaba sola:** en el laboratorio, el PLC real conectaba y cortaba a los 0,03 s sin enviar datos. Las marcas `pulsoEnvio` y `pulsoReinicio` de `FB_Celda_PC_LAD` eran temporales y no conservan su valor entre ciclos, así que la orden de reiniciar la conexión quedaba activa. Ahora son estáticas. Hay que cargar el bloque y su DB (`DB_CeldaPC_LAD`).
- **Modo cíclico:** queda fijo mientras se lee la caja (etapas 3 y 4). Así el PLC y el robot deciden lo mismo aunque el operador lo cambie en ese momento.
- **IP del PLC:** ahora es .30. Antes era .69, la misma que la PC Ubuntu.

**HMI**
- Pantalla **Ajustes** nueva: diez tiempos, modo sin robot y resultado manual.
- Menú, Alarmas, Usuarios y la barra de Proceso con el mismo diseño que las demás. El botón de alarmas es RESET.
- Tres usuarios: Operador, Supervisor y Administrator. Las contraseñas no se anotan aquí porque el repositorio es público.
- El modo sin robot se elige en Ajustes (FORZADO). **Con el robot real debe estar en AUTO.**

![Menú, Ajustes, Usuarios y Alarmas](pantallas_hmi_2026-12-08.png)

**Python**
- `pc_robot_simulado.py`: modo `--manual` y resumen de los dos sentidos.
- `plc_virtual.py`: nuevo, hace de PLC para probar sin la mesa. Las variables temporales entran con un valor cualquiera (`--temporales 0` o `1`), para detectar el error de la conexión.

## 7. Archivos

| Archivo | Qué es |
|---|---|
| `herramientas/recibir_plc.py` | muestra lo que envía el PLC |
| `herramientas/pc_robot_simulado.py` | intercambio en los dos sentidos |
| `herramientas/plc_virtual.py` | PLC emulado |
| `bloques_tia_2026-12-08/PLC_1/` | bloques corregidos, exportados de TIA en XML |

El proyecto que se carga al PLC y al HMI está **solo en la laptop Windows**: `comunicacion_SIM_2026-12-08/comunicacion_SIM.ap20` (TIA Portal V20). El anterior, `comunicacion/comunicacion.ap20`, no tiene estas correcciones.

## 8. Qué está probado y qué falta

**Probado en la laptop**
- PLC y HMI compilan con 0 errores y 0 advertencias.
- Pantallas y permisos de los tres usuarios, con PLCSIM y el simulador del HMI.
- Telegrama por TCP con el PLC emulado: ciclos con los tres colores, sin robot, cíclico, emergencia, falta de caja, pérdida de enlace y cambio de modo durante la lectura.
- Modo manual: las seis señales y la fase llegaron al PLC emulado.

PLCSIM no puede enviar TCP a otra PC con un S7-1200. Por eso el envío se probó con el PLC emulado.

**Visto en el laboratorio (8 de diciembre)**
- PLC, panel y robot responden al ping desde la IP .69.
- El PLC real llama al puerto 2000. Con el bloque anterior cortaba enseguida, sin enviar telegramas.
- El bloque corregido compila con 0 errores y 0 advertencias y pasa todos los casos del emulador.

**Falta en la mesa**
- Celda con ROS y robot. El PLC con el bloque corregido, el panel y la PC Ubuntu ya se probaron juntos en los dos sentidos: ver la sección 9.
- Confirmar el inicio de sesión de Operador y Administrator en el panel real (Supervisor se usó en la sección 9 para cambiar Ajustes).
- Afinar los tiempos de Ajustes, que son valores iniciales y no tienen límite mínimo ni máximo.
- Algunos textos propios del panel siguen en inglés (Login, User, Password).

## 9. Pruebas en la mesa con el PLC real (8 de diciembre, 21:06 a 21:30)

PLC y panel reales, con la PC Ubuntu haciendo de robot (`pc_robot_simulado.py`). El robot no se movió ni se leyó: solo se le hizo ping.

### Red

- El PLC, el panel y el IRC5 responden al ping. Puerto 2000 libre y cortafuegos de Ubuntu apagado.
- La PC recibió la .203 por DHCP. Hubo que agregar la .69 a mano. Es temporal: se pierde al reiniciar o desconectar el adaptador.

```bash
sudo ip addr add 192.168.125.69/24 dev enx00e04c36006d
```

### Comunicación

| Prueba | Resultado | Cómo se comprobó |
|---|---|---|
| PLC → PC, 4 minutos seguidos | 2238 telegramas en una sola conexión, sin cortes. Periodo medio 107 ms (79 a 134). La vida alternó siempre | registro de la PC |
| Emergencia (bit 3) | pasa a 1 al presionar y a 0 al soltar | registro de la PC |
| PC → PLC, seis señales y fase 7 | llegan al panel | vistas por el operador en el panel |
| Intercambio del color, caja blanca | 5 de 5: pedido, `RB_ResBlanco`, `PLC_ResultadoRecibido` y borrado | registro de la PC |
| Ciclo completo, caja blanca, modo normal y AUTO | 1 completo (21:28:47 a 21:29:31). Etapas 1, 2, 3, 4, 21, 22, 40, 41, 42, 45 y 0 | registro de la PC y operador |

Resumen del programa al cerrar los ciclos, con una sola conexión:

```text
PLC → PC: 7685 telegramas, 7684 cambios del bit de vida. FUNCIONA
PC → PLC: 7685 telegramas enviados, 5 resultado(s) confirmados por el PLC. FUNCIONA
```

La etapa 20 no aparece en el registro porque dura menos que el periodo de envío.

Antes de estas pruebas, con el bloque anterior, el PLC cortaba la conexión: en un caso a los 0,03 s sin enviar datos, y en otro después de 62 telegramas. El primero se explica por las marcas temporales de `FB_Celda_PC_LAD` (sección 6), corregidas en el bloque que se cargó a las 20:36. Del corte a los 62 telegramas no se confirmó la causa; con el bloque corregido no se repitió.

### Por qué no terminaron los otros intentos

| Intento | Dónde paró | Causa |
|---|---|---|
| Primera marcha | no arrancó | faltaba RESET **después** de soltar la emergencia: la alarma queda guardada |
| 21:18 | etapa 1, a los 10 s | la caja no llegó a P6. Causa sin confirmar: en los demás intentos llegó en 6 o 7 s |
| 21:21 | etapa 30, a los 10 s | el PLC no pidió el color: todo indica que el panel seguía en FORZADO. Tomó la ruta de no segura y la caja no llegó a P3 a tiempo |
| 21:23, 21:24, 21:25 y 21:25:51 | etapa 40, a los 10 s | la caja avanzaba, pero necesita 11 s para llegar a P2 |

Con «Falla: sin caja» en 20000 ms, el ciclo terminó.

### Tiempos medidos en el ciclo completo

| Tramo | Tiempo |
|---|---|
| Inicio de la cinta 2 → P6 | 7 s |
| CW retraído → P2 | 11 s |
| P2 → P1 | 16 s |

- **«Falla: sin caja»** (`T_Vigilancia`): 10000 ms no alcanza. Con 20000 funciona, con 4 s de margen. Se propone 25000, sin probar. Hay que dejarlo también en el proyecto de TIA: el valor inicial de `DB_Receta` sigue en 10 s y no es remanente.
- Los tiempos de Ajustes van en **milisegundos**.
- La etapa 45 duró 1 s: el PLC vuelve a reposo cuando P1 deja de ver la caja. Falta confirmar si la retiró el operador o si la caja se pasó de P1. En ese caso, bajar «Parar en MA».

### Entradas y salidas comprobadas por el operador en la mesa

| Entrada | Señal | Salida | Actuador |
|---|---|---|---|
| I0.0 a I0.5 | P1 a P6 | Q0.0 | cinta 1 (MA) |
| I0.6 | marcha | Q0.1 | cinta 3 (MC) |
| I0.7 | emergencia (NC) | Q0.2 | cinta 2 (MB) |
| | | Q0.3 | CX |
| | | Q0.4 | CZ |
| | | Q0.5 | CW |

> **No cargar los bloques exportados en esta carpeta sin corregirlos.** `bloques_tia_2026-12-08/PLC_1/PLC tags/Tabla_Celda.xml` tiene direcciones anteriores: emergencia I0.6, marcha I0.7, MB Q0.1, MC Q0.2, CW Q0.3 y CX Q0.5. El programa correcto se cargó al PLC a las 20:36 desde Windows y falta volver a exportarlo.

### Qué sigue sin probar

- Resultados negra y no segura, y pérdida de enlace en pleno ciclo.
- Modo cíclico: CX no termina de salir (mecánico o de aire).
- Celda con ROS (`brazo.sh celda`) y robot.
- Zona prohibida y postura `fuera_de_zona` sin medir: `RB_FueraDeZona` todavía no es fiable. Además, según el programa exportado, **en FORZADO el cilindro CW empuja sin mirar esa señal**. Mantener el brazo lejos.
