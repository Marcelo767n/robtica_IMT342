# Presentación 16/12: el brazo con la cámara en UN comando

Laptop del brazo (la otra PC lleva TIA Portal). Todo en `~/Documentos/robtica_IMT342/proyecto/ros2_ws`.

## Antes (5 min)

1. Cable de red del robot y **cámara PS Eye por USB directo** a la laptop, con el cable sin tirar del soporte.
2. Controlador: llave en **AUTO**, **Motors ON**. Nadie dentro del alcance. **CW vacía**. Pieza verde del sensor en su sitio.
3. Que se vean los **ArUco 0, 3 y 5**: limpios, sin tapar.

## Con el panel (recomendado)

```bash
cd ~/Documentos/robtica_IMT342/proyecto/ros2_ws && ./brazo.sh tablero --real --sin-ros
```

http://127.0.0.1:8095 → **Control** → tarjeta «Celda automática»: contraseña RWS, velocidad, casilla «CW vacía y nadie dentro»,
**Verificar** (lista ✔/!/✘) e **INICIAR**. «Lo que hace» muestra el ciclo en vivo. **DETENER** para el programa (el robot: Stop).

## Con el PLC (el PLC avisa «caja detenida» y el robot actúa)

Marcar **«con PLC»** en la tarjeta INICIAR (o `./brazo.sh presentacion --plc`). Mismo telegrama que el 8/12: TCP, el PLC es cliente,
esta laptop es servidor en **192.168.125.69:2000**, 4 bytes por sentido.

1. PLC `PLC_CajaEnLectura = 1` → la cámara decide → `RB_ResNegro` / `RB_ResBlanco` / `RB_ResNoSeguro`.
2. PLC `PLC_ResultadoRecibido` → se borra el resultado.
3. Negra (modo no cíclico): el robot la retira al recipiente (`RB_FueraDeZona = 0`) y avisa `RB_RetiroCompleto = 1`.
   Blanca / no segura: el brazo no se mueve.

Antes, en el PLC (TIA Portal): cargar el proyecto vigente `comunicacion_SIM_2026-12-08/comunicacion_SIM.ap20` (el cargado el 8/12), `DB_ConfigCom.IpPC = 192.168.125.69`, puerto 2000. En la laptop, la IP .69
(`sudo ip addr add 192.168.125.69/24 dev enx00e04c36006d`). **En el HMI → Ajustes (Supervisor), «Falla: sin retiro» (`T_Retiro`) = 99999 ms (el máximo del HMI)**: viene en 60 s y un retiro a
velocidad 10 tarda más (el registro dice cuánto). `T_Robot` (15 s) alcanza. Panel en **AUTO**, no FORZADO. En «Lo que hace» debe salir «enlace con el PLC ACTIVO».
Ensayo sin nada: `./brazo.sh presentacion --ensayo --plc` (PLC simulado, cajas negra/blanca alternadas).

## El comando (sin panel)

```bash
cd ~/Documentos/robtica_IMT342/proyecto/ros2_ws && ./brazo.sh presentacion
```

- Escribir **AUTO** (confirma CW vacía y nadie en el alcance) y la **contraseña RWS** (una vez).
- Si RAPID estaba parado o en otro programa: la terminal lo dice; **Stop** si hace falta y **«Iniciar»** en el FlexPendant.
- Solo, sin preguntar nada más:
  1. Ubica la cámara con los ArUco (segundos). Si no los ve, **calibra con el robot** en versión rápida (~1,5 min, CW vacía).
  2. Abre la vista CW (http://127.0.0.1:8091) y toma el fondo de la CW vacía.
  3. Espera una caja: **poner la caja y retirar la mano**; a los 3 s de quieta el robot verifica, baja, agarra, la lleva **alta**
     hasta el recipiente con la MUÑECA QUIETA, baja en vertical, suelta y vuelve al reposo. Sigue con la caja siguiente.
- Velocidad: `--velocidad 15` por defecto (`--velocidad 10` más lento, máx. 30).

**Parar:** Stop o paro de emergencia. Ctrl-C en la PC NO detiene el robot. Ante cualquier fallo (no llegó, pinza, rechazo) el ciclo
se detiene solo; si quedó con la caja agarrada, terminar con RViz (`./brazo.sh sesion --v4`, siempre con `--v4`).

## Ensayo sin robot ni cámara

```bash
./brazo.sh presentacion --ensayo
```

## Qué se probó

| | Mesa real 15/12 | Solo simulación |
|---|---|---|
| Visión + calibración ArUco (cámara movida y remontada) | sí | |
| Verificación, agarre, recipiente (con «si» por paso) | sí, la caja cayó en el recipiente | |
| Ruta automática al recipiente (alta + vertical) y modo AUTOMÁTICO sin «si» | | **sí: falta probarlo en la mesa** |
| Calibración rápida (21 posturas) | | **sí: la completa (27) sí se probó** |

Recomendación: ensayar una vez en la mesa con `--velocidad 10` antes de presentar.

## Si algo falla

| Síntoma | Qué hacer |
|---|---|
| «SIN RED con el robot» | Cable; `sudo ip addr add 192.168.125.69/24 dev enx00e04c36006d` |
| «CÁMARA NO CONECTADA» | Reconectar el USB y volver a lanzar |
| «FALTA: RAPID corre otra rutina» | Stop en el FlexPendant; la cola arranca ServidorPC; «Iniciar» |
| La caja sale «no_seguro» | Algo fijo cambió en la CW: con la CW vacía, botón «Fondo: CW vacía» en la vista |
| Calibración rápida rechazada | `./brazo.sh vision-recalibrar --perfil ../salidas/vision/sesion_cw/perfil.yaml` (la completa) |
