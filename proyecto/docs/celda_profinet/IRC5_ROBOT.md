# Lado robot: qué necesita el IRC5 para la celda

Contrato: [`../CELDA_PROFINET.md`](../CELDA_PROFINET.md). Lado PLC: [`LADO_PLC.md`](LADO_PLC.md). Fragmento opcional:
[`rapid/celda/EIO_pinza_opcional.cfg`](../../ros2_ws/src/irb120_control/rapid/celda/EIO_pinza_opcional.cfg).

> **Estado: sin probar con el robot.** El nombre del archivo conserva «celda_profinet» por historia; la arquitectura vigente no usa
> PROFINET en el robot. Lo no medido va como «PENDIENTE (equipo, en la mesa)».

## 1. Arquitectura

```
PLC S7-1200 ──TCP, puerto 2000 (PLC cliente)──► PC Ubuntu (servidor) ──RWS──► IRC5
```

El IRC5 solo hace lo que ya hace con `brazo sesion`: atiende RWS y ejecuta el módulo `LabJointRws`. El PLC nunca lo ve.
No hace falta ninguna opción PROFINET, GSDML ni cambio de EIO (salvo la pinza, opcional).

## 2. Qué debe estar listo en el IRC5

1. RWS accesible (`192.168.125.1`, puerto de servicio), usuario UAS autorizado entregado por el docente (no se guardan contraseñas aquí).
2. Módulo `LabJointRws` cargado y RAPID en marcha como en `brazo sesion` (v4 probado; v5 sin probar en el robot, respaldo `brazo sesion --v4`).
3. Pinza (opcional): la secuencia de retiro necesita abrir/cerrar la pinza. **PENDIENTE (equipo, en la mesa):** confirmar qué señal real la acciona.
   Si es una DO existente, darle `Access Level = All`; si hay que crearla, usar `rapid/celda/EIO_pinza_opcional.cfg` (respaldo antes: `brazo respaldar`; cargar exige reinicio).
4. Robot en AUTO, motores ON y zona despejada, con el docente presente, antes de cualquier movimiento (`brazo celda` solo mueve si el docente lo autoriza).

## 3. Red

El PC necesita hablar con el robot (192.168.125.x) y con el PLC. Dos montajes posibles; **IP del PLC y del PC en la mesa: PENDIENTE (equipo, en la mesa)**:

| Montaje | Descripción |
|---|---|
| A. Dos conexiones en el PC | red del robot `192.168.125.x` (puerto de servicio del IRC5) y red de la mesa con el PLC (switch del tablero); IP del PC en la red del PLC |
| B. Un solo switch | robot, PLC y PC en la misma subred (p. ej. 192.168.125.0/24, con el IRC5 en 192.168.125.1); IP fija para PLC y PC |

El PLC (cliente) se conecta a la **IP del PC, puerto 2000**; esa IP la pone la rama PLC en su bloque de conexión. El PC debe tener IP fija en esa red y el cortafuegos abierto al puerto 2000 (`sudo ufw allow 2000/tcp` si `ufw` está activo; comprobarlo, no asumirlo).

## 4. Pruebas, en este orden

1. **Robot solo:** `brazo sesion --simulado` (sin robot), luego `brazo sesion` con el robot (como ya se hace).
2. **Enlace con el PLC, solo lectura:** `brazo celda-io` (comando de diagnóstico que añade otro agente; si no aparece en `brazo ayuda`, saltar). Con el PLC en RUN y su bloque de conexión activo, debe mostrar el telegrama recibido: palabra 0 (bits `PLC_*` y vida que alterna) y palabra 1 (etapa GRAFCET). Con forzados en TIA, verificar bit a bit.
3. **Celda completa:** `brazo celda` (máquina de estados del robot; habilitar desde la pestaña «Celda» del panel RViz). Primero sin mover (solo resultados), luego retiro con el docente. ROS_DOMAIN_ID 120 con el robot real.

La seguridad no depende del PC: seta de la mesa en el PLC; habilitador y paro del robot.

## 5. Resolución de problemas

| Síntoma | Causa probable | Qué hacer |
|---|---|---|
| El PLC no conecta (`ComStatus` de TCON con error) | IP/puerto mal, PC sin escuchar, cortafuegos, cable o subred distinta | Comprobar que `brazo celda`/`celda-io` esté escuchando en el 2000 (`ss -ltn`), `ping` entre PC y PLC, IP del PC en el bloque de conexión |
| Conecta pero la vida del PC no alterna en el PLC | el PC no responde (nodo caído) | Reiniciar el nodo; el PLC mostrará «Falla de comunicación con robot» tras 1 s |
| El PC no ve cambiar la vida del PLC | el PLC no envía o envía otro tamaño | Telegramas de **4 B** en cada sentido; revisar `LEN` en TSEND/TRCV |
| Bits corridos o negro/blanco invertidos | orden de bytes | Palabra 0 en big-endian: bits 0..7 en el **segundo** byte; ver `LADO_PLC.md` |
| 403 al escribir señal por RWS (pinza) | `Access` de la señal o permiso UAS | Dar `Access Level = All` y usar la cuenta autorizada; nombre del permiso: **PENDIENTE (equipo, en la mesa)** |
| `RB_Listo` nunca llega a 1 | celda sin habilitar en RViz, enlace RWS caído, robot no AUTO/motores ON, `PLC_Emergencia` = 1 | Ver `motivos_no_listo` en `/irb120/celda/estado` o la pestaña «Celda» |
| Fase 12 (sin_enlace) | RWS sin respuesta > 1 s | Revisar la red del robot (192.168.125.x) |
