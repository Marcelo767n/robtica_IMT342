# Celda PLC S7-1200 ↔ PC ↔ IRC5 (carpeta `celda_profinet`)

Índice. Arquitectura vigente: PLC ⇄ TCP (puerto 2000, PLC cliente) ⇄ PC Ubuntu ⇄ RWS ⇄ IRC5. Sin acceso al robot ni a TIA Portal: lo no confirmado va como «PENDIENTE (equipo, en la mesa)».

| Archivo | Para quién | Contenido |
|---|---|---|
| [`IRC5_ROBOT.md`](IRC5_ROBOT.md) | lado robot (Ubuntu) | qué necesita el IRC5 (RWS, `LabJointRws`, pinza), red, pruebas `brazo celda-io` y `brazo celda`, problemas |
| [`LADO_PLC.md`](LADO_PLC.md) | rama PLC (Windows, TIA Portal) | desviación respecto al enunciado, telegrama de 4 B, DB, vida, handshake, GRAFCET, emergencia, ejemplo SCL, pruebas |

- Contrato único de señales y reglas del robot: [`../CELDA_PROFINET.md`](../CELDA_PROFINET.md).
- IRC5 (opcional, pinza): [`../../ros2_ws/src/irb120_control/rapid/celda/`](../../ros2_ws/src/irb120_control/rapid/celda/).
- Enunciado: `../../plc_s7_1200/Proyecto_Final_Clasificacion_Cajas.pdf`. Patrón TCP reutilizable: `../../plc_s7_1200/FB_IRB120_PC.scl`, `../PLC_S7_1200.md`.
- Si cambia una señal o el telegrama, se cambia en las dos ramas, empezando por el contrato.
