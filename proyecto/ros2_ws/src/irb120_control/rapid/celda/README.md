# Configuración opcional del IRC5 para la celda

La celda **no usa PROFINET en el robot**: el PLC habla por TCP con el PC (puerto 2000) y el PC con el IRC5 por RWS
(contrato: [`docs/CELDA_PROFINET.md`](../../../../../docs/CELDA_PROFINET.md)). Por eso el IRC5 no necesita señales `PLC_*`/`RB_*`.

`EIO_pinza_opcional.cfg` solo define una DO de pinza escribible por RWS. **PENDIENTE (equipo, en la mesa):** confirmar qué
señal acciona la pinza; el archivo trae marcadores `<...>` que hay que sustituir, así que no es cargable tal cual. Sin probar en el robot.

Cargar (solo si hace falta): `brazo respaldar` y backup del sistema antes; RobotStudio → Configuration → I/O System → *Load Parameters* →
*Load parameters if no duplicates*; reiniciar el controlador. Verificar en el FlexPendant (Inputs/Outputs) que la DO existe.
Más contexto: [`docs/celda_profinet/IRC5_ROBOT.md`](../../../../../docs/celda_profinet/IRC5_ROBOT.md).
