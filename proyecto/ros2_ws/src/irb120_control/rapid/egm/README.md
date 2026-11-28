# Módulo RAPID y configuración del IRC5 para el modo EGM

- `LabEgm.mod`: `ServidorEgm` (espera `pcEgmPedir`, abre EGM articular a 4 ms y re-entra mientras se pida). ≤ 4900 caracteres.
  **Sin probar en el IRC5 real** (sintaxis contrastada con `EGM_ROS.mod` e `IRB120_EGM_Prueba.mod`). Dudas marcadas en el módulo:
  `\CommTimeout` en `EGMSetupUC`, `RETURN` en el manejador de errores, valores de `MaxPosDeviation`/`MaxSpeedDeviation`.
- `SIOC_egm.cfg`: dispositivo UDPUC `ROB_1` (puerto remoto 6510). `<IP_PC_PENDIENTE>` lo sustituye `brazo egm-configurar`
  con la IP de la PC en la red del robot. Cambiar la configuración exige reiniciar el controlador.

Todo se instala desde la PC por RWS (`brazo egm`, `brazo egm-configurar`); en el FlexPendant solo queda Motors On,
modo AUTO e «Iniciar», como en el modo RWS. Ver `docs/EGM_SEGUIMIENTO.md`.
