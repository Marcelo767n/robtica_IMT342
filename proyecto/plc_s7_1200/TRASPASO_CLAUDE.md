# Traspaso de la celda de clasificación IMT-343

> **Actualización del 8 de diciembre de 2026:** el proyecto vigente es `comunicacion_SIM_2026-12-08/comunicacion_SIM.ap20`, y el HMI ya está terminado y probado en simulador. Los cambios y lo pendiente están en [CONSTANCIA_2026-12-08.md](CONSTANCIA_2026-12-08.md). Lo que sigue es el estado del 5 de diciembre.

Actualizado el 5 de diciembre de 2026. La rama acordada es **`proyectoPLC`** en `Marcelo767n/robtica_IMT342`. El receptor y su guía quedaron en el commit `7c87627`. Comprueba el estado de Git antes de sincronizar. Las carpetas locales `celda/`, `ref_ejercicios/` y `tia_vci/` estaban sin seguimiento y quedaron fuera de ese commit.

## Proyecto de TIA Portal

El programa compilado está en **`comunicacion/comunicacion.ap20`**, junto a la carpeta del repositorio en el equipo Windows. Es un proyecto de **TIA Portal V20** para Siemens **S7-1212C AC/DC/relé** y HMI **KTP400 Basic PN**. El `.ap20` está fuera del repositorio. Los XML auxiliares de `tia_vci/` pueden conservar nombres anteriores, por lo que el `.ap20` es la referencia para abrir y revisar los bloques vigentes.

- En `Program blocks → Comunicacion PLC-PC`, `OB1` llama una vez a `Comunicacion_LAD`. `FB_Celda_PC_LAD` contiene las redes comentadas en español. `TSEND_C` abre y mantiene una sola sesión TCP y `TRCV` recibe por el mismo ID local `1`. La rama SCL anterior queda fuera de la ejecución de `OB1`.
- `Secuencia` reúne las 49 redes de transiciones y solicitudes del GRAFCET en el orden que tenían. `Accionar_Cintas` y `Accionar_Cilindros` reutilizan `Permiso_Accionamiento` para MA, MB, MC, CW, CZ y CX. `OB1` pasó de 14 a 10 llamadas directas. Las FC anteriores de lectura, recirculación y salida blanca se conservan en `Referencia de secuencia` sin llamadas desde `OB1`.
- Los recorridos son retiro por ABB para negra en modo normal, CW y CZ para recircular una lectura no segura, y CW con las cintas 3 y 1 para la salida blanca. CX devuelve la caja al inicio en modo cíclico. La selección explícita de **Sin robot** permite la práctica. En operación normal, la pérdida de comunicación o de `RB_Listo` dispara la alarma.

## Red y contrato TCP de la celda

| Equipo | Dirección |
|---|---|
| PLC, cliente TCP | `192.168.125.30` |
| PC Ubuntu, servidor TCP | `192.168.125.69:2000` |
| Robot ABB | `192.168.125.1` |
| HMI | `192.168.125.67` |

El destino del PLC se configura en `DB_ConfigCom`. El contrato de la celda usa **4 bytes big-endian por sentido**. La primera palabra contiene las señales y el bit 15 de vida. La segunda contiene la etapa del GRAFCET en el envío del PLC y la fase del robot en el retorno. Desde Ubuntu, `RB_Listo`, los resultados, `RB_RetiroCompleto` y `RB_FueraDeZona` van en la primera palabra. El contrato está en [telegrama.py](../ros2_ws/src/irb120_control/irb120_control/celda_profinet/telegrama.py).

## Receptor en Ubuntu

Desde la raíz del repositorio completo en `proyectoPLC`:

```bash
python3 proyecto/plc_s7_1200/herramientas/recibir_plc.py
```

El lanzador reutiliza el diagnóstico y el transporte del nodo de la celda. Solo requiere Python 3, imprime cada trama con bytes crudos y señales decodificadas y responde con el bit de vida. Mantiene `RB_Listo=0` durante esta comprobación. `80 01 00 03`, por ejemplo, indica caja en lectura, vida activa y etapa 3.

La [guía de Ubuntu](README.md#recibir-el-telegrama-de-la-celda-en-ubuntu) explica la prueba por `127.0.0.1` y el paso a ROS 2 Jazzy. Para la integración real se usan `bash brazo.sh sesion` y `bash brazo.sh celda` desde `proyecto/ros2_ws`. Cierra primero el diagnóstico para liberar el puerto `2000`.

## Verificado y pendiente

- **TIA Portal offline.** Última reconstrucción del software de `PLC_1` con 0 errores y 0 advertencias. Se verificaron el orden de las 49 redes y 2.048 combinaciones equivalentes de permisos de accionamiento. El proyecto está guardado.
- **TCP local.** Se comprobaron tramas de 4 bytes, tráfico fragmentado y agrupado, decodificación y respuesta con vida alternante. Esta prueba se ejecutó sin equipos de la mesa.
- **Pendiente en la mesa.** Confirmar cableado de E/S, intercambio PLC–Ubuntu, handshake con ROS, respuesta a pérdida de enlace y secuencia física con el robot. El PLC y el panel quedaron sin descarga. Las pruebas físicas se harán cuando el usuario conecte los equipos y las autorice.
- **HMI.** El último trabajo se concentró en el PLC y Ubuntu. El panel conserva su base. Después de verificar la comunicación, retomar `Proceso` y `Robot` según la rúbrica. Para el KTP400, usar exclusivamente las imágenes de `hmi_images/celda_ktp400` en el equipo Windows.
