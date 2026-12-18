# Revisión de `Integracion_ABB_TIA_Vision.md` (13/12/2026)

Documento compartido por terceros: guía de integración PLC (Ladder) ↔ ABB ↔ visión, una propuesta de nodos ROS 2 y un
script de prueba de la electroválvula en **DO7** de la tarjeta DeviceNet **d652**. Lo que dice se trata como
propuesta: nada de él se ha comprobado en la mesa todavía.

## 1. La pinza: lo más útil del documento

- **Afirma que la electroválvula de la pinza es DO7 (DeviceNet/d652).** El 12/12 escribimos DO7 en 1 durante 4 s
  (secuencia `g1`) y luego como pulso de 1,5 s (`p7`). El operador no pudo asociar un cambio claro a DO7. Al terminar
  `g1` la pinza pasó de abierta a cerrada con aire circulando, pero ese mismo rato se cambió la manguera de AIR 1 a AIR 2:
  el resultado no es concluyente.
- **Lo que nos faltó y el documento sí hace:** leer el estado FÍSICO de la señal. Nuestras herramientas solo leían el
  valor lógico (`lvalue`): «DO0–DO15 se leen en 1» prueba que el controlador aceptó la escritura, **no que la tarjeta
  sacara 24 V**. Si la unidad d652 está caída, sin alimentación de salidas o la señal está simulada, `lvalue` cambia y
  nada se mueve. Esa es ahora la hipótesis principal.
- **Agregado al proyecto (solo lectura):**
  `./brazo.sh pinza diagnostico --senal DO7 --red DeviceNet --dispositivo d652` muestra `lvalue`, `pvalue`, `lstate`,
  `phstate` de la señal y el estado de la unidad d652, y avisa si está simulada, si el estado físico no es válido o si el
  valor lógico y el físico no coinciden (`rws_io.detalle_senal`, `rws_io.detalle_dispositivo`; prueba en
  `test_celda_profinet.py`).

## 2. El script `prueba_piloto_do7.py` del documento

Bien planteado para una primera prueba: pide credenciales localmente, comprueba `phstate == valid`, que no esté
simulada y que DO7 esté en 0; pide «SI»; un solo pulso de 1 s; no reintenta. Observaciones:

1. Los nombres de los campos del pulso (`mode=pulse`, `Pulses`, `ActivePulse`, `PassivePulse`) hay que verificarlos
   contra el manual RWS 1.0 de RobotWare 6.12: si RWS no los acepta responde 400 y el script se detiene (seguro).
2. `leer_estado` toma `_state[0]` sin comprobar el nombre de la señal; con la ruta de una sola señal es aceptable.
3. Como dice el propio documento, que se encienda el piloto (LED) solo prueba que la salida se energizó, **no** que la
   válvula conmute ni que la pinza se mueva.
4. Es redundante con nuestro `brazo pinza abrir|cerrar --senal DO7 --red DeviceNet --dispositivo d652` (también pide
   «SI») y con la cola (`{"pinza": {"senal": "DO7", "valor": 1}}`); no usar dos herramientas a la vez sobre DO7.

**Orden recomendado en la mesa (robot quieto, manos lejos de los dedos):**
1. `brazo pinza diagnostico ... DO7` (solo lectura). Si dice simulada o `phstate` no válido → el problema es la
   configuración o la alimentación de la d652 (conector XS… de 24 V de salidas, ver manual DSQC 652 pp. 87–92), no el
   software. Resolverlo con el docente.
2. Si es válido: un pulso de 1 s (script del documento o `brazo pinza cerrar --senal DO7 ...`) y mirar el LED de DO7 y la
   válvula. Luego DO7 = 1 sostenido y DO7 = 0, anotando cuál abre y cuál cierra → `pinza.valor_cerrar`.
3. Recién entonces fijar en `celda_profinet.yaml`: `pinza.senal: DO7`, red `DeviceNet`, dispositivo `d652`.

**Seguridad (coincide con el documento):** la MHZ2-20S es de simple efecto y la válvula probablemente monoestable: si se
corta la energía o el aire, la pinza vuelve a su reposo y **puede soltar la caja**. Decidirlo con el docente antes de
levantar cajas.

## 3. Resto del documento frente a lo que ya existe

| Documento | En el proyecto |
| --- | --- |
| Redes 1–7 del Ladder, temporizadores, HMI | Del lado PLC (TIA Portal, rama `proyectoPLC`); los nombres de señales coinciden con nuestro contrato `docs/CELDA_PROFINET.md` (RB_Listo, RB_FueraDeZona, RB_RetiroCompleto, PLC_CajaEnLectura, PLC_ResultadoRecibido…) |
| Intercambio con memoria y confirmación («mantener hasta confirmar») | Ya así en `celda_profinet/maquina.py` (probado en simulación y la comunicación con el PLC real el 8/12) |
| nodo_abb_io / coordinador / visión / robot / pinza | Equivalentes: `nodo_io` (PLC por TCP), `nodo_celda` (máquina), `nodo_color` + `FuenteCW` (visión), retiro con visión, `pinza.py`. Diferencia: nuestro enlace PLC ↔ robot pasa por la PC (TCP), no por PROFINET directo al IRC5 |
| «Capturar una imagen posterior a la solicitud» | Nuestra visión lee en continuo y congela la decisión cuando la caja está detenida; hay voto de 5 cuadros y edad máxima de la lectura |
| NO_SEGURO solo para imágenes válidas; cámara caída = falla | **Distinto:** `FuenteCW` contesta `no_seguro` al vencer el plazo aunque la cámara no dé cuadros (el motivo queda registrado, p. ej. sin cámara). Es más seguro para la caja (recircula), pero oculta la falla al PLC. **Decisión pendiente del equipo**: si se adopta la del documento, cambiar `_contestar` en ese caso por una falla de adquisición |
| Negra en cíclico: sin definir | Sigue pendiente, también para nosotros |
