# Prompt para la sesión de laboratorio: celda completa con el robot real

Copiar el bloque en una sesión nueva de Claude Code, abierta en `~/Documentos/robtica_IMT342`.

---

```text
Trabajas en mi laptop (Ubuntu 26.04, ROS 2 Jazzy) en el proyecto ABB IRB 120 + celda de clasificación de cajas
(UCB, IMT-342/343). Respóndeme en español, con pasos cortos, y vamos etapa por etapa: no pases a la siguiente sin
que la anterior funcione y yo la confirme.

ANTES DE EMPEZAR
- Lee proyecto/CLAUDE.md (sobre todo «Estado al 11 de diciembre de 2026») y la bitácora
  proyecto/ros2_ws/src/irb120_vision/MEDICIONES_CELDA.md. Ahí está lo hecho, lo probado y lo PENDIENTE.
- Mira `git status` y la rama (debe ser `vision`). No pises cambios sin commitear: pregúntame. Nunca ramas claude/*,
  sin coautoría de Claude en los commits, sin push si no lo pido.
- Corre `cd proyecto/ros2_ws && bash brazo.sh pruebas` y `bash brazo.sh celda-prueba --rapida` para confirmar que
  todo sigue verde antes de tocar nada real.

HOY ESTAMOS EN LA MESA con el PLC, la cámara PS Eye y el robot real. Objetivo: el ciclo completo real
(caja → color por cámara → PLC → retiro de la negra con la pinza → la deja → PLC sigue).

ETAPAS (una a la vez, con mi confirmación)
1. Medidas con cinta métrica (yo mido, tú anotas en MEDICIONES_CELDA.md con fecha): base del robot → CW (X, Y),
   altura de la cinta y de la lente sobre la base, brida → puntas de los dedos (el CAD dice 168 mm).
   Con eso, recalcula el alcance (pinza vertical o inclinada) y dime si llega.
2. Cámara: conecta la PS Eye (by-id), `brazo vision cw --perfil proyecto/salidas/vision/sesion_cw/perfil.yaml`,
   dibujo el recuadro frente a CW y el «Área de referencia» con un cubo. Si cambió la luz, revisa exposición/balance.
   Prueba negro, blanco, mano y objeto de color en vivo.
3. Calibración cámara–base: ≥ 6 puntos (4 ajuste + 2 reserva) con «Puntos de calibración» y X, Y medidos;
   `brazo vision calibrar-cinta ...`. Solo vale si las reservas fallan ≤ 5 mm. Muestra el error medio y máximo.
4. Pinza: `brazo pinza senales` (solo lectura) para encontrar la DO; yo confirmo cuál es. Prueba abrir/cerrar
   SOLO con mi sí en ese momento (`brazo pinza cerrar --senal X`, pide escribir SI). Anota `valor_cerrar`.
5. Postura `dejar` (dónde soltar la caja) y postura fuera de zona: las grabo en el panel de RViz; tú las pasas a
   celda_profinet.yaml. Zona prohibida (CW + cinta 2): medir y cargar.
6. PLC: revisar con TIA Portal que `t_retiro` de la rama negra sea > 45 s + movimiento, y el sensor de CW que no paró
   la cinta el 9/12. Prueba de color con el PLC real sin mover el robot (`brazo celda --color camara`, celda
   habilitada desde RViz, retiro sin confirmar).
7. Simulado primero: `brazo sesion --simulado` + `brazo vision cw --perfil ... --rviz --simulado`. Revisa en RViz la
   caja, la pinza verde y el objetivo.
8. SOLO con mi sí, con el docente presente y la zona despejada, a velocidad baja: primero lectura sin mover; luego un
   movimiento corto a la aproximación sin tocar la caja; luego un retiro completo con `confirmar_retiro`.
   Un sí vale para un solo movimiento.

SEGURIDAD
- Una coordenada de visión nunca mueve el robot sola: el retiro necesita mi confirmación por caja.
- Nada de motores, escritura en el IRC5 ni cambios en el PLC sin mi sí en ese momento.
- Lo que no esté medido queda PENDIENTE: nunca inventes medidas.
- Cierra la cámara y los procesos ROS al terminar cada prueba. La laptop tiene ~7 GB de RAM: un proceso pesado a la vez.

FORMA DE TRABAJO
- Usa subagentes (Haiku para leer, Sonnet para escribir código), uno a la vez; tú decides y revisas.
- Commit en `vision` al cerrar cada etapa. Deja constancia de lo medido en MEDICIONES_CELDA.md con fecha.
- Cuando todo el ciclo real funcione, propón el merge de `vision` en `proyectoPLC`/`proyectoRobot` y luego `main`.
```
