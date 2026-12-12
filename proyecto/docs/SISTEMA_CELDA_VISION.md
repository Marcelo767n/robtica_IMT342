# Sistema de la celda con visión: cómo se arranca

Un solo comando, desde `proyecto/ros2_ws`:

```bash
./brazo.sh sistema                      # SIMULACIÓN (por defecto): robot, PLC y cámara simulados
./brazo.sh sistema --camara-real        # simulación con la PS Eye conectada
./brazo.sh sistema --real               # mesa real: IRC5 + PLC + PS Eye
```

Opciones: `--sin-calibrar` (salta la ventana de ArUco), `--cajas "x,y,yaw,color" ...` (guion de la cámara
simulada, mm y grados en `base_link`, color `negro|blanco`), `--perfil P`, `--sin-navegador`. Ctrl-C cierra todo.
Los registros quedan en `proyecto/salidas/sistema/<fecha>/`.

## Qué hace, paso a paso

1. **Comprobaciones**: que estén `perfil.yaml`, `cinta_base.yaml` (estado `medida`), `camara_robot.yaml`,
   `marcadores_aruco.yaml`, `recuadro_cw.yaml` y `referencia_camara.png` en `salidas/vision/sesion_cw/`; RAM
   libre; en real, enlace con el IRC5 (`brazo enlace`), PLC en 192.168.125.30 y la PS Eye por by-id.
2. **Cámara**: real (v4l2) o simulada. La simulada (`brazo vision-simular-camara`) toma la foto real
   `referencia_camara.png`, borra la caja y dibuja cubos de 50 mm proyectados con la cámara calibrada; por defecto
   cuatro cajas (negra girada −44°, negra derecha, blanca a +20°, negra a −30°) que llegan deslizando y se detienen.
3. **Ventana de calibración** (http://127.0.0.1:8092): marca en verde los ArUco que ve y en amarillo dónde
   deberían estar según la calibración guardada. Acomodar la cámara hasta que coincidan y pulsar «Recalibrar y
   guardar» (escribe `cinta_base.yaml`, `camara_robot.yaml` y `referencia_camara.png`, con copias `.bak`). Hacen
   falta 3 ArUco visibles (IDs 1, 3, 5 registrados el 12/12).
4. **Celda**: simulada = `brazo celda --simulado --color camara` (panel + RViz + nodos + PLC simulado, dominio
   121); real = `brazo celda --color camara` (dominio 120).
5. **Visión CW** (http://127.0.0.1:8091) con `--rviz`: caja, pinza y objetivo en RViz. Si la cámara se mueve y se
   ven 3 ArUco, se recalibra sola; mientras tanto el robot queda bloqueado («cámara movida»).

En real, al final se abre el panel del robot (`brazo sesion --v4`: el IRC5 tiene `servidor_v4_auto`), que pide la
contraseña RWS; en AUTO la PC pone el PP en `ServidorPC` y el operador pulsa «Iniciar» en el FlexPendant.

## Simulación: qué se probó (12/12, sin robot ni cámara)

- `./brazo.sh sistema --sin-calibrar`: con las 4 cajas del guion por defecto, la visión ubicó cada caja a ≤ 1 mm y
  1° de la posición simulada; la celda (PLC simulado) retiró con el robot simulado la negra girada −44° y la negra
  derecha, y mandó la blanca (girada 20°) al PLC sin robot.
- En simulación (cámara simulada o `--imagen`) la autocalibración y el botón de la ventana de ArUco recalibran
  **solo en memoria**: nunca sobrescriben la calibración real de `sesion_cw/`.
- El detector ignora lo blanco pequeño y fijo de `referencia_camara.png` (sensor de CW, guarda): sin eso una caja
  blanca parada junto al sensor salía «parcial».

## Calibración desde cero (solo si los ArUco no alcanzan)

```bash
./brazo.sh vision calibrar-robot capturar --perfil ../salidas/vision/sesion_cw/perfil.yaml --color puntas --puntos 27
#   (otra terminal) ./brazo.sh vision-cola --perfil ../salidas/vision/sesion_cw/perfil.yaml --modulo v4  y una
#   secuencia de ~27 posturas con la pinza inclinada 35° alrededor de la caja (ver MEDICIONES_CELDA.md, 12/12)
./brazo.sh vision calibrar-robot resolver --perfil ../salidas/vision/sesion_cw/perfil.yaml --z-cinta-mm 295
./brazo.sh vision aruco registrar --perfil ../salidas/vision/sesion_cw/perfil.yaml --imagen <fotos de la captura>
```

## Matemática

Calibración cámara–base y cadena de transformaciones homogéneas hasta la IK: [TRANSFORMADAS_CAMARA_BASE.md](TRANSFORMADAS_CAMARA_BASE.md)
(`./brazo.sh vision-transformadas --perfil ../salidas/vision/sesion_cw/perfil.yaml`).

## Agarre (perfil, sección `agarre`)

- `inclinaciones_deg: [0, 15, 30, 35, 45]`: vertical si llega; si no, inclinada hacia afuera.
- `inclinar_sobre_dedos: true`: la inclinación se hace alrededor de la línea de los dedos, que quedan horizontales y
  paralelos a las caras de la caja aunque esté girada (con `false`, a 45° un dedo quedaba ~20 mm más bajo y 4° fuera).
- `desfase_dedos_mm: [-0.03, 1.71]`: medio de los dedos respecto del TCP (ejes de la herramienta), medido el 12/12
  entre dos roces con el cubo de 50 mm. La pinza deja ~1 mm por lado: bajar paso a paso la primera vez.

## Pendiente para las pruebas físicas

- La pinza no abre ni cierra desde el robot (ninguna DO0–DO15 cambia el aire): revisar el cableado de la válvula.
- Soporte firme de la cámara y un 4.º ArUco donde el brazo no lo tape.
- Probar en la mesa el agarre girado con `inclinar_sobre_dedos` (en simulación queda alineado a 0,0°).
- Segunda cámara frontal en CW (recomendada) para medir la holgura dedo–caja directamente.
