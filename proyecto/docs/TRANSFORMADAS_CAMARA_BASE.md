# De la cámara al TCP: calibración y cadena de transformaciones homogéneas

Cómo pasa el proyecto de un píxel de la cámara a los ángulos del IRB 120 para recoger la caja, con qué se calibró cada
eslabón y con qué precisión. Todo en milímetros y en `base_link`. Para regenerar las matrices con los datos actuales:

```bash
cd proyecto/ros2_ws
./brazo.sh vision-transformadas --perfil ../salidas/vision/sesion_cw/perfil.yaml            # foto real de la sesión
./brazo.sh vision-transformadas --perfil ../salidas/vision/sesion_cw/perfil.yaml --imagen F  # otra foto cruda
```

Escribe `salidas/vision/sesion_cw/transformadas.md` (matrices en texto y en LaTeX). Código:
`ros2_ws/src/irb120_vision/irb120_vision/transformadas.py`; pruebas: `test/test_transformadas.py`.

Notación: ᴬT_B lleva coordenadas del marco B al marco A: p_A = ᴬT_B · p_B.

## 1. La cadena

```
píxel (u, v) ──K⁻¹, ᵇT_c──▶ rayo en la base ──∩ plano de la tapa──▶ centroide p = (x, y, z_tapa)
      └──── contorno + modelo de la caja ────▶ yaw ──▶ ᵇT_k = Trans(x, y, z_tapa − h/2)·Rz(yaw)
ᵇT_tcp = ᵇT_k · ᵏT_tcp   (agarre elegido: pinza inclinada alrededor de la línea de los dedos)
q = IK(ᵇT_tcp)   (Pieper, 8 ramas, la más cercana a la postura de referencia)   ──▶ comprobación FK(q) = ᵇT_tcp
```

1. **Intrínseca K** (focal f y centro óptico de la imagen) y **extrínseca ᶜT_b = [R | t]**, la pose de la base vista
   desde la cámara. La cámara está fija y el robot se mueve: es una calibración mano-ojo de tipo *eye-to-hand*.
   La pose de la cámara en la base es ᵇT_c = (ᶜT_b)⁻¹ = [Rᵀ | −Rᵀt]; su traslación es el centro óptico.
2. **Píxel → base.** El centroide de la tapa (u, v) define el rayo d_c = K⁻¹[u, v, 1]ᵀ. En la base sale del centro
   óptico C con dirección d_b = Rᵀ d_c, y se corta con el plano de la tapa Z = z_cinta + h
   (z_cinta = 295 mm medida con el robot, h = 50 mm). Con una sola cámara hace falta conocer ese plano: por eso se
   midió la altura de la cinta y se usa el alto de catálogo de la caja.
3. **Caja.** ᵇT_k pone el marco de la caja en su centro, con z vertical y el yaw del ajuste del contorno (para un cubo
   vale módulo 90°).
4. **Agarre.** ᵏT_tcp es la pose del TCP (150 mm desde la brida) vista desde la caja. Es **constante** para un tipo
   de caja y una inclinación: no depende de dónde esté la caja (hay una prueba que lo comprueba). Incluye la
   inclinación de 30–35° (la pinza vertical no llega a CW), la profundidad de agarre (25 mm bajo la tapa) y el
   desfase medido de los dedos (1,71 mm en el eje y de la herramienta).
5. **IK y verificación.** q = IK(ᵇT_tcp) con la cinemática propia del Hito 2/3; FK(q) devuelve ᵇT_tcp con error
   0,0000 mm y 0,0000° en los casos probados.

## 2. Cómo se calibró ᶜT_b (y por qué así)

**Método usado: el robot como patrón de calibración.** La pinza, inclinada 35°, recorre unas 27 posturas en tres
alturas alrededor de la zona de agarre (`brazo vision-cola`, un «si» del operador). En cada una:

- la FK del robot da la posición 3D de las puntas de los dedos en la base (punto 168 mm desde la brida),
- la cámara detecta las dos puntas azules (`calib_robot.detectar_puntas_pinza`) y toma su punto medio (u, v).

Con esos pares 3D–2D se resuelve **PnP** (`cv2.solvePnPRansac` + Levenberg–Marquardt), con el centro óptico en el
centro de la imagen, píxel cuadrado, sin distorsión y la focal buscada entre 450 y 1200 px. RANSAC descarta las fotos
donde la manguera tapó un dedo. Se valida con puntos de **reserva** que no entran en el ajuste.

| calibración | puntos (ajuste / reserva) | error de reserva medio / máx | focal |
| --- | --- | --- | --- |
| cal_c | 18 / 7 | 0,71 / 1,74 mm | 755 px |
| cal_e | 17 / 4 | 0,57 / 1,01 mm | 750 px |
| cal_f (robot) | 20 / 6 | 0,50 / 0,82 mm | 740 px |
| ArUco (12/12, tras mover la cámara) | 12 esquinas / 3 centros | 0,54 / 1,11 mm (dejando un marcador fuera: 2,8–4,1 mm) | 740 px (fija) |

Comprobación independiente: con la pinza quieta sobre el cubo, la cámara vio las puntas a 0,7 / 1,7 mm de la
posición que da la FK, y bajando con la visión la pinza quedó centrada a 1 cm de la tapa.

**¿Por qué no `cv2.calibrateHandEye`?** Esa función resuelve AX = XB y necesita que la cámara mida la **pose
completa** (posición y orientación) de un patrón en cada postura, por ejemplo un tablero de ajedrez sujeto a la
pinza. Aquí la marca es un punto (las puntas), así que el planteamiento correcto es PnP con puntos 3D conocidos por
la FK, que da directamente ᶜT_b. Es la versión *eye-to-hand* de la calibración mano-ojo y tiene la misma precisión.
Si el docente pide AX = XB explícito, se puede hacer con un tablero pegado a la pinza y
`cv2.calibrateRobotWorldHandEye`, que devuelve a la vez ᶜT_b y la pose del tablero en el TCP.

**¿Homografía o matrices?** `cinta_base.yaml` guarda una homografía plana H (más el centro óptico para el paralaje)
que el resto del sistema ya usaba. Como la cámara se modela sin distorsión, H sale exactamente de K y ᶜT_b
(H ∝ K·[r₁ r₂ R·(0,0,z) + t]): la diferencia medida entre ambas es **0,000 mm** en la cinta y a +50 mm. Son el mismo
modelo; la cadena de matrices es la forma explícita para el informe y la que se usa para encadenar con el TCP.

## 3. De dónde viene el error (y qué lo mejoraría)

- **Calibración:** ~0,5–1 mm (reserva). Mejorarían: más posturas cerca de la altura de la cinta (hoy van de 410 a
  520 mm; la tapa está a 345), calibrar la intrínseca y la distorsión con un tablero, y una segunda cámara frontal.
- **Detección del centroide y del yaw:** ~1 mm y ~1° (cámara simulada: poses a ≤ 1 mm y 1°).
- **Altura del plano:** un error δz en z_cinta mueve el punto δz·tan(θ) en XY (θ = ángulo del rayo con la vertical,
  ~26° aquí → ~0,5 mm por mm de error en z).
- **Robot:** FK propia frente al IRC5, 7,5e-8 m de mediana (Hito 3); llegada ≤ 0,19°.
- **Pinza:** con la pinza «abierta» de hoy queda ~1 mm por lado con el cubo de 50 mm. Por eso un error de 2 mm ya
  roza, y por eso se midió el desfase de los dedos y se baja paso a paso la primera vez.

## 4. Números de la sesión del 12/12 (foto real, cubo en la posición 2)

Centroide de la tapa (441,7; 323,0) px → p = (499,4; 106,2; 345,0) mm. Pose de agarre del TCP
(490,3; 107,5; 340,6) mm, roll 180°, pitch −30°, yaw 3°. q = [15,00; 17,94; −2,29; −8,42; 45,21; −163,61]°.
FK(q) − ᵇT_tcp: 0,0000 mm, 0,0000°. Matrices completas en `salidas/vision/sesion_cw/transformadas.md`.
