# Cadena de transformaciones cámara → base → caja → TCP (2026-12-12 14:34)

Cámara: f = 740.0 px, centro óptico de imagen (320, 240) px, rms de la calibración 0.55 px.

## ᶜT_b (base → cámara), mm
```
    [    -0.976      -0.219       0.006     610.461 ]
    [    -0.192       0.841      -0.506     250.804 ]
    [     0.105      -0.495      -0.862     918.600 ]
    [     0.000       0.000       0.000       1.000 ]
```
## ᵇT_c (pose de la cámara en la base), mm
```
    [    -0.976      -0.192       0.105     546.864 ]
    [    -0.219       0.841      -0.495     377.577 ]
    [     0.006      -0.506      -0.862     915.295 ]
    [     0.000       0.000       0.000       1.000 ]
```
Centro óptico en la base: (546.9, 377.6, 915.3) mm.

## Píxel → base
Centroide de la tapa en la imagen: (u, v) = (441.7, 323.0) px.
Rayo: C = (546.9, 377.6, 915.3), d = (-0.0750, -0.4284, -0.9005).
Corte con la tapa: p = (499.4, 106.2, 345.0) mm (reproyección 0.000 px).

## ᵇT_k (caja en la base), mm
```
    [     0.999      -0.052       0.000     499.351 ]
    [     0.052       0.999       0.000     106.246 ]
    [     0.000       0.000       1.000     320.000 ]
    [     0.000       0.000       0.000       1.000 ]
```
## ᵇT_tcp (TCP de agarre en la base), mm
Pose de agarre: 490.3, 107.5, 340.6, 180.0, -30.0, 3.0 (x, y, z mm; roll, pitch, yaw °), pinza inclinada 30°.
```
    [     0.865       0.052       0.499     490.300 ]
    [     0.045      -0.999       0.026     107.484 ]
    [     0.500       0.000      -0.866     340.603 ]
    [     0.000       0.000       0.000       1.000 ]
```
## ᵏT_tcp (agarre visto desde la caja), mm
```
    [     0.866      -0.000       0.500      -8.974 ]
    [    -0.000      -1.000      -0.000       1.710 ]
    [     0.500       0.000      -0.866      20.603 ]
    [     0.000       0.000       0.000       1.000 ]
```

## Cinemática inversa
q = [15.00, 17.94, -2.29, -8.42, 45.21, -163.61] °
Comprobación FK(q) vs ᵇT_tcp: 0.0000 mm y 0.0000°.

Consistencia con la homografía de cinta_base.yaml: máx 0.000 mm en la cinta y 0.000 mm a +50 mm.

## LaTeX
```latex
{}^{c}T_{b} = \begin{bmatrix}
-0.976 & -0.219 & 0.006 & 610.461 \\
-0.192 & 0.841 & -0.506 & 250.804 \\
0.105 & -0.495 & -0.862 & 918.600 \\
0.000 & 0.000 & 0.000 & 1.000
\end{bmatrix}
{}^{b}T_{tcp} = \begin{bmatrix}
0.865 & 0.052 & 0.499 & 490.300 \\
0.045 & -0.999 & 0.026 & 107.484 \\
0.500 & 0.000 & -0.866 & 340.603 \\
0.000 & 0.000 & 0.000 & 1.000
\end{bmatrix}
```
