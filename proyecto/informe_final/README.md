# Informe final de Robótica (IMT-342)

Artículo en formato IEEE a dos columnas (5 páginas; la [guía del proyecto](../material_docente/Guia_PFI.pdf) pide entre 4 y 6),
centrado en la parte robótica: cinemática, alcance y singularidades, calibración cámara–robot, trayectorias y resultados del robot real.

| Archivo | Qué es |
|---|---|
| [informe_final.pdf](informe_final.pdf) | El informe |
| [informe_final.tex](informe_final.tex) | Fuente LaTeX (`IEEEtran.cls` incluida) |
| [analisis.py](analisis.py) | Calcula los números y las figuras con la cinemática propia de [`hito2/irb120`](../hito2/README.md) |
| [extraer_datos.py](extraer_datos.py) | Saca `datos/` de los registros de la celda, que no están en git |
| [datos/](datos/) | Órdenes reales, cajas leídas, tiempos por etapa y las tablas y valores que lee el informe |

```bash
make figuras && make        # recalcula y compila
make entregar               # copia el PDF a entregables/informe_final/
```

Los números del texto vienen de `datos/valores.tex`; no se escriben a mano. `datos/etapas.csv` se sacó de `cola_resultados.jsonl` (hora de
fin de cada etapa).
