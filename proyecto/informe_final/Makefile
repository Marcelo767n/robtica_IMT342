# Informe final de Robótica (IMT-342): artículo IEEE a dos columnas.
# make            compila informe_final.pdf
# make figuras    recalcula números y figuras desde datos/ (python3, numpy, matplotlib, pyyaml, pillow)
# make datos      vuelve a extraer datos/ de los registros de la celda (solo en la laptop que los tiene)
# make entregar   copia el PDF a ../entregables/informe_final/
TEX = informe_final

$(TEX).pdf: $(TEX).tex datos/valores.tex $(wildcard datos/tabla_*.tex) $(wildcard figuras/*)
	latexmk -pdf -interaction=nonstopmode -halt-on-error $(TEX).tex

figuras:
	python3 analisis.py
	python3 montar_fotos.py

datos:
	python3 extraer_datos.py

entregar: $(TEX).pdf
	mkdir -p ../entregables/informe_final
	cp $(TEX).pdf ../entregables/informe_final/informe_final_robotica.pdf

clean:
	latexmk -c $(TEX).tex

.PHONY: figuras datos entregar clean
