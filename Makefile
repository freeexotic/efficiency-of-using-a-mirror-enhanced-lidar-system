LATEX ?= tectonic

.PHONY: all clean

all:
	mkdir -p build
	$(LATEX) -o build main.tex

clean:
	rm -rf build
	rm -f main.pdf *.aux *.log *.out *.toc *.bbl *.blg *.bcf *.run.xml *.xdv *.synctex.gz *.fls *.fdb_latexmk
