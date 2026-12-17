LATEX ?= tectonic

.PHONY: all article example clean

all: article

article:
	mkdir -p build
	$(LATEX) -o build article.tex

example:
	mkdir -p example/build
	cd example && $(LATEX) -o build example.tex

clean:
	rm -rf build example/build
	rm -f article.pdf main.pdf example/example.pdf *.aux *.log *.out *.toc *.bbl *.blg *.bcf *.run.xml *.xdv *.synctex.gz *.fls *.fdb_latexmk
