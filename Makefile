PYTHON ?= python3
ECO    ?=
PROSE  ?=

.PHONY: check derive prose test ecos eco attrs export pdf clean

check: derive prose test ecos

derive:
	$(PYTHON) tools/derive_check.py

prose:
	$(PYTHON) tools/numcheck.py prose

test:
	$(PYTHON) -m unittest discover -s reference/tests

ecos:
	@for f in eco/*.adoc; do \
	  case $$f in */TEMPLATE.adoc|*/BACKLOG.adoc) continue;; esac; \
	  $(PYTHON) tools/numcheck.py eco $$f || exit 1; \
	done

eco:
	@test -n "$(ECO)" || (echo "usage: make eco ECO=eco/<file>.adoc [PROSE=1]"; exit 2)
	$(PYTHON) tools/numcheck.py eco $(ECO) $(if $(PROSE),--prose,)

attrs:
	$(PYTHON) tools/gen_attrs.py

export:
	$(PYTHON) tools/export_json.py

# Reproducible PDF: pinned image, fixed timestamp.  Pin the image by digest before the first freeze.
pdf: attrs
	SOURCE_DATE_EPOCH=$$(git log -1 --format=%ct) docker run --rm -e SOURCE_DATE_EPOCH -v "$$PWD":/documents asciidoctor/docker-asciidoctor \
	  asciidoctor-pdf -a reproducible spec/main.adoc -o build/wmas-spec.pdf

clean:
	rm -rf build
