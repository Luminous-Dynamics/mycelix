.PHONY: test benchmark-example compile-check

test:
	python3 -m unittest discover -s tests -v

benchmark-example:
	python3 benchmarks/run_pabulib_corpus.py examples --limit 2 --output /tmp/mycelix-pabulib-reference-results.json

compile-check:
	python3 -m compileall -q participatory_allocation.py benchmarks tests
