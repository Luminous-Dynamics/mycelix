# Praxis G-study / D-study benchmark v0.1

A small, dependency-free, synthetic-first research tool for issue #6907. The CSV fixture is invented; it is not candidate data or pilot evidence.

Run from this directory:
\`\`\`bash
python -m unittest discover -s tests -v
python src/gstudy.py --input fixtures/synthetic_fully_crossed.csv --output results.json
\`\`\`

See docs/GSTUDY_DSTUDY.md for assumptions and claim limits.
