# ERCC-PBA Eight-Value Institutional Crosswalk v0.1

This is an additive research crosswalk for Mycelix PR #6960 / DEAP issue #6942. It maps Autonomy, Dignity, Participation, Equity, Transparency, Sustainability, Knowledge and Solidarity to scoped institutional obligations and the existing 27 synthetic ERCC-PBA scenarios.

It does not score people, produce an aggregate value score, create new identity/evidence/authority/finance/impact stores, or claim field performance. It references existing Mycelix owner work.

## Validate locally

Requires Python 3.11+ and `jsonschema==4.26.0`.

```sh
python3 -m pip install --disable-pip-version-check -r ERCC_PBA_EIGHT_VALUE_REQUIREMENTS.txt
python3 validate_ercc_pba_eight_value_crosswalk.py
python3 -m unittest -v test_ercc_pba_eight_value_crosswalk
sha256sum --check ERCC_PBA_EIGHT_VALUE_SHA256SUMS
```

The example is synthetic only. Scenario-to-value mappings are proposed classifications and need independent review.
