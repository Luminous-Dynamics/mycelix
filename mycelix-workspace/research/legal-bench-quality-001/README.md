# LEGAL-BENCH-QUALITY-001

**Tracking:** [Issue #7087](https://github.com/Luminous-Dynamics/mycelix/issues/7087)  
**Parent:** #7076; interoperability TCK #7085; temporal handoff #7080.

This package specifies a three-lane benchmark:
- hard, non-compensatory legal-integrity checks;
- blind expert pairwise work-product review;
- reviewer-effort and operational cost.

The 12-entry public fixture is a **synthetic task-shell manifest only**. It contains no legal prompts, legal text, gold conclusions, or actual permission receipts. It must not be represented as a completed benchmark or used to rank models.

## Files

- `PROTOCOL_001.md` — preregistration, human-review and statistical protocol.
- `schemas/legal-bench-task-manifest-v0.1.schema.json` — task/source manifest contract.
- `schemas/legal-bench-review-v0.1.schema.json` — blinded pairwise expert-review record.
- `fixtures/legal-bench-task-shells-v0.1.json` — twelve synthetic shells for schema smoke tests.
- `tools/validate_manifest.py` — dependency-light contract checks.
- `tests/test_validate_manifest.py` — mutation tests.

## Run

Python 3.11+ with pinned `jsonschema==4.26.0`:

```sh
python -m pip install -r requirements-test.txt
python tools/validate_manifest.py
python -m unittest discover -s tests -v
```

## Data and rights guardrail

Before any real legal corpus is added, record the exact operation-scoped permission under #5215. Public readability is not sufficient permission for retrieval, caching, indexing, model evaluation, training, quotation or redistribution. Prefer official primary-source publishers and synthetic case materials until permissions are evidenced.
