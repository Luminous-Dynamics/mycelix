# LEGAL-INTEROP-TCK-001

**Status:** Synthetic conformance test kit, v0.1  
**Tracking:** [Issue #7085](https://github.com/Luminous-Dynamics/mycelix/issues/7085)  
**Parent:** [LEGAL-INTEROP-001 / #7076](https://github.com/Luminous-Dynamics/mycelix/issues/7076)

## Purpose

Three independent gates for legal-information interoperability:

1. **Source-use permission** — whether this exact deployment may perform this exact operation on this exact source/content and terms version.
2. **Translation fidelity** — what the exact profile transformation preserves, normalizes, narrows, widens, loses, leaves unmapped or conflicts.
3. **Instrument status evidence** — what authoritative status source says about a specific instrument, jurisdiction and verification horizon.

Every operation permission binds an exact source-content SHA-256 and terms SHA-256; the transform receipt binds that same source-content digest and an exact target-profile digest. Status evidence separately binds its source and instrument digests. No aggregate "trusted legal source" flag exists. Permission does not prove authority; authority does not grant permission; representation fidelity does not prove legal or authority equivalence.

## Existing owners

- #5215 — permission vectors and source custody receipts.
- #1112 — semantic translation loss accounting and interoperability TCK principles.
- #1069 — instrument status, reservations, territorial extensions and applicability evidence.
- #1116 — temporal replay and non-retroactivity.
- #7080 — legal source-to-obligation temporal handoff.
- #7076 — legal instrument interoperability profile.

This package contains only synthetic fixtures and a profile-specific validator. It does not duplicate these owners' production functions.

## Run locally

Python 3.11+ and pinned test dependency (`jsonschema==4.26.0`):

```sh
python -m pip install -r requirements-test.txt
python tools/validate_tck.py
python -m unittest discover -s tests -v
```

The expected fixture has 50 cases and is checked against Draft 2020-12 by the pinned schema validator. Each case reports three independent axis dispositions. There is deliberately no global PASS that can compensate one axis with another.

All publisher IDs, source IDs, source/profile identifiers, hashes, grants and authority-status records are synthetic. Every URI in the fixture is a reserved `example.invalid` reference. No real legal text or personal case data is included.

## Claim ceiling

The strongest positive outputs are:
- `PERMITTED_FOR_DECLARED_OPERATION` — exact synthetic permission scope match only;
- `REPRESENTATION_ONLY` — transformation representation behavior only;
- `STATUS_REVIEWED` — the synthetic status receipt is internally consistent and in scope.

None is a legal opinion, licensing opinion, copyright conclusion, treaty applicability decision, legal equivalence statement, compliance certificate or authorization for external action.

See [RECEIPT_GAP_MATRIX_001.md](RECEIPT_GAP_MATRIX_001.md) for the owner-by-owner distinction between v0.1 TCK coverage and the full #5215/#1112/#1069/#6140/#6069/#6219 integration contracts.

The source-permission lane now includes an exact pinned checkout of the Rust owner evaluator in #5219. This validates its operation-scoped admission contract against five fictional owner fixtures; emitted JSON receipts are still unsigned, so receipt authenticity remains explicitly unproven pending #5220.
