# LEGAL-TEMPORAL-INTEROP-001

**Status:** Research profile and synthetic qualification fixture, v0.1  
**Parent:** [LEGAL-INTEROP-001 / #7076](https://github.com/Luminous-Dynamics/mycelix/issues/7076)  
**Tracking:** [#7080](https://github.com/Luminous-Dynamics/mycelix/issues/7080)

## What this is

A read-only handoff contract between a legal instrument/provision, reviewed interpretation, jurisdiction profile, temporal reconstruction receipt, change-invalidation receipt and owner-native obligation reference.

It binds interpretation to the exact source digest, provision and jurisdiction; temporal receipts to the exact valid_at/known_at cutoffs; invalidation and obligation mappings to the same source. It checks whether a handoff is safe to present to the responsible owner. It does **not** decide that a law applies, that an obligation is satisfied, or that an external action is authorized.

## What it reuses

- #6069 — bitemporal institutional reconstruction and contestability.
- #6219 — event-driven invalidation and targeted requalification.
- #6140 — evidence provenance, dependency coverage and source independence.
- #6998 — South African water-service obligation catalogue and evaluators.
- #7017/#7018 — global water semantics and jurisdiction adapters.
- #6113 — lifecycle/integration contract.

No new temporal database, event store, dependency graph, source registry, legal interpreter, obligation evaluator or evidence ledger is introduced.

## Run

Requires Python 3.11+ (standard library only):

```sh
python tools/validate_handoff.py
python -m unittest discover -s tests -v
```

Expected fixture summary: 22 cases; 2 HANDOFF_READY, 5 REVIEW_REQUIRED, 3 INDETERMINATE, 12 REJECTED. All owner receipts and content digests are synthetic placeholders at reserved example.invalid URIs; they are not actual receipts from the referenced Mycelix issues.

## Key safety boundary

HANDOFF_READY means only that the declared synthetic contract is internally consistent and may be routed to the named owner for its own evaluation. It is never a legal APPLIES result, compliance PASS, professional legal opinion or authorization to cause an external effect.

See [ARCHITECTURE_001.md](ARCHITECTURE_001.md) and [BENCHMARK_001.md](BENCHMARK_001.md).
