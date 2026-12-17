# LISE S15 W3 Measurement Admission — Research Reference

A fail-closed structural validator for candidate water-service measurement packages, with exact binding to a frozen statutory-obligation registry.

## Claim ceiling

The validator emits READY_FOR_OWNER_REVIEW, BLOCKED or INDETERMINATE. Every output hard-codes `w3_admitted=false`. It does not authenticate publishers, prove physical truth, authenticate calibration labs, establish source independence, decide legal applicability, or verify service delivery.

## Local run

Install `jsonschema` using `python3 -m pip install -r requirements-dev.txt`, then run:

```bash
./run_all.sh
```

The 27-case development panel is synthetic with a public author-generated oracle. The combined GitHub test modules contain 57 uniquely named tests (16 structural admission, 22 metric, 10 exact-binding and 9 strictness tests), including digest tampering, unsupported evaluator dispositions, oversized integers, strict numeric values and as-of incident-state semantics.

## Obligation registry v0.3

`obligations/sa_water_obligations_v0.3.json` contains 50 separate obligation records spanning Regulations 2–5, 16–17 and 27. The exact profile version and SHA-256 digest, stable obligation ID, metric code, unit and scope level are bound in each measurement package. Stale profile IDs, digest mutations, unknown obligations, mismatched metric/unit and invalid spatial aggregation are blocked.

Only three metric codes currently have generic executable evaluators:
- household-month delivered volume;
- leak repair elapsed time;
- burst isolation elapsed time.

Every other obligation resolves to `UNSUPPORTED`, not a pass. The W3 validator always keeps admission false. The profile is a benchmark crosswalk, not a legal compliance certificate.

See [v0.3 full obligation crosswalk](../../docs/SA_SERVICE_OBLIGATION_PROFILES_v0.3.md), [registry binding design](../../docs/OBLIGATION_REGISTRY_BINDING.md), [dataset crosswalk](../../docs/CIVBENCH_WATER_DATASET_CROSSWALK_v0.1.md) and [operational benchmark protocol](../../docs/OPERATIONAL_BENCHMARK_PROTOCOL.md).


Each W3 package now binds exact obligation ID, profile ID and registry SHA-256, plus metric, unit and spatial scope. Unsupported evaluator status is explicit and never becomes PASS.
