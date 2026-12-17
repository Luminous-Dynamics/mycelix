# LISE S15 — Exact obligation-registry binding v0.1

**Status:** Proposed semantic binding contract; not legal applicability or compliance certification.

## Required binding

Every W3 measurement package must carry:
- exact `obligation_id`;
- exact `profile_id`;
- SHA-256 digest of the exact registry profile bytes;
- exact `scope_level`;
- a measurement record with metric code, unit, time period and spatial/site scope.

The resolver loads the frozen registry, verifies profile ID and byte digest, resolves the exact stable obligation ID, checks the duplicated `service_obligation_ref`, metric code, unit and allowed aggregation level. Unknown/stale IDs, changed profile digest, mismatched metric/unit and invalid scope are blocked.

## Resolution is not evaluation

| State | Meaning |
|---|---|
| RESOLVED + SUPPORTED_NOT_EVALUATED | The exact obligation/metric/unit/scope binding resolves; an evaluator family exists but has not yet been applied to a qualifying evidence case |
| RESOLVED + UNSUPPORTED | The registry record resolves, but no obligation-specific evaluator exists; this must never appear as PASS |
| BLOCKED | Missing/stale/unknown profile, digest mismatch, unknown obligation, metric/unit mismatch or invalid spatial aggregation |

None of these states establishes legal applicability, source-owner approval, calibration authenticity, source independence, physical truth or W3 admission. W3 remains false until its source-owner and measurement qualification requirements are actually satisfied.

## Current generic evaluator coverage

1. Household-month delivered volume: per-subject minimum threshold.
2. Leak awareness-to-repair elapsed time: incident cohort.
3. Burst awareness-to-isolation elapsed time: incident cohort.

Other registered duties—including interim/emergency supply, SANS 241 quality, pressure, availability, wastewater, tanker, water-safety planning and reporting—resolve explicitly as UNSUPPORTED until owner-reviewed evaluators and independent oracles exist.

## Ownership

The registry/profile and binding contract are S15 benchmark semantics. #6140 and source-observation owners remain authoritative for evidence kind, source identity, expected coverage and dependency lineage. #2953/#3117/#6136 retain authorization and execution lifecycle semantics. #6069/#3126 retain bitemporal reconstruction and contested/unknown evidence. #4835 retains evaluator independence. Symtropy/CivBench retains hydraulic modelling and operational benchmark comparisons.

No second evidence store, authority engine, telemetry service or physical-truth oracle is introduced.
