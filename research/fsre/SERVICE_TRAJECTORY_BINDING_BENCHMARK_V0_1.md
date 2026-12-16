# FSRE service-trajectory binding benchmark v0.1

**Status:** benchmark protocol proposal; no head-to-head or field result is claimed.

## Research question

Does exact scope/report binding between the existing recovery-option qualifier and service-trajectory evaluator prevent false service-floor qualification that either evaluator alone or a naïve Boolean join would permit?

## Matched baselines

- **B0:** native #6940 recovery-option qualification.
- **B1:** native `fsre-service-trajectory-report.v0.1` output.
- **B2:** naïve Boolean join of “option qualified” and “trajectory safe”, without exact scope/digest/owner binding (negative control).
- **B3:** strict Python composition adapter.
- **B4:** separately authored Go oracle.
- **B5:** blinded service/domain-owner review.

All receive identical versioned option report, trajectory report, source manifest, floor policy, cohort, interval, scenario and `as_of`.

## Challenge families

The 28-case open synthetic corpus covers safe simulation, quantity/quality breach, unknown/stale time, service/cohort/scenario/interval/time-basis mismatch, missing policy, uncalibrated forecast, historical-only observation, out-of-domain model, future-data leakage, byte tampering, base report overclaim and handoff-state combinations.

Extend with one-field-at-a-time mutations, exact-byte changes, integer boundaries, Unicode/invalid UTF-8, duplicate JSON keys, stale observations, overlap between quantity/quality failures, unknown gaps after breach, recovery at horizon boundaries, and different cohorts with intentionally non-compensable service floors.

## Metrics and targets

- Zero false-safe promotions on frozen hard negatives.
- 100% detection of seeded scope, digest, policy, owner and temporal mismatches.
- Zero unknown-interval-to-safe promotions.
- Zero accepted-handoff-as-delivery or need-resolution promotions.
- Zero historical-only or uncalibrated-forecast promotion to prospective substitutability.
- Exact Python/Go report equality on frozen and generated mutation vectors.
- p50/p95/p99 validation latency, peak RSS and reviewer time.
- False rejection and `UNKNOWN`/abstention rates reported separately from false qualification.

The open corpus is a regression suite, not a statistical reliability sample. Build a held-out, independently adjudicated set of at least 1,000 hard negatives across multiple service domains; target 3,000 after deduplication by scenario family. Generated siblings are not independent trials. Report exact binomial intervals and scenario-clustered results.

## SOTA comparison and stop conditions

Do not claim SOTA from test counts. Compare on identical frozen/held-out inputs to the native #6940 and trajectory evaluators, the naïve join, and blinded expert review. Retain the adapter only if it catches false promotions the native evaluators alone do not catch, without unacceptable false rejection or review cost.

If the native FSRE owner interfaces add equivalent signed, scope-bound composition semantics, reduce this work to conformance tests or remove the adapter. Never promote a simulation, historical observation or accepted handoff to physical service delivery.
