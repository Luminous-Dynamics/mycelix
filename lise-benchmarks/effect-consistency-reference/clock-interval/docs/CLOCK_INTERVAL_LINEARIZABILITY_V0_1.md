# LISE Clock-Interval Linearizability Adapter

## Motivation

The #6971 history checker models real-time precedence with scalar invocation and completion values. The #7068 two-host protocol correctly notes that monotonic clocks from different kernels are not comparable and that wall-clock ordering is usable only within measured clock uncertainty.

This adapter is a conservative bridge. It does not replace the independent checker or declare a clock trustworthy.

## Pair relation rules

For calls A and B:

- A-before-B is mandatory only when response_A.upper < invoke_B.lower.
- B-before-A is mandatory only when response_B.upper < invoke_A.lower.
- Equality is not strict precedence; the calls remain potentially overlapping.
- Same-host, same-boot event sequence is taken from local monotonic ordering.
- Cross-host monotonic counters are never compared.
- Causal edges are retained; unknown parents defer and cycles deny.

The implementation preserves each call's internal invocation-before-response condition while computing pairwise feasible orders. It enumerates acyclic combinations and checks every candidate sequentialization with the pinned #6971 oracle.

## Decision semantics

Robust pass requires every interval-compatible relation scenario to admit a legal checker ordering. If only some do, the result is CLOCK_ORDER_UNCERTAIN, not pass. If none do, the result is DEFINITE_NON_LINEARIZABLE. Incomplete calibration or scenario-bound exhaustion defers.

The pairwise composition intentionally over-approximates feasible assignments when event clock offsets are correlated across more than two calls. This may create false deferrals. A future extension may model the jointly calibrated offset/drift feasible region to reduce deferral without excluding real clock assignments.

## Qualification limits

The first panel contains three synthetic clock histories and a 1,521-combination finite relation check. CI reuses the exact #6971 checker by immutable commit and SHA. No clock service, physical hosts, distributed consensus, provider behavior, or external effects are verified here.
