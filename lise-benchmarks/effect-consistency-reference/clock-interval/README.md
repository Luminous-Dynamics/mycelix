# LISE Clock-Interval Linearizability Adapter v0.1

Additive adapter for the LISE effect-consistency work. It does not add a second consistency checker, effect owner, consensus system, or clock service.

## Contract

For cross-host calls, invocation and response timestamps are represented as calibrated UTC intervals. A real-time edge A-before-B is mandatory only when response_A.upper is strictly less than invocation_B.lower. Equality is not a strict edge. Same-host, same-boot event ordering uses the host-local monotonic sequence; monotonic counters are never compared across hosts or boots.

The adapter enumerates acyclic clock-compatible pairwise relation scenarios and checks every candidate sequentialization with the immutable #6971 independent checker. Results are distinct:

- ROBUST_PASS_WITHIN_CLOCK_INTERVALS: every scenario has a legal sequentialization.
- CLOCK_ORDER_UNCERTAIN: some scenarios pass and some fail; this is not a clean pass.
- DEFINITE_NON_LINEARIZABLE: no scenario has a legal sequentialization.
- DEFER / DENY: missing or contradictory clock evidence.

Pairwise interval choices may over-approximate globally feasible clock assignments. This can increase deferrals; it must never be fixed by choosing the favorable relation.

## Validation

Run 13 unit tests and a 1,521-combination interval-calculus exhaustion against brute-force integer-nanosecond timestamp assignments.

CI validates the frozen fixture JSON against a strict schema, fetches checker.py.gz from immutable #6971 commit 4b5709a132043461df0ab6f1fa150b0411e59cff, verifies SHA-256 1587ba5aad55ffaaa684547ad7b62b8445ad39fee26edda0a1627a5b6a10f86b, and evaluates the three fixture-driven histories (robust, uncertain, definitely non-linearizable).

## Claim ceiling

Clock calibration in the fixtures is synthetic. This does not verify PTP/NTP infrastructure, clock trust, consensus, physical host independence, provider application, or external effects. The two-host fault-injection protocol remains separate and has not been executed by this PR.

See docs/CLOCK_INTERVAL_LINEARIZABILITY_V0_1.md, docs/INDUSTRY-AND-FORMAL-METHODS.md and benchmarks/UPAB-CLOCK-INTERVAL-LINEARIZABILITY-V0_1.md.
