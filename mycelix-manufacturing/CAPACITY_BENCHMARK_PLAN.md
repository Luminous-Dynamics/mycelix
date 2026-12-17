# Temporal Capacity Benchmark Plan

Status: Proposed benchmark protocol for `manufacturing_common::capacity`.

## 1. Scope

The capacity module implements deterministic assessment of concurrent occupancy over piecewise-constant capacity windows. Its benchmark must not imply it is a scheduling optimizer, MES, transaction coordinator, or qualification authority.

Evaluate four different questions separately:

1. **Arithmetic correctness** — does interval load calculation match a simple independent oracle?
2. **Input integrity** — does it reject malformed, dimensionally incompatible, duplicate or overflow inputs?
3. **Computational performance** — what are time and memory costs as reservations and capacity segments grow?
4. **Reservation safety** — can the authority layer prevent two agents from committing the same scarce capacity? This is not answered by the snapshot calculator and needs a separate linearizability/partition test harness.

## 2. Correctness oracle

Build a deliberately simple discrete-time reference implementation for small bounded domains:
- integer timestamps in a small horizon;
- capacity expanded to each tick;
- reservations expanded to each tick;
- compare per-tick load, feasibility, exact overage, peak load and the capacity at peak.

Generate exhaustive small cases and property-based cases. The optimized event-sweep implementation must match the reference output exactly after normalization of conflict intervals.

The oracle is not a production scheduler. It is an independent correctness reference.

## 3. Metamorphic properties

Freeze these properties:

- Permuting reservation input order does not change the assessment.
- Adding a reservation for another resource does not change the assessment.
- Splitting a reservation `[a,c)` into adjacent reservations `[a,b)` and `[b,c)` with the same resource/unit/quantity and unique IDs preserves load and feasibility.
- Merging adjacent equal-capacity segments preserves results.
- Splitting a capacity segment into adjacent equal-capacity segments preserves results.
- Translating every pool, segment and reservation timestamp by the same integer offset preserves all interval lengths, loads and feasibility.
- Multiplying every reservation quantity and capacity by the same positive integer factor preserves feasibility and scales loads/overages by that factor, provided arithmetic does not overflow.
- Adding a zero-load time segment with a lower capacity may change the empty-schedule minimum-capacity summary, but must not change feasibility or peak reserved load.
- A reservation ending at timestamp `t` and another starting at `t` do not overlap under half-open semantics.
- A reservation during a zero-capacity segment is a conflict.
- A reservation wholly outside the assessment horizon does not affect the assessment, while invalid same-resource reservation metadata is still rejected according to the module's declared validation policy.

Any counterexample becomes a frozen regression fixture.

## 4. Adversarial and boundary corpus

Minimum categories:
- empty reservations with constant and variable capacity;
- zero-capacity maintenance/outage windows;
- touching intervals and one-microsecond overlaps;
- starts/ends exactly at horizon boundaries;
- reservations spanning several capacity segments;
- reservations partly outside the horizon;
- negative timestamps and large positive timestamps;
- duplicate and blank reservation IDs;
- mixed resources and mixed units;
- zero units and invalid windows;
- u64 addition overflow;
- gaps, overlaps and incomplete capacity coverage;
- capacity changes while reservations are active;
- many simultaneous starts/ends at one timestamp;
- adversarial input ordering.

Keep the input corpus immutable and versioned. Do not count generated-case quantity as independent external evidence.

## 5. Performance methodology

Measure on fixed hardware and record:
- CPU model, RAM, OS/kernel, compiler version, target triple and build profile;
- exact Git commit and test corpus digest;
- reservation count `n`, segment count `s`, event count, distinct timestamps;
- wall-clock p50/p95/p99 over repeated runs;
- maximum resident memory or allocator bytes where available;
- cold and warm results;
- optimized release build separate from debug correctness runs.

Suggested scale points:
- 10² reservations / 10 segments;
- 10³ / 10²;
- 10⁴ / 10³;
- 10⁵ / 10⁴;
- 10⁶ / 10⁵ only if memory remains within a published budget.

Expected complexity is approximately `O((n+s) log(n+s))` time and `O(n+s)` memory due to ordered event maps/sets. Verify rather than assuming the asymptotic model predicts actual constants.

Do not set a universal latency target before measuring a baseline on representative hardware. First establish the reference-oracle and current implementation curves; then set a service-level target for the expected operational workload.

## 6. Baseline comparisons

Compare against at least:
1. A straightforward sorted-interval sweep using a flat vector.
2. A simple discrete-time occupancy oracle for bounded windows.
3. A mature interval-tree/scheduling library where its semantics are equivalent.
4. The actual customer-side planning or booking workflow for end-to-end human/operational performance.

Do not compare unlike semantics: a throughput optimizer and a concurrent-slot checker are not interchangeable.

For each comparison disclose:
- same inputs and semantics;
- same hardware/runtime;
- correctness equivalence;
- dependency footprint;
- memory, latency and CPU;
- implementation complexity and maintenance burden.

## 7. Distributed reservation safety benchmark (separate system)

The snapshot checker cannot commit reservations atomically. A future authority service must be tested independently.

Required scenarios:
- two agents concurrently request the last available slot;
- retry and duplicate idempotency;
- out-of-order hold/accept/cancel messages;
- stale schedule revision;
- hold expiry;
- owner process restart/failover;
- partition before/after acknowledgement;
- duplicate signing or source-chain fork;
- capacity reduction after an accepted booking;
- partial reservation across multiple resources/time buckets;
- revoked capability or expired calibration after a provisional hold;
- supplier-private schedule leakage through repeated queries.

Hard safety target: zero over-capacity **accepted bookings** in the frozen adversarial corpus. Liveness is a separate metric: quantify how often a valid request is conservatively blocked during partition, and how quickly capacity recovers after authority resumes.

The initial production architecture should use the resource owner's transactional single-writer schedule and signed booking receipts. Escrowed capacity rights remain a separate research track until formally analysed and tested.

## 8. Benchmark result format

Every run should publish:
- benchmark version and corpus digest;
- implementation commit and build flags;
- environment and hardware;
- test count and failures;
- oracle agreement rate;
- false-accept / false-reject counts for malformed or adversarial inputs;
- p50/p95/p99 latency and memory;
- known exclusions;
- whether the result is synthetic, historical, simulated or physical.

## 10. Current reference implementation status (2026-12-17)

The Rust module now contains 20 authored unit tests, including a discrete-tick oracle comparison over:
- 81 capacity profiles (four time ticks, each with capacity 0, 1, or 2);
- all 1,024 subsets of the ten possible non-empty reservation intervals;
- 82,944 total small-domain combinations.

Additional metamorphic tests cover:
- equal-capacity segment splitting;
- splitting one reservation into adjacent intervals;
- reservation input-order invariance;
- zero-capacity shutdown windows.

The event-sweep output coalesces adjacent conflict intervals when load, capacity and overage are identical, so harmless event/segment splitting does not change the normalized result.

**Status:** test code is authored but has not yet run under the repository's pinned Rust toolchain. Do not report oracle agreement or test passage until CI or an exact local toolchain produces a receipt for the relevant commit. The CI path-filter issue is tracked separately; PR #7005 proposes a dedicated manufacturing-common test job and D6S workflow isolation.

## 9. Promotion gates

- **Gate A — Correctness:** 100% match to the independent oracle on exhaustive bounded cases and frozen property corpus.
- **Gate B — Integrity:** zero accepted malformed, overflowed or dimensionally inconsistent inputs.
- **Gate C — Performance:** published repeatable curves; target is set after workload baseline rather than guessed.
- **Gate D — Reservation protocol:** zero over-capacity accepted commits under concurrency/partition tests.
- **Gate E — Operational value:** demonstrate reduced schedule/evidence assembly effort against a real customer baseline without weakening quality, safety, privacy or qualification criteria.

Passing A–C does not imply D or E. Passing synthetic tests does not establish real factory performance.
