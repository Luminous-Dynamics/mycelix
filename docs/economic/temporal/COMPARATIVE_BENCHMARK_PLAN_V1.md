# Comparative benchmark plan for authenticated temporal evidence V1

Status: experimental benchmark protocol. The current reference benchmarks are
one-iteration smoke harnesses. No SOTA-superiority claim is established.

## The actual problem being compared

Separate three query families; they are not semantically interchangeable.

1. **Temporal point membership / interval stabbing**: return assertions for
   which `valid_from <= t < valid_to`, with explicit open-end semantics.
2. **Bitemporal historical reconstruction**: answer which record version was
   valid at business time `t`, as known at system/transaction time `k`.
3. **Verifier-relative evidence query**: answer the point query from an exact
   causal frontier `F`, policy epoch and owner set, and provide independently
   checkable evidence that the owner receipts were projected into the committed
   interval forest.

Run separate result tables for each. Do not compare a SQL `AS OF` query that
only reconstructs system-time state against a causal-frontier proof query as if
they performed the same operation.

## Industry and research baselines

| Baseline | Relevant strengths | What it does not provide by itself | Benchmark role |
|---|---|---|---|
| Plain scan | Low setup cost, often very fast for small or vectorized data | No cryptographic completeness proof against an external root | Mandatory raw-query control |
| Ordinary interval tree / ordered range index | Optimized local point/range lookup | No independent proof of the full source inventory | Local data-plane baseline |
| SQL Server system-versioned temporal tables | Mature point-in-time history, `FOR SYSTEM_TIME AS OF`, datetime2 precision | Database query output is not a portable Merkle completeness proof; system versioning is not a general verifier-relative causal frontier | Production temporal DB baseline |
| XTDB bitemporal database | System-time + valid-time, backdated corrections, historical as-known-at-time queries; closed-open periods | Bitemporal semantics do not by themselves provide a portable proof binding a distributed owner set and verifier-relative causal frontier | Closest production semantics baseline |
| VeriTS authenticated aggregate interval tree | Authenticated time-series range and windowed aggregate queries; minimum-covering-set completeness and aggregate folding | Its stream/time-window query semantics and total chain order differ from owner-scoped validity assertions, causal corrections and historical decision replay | Closest direct authenticated-query ADS baseline |
| Merkle B+ tree / authenticated range tree | Familiar ordered-key lookup and authenticated range proof structures | Needs exact interval-stabbing semantics and proof format to be fair | Candidate authenticated index baseline |
| Huffman-Merkle Tree / elastic hot-cold tiers | Optimizes authenticated membership for skewed access frequencies | Membership is not interval stabbing; adaptation can affect proof shape and state migration | Optional hot/cold layout experiment, not a direct competitor |

Sources:
- [VeriTS (2026 preprint)](https://arxiv.org/abs/2608.28318)
- [SQL Server temporal tables](https://learn.microsoft.com/en-us/sql/relational-databases/tables/temporal-tables?view=sql-server-2016)
- [SQL Server `FOR SYSTEM_TIME` queries](https://learn.microsoft.com/en-us/sql/relational-databases/tables/temporal/query-data?view=sql-server-2017)
- [XTDB: time and bitemporality](https://docs.xtdb.com/about/time-in-xtdb.html)
- [XTDB: temporal columns and bitemporality](https://docs.xtdb.com/concepts/key-concepts.html)
- [RFC 9162: Certificate Transparency 2.0](https://www.rfc-editor.org/rfc/rfc9162.html)
- [Huffman-Merkle Trees for dynamic authenticated workloads (2026 preprint)](https://arxiv.org/abs/2608.25206)

## Fairness controls

Every system must receive the same canonical dataset, query set, interval
semantics, and result ordering. Verify outputs against an independent linear
oracle before timing. Preserve the distinction between:

- index build and update;
- raw query execution;
- proof generation;
- proof serialization / decode;
- proof verification;
- complete receipt-to-interval projection replay;
- full forest composition;
- historical decision certificate replay.

Pin CPU model, physical/logical cores, RAM, OS, compiler, dependency graph,
feature flags, storage medium, filesystem cache state, and dataset seed.
Report exact source SHA and toolchain. Warm and cold-cache results must be
separate. Run at least 20 independent measured repetitions after warmup;
publish raw samples, median, p50/p95/p99, min/max, confidence intervals,
allocated bytes, allocation count, peak RSS, proof bytes, proof-node count,
and output cardinality. A `-benchtime=1x` smoke run catches regressions but is
not a performance qualification.

Do not let a baseline skip verification while Mycelix includes verification.
Do not let Mycelix include signature validation while a baseline excludes
database or log-root validation; report each layer separately. Record both
standalone verifier costs and end-to-end costs.

## Dataset dimensions

Sizes:
- 1k / 10k / 100k / 1m / 10m / 16m assertions.
- 1 / 10 / 100 / 1k / 10k owner histories.
- owner history lengths from 1 to 1m receipts, including sparse owner sequence
  gaps and skewed owner sizes.

Interval distributions:
- disjoint;
- clustered;
- nested;
- uniformly random;
- all-overlap;
- high-selectivity / low-selectivity;
- many future-only and expired-only;
- explicit open-ended;
- repeated validity episodes for the same subject/claim with distinct
  `validity_interval_ref`;
- malformed, incomplete, duplicate and competing endpoint records.

Query selectivity:
- 0%, 0.001%, 0.1%, 1%, 10%, 50%, 100%;
- misses before all intervals, between intervals, at inclusive start, exactly
  at exclusive end, and after all intervals.

Temporal/causal dimensions:
- late-arriving and backdated valid-time assertions;
- corrections accepted before and after the verifier frontier;
- concurrent incomparable correction heads;
- missing predecessor and explicit supersession;
- multiple policy epochs and verifier-relative frontiers;
- owner history changes, declared gaps, stale roots and root substitution.

## Security and correctness gates

Correctness is a prerequisite, not a speed score:

- 100% point-query parity with the independent linear oracle.
- 100% differential parity for interval roots, owner log roots, forest roots,
  endpoint mappings and certificate bytes across independent Go/Rust code.
- Zero false-empty, false-complete or false-reproducible results.
- Zero acceptance of malformed/trailing/noncanonical proof encodings.
- Zero missing or duplicated owner-log leaves silently accepted.
- Zero cross-interval endpoint pairing.
- Zero implicit OPEN inference.
- Zero selection of a correction by wall-clock or unrelated sequence order.
- Zero acceptance of two incomparable maximal corrections as a unique current
  endpoint.
- Stale frontier, wrong policy epoch, owner omission, gap substitution, and
  root substitution must fail closed.

Negative controls must intentionally omit an owner, receipt, endpoint, gap,
proof node, dependency, predecessor, or checkpoint and confirm rejection.
Positive controls must include sparse hits, all-overlap hits, explicit OPEN,
multi-owner result, backdated assertion, and unique causal correction.

## Current preliminary observations

These are one-iteration hosted-runner smoke observations from the Go reference,
not stable benchmark claims:

| Workload | Observation | Interpretation |
|---|---:|---|
| 100k disjoint sparse interval proof verify/decode | ~56 μs / ~6.2 KB allocated | Promising for a low-selectivity proof path; verify separately from query generation |
| 100k clustered proof verify/decode | ~166 μs | Distribution changes the branch/proof work |
| 100k all-overlap proof verify/decode | ~316–331 ms / ~207–210 MB allocated | High-selectivity memory amplification is a primary bottleneck |
| 100k full owner-log projection replay | ~858 ms / ~475.5 MB allocated | Full replay needs streaming and lower-allocation parsing |
| 100k streaming RFC 9162 MTH | ~20.3 ms / 4.8 MB allocated | vs recursive reference ~21.8 ms / 8.0 MB in same one-iteration smoke |
| 100k linear scan | ~0.75 ms / no allocations in fixture | Fast raw-query control; does not establish root-relative completeness |

Do not combine rows as direct speed comparisons: each measures a different stage
and proof/query cardinality.

## Proposed engineering objectives

Targets for repeated, pinned-runner qualification—not current achievements:

| Path | Initial target |
|---|---:|
| Sparse 100k interval query, <=100 results | proof verification <=1 ms; proof <=20 KiB |
| 100k all-overlap query | verifier <=150 ms; <=100 MiB allocated |
| 100k accepted owner-log projection replay | <=250 ms; <=128 MiB allocated |
| Streaming MTH | O(log n) hash-state; exact RFC 9162 root parity |
| Endpoint mapping | 100% correct interval pairing and endpoint provenance |
| Forest composition | exact owner-set parity; deterministic mapping digest |
| Historical decision replay | 100% certificate byte/result parity; zero false reproducibility |

Latency targets must be accompanied by memory, proof bytes, index build/update
cost, result cardinality, and the correctness gates above. If an objective is
missed, publish the trace and bottleneck rather than weakening semantics.

## How to improve beyond the current approach

1. Keep a conventional, cache-friendly data plane for raw local analytics and
   a separate proof plane for portable evidence; do not force every dashboard
   query to pay cryptographic costs when no proof is required.
2. Use streaming inventory hashing and RFC 9162 MTH; next remove duplicate
   receipt/payload object graphs and implement bounded streaming decode.
3. Replace pointer-heavy recursive proof nodes with a canonical flat proof
   array and iterative verifier under an explicit V2 wire profile.
4. Reuse authenticated proof subtrees only when both root and exact frontier
   are unchanged; delta proof reuse must include invalidation tests for stale
   roots/frontiers.
5. Model corrections as a causal supersession DAG and select only a unique
   maximal head in the accepted partial order.
6. Compose owner proofs into one deterministic frontier certificate; parallelize
   owners only after proving deterministic order and bounded aggregate memory.
7. Explore HMT-style hot/cold tiers as an optional cache/index layout for access
   skew, while leaving logical root and proof semantics invariant.
8. Generate a proof-carrying historical decision certificate that binds
   verifier, policy epoch, frontier, query time, owner set, evidence roots,
   evaluator profile and result bytes.

## Publication standard

Any claim of "better than SOTA" must identify the precise metric and semantics,
name the baseline version, publish the exact dataset, hardware/toolchain and
raw samples, include correctness/security results, and compare equivalent
verification scope. We can credibly claim a new composition of capabilities
only after independent implementation parity and a repeatable benchmark suite;
until then this is a research prototype.
