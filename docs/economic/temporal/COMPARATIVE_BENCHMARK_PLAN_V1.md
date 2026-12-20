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


## Expanded comparator track — verifiable SQL and incremental proof forests

The temporal ADS comparison must include three *distinct* proof domains.

### 1. Specialized temporal ADS

- **VeriTS** (Yao et al., arXiv:2608.28318, 28 Aug 2026): authenticated aggregate interval tree over append-only time-series streams; minimum-covering-set completeness, boundary records, aggregate folding, and an approximate model-segment path. It is the closest comparator for authenticated temporal range/aggregate proofs. Its stream query is an inclusive time-window query `[t_s,t_e]`, not the same as Mycelix's half-open validity interval and verifier-relative accepted owner frontier. The paper reports five stream workloads from Ethereum/TRON and a Python implementation on an Intel i9-12900H / 32 GB RAM. Reproduce the exact path and aggregate path separately; don't equate its model-segment approximation with exact interval membership.
- **VTRQ** (Yao et al., arXiv:2608.21314, 21 Aug 2026): a trajectory-range framework with separate spatial ADS and temporal ADS; the temporal ADS uses an interval tree indexing trajectory start/end times. It is directly relevant to interval-tree temporal pruning, but its full workload is spatio-temporal trajectory range querying. Benchmark its temporal component alone on matched interval stabbing, and separately report the cost of spatio-temporal edge aggregation. Do not attribute trajectory spatial semantics to Mycelix.
- **Authenticated Merkle B+ tree / 2D range ADS**: implement or adapt only when the chosen structure can prove the exact same half-open interval-stabbing result and completeness. A point lookup in a 2D index is not a fair substitute for a sound interval-stabbing proof.

### 2. General verifiable query execution

- **TruthTable: A Verifiable Query Engine** (Namboothiry et al., IACR ePrint 2026/1260, manuscript dated 14 June 2026): a general verifiable SQL engine with modular relational-operator protocols and a planner tuned for prover time rather than ordinary query execution time. The paper reports 17/22 TPC-H queries at scale factor 0.1 (about 1m rows in the largest table), average 55 s proving (4 threads), 32 ms verification, and 24 KB average proof. It does not support five TPC-H queries in that experiment (including outer/semi-join cases), and its paper notes that it is not a privacy system. These are paper-reported TPC-H figures, not temporal-frontier measurements.
- Compare **TruthTable**, **qedb**, and **Proof-of-SQL / Poneglyph** only on the exact query operators each supports. Report query coverage, commitment/setup cost, prover/verification time, proof size, data leakage, trusted setup, supported arithmetic, and re-commit/re-key cost when schemas or query plans change.
- The key experiment is a hybrid: use authenticated owner-universe / log / frontier commitments to authenticate the exact source snapshot, then use a TruthTable-like relational proof to establish execution of supported joins/filters/aggregates over that snapshot. It still does not prove the real-world truth of source assertions or that a registry enumerated every real-world owner.

### 3. Incremental view and proof maintenance

- **VeriFed** (Hao et al., *Entropy* 28(4), 478, 21 Apr 2026): cross-chain continuous joins using a Unified Adapter Layer to align finalized snapshots, an Epoch Attestation Mesh, and a Delta-Linked Proof Forest that updates proof paths across epochs. Its temporal consistency is expressed as a user-bounded timestamp skew `Δ` among chain snapshots; this is a different trust/ordering model from Mycelix's verifier-relative owner vector frontier and partial-order knowledge cuts. The paper reports approximately 38 ms per epoch in its simulated WAN evaluation and a committee threshold for global root attestation. Treat those as paper-reported simulation results, not a directly comparable production latency.
- **DBSP** (Budiu et al., VLDB Journal 34, 2025, DOI 10.1007/s00778-025-00922-y) and **Differential Dataflow / Materialize-style IVM** are result-maintenance baselines. They maintain query results under input changes; they do not by themselves authenticate source completeness or provide independently verifiable proof deltas. Measure result-delta maintenance separately from proof-delta maintenance.
- **HMT** (Shangguan, Yaish & Malkhi, arXiv:2608.25206, 25 Aug 2026) optimizes access-weighted membership paths under changing skew with Huffman-Merkle layouts and elastic hot/cold tiers. Benchmark it for hot owner/receipt membership and repeated reference lookups only. Do not use it as a range-completeness structure; include migration/rebuild cost and worst-case depth, since cold paths can become long.

### Proof-domain planner experiment

Do not hard-code one proof engine for every workload. Prototype a planner that estimates total *qualified-answer* cost:

`C = C_source_auth + C_frontier + C_semantic_projection + C_query + C_proof + C_verify + C_update + C_invalidation`

Candidate plans:
1. **ADS-first** for point interval stabbing, narrow selectivity, and simple exact queries.
2. **Verifiable-SQL-first** for broad relational joins/aggregates after the exact input snapshot has been authenticated.
3. **IVM/delta-first** for continuous queries when the frontier transition is verified and invalidation precision is high.
4. **Full replay** when the delta preconditions fail, owner identity changes, a correction cone is uncertain, or policy/evaluator versions change.
5. **Indeterminate** when source-universe closure, checkpoint authenticity, correction ancestry, or query-plan semantics cannot be established.

The planner must report a proof-obligation matrix and never trade away a required proof obligation for lower latency. It should optimize only among plans that satisfy the same assurance level. Cost estimates must include proving, verification, data transmission, index update, re-commitment, cache invalidation, and peak memory; raw SQL execution time alone is not an objective.

### Fair-comparison matrix additions

Add these explicit workloads and failure modes:

- Same canonical validity-interval data translated into the native input semantics of VeriTS AIT, VTRQ T-ADS, XTDB, SQL Server, and Mycelix.
- Inclusive time windows vs half-open validity intervals as separate query profiles, with explicit conversion fixtures only when mathematically exact.
- Snapshot alignment with skew bound `Δ` vs vector-frontier incomparability; test that a scalar timestamp cannot silently stand in for an accepted causal frontier.
- Changed source root with unchanged query result; unchanged source root with changed verifier/policy scope; changed interval root with identical owner name but changed history reference.
- Result IVM with stale proof; valid proof-delta reuse; delta rejection followed by full recomputation.
- Hot-owner and Zipf membership skew, including cold-owner worst-case paths and tier migration churn.
- Query-plan adaptation where the cheapest execution plan is not the cheapest proof plan.

Sources:
- VeriTS: https://arxiv.org/abs/2608.28318
- VTRQ: https://arxiv.org/abs/2608.21314
- TruthTable: https://opencryptology.org/2026/1260/text
- VeriFed: https://doi.org/10.3390/e28040478
- DBSP: https://doi.org/10.1007/s00778-025-00922-y
- HMT: https://arxiv.org/abs/2608.25206

The benchmark must report these as distinct semantic families. A paper's headline result must never be transplanted into the Mycelix column without the same workload, proof obligation, and measurement boundary.
