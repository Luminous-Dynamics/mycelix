# Economic OS authenticated temporal interval query

Research prototype for complete point-in-time interval-stabbing proofs under one exact scoped root.

## Scope

The reference model answers:

`valid_from <= V && (valid_to == OPEN || V < valid_to)`

for one exact verifier, policy epoch, namespace, subject, claim and source-frontier digest. The output is complete only relative to the supplied tree root and exact scope.

This is **not** a source-completeness proof, root-authentication service, trusted clock, transparency service, witness quorum, payment authorizer or production index. A valid empty result does not establish that every accepted receipt was indexed or that a claim is globally absent.

## Go reference implementation

The first reference implementation is intentionally standard-library-only:

```sh
cd tools/economic/temporal-range-index/reference/go
gofmt -w .
go test -count=1 ./...
go vet ./...
go test -run '^$' -bench '^BenchmarkAuthenticatedIntervalV1$' -benchtime=1x -benchmem
```

The benchmark harness separates tree build, linear-scan semantic baseline, proof generation and proof verification at 1k, 10k and 100k records. The linear scan is a correctness/performance baseline, not an equivalent authenticated query.

## Preliminary one-shot baseline (not a performance qualification)

A local Go 1.23.2 smoke benchmark was run on an Intel Xeon Platinum 8573C with `-benchtime=1x`. One observed run after the hash-preimage allocation reduction:

| Records | Build | Build allocations | Linear scan | Proof generation | Proof verification |
|---:|---:|---:|---:|---:|---:|
| 1k | 0.97 ms | 0.60 MB | 7.9 µs | 5.4 µs | 20.5 µs |
| 10k | 13.8 ms | 5.84 MB | 75.3 µs | 4.0 µs | 8.0 µs |
| 100k | 159.6 ms | 57.95 MB | 745.7 µs | 8.4 µs | 9.5 µs |

These are single-sample smoke measurements, not p50/p95/p99, and must not be compared directly as equivalent query semantics: the scan is unindexed, while the proof-generation/verification numbers reuse an already-built in-memory tree and do not include source completeness, checkpoint authentication, network transfer or proof-wire decoding. The 100k builder remains expensive relative to a single scan. The hash encoding change reduced one observed build from 467 ms / 147 MB to 160 ms / 58 MB and reduced verifier allocations from 167 to 3; repeated controlled measurements are required before attributing a stable improvement.

Next benchmark pass must use at least 30 independent timed samples after warm-up, report p50/p95/p99 and raw samples, pin CPU/runtime/toolchain, run all workload distributions and selectivity classes, and include proof bytes, memory retained per record, incremental update costs and the Merkle B+ / conventional interval-index baselines. The output cardinality must be reported: all-overlap queries are output-bound.

## Qualification boundary

The Go reference includes interval-tree query proofs, bounded V1 wire encoding/decoding, full owner-log receipt inventory replay, and a separate strict `MYCITAE1` endpoint mapper. The standalone Rust crate at `tools/economic/rfc9162-proof-verifier` implements RFC 9162 tree hashing, inclusion and consistency proofs; it is not yet an independent Rust implementation of the temporal interval wire/profile.

The strict Go endpoint path can derive validity intervals from canonical endpoint payloads and compose that mapping over the exact manifest owner set. Its result is scoped to the supplied owner inventories and declared sequence cuts/gaps. The owner-log roots and frontier/forest root still require a separate authenticated checkpoint/signature/key/witness trust layer.

Remaining work includes Rust parity for the temporal interval profile and endpoint mapper, signed checkpoint binding, witness/gossip and split-view defense, frontier-relative correction resolution, historical decision certificate implementation, TLC execution for the authored TLA+ models, and repeated pinned-runner performance distributions.

This remains a research/reference verifier. It does not establish real-world source truth, legal effect, global absence, or authority to write journals, make payments, or perform external mutations.


## Frontier-index forest experiment

`forest.go` composes one authenticated interval root per owner into a canonical manifest bound to:

- verifier identity and policy epoch;
- accepted frontier digest;
- interval-query profile and scope;
- owner reference and stable history identity;
- owner-local sequence cut and separate append-only log tree size;
- owner receipt-log root, interval-index root and projection-audit digest;
- explicit unresolved owner gap ranges.

The caller must supply the exact owner set and forest root obtained from the separately verified frontier/checkpoint layer. Owner identifiers are sorted only for canonical encoding; sequence values from different owners are never compared or treated as a global time order.

The verifier returns only `CompleteForDeclaredIndexForest`: every result relative to the exact declared owner-index roots has been verified. `ProjectionCompletenessNotEvaluated` is always returned because this module does not verify that every accepted owner receipt was projected into the index. Gap metadata is retained in `HasOwnerGaps`; a forest result cannot silently hide it.

This is a composition prototype. It does not authenticate the frontier/checkpoint root, verify log consistency proofs, verify the projection-audit receipt, or grant a `CompleteForAcceptedFrontier` disposition.


## Full owner-log receipt-to-index projection replay

projection.go verifies the entire owner-log leaf sequence, not merely verifier-receipt entries. Ordinary owner-history events may occupy log positions, while canonical MYCELIX-KNOWLEDGE-RECEIPT-V1 leaves replace particular positions when verifier-acceptance receipts are present.

The inventory carries every ordered log leaf: zero-based leaf index, owner-local sequence and exact entry bytes. The verifier checks the sequence-to-leaf mapping against explicit gaps, recomputes receipt digests, recomputes the RFC 9162 SHA-256 Merkle Tree Hash over all leaves, and requires the result to match the owner log root digest in the forest binding.

Each canonical knowledge-receipt leaf must have exactly one typed interval or non-temporal projection. Leaves that do not use the V1 knowledge-receipt envelope stay in the log root and are counted separately. Missing receipt projections, malformed receipt-envelope prefixes, non-canonical leaf positions and mismatched root bytes fail closed.

The generic replay result is deliberately `ProjectionMatchesSuppliedAcceptedInventory`, with `ReceiptInventoryAuthentication=LogRootRecomputedButTrustExternal`. It proves that supplied ordered bytes reconstruct the claimed root; it does not authenticate the checkpoint/tree head that makes that root authoritative. The separately qualified signed-checkpoint/frontier owner must authenticate it.

The generic replay continues to report `ProjectionMappingAuthentication=NotEvaluated`. The strict endpoint mapper described below derives intervals from the canonical `MYCITAE1` payload profile; it does not reinterpret legacy JSON fixtures or trust caller-supplied endpoints.

## Forest-wide projection replay and formal model

`forest_projection.go` retains the generic legacy projection replay API, whose semantic mapper remains `NotEvaluated`. It also provides the strict `VerifyTemporalFrontierEndpointProjectionReplayV1` path: it checks the exact manifest owner set and external expected forest root, calls the strict per-owner endpoint replay verifier for every owner, verifies each committed projection-audit digest, and composes a deterministic forest mapping digest. Strict mapping reports `MappedFromCanonicalValidityEndpointsV1`; receipt-root authentication remains `LogRootRecomputedButTrustExternal`. Declared gaps are preserved in each audit and the forest result.

Owner sequence and receipt-log tree size are distinct coordinates. The V1 owner-log contract requires one log leaf for each non-gap owner sequence: TreeSize + total_gap_cardinality = OwnerSequenceCut. Each sequence maps to a zero-based leaf index after subtracting the gap positions that precede it. The quantities are not interchangeable, and the raw values are not assumed equal.

A first bounded TLA+ model is in `formal/TemporalIntervalProof.tla` with `TemporalIntervalProof.cfg`. It models four leaves, exact-start inclusion, exact-end exclusion, an open-ended interval, safe pruning, and complete partitioning of matching versus pruned records. It states invariants for no false pruning, no false result, complete proof partition, and exact result completeness at termination.

**Formal status:** the TLA+ module/config have been authored but TLC has not been run. Do not describe these invariants as model-checked until an exact TLC version, state count and successful run are recorded.


## Canonical validity endpoint mapper

`endpoint_mapper.go` defines the binary `MYCITAE1` endpoint payload profile. It requires explicit `VALID_FROM`, `VALID_TO`, or `OPEN_END` events, exact integer seconds/nanoseconds, and an explicit `validity_interval_ref`. Pairing is exclusively by that interval identity. Duplicate or competing endpoints return Conflict; missing endpoints return Incomplete; open-endedness is never inferred.

The mapper replays the entire declared owner-log prefix, validates canonical receipt-to-leaf binding and payload digests, checks owner sequence/gap mapping, reconstructs the RFC 9162 owner-log root with the streaming MTH accumulator, derives interval records and rebuilds each committed interval root. `ComputeOwnerEndpointProjectionReplayAuditV1` verifies the per-owner mapping; `VerifyTemporalFrontierEndpointProjectionReplayV1` composes it across the exact forest; `VerifyTemporalFrontierEndpointAwareQueryV1` combines the query proof with full endpoint replay.

The combined query reports `ProjectionCompleteness=MappedForDeclaredOwnerInventories`. This is deliberately narrower than "all accepted truth": it remains scoped to the declared owner logs/cuts, carries `HasOwnerGaps`, and keeps checkpoint/forest root trust external. The V1 mapper does not resolve corrections. See `docs/economic/temporal/VALIDITY_ENDPOINT_PROFILE_V1.md` and future design `CAUSAL_SUPERSESSION_PROFILE_V2.md`.

## Comparative benchmark and next research

The benchmark protocol in `docs/economic/temporal/COMPARATIVE_BENCHMARK_PLAN_V1.md` separates raw scans, ordinary interval indexes, SQL Server/XTDB bitemporal semantics, VeriTS authenticated time-series queries, and authenticated range-tree baselines. It specifies matched workloads, 20+ repeated runs, p50/p95/p99, raw samples, memory/proof-size metrics and correctness gates. Current CI benchmarks are one-iteration smoke only.

The historical-decision and correction follow-ons are specified in `HISTORICAL_DECISION_REPLAY_CERTIFICATE_V1.md` and `CAUSAL_SUPERSESSION_PROFILE_V2.md`. These are designs, not yet implementations.

## Canonical proof wire format

`wire.go` provides `MarshalIntervalPointProofV1` and `UnmarshalIntervalPointProofV1`. The wire frame begins with `MYCITPQ1`, then exact scope strings, the seconds/nanoseconds query instant, result count and a typed proof tree. Pruned nodes carry the authenticated count/summary/hash; branch nodes carry only their two ordered children; leaf nodes carry the canonical interval record. The decoder reconstructs leaf hashes/summaries and validates the proof tree before returning it.

Bounds: 64 MiB encoded proof, **1,000,000 records**, 2,000,001 proof nodes, recursion depth 64, and 1,024-byte UTF-8 strings. Nanoseconds must be below 1,000,000,000; end tags are exactly Finite or Open; trailing bytes and unknown node tags fail closed. The expected index root is intentionally **not embedded**: the caller supplies it from the independently authenticated checkpoint/frontier.

The benchmark harness now includes canonical proof wire encoding and decode-plus-verification sub-benchmarks and reports encoded proof bytes. They remain one-iteration CI smoke measurements unless explicitly run with repeated samples and a pinned environment.


## Adversarial interval workload matrix

`BenchmarkTemporalQueryWorkloadsV1` separates seven deterministic workloads at 1k / 10k / 100k intervals:

- disjoint sparse (one result);
- clustered intervals (local result groups);
- nested intervals (all overlap at the query point);
- all-overlap;
- future-only (complete empty result via future pruning);
- expired-only (complete empty result via end-boundary pruning);
- open-ended (all matching).

For each it reports build, linear-scan baseline, proof generation, proof node/pruned/expanded/returned-leaf counts, canonical proof bytes, and wire decode-plus-verification. The CI invocation uses one iteration per case only to catch harness/code regressions. It is not a stable performance measurement. Repeated pinned runs are still required for p50/p95/p99, confidence intervals and raw sample publication.


### Assertion payload byte binding

Each projected knowledge receipt now carries the exact assertion payload bytes referenced by its canonical `assertion_digest`. The replay recomputes SHA-256 over those bytes, requires it to match the digest inside the canonical receipt, applies 1 MiB per-payload and 64 MiB aggregate limits, and commits the payload bytes into the inventory digest.

This proves byte-to-digest consistency and binds the payload bytes used by later semantic mapping. It does **not** parse the temporal assertion schema or independently derive the supplied validity endpoints; `ProjectionMappingAuthentication=NotEvaluated` remains the only honest outcome until #6786 is implemented and qualified.


### Assertion payload bytes

Every knowledge-receipt projection now carries the exact assertion payload bytes named by the receipt's `assertion_digest`. The replay checks SHA-256(payload bytes) against that digest, limits each payload to 1 MiB and all payloads to 64 MiB per owner replay, and includes the payload bytes in the inventory digest. The canonical receipt bytes independently bind the same assertion digest.

This closes byte substitution and digest-only inventory gaps. It still does not parse the payload schema or derive the supplied validity endpoints. The status remains `ProjectionMappingAuthentication=NotEvaluated` until the separate mapper in #6786 is implemented and independently qualified.

### Owner-count and projection scaling smoke

The harness now includes:
- `BenchmarkFrontierForestV1`: 1 / 10 / 100 / 1,000 owners, separately measuring forest build and verification, with summed per-owner wire proof bytes;
- `BenchmarkOwnerProjectionReplayV1`: 100 / 1k / 10k / 100k owner-log receipts, measuring full-log RFC 9162 root reconstruction, payload digest checks and interval-index rebuild.

Both are one-iteration hosted CI smoke tests only. They do not produce stable p50/p95/p99 measurements or claim production performance.


## Frontier forest bounded formal model

`formal/TemporalFrontierForest.tla` and its configuration model two owners with independent sequence cuts, log tree sizes and gap cardinalities. The state machine distinguishes:
- manifest owner inclusion;
- per-owner interval proof presence;
- exact frontier digest binding;
- declared forest query completion;
- per-owner projection replay;
- frontier advance that invalidates a prior completion certificate.

Invariants require exact owner-set coverage before a declared forest result, projection replay to follow forest completion and cover every owner, and no completion certificate to survive a frontier advance. The configuration also checks the owner-local cardinality relation without introducing a cross-owner sequence ordering.

This model is authored but TLC has not been run. It is a formal specification artifact, not a model-checking result.
