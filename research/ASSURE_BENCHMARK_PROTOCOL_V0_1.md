# ASSURE matched benchmark protocol v0.1

Status: prospective protocol; no performance superiority has been demonstrated.

Purpose: compare owner-side dependency assurance and compressed witness provenance against existing provenance, graph-storage and preservation-adjacent systems without changing the correctness contract or comparing unlike operations.

## 1. Benchmark principles

1. Correctness is a gate, not a score. Any false `COMPLETE`, missing witness, wrong edge version, wrong role scope or stale result invalidates the run.
2. Compare equivalent semantics. A system that answers a broader or narrower query is reported as a different workload, not as a directly comparable competitor.
3. Measure the full assurance package as well as the compressed circuit. Do not exclude evidence payloads from one implementation and include them in another.
4. Separate cold construction, persistence, warm lookup, update maintenance, invalidation and output materialization.
5. Never infer independence from path multiplicity, replica count, cache partitioning or distinct identifiers.
6. Keep v0.1 explicit enumeration as the audit-simple reference until v0.2 has exact differential agreement and independent review.
7. Synthetic performance does not establish source authenticity, archival recovery or Designated Community usability.

## 2. Implementations and comparison baselines

| Baseline | Role in comparison | Fair-comparison requirement |
|---|---|---|
| ASSURE v0.1 explicit owner exporter | Correctness oracle and current owner-side baseline | Same graph snapshot, relation policy, role roots, time coordinates, selected evidence and output policy. |
| ASSURE v0.2 full circuit | Compressed exact path representation | Include canonical record serialization, scope commitment and source/evidence records in package accounting. |
| ASSURE v0.2 incremental update | Target implementation for update workloads | Must match a fresh full rebuild exactly after each mutation. |
| Topological DAG dynamic programming | Lightweight algorithmic baseline | Report separately for reachability/path counts versus full path enumeration; it cannot stand in for exact evidence witnesses if it returns only counts. |
| ProvSQL 1.14.1 | Relational provenance/circuit baseline | Record PostgreSQL version, semiring, recursive-query shape, `provsql.prob_cache`, `provsql.prob_cache_size`, `provsql.idp_fold`, canonical circuit forms, hits/misses/evictions, compiler and cancellation budgets. Include cold-cache and warm-cache runs. |
| SPARSECALIB | Query-oriented lossless provenance storage baseline | Match POI/forward/backward query semantics, include complete source records and resolver artifacts, and separate startup/load cost from resident batch latency. Its published evaluation is five graphs from one CADETS file family; do not transfer its ratios to other data. |
| Neo4j / indexed graph database | General-purpose graph query baseline | Record indexes, constraints, query plans, cache state, storage layout and full graph/evidence payload. |
| Dehydrator / LEONARD | Provenance compression and lossless-reconstruction baselines | Measure storage, calibration/training, reconstruction, supported query cost and any auxiliary model/data. Exclude no calibration cost. |
| IMP provenance sketches | Incremental approximate-provenance baseline | Report stale-sketch detection, maintenance cost and safe over-approximation separately. A data-skipping sketch is not an exact path witness. |
| ASSURE fixed binary archive v1 | Experimental compact durable circuit package | Include encode/decode time, bytes, validation and cross-version rejection. |
| Deterministic CBOR (RFC 8949 core deterministic encoding) | Interoperable structured binary serialization baseline | Use an explicit CDDL schema, identical semantic fields, deterministic ordering and strict decoding. Compare package size, encode/decode latency, memory and independent-language support. |

**Current literature boundary:** ProvSQL 1.14.0 introduced canonical structural-form reuse for compiled d-DNNFs and independent-component folding; 1.14.1 added further shared-circuit evaluation improvements and reported about 3× faster `add_provenance` on one 500,000-row/two-index workload. The default compiled-structure cache is per session and 64 MiB. IMP studies incremental maintenance of over-approximating provenance sketches under updates. SPARSECALIB specializes storage and query execution for POI filtering and forward/backward tracing. None of these results directly establishes the performance of owner-scoped, bitemporal, fail-closed dependency assurance.

## 3. Frozen graph corpus

Every generated graph must record generator version, seed, node/edge count, serialized input SHA-256, degree distribution, path-count distribution, role-root set and expected output SHA-256.

### Topology panel

- Chains and long dependency ladders.
- Trees and high-fan-out hubs.
- Layered diamonds and exponential path families.
- Shared-prefix and shared-suffix DAGs.
- Multiple roots with overlapping and disjoint closures.
- Alias-heavy identities where many nodes map to one canonical identity.
- Sparse and dense acyclic graphs.
- Many small components and one large connected component.
- High-degree join points, repeated edge types and deep graphs.
- Cycles, dangling endpoints, duplicate IDs and malformed topological orders as rejection fixtures.

### Scale panel

| Tier | Nodes | Edges | Purpose |
|---|---:|---:|---|
| Small | 100 | 500 | Exhaustive path-set equality, debugging and mutations. |
| Medium | 10,000 | 50,000 | Primary latency, memory and incremental-update target. |
| Large | 100,000 | 500,000 | Owner input-ceiling stress and bounded-memory behavior. |

A graph that exceeds crate limits is a declared rejection test, not a benchmark success.

### Assurance panel

Vary role-root count, identities per node, 15 fault-domain dimensions, source-evidence multiplicity, relation dispositions, currentness, valid-time intervals, transaction-time intervals, time quality, coverage completeness, disclosure mode and resource budgets.

Include these edge classes independently: dependency, correlation-only, independence evidence, unknown and unsupported. Do not merge these classes in the benchmark adapter.

## 4. Query suite

| Query ID | Operation | Required output |
|---|---|---|
| Q1 | Validate snapshot and relation policy | Validation result and explicit failure code. |
| Q2 | Build one role's dependency closure | Ordered selected nodes/edges, status and unresolved remainder. |
| Q3 | Count paths to a target | Exact count or explicit overflow. |
| Q4 | Expand one exact witness | Ordered nodes, edge IDs and versions, role/scope reference. |
| Q5 | Expand bounded k witnesses | Deterministic output, output bytes and truncation flag. |
| Q6 | Expand all witnesses on tractable graphs | Exact witness set and equality receipt. |
| Q7 | Build fault-domain inventories | Multi-valued identities, effect classes and completeness per dimension. |
| Q8 | Resolve correlation/independence references | Separate evidence records without dependency traversal. |
| Q9 | Reverse dependency-impact cone | Exact affected nodes/edges/claims after an update. |
| Q10 | Rebuild at historical valid-time / recorded-time pair | Exact bitemporal result and scope ID. |
| Q11 | Durable archive encode/decode | Byte-identical reserialization, identical ScopeId and terminal WitnessReferences, strict rejection of tampered/truncated/noncanonical packages. |
| Q12 | Exact full-rebuild circuit diff | Reused/added/removed ContentIds, changed terminal families, scope reissue requirements and equality with a fresh full rebuild. This is the oracle target for future incremental maintenance, not itself an incremental benchmark result. |
| Q13 | Reverse dependency impact planning | Affected terminal path suffixes, upstream claim/consumer roots, scope-only reissue, and global-semantic full-rebuild classification. Compare with explicit old/new path enumeration. |
| Q14 | Versioned delta application | Apply authenticated insert/replace/revoke/coverage/time deltas to an exact base snapshot; verify predecessor chaining, version monotonicity, stale-verdict withdrawal and byte-equivalent full-rebuild reconciliation. |
| Q15 | Deterministic CBOR serialization | Encode/decode the identical circuit fields using the proposed CDDL profile and RFC 8949 core deterministic rules; compare bytes, latency, allocation, strict validation and cross-language agreement. |

When a baseline cannot perform a query with the same semantics, mark it unsupported. Do not substitute a nearby metric.

## 5. Mutation and incremental-update panel

Use frozen parent snapshots and deterministic update scripts:

- dependency edge insertion, removal, version replacement and endpoint replacement;
- node insertion, removal, identity change and source-evidence change;
- RoleBinding root, role, currentness, validity, recorded interval and evidence changes;
- relation-policy disposition and version changes;
- retroactive valid-time correction and transaction-time correction;
- source revocation, supersession, stale status and unknown status;
- coverage Complete -> Partial / Unknown / NotApplicable transitions;
- graph schema and canonicalization-version changes;
- local change outside a root's dependency cone;
- global change to a shared trust root or policy;
- cache corruption, scope mismatch, stale entry and replay from another role/snapshot;
- durable archive truncation, trailing bytes, unknown version/tag, oversized count, duplicate ContentId, missing/forward gate reference, Choice endpoint mismatch, terminal mismatch, altered gate digest and scope digest;
- dependency node and edge insertion/removal/endpoint replacement/currentness changes, verifying both terminal path-family suffixes and reverse consumer/claim cones against explicit previous/next graph traversal;
- deterministic binary archive versus RFC 8949 core deterministic CBOR encoding of the same fields;
- dependency node and edge insertion/removal/endpoint replacement/currentness changes, verifying both terminal path-family suffixes and reverse consumer/claim cones against explicit previous/next graph traversal;
- delta-log duplication, missing predecessor, wrong base digest, out-of-order version, stale/revoked issuer, time correction, policy/profile change and unknown-remainder introduction.

For every mutation compare:
1. full v0.1 projection;
2. v0.2 full circuit rebuild;
3. v0.2 incremental update;
4. a clean-room replay of the serialized receipt.

The incremental result must equal the fresh rebuild byte-for-byte after canonicalization. Every affected expression/claim is invalidated; unchanged structural ContentIds may be reused only with a newly checked ScopeId. Cache lookup must fail closed on missing source evidence or mismatched graph/policy/time/header/role context.

## 6. Measurements

### Latency and compute

Record p50/p95/p99 and max latency for:
- validation;
- full owner projection;
- circuit construction;
- header/role/policy/closure canonicalization and hashing;
- circuit persistence/load;
- single-witness expansion;
- k-witness expansion;
- full witness expansion on tractable graphs;
- incremental update and invalidation;
- full rebuild;
- cold process startup and warm resident query separately.

Also record CPU time, core count, peak RSS, allocation count where available, GC if applicable, energy if measured, and exact hardware/toolchain.

### Storage, reported in two mandatory ledgers

**Ledger A — circuit representation:** gate bytes, ContentId/ScopeId bytes, topology/index bytes, serialization overhead and caches.

**Ledger B — full assurance package:** Ledger A plus SnapshotHeader, RoleBinding, relation policy, complete selected node/edge records, all source-evidence references and payloads, role inventories, unresolved-remainder records, signature/authentication material when implemented, and any external calibration/model/index artifacts.

Compare both with the explicit enumerated-witness package containing the *same* node/edge/evidence records and the same query capability. Report both compression ratios. A small circuit that omits evidence is not a smaller equivalent assurance package.

### Serialization and durability

Record circuit archive bytes, full assurance-package bytes, encode/decode p50/p95/p99, peak decode RSS, validation steps, cold/warm behavior and cross-language equality. The circuit-only archive MUST NOT be reported as the full assurance package because it omits selected source records and evidence payloads. Compare the v1 fixed binary archive with the proposed fixed-array deterministic-CBOR profile (`DURABLE_WITNESS_CIRCUIT_CBOR_V1.cddl`) using the same data. Record whether an independent CDDL parser and second CBOR implementation validate the schema and produce identical semantic values.

### Versioned delta application

Replay delta batches of 1, 10, 100 and 1,000 changes. Record base-snapshot verification, predecessor checks, authenticated update-material verification, delta processing latency, requalification latency, fallback/full-rebuild rate, stale-verdict withdrawal latency and reconciliation equality. Deliberately inject duplicated, reordered, missing and wrong-base deltas; they must fail closed. The delta ledger must preserve old/new record digests and bitemporal coordinates.

### Structural diff and dependency invalidation

For every generated old/new DAG pair, compare planned affected terminal families and affected claim roots with explicit path enumeration on both snapshots. The safety target is 100% recall: zero missed terminals and zero missed impacted role roots. Report precision/over-invalidation separately, since conservative over-invalidation is safer than stale positive claims but can damage performance.

Also report reverse-cone size, forward dependency-suffix size, affected claim count, affected terminal count, planner p50/p95/p99, and work saved versus a full rebuild. Do not call the planner an incremental cache. Only report actual reuse after an updater consumes the plan and its post-update circuit matches a fresh full rebuild.

For two fully rebuilt circuits, report the exact reused/added/removed ContentId sets, changed terminal families and whether ScopeId changed. Distinguish structural reuse from terminal-reference reissuance: a metadata-only scope change can reuse every gate while invalidating every old `(ScopeId, ContentId)` witness reference.

For an eventual incremental updater, compare its post-update gate/terminal sets and serialized receipt byte-for-byte with the full rebuild and this diff oracle. Report actual cache reads/writes/reuse separately; the full-rebuild oracle's candidate reuse set is not evidence that any gate was incrementally reused.

Report:
- fraction of structural gate ContentIds reused;
- number and bytes of gates recomputed;
- affected reverse-cone size;
- number of claims re-evaluated;
- cache hits, misses, evictions and invalidations;
- invalidation false negatives and unnecessary invalidations;
- ScopeId changes for every changed authority or temporal context.

## 7. Correctness and acceptance gates

These are prospective, not achieved results:

- 100% exact witness-set agreement on exhaustive small graphs and at least 10,000 deterministic generated DAGs.
- 100% exact owner-receipt-to-circuit differential agreement for every selected terminal on a frozen branching/shared-suffix corpus.
- Zero false `COMPLETE` across at least 10,000 adversarial source, relation, coverage, time, budget and scope mutations.
- 100% deterministic canonical bytes and IDs under permutations of set-like input collections.
- Zero accepted cross-role, cross-claim, cross-policy, cross-snapshot, cross-valid-time or cross-recorded-time witness replay.
- For exponential-path graphs, at most 3 x (V + E) structural expression nodes per binding, excluding source-record payloads.
- At least 100x smaller circuit representation than explicit path enumeration on the deliberately exponential-path panel, with exact requested witness expansion.
- p95 one-witness expansion below 10 ms and p95 expansion of 100 witnesses below 100 ms on a declared 10k-node/50k-edge warm runner, with path length <=64 and output bytes reported.
- At least 90% structural ContentId reuse after a local single-edge update where the changed edge does not affect the remaining dependency cone.
- Exact equivalence of incremental and full rebuild results after every mutation.
- No increase in false COMPLETE, no weakened failure gates and no hidden unknown remainder.

If a performance target fails, retain the correctness gate and explain the shape-dependent cause. Do not tune by excluding hard graph classes or source evidence.

## 8. Reproducibility manifest

Each run emits a machine-readable record with:
- benchmark protocol version and case ID;
- repository commit and exact tree SHA;
- compiler/toolchain and dependency lock digest;
- OS, CPU, RAM, storage and runner image;
- graph generator version, seed, graph SHA-256, node/edge counts and topology descriptors;
- source/evidence payload byte counts and canonical digest;
- baseline version/configuration, cache settings and warm/cold phase;
- query ID, output size, latency samples, CPU and peak RSS;
- correctness oracle/version and exact result digest;
- failed, skipped, queued and not-run states without conflation.

A benchmark result without this manifest is exploratory only.

## 9. Evidence ceiling

Synthetic DAG equality establishes algorithmic behavior on the generated corpus. It does not authenticate LEX-NET source records, prove a real inventory complete, establish organizational independence, certify an OAIS/ISO 16363 repository, show a successful LOCKSS repair, demonstrate a restore, or prove designated-community usability. Those need separate source-owner authentication, independent evidence, restore drills and operational audits.

## 10. Reference literature

- ProvSQL 1.14.1 changelog: https://www.pgxn.org/dist/provsql/1.14.1/CHANGELOG.html
- ProvSQL canonical circuit and d-DNNF cache documentation: https://provsql.org/docs/dev/probability-evaluation.html
- ProvSQL overview: https://provsql.org/overview/
- IMP / Incremental Maintenance of Provenance Sketches: https://arxiv.org/abs/2505.20683
- SPARSECALIB: https://doi.org/10.1007/s44443-026-01439-2
- SPARQLcirc: https://arxiv.org/abs/2611.00128
- ProGQL: https://arxiv.org/abs/2510.22400
- OAIS / ISO 14721:2025: https://www.iso.org/standard/87471.html
- OCFL 1.1: https://ocfl.io/1.1/spec/
- PREMIS 3.0: https://www.loc.gov/standards/premis/v3/
- LOCKSS: https://www.lockss.org/use-lockss/how-lockss-works
- NDSA Levels v2.1: https://www.ndsa.org/publications/levels-of-digital-preservation/
