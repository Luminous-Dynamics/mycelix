# ASSURE Incremental Proof Maintenance — Semantics and Protocol v0.1

Status: research design proposal, complementary to the owner exporter, full-rebuild circuit diff oracle and reverse invalidation planner. No incremental cache or delta-application engine is implemented by this note.

## 1. The paradigm shift

Treat changes to an assurance graph as **versioned evidence deltas**, not merely mutations to an in-memory graph. Each delta says which exact source record version was added, replaced, revoked, superseded or corrected; which previous snapshot it extends; and which claim/role/time scopes may be affected.

The target is not simply fast graph update. It is:

> Incremental proof maintenance whose output is exactly equivalent to a fresh full rebuild, while every stale or unverified claim is withdrawn before it can be consumed.

This requires separating at least four operations:
1. structural graph delta maintenance;
2. witness-circuit/path-family maintenance;
3. role/claim/time ScopeId maintenance;
4. non-monotonic assurance verdict recomputation.

A structural ContentId may be reusable while its old ScopeId is no longer valid. A cached path family is not permission to reuse an old completeness or authorization verdict.

## 2. Prior art and what it does not solve

| Work | Established idea | ASSURE-specific boundary |
|---|---|---|
| Differential Dataflow (CIDR 2013) | Incremental computation over changing collections, including nested iteration and incrementally updated graph analyses. | We must preserve exact owner record versions, authority, bitemporal state and fail-closed claim semantics. |
| DBSP / Incremental View Maintenance (VLDB 2025) | General delta-based maintenance for rich queries, including recursive and non-monotone query classes. | A correct delta view is not automatically a trustworthy assurance statement; source authentication and claim scope remain separate. |
| IMP / Incremental Maintenance of Provenance Sketches (EDBT 2026) | Efficiently maintains coarse over-approximating provenance sketches under updates and handles stale sketches. | Sketches are not exact materialized witness paths; compare update economics without weakening exact provenance. |
| Fully Dynamic Transitive Reduction (ICALP 2025) | Maintains a reachability-preserving directed graph under edge insertions/deletions; one reported algorithm has O(m + n log n) amortized update time for sparse directed graphs. | Transitive reduction can discard edges while preserving reachability. ASSURE cannot discard distinct edge versions or source-evidence records merely because reachability is unchanged. |

These systems establish incremental computation and dynamic graph maintenance as prior art. The potential ASSURE contribution is the correctness contract connecting those techniques to exact, role-bound, bitemporal, evidence-complete assurance.

## 3. Delta envelope

Every immutable delta should include:

- delta schema/version and operation type;
- previous graph snapshot digest and next graph snapshot digest;
- source registry ID/version and source record ID/version;
- previous record digest (required for replace/revoke when a predecessor exists);
- next canonical record digest or authenticated tombstone digest;
- exact changed node/edge IDs and old/new edge endpoints;
- valid-time interval and transaction/recorded time;
- issuer identity and authentication verdict reference;
- declared policy/profile/claim/role impact hints;
- source-evidence references supporting the update.

A delta MUST name the exact base snapshot it extends. Applying it to a different base, skipping a required predecessor, receiving an ambiguous duplicate, or encountering an out-of-order sequence must fail closed and trigger a full reconciliation.

### Delta classes

| Class | Examples | Required effect |
|---|---|---|
| Dependency structure | edge insert/remove/endpoint replacement/version change | Update affected Root/Extend/Choice families; recompute reverse consumer/claim cone. |
| Node evidence | identity, effect class, source evidence or currentness change | Recommit exact node record; invalidate paths whose suffix contains it; re-evaluate inventories and affected claims. |
| Role authority | root set, role, currentness, validity interval, source evidence | Recompute that role binding; reissue every terminal reference under the new ScopeId. |
| Relation semantics | relation policy version/disposition, graph schema mapping | Full rebuild for every claim whose semantics depend on the changed policy/mapping. |
| Coverage/completeness | Complete -> Partial/Unknown; newly authenticated completeness evidence | Recompute dimension inventories and claim disposition. Never infer Complete from absence of an observed blocker. |
| Time correction | valid-time or recorded-time retroactive correction | Rebuild at each affected bitemporal query; retain prior historical result and its old ScopeId. |
| Authentication/trust | signer revocation, issuer delegation change, trust-policy version | Re-evaluate current acceptance of affected attestations without erasing the historical fact that a signature was made. |
| Global policy/profile | claim semantics, fault-domain profile, canonicalization version | Full owner projection and circuit rebuild for all dependent scopes. |

## 4. Monotone and non-monotone state

Do not combine all updates into one Boolean "valid" flag.

### Structural state
The selected graph and its path-family circuit may be maintained using exact signed deltas. An edge version is immutable: replacing an edge creates a new version and retracts the old version from the new snapshot; it does not edit an old record in place.

### Scope state
A scope commits the binding, claim, profile, header, relation-policy record, projection record package, and both bitemporal coordinates. Any scope-field change causes a new ScopeId. Structural ContentIds may survive a scope change, but all old WitnessReferences must be reissued.

### Completeness and assurance state
Completeness is non-monotone:
- A new stale/revoked/unknown edge can downgrade a previously Complete binding.
- A policy change can turn a previously followed relation into correlation-only, unknown or unsupported.
- A coverage correction can introduce an unknown remainder.
- A resource-budget change can alter whether a bounded closure is complete.
- A source correction can change the historical validity of a prior record.

A delta processor MUST NOT incrementally preserve a positive Complete verdict merely because all previously seen witnesses still exist. It must re-evaluate the relevant negative/coverage conditions or fall back to a full projection.

### Authentication and authorization state
A valid signature is not source truth. A revocation or trust-policy change can make a receipt unacceptable now while retaining it as a historical attestation. The verifier must report historical validity and current acceptance separately.

## 5. Exact invalidation contract

PR #7079 now provides two reference oracles:

- src/circuit_diff.rs compares two full circuits by structural ContentId, terminal mappings and ScopeId. It identifies the exact structural reuse candidate set and whether all old references must be reissued.
- src/invalidation.rs uses the union of previous and next dependency snapshots to identify terminal path suffixes and upstream consumer/claim roots affected by changed node/edge records, plus explicit scope/global rebuild requirements.

An incremental updater must:
1. validate the delta base digest and authenticate source material before applying authority-bearing changes;
2. derive the complete changed-node/edge set from the authenticated delta;
3. obtain the invalidation plan from old/new edge snapshots;
4. retract or mark stale every affected old witness/claim reference before publishing the new snapshot;
5. update/rebuild only the affected circuit regions when the semantics permit;
6. re-evaluate inventories, currentness, relation policy, bitemporal validity, unknown remainder and resource budgets;
7. produce a new complete ProjectionReceipt and circuit;
8. compare the result against the v0.1 full owner projection and v0.2 full circuit rebuild in qualification tests;
9. publish a new ScopeId and immutable package manifest;
10. emit an authenticated update receipt in the #7093 attestation layer.

The incremental result MUST equal the fresh full rebuild after canonicalization. If the base snapshot, delta sequence, policy version or source verification is ambiguous, perform a full rebuild or return non-PASS. Never silently reuse a stale Complete result.

## 6. Candidate implementation architecture

### Layer A — immutable delta log
Append-only, content-addressed sequence of signed or externally authenticated record transitions. Each item references its predecessor and exact source version.

### Layer B — impact index
Maintain forward dependency adjacency, reverse consumer adjacency, root/terminal membership, node-to-gate and edge-to-gate indexes, and a mapping from changed source IDs to affected ScopeIds.

### Layer C — circuit updater
Apply Root/Extend/Choice insertions/retractions using exact ContentId preimages. Reference counts or a proven liveness algorithm can identify unreachable gates. Do not use probabilistic reference counting or approximate deletion on the normative path.

### Layer D — semantic requalification
Run the owner projection's temporal, relation, currentness, coverage, budget and orphan checks. This layer can downgrade or reject the entire binding even when only a local circuit cone changed.

### Layer E — reconciliation
Periodically compute a fresh full projection/circuit and compare every package field and witness set against the incrementally maintained result. This is a production safety backstop, not a replacement for correctness proofs.

### Layer F — attested publication
Bind the new circuit archive, full owner records, source evidence and delta chain in one immutable package manifest. #7093 supplies signer authorization, transparency, revocation and rollback/freeze protection.

## 7. Rebuild and trust boundaries

- A missing or corrupt reverse index is reconstructed from authoritative records; never infer an empty dependency set.
- A missing delta predecessor or base snapshot mismatch invalidates the incremental chain.
- A changed graph schema, relation policy, fault-domain profile or canonicalization version forces requalification/full rebuild.
- A changed RoleBinding root set requires full binding reconstruction.
- A source revocation or issuer distrust must withdraw current acceptance even if content hashes remain unchanged.
- A scope-only change can preserve circuit structure but can never preserve the old witness references.
- Unknown/unavailable records remain explicit unknown remainder; incremental absence is not evidence of completeness.
- Historical snapshots remain queryable with their original valid-time/recorded-time coordinates and immutable ScopeIds.

## 8. Benchmarks and gates

Use the same frozen graphs and mutation manifests as ASSURE_BENCHMARK_PROTOCOL_V0_1.md.

### Update workloads
- 1, 10, 100 and 1,000 deltas per batch;
- local leaf evidence replacement;
- edge deletion and endpoint replacement;
- shared suffix/common trust-root change;
- role-root change;
- relation-policy change;
- retroactive valid-time correction;
- revocation and supersession;
- coverage Complete -> Partial/Unknown;
- out-of-order, duplicate, missing and forged delta envelopes.

### Metrics
- delta validation and authentication latency;
- impact-plan p50/p95/p99;
- changed terminal count and upstream claim-root count;
- touched/reused/added/removed gate ContentIds;
- number of records and gates re-canonicalized;
- actual bytes read/written and cache hit/miss/eviction/invalidation counts;
- incremental update p50/p95/p99 and peak RSS;
- full rebuild latency and amortized cost;
- stale verdict withdrawal latency;
- exact full-rebuild equivalence and false-negative impact rate;
- serialization and complete package bytes.

### Prospective gates
- 100% recall of affected terminal families and impacted claim roots on at least 10,000 generated old/new snapshot pairs; zero false-negative invalidations.
- 100% exact incremental-vs-full-rebuild package equivalence on the frozen mutation corpus.
- 0 stale Complete results after revocation, policy, scope, time or completeness changes.
- 0 accepted out-of-order/missing-predecessor deltas.
- 0 cross-role, cross-claim, cross-policy, cross-snapshot or cross-time replay.
- At least 90% structural ContentId reuse on defined local leaf updates where no shared suffix/common root is touched; report shape and evidence bytes.
- No incremental optimization may increase false Complete or hide unknown remainder.
- Full rebuild fallback is always available and must be deterministic.

All thresholds are proposed acceptance targets, not achieved results. Report precision/over-invalidation separately from recall; conservative extra invalidation is a performance cost, while missed invalidation is a safety failure.

## 9. Relation to standards and SOTA

- Differential Dataflow: https://www.microsoft.com/en-us/research/publication/differential-dataflow/
- DBSP / IVM: https://arxiv.org/abs/2203.16684
- DBSP VLDB 2025 publication: https://mihaibudiu.github.io/work/budiu-vldb25.pdf
- IMP / EDBT 2026: https://arxiv.org/abs/2505.20683
- Fully Dynamic Transitive Reduction / ICALP 2025: https://drops.dagstuhl.de/entities/document/10.4230/LIPIcs.ICALP.2025.92
- RFC 8949 deterministic CBOR: https://www.rfc-editor.org/rfc/rfc8949.html
- CDDL updated by RFC 9682: https://www.rfc-editor.org/rfc/rfc9682.html

These systems show that delta-based and dynamic graph maintenance are established. The unresolved engineering contribution is to couple exact updates with source-owner evidence, bitemporal role scope, non-monotonic completeness and authenticated historical receipts without stale positive assurance.
