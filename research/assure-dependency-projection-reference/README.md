# ASSURE-DEPENDENCY-PROJECTION-001 — Owner-side reference exporter

**Tracking:** Mycelix #6124  
**Source relation owner:** LEX-NET-030 / #1243  
**Fault-domain profile owner:** QUAL-001E / #1371  
**Receiving model:** ASSURE-PORTFOLIO-CUT-002 / #5762, #5765, #6121  
**Status:** research-only reference, draft; not a deployed API.

## Why this exists

The transitive graph and multi-valued receiver solve different halves of the problem. LEX-NET-030 defines evidence/provenance relations; the transitive reference computes dependency closure and common-cause facts; the #6121 receiver consumes multi-valued, dimension-qualified fault-domain identities. Domain consumers such as Symtropy need the actual role-specific closure and its paths—not only a cut-set report or a node count.

The missing object is a deterministic, versioned, role-bound closure projection. A consumer must be able to verify exactly which root, nodes, edges, evidence records and temporal snapshot support every projected dependency.

This crate is a proposed owner-side reference for that export boundary. It is deliberately separate from the cut-set solver and from Symtropy's property-specific impact evaluator.

## Core design decisions

### Three non-interchangeable type axes

The projection keeps three concepts separate:

1. LEX-NET relation kind: DerivedFrom, MirrorOrRepublish, SameTrustRoot, SameOperator, PotentiallyCorrelated, DependencyUnknown, and related relations.
2. QUAL-001E fault-domain dimension and canonical identity: for example ExecutionProvider plus identity digest, Runtime plus identity digest, TrustRoot plus identity digest.
3. Downstream consumer dependency category: for example a preservation reader, font, schema, parser, runtime, sensor, route or verifier.

These are not aliases. A relation kind is not a fault-domain dimension, and neither is a consumer's required capability. Consumers need an explicit, separately versioned mapping from their domain propositions to owner-projected source identities.

### Pinned relation policy

Each edge carries its relation kind, stable ID/version, direction, currentness, validity/recorded intervals and source evidence. It does not carry a free-form per-edge traversal decision.

A separately identified relation policy classifies every supported relation kind as FollowAsDependency, CorrelationOnly, IndependenceEvidence, Unknown or Unsupported.

The policy digest must equal the pinned relation-policy digest, and the policy must classify all 14 relation variants exactly once. Unknown/unsupported relations cannot be treated as ordinary dependency edges or silently discarded.

This prevents a mutable edge flag from changing graph meaning without changing the pinned interpretation policy.

### Bitemporal selection

Each binding, node and edge has two half-open intervals: valid time (when the record is true in the modeled world) and transaction time (when the source registry recorded that version). The projection selects a valid-time instant and a registry transaction-time snapshot independently.

It supports both “what dependency graph is valid at time T?” and “what did the registry know about that graph as of transaction time S?” Exact-time claims require Exact time quality. Bounded or unknown time quality yields INCOMPLETE.

### Full path witnesses, not just reachability

For every admitted root-to-node path, the output retains the binding and role, root and terminal IDs, ordered node IDs, ordered edge IDs, source evidence for the binding/nodes/edges, and a witness status.

Two different paths to the same canonical identity remain two witnesses. Inventory deduplication does not erase provenance. Two node IDs with the same dimension-qualified identity are counted once in the identity set while preserving both source node IDs and all paths.

### Multi-valued identity and completeness

Every role binding has one declaration per canonical fault-domain dimension: Complete, PartialKnownWithUnknownRemainder (known identities retained), Unknown, or NotApplicable with a claim-specific rationale.

Identities are never collapsed into one composite digest. Identical digest bytes in different dimensions remain different identities. An incomplete inventory retains its known subset but cannot yield a complete projection.

### Fail-closed resource limits

The first reference sets hard caps before traversal:

| Dimension | v0.1 cap |
|---|---:|
| Role bindings per snapshot | 256 |
| Input dependency nodes | 100,000 |
| Input dependency edges | 500,000 |
| Total source evidence references | 500,000 |
| Canonical identities per node | 64 |
| Per-binding closure nodes | 100,000 |
| Per-binding closure edges | 500,000 |
| Per-binding path witnesses | 1,000,000 |
| Per-binding dependency depth | 4,096 |

A caller may set lower per-binding budgets. Reaching a depth, node, edge or witness budget emits a bounded prefix with explicit remainder and a non-PASS disposition. It never publishes a truncated inventory as complete.

These are safety ceilings, not demonstrated throughput claims. Adjust them only after adversarial memory/runtime benchmarks.

## Owner/consumer boundaries

| Component | Owns | Must not do |
|---|---|---|
| LEX-NET-030 (#1243) | Canonical evidence-dependency and corroboration relation semantics | Infer trust or factual truth |
| QUAL-001E (#1371) | Fault-domain dimensions, sharing and correlated-failure profile | Turn unknown into independent |
| This projection reference / #6124 | Snapshot selection, role-root binding, typed graph closure, path witnesses, multi-valued inventory and owner issues | Reimplement cut-set enumeration or certify source bytes |
| ASSURE-PORTFOLIO-CUT-002 (#5762) | Profile-specific separation and common-cause/cut-set semantics | Pretend a partial inventory is complete |
| Domain consumer, e.g. Symtropy #8229 | Map essential properties/claims to dependencies and assess impact | Traverse LEX-NET independently or invent relation semantics |

This project intentionally does not compute cut sets. It exports canonical identities and path evidence for the receiving assurance implementation.

## Relation to standards and current systems

The reference should complement, not replace, established preservation and provenance systems.

| Baseline | Established strength | Complementary contribution targeted here |
|---|---|---|
| OAIS / ISO 14721:2025 | Designated Community, information preservation responsibilities and the OAIS functional model | Machine-checkable dependency graph export bound to the exact claim, profile and temporal snapshot |
| OCFL 1.1 | Versioned, transparent, rebuildable digital object storage and fixity inventories | Explain which interpretation/evidence paths survive when dependencies—not just stored files—change |
| PREMIS 3.0 | Preservation metadata around Objects, Events, Rights and Agents | Bind typed dependency edges, role roots, source records and full path witnesses into a consumer-ready closure |
| LOCKSS | Distributed preservation lifecycle, peer comparison and repair | Retain provenance/correlation paths and role-specific dependency closure alongside fixity/replication evidence |
| NDSA Levels v2.1 | Practical program-level preservation assessment, with a March 2026 sustainability update | Measure object/property-level closure and recovery evidence, not only program maturity |
| Provenance semirings / ProvSQL | Explain how query results depend on source tuples and paths; support richer provenance reasoning | Combine query provenance with bitemporal graph snapshots, fault-domain identities, source-path witnesses and fail-closed completeness |

This is an integration target, not a claim that the reference is already superior to those systems. The strongest algorithmic comparison is graph-query provenance: semiring provenance over graph databases computes provenance for regular path queries and examines performance/generalization trade-offs; ProvSQL offers provenance circuits for relational query evaluation. We should compare closure/witness generation to those methods on matched graph families, not claim that an owner-specific DAG walk beats general-purpose provenance systems.

## Paradigm shifts to pursue

### 1. From dependency graph to claim-conditioned proof graph

A source edge may be essential for an authenticity claim, relevant only as evidentiary lineage to a semantic claim, or a correlation fact for an independence profile. The same graph snapshot can support different claim/profile projections without changing source truth.

### 2. From reachability to path-complete provenance

A dependency is not fully explained by saying it is reachable. Every emitted canonical identity should carry exact root-to-source paths, edge versions and evidence references. This enables downstream consumers to reproduce the path and explain why a dependency affected a property.

### 3. From wall-clock freshness to bitemporal truth

Historic audits must reproduce what was valid at time T and what the registry knew as of time S. “Current” is a temporal query result, not a mutable boolean. Revocation and supersession should preserve historical receipts while changing future projections.

### 4. From Boolean completeness to known-subset plus unknown remainder

A partial graph is not empty and it is not complete. Preserve known identities and overlap while recording the unknown remainder. Consumers can diagnose the known subset without receiving a false completeness or independence claim.

### 5. From scalar resilience scores to separate assurance vectors

Keep semantic preservation, authenticity, format conformance, operational closure and accessibility distinct in consumers. Separately keep provenance relation, fault-domain identity, currentness and completeness distinct in this owner export. Do not average them into a trust score.

### 6. From copies exist to restoration of accepted capability

Ultimately, success should be measured by the time, cost, energy and evidence required to restore a community-accepted capability after dependency loss. Bytes surviving is necessary but not sufficient.

## Frozen reference corpus

The first committed corpus contains 14 cases:

1. Single source path with exact edge and node evidence.
2. Multiple identities in one canonical dimension.
3. Two alias paths to one canonical identity.
4. Known identity plus unknown remainder.
5. Stale edge retained as a blocker.
6. Bitemporal snapshot selects the valid source at the requested time.
7. Correlation-only edge is not traversed as a dependency.
8. Unknown relation remains visible and blocks completeness.
9. Unsupported relation remains visible and returns UNSUPPORTED.
10. Witness-budget exhaustion returns a non-PASS prefix and remainder.
11. Dependency cycle is rejected.
12. Bounded time quality cannot produce COMPLETE.
13. Missing pinned relation-policy rule is rejected.

The independent Python oracle verifies exact binding disposition, closure node/edge IDs, correlation and independence edge IDs, blocked IDs, ordered witnesses, per-dimension identity sets/completeness, and global selected records.

## Benchmarks and acceptance gates

### Correctness gates

- 100% exact agreement with the independent Python oracle on the frozen corpus.
- Zero missing/extra closure nodes and dependency edges on the independent generated graph panel.
- Zero witness path mismatches (ordered nodes, ordered edges, binding root and source evidence).
- Zero false COMPLETE when a required edge/node is stale, revoked, superseded, unknown, unsupported or outside the selected bitemporal snapshot.
- Zero false COMPLETE after any traversal budget is hit.
- 100% canonical identity-set preservation, including multiple identities per dimension and same digest bytes in different dimensions.
- 100% deterministic output under input-node, edge, binding, rule and coverage reordering.
- 100% explicit per-role/per-dimension coverage; no missing denominator cells.

### Performance panel

Freeze graph generators and seeds. Vary:

- 2, 4, 8, 32 and 128 role bindings;
- 10², 10³, 10⁴ and 10⁵ nodes (within the hard cap);
- sparse, medium and dense DAGs;
- depth, fan-out, alias-path multiplicity, shared-root density and multi-value identity count;
- relation-policy mix (dependency, correlation, independence evidence, unknown and unsupported);
- 1, 10 and 100 temporal versions of selected edges/nodes;
- low, medium and high witness budgets.

Measure p50/p95/p99 projection latency, time to first witness, peak resident memory, selected node/edge counts, witness count, output bytes, identities per dimension, budget exhaustion rate and time to reconstruct an earlier bitemporal snapshot. Always report the exact graph, relation policy, generator digest, seed, time query and output count.

### Prospective targets (not achieved results)

- 0 oracle mismatches across at least 10,000 generated bounded DAGs.
- 0 false COMPLETE on at least 10,000 adversarial mutations (stale/revoked edges, unknown relation, missing identities, partial dimensions, invalid times, cycles, dangling references, duplicated IDs and budget exhaustion).
- Deterministic p95 projection under 1 second for a 10,000-node / 50,000-edge DAG when emitted path count is at most 50,000 on a declared reference runner.
- Peak RSS under 1 GiB at that same test point.
- Under 100 ms p95 for reconstructing one prior snapshot from an indexed in-memory 10,000-node / 50,000-edge synthetic temporal panel.
- Zero hidden path omission inside the declared witness budget; above budget, explicit BUDGET_EXCEEDED with retained prefix and unknown remainder.

These latency/memory targets are proposed engineering goals. They require a pinned runner, frozen generators, repeated measurements and confidence intervals before they become acceptance claims.

### Consumer-level preservation benchmark (separate project)

Once #6124 is integrated into Symtropy, benchmark property × claim-domain × scenario, not just graph closure. Use real documents with declared layout, text, units, structure, color, provenance and access properties. Inject reader, font, schema, parser, trust-root, runtime and operator losses. Measure false PASS, false attribution, incomplete/abstention rate, retained denominator, time-to-first-viable-path, and actual human-adjudicated restoration time/cost/energy. That is where end-user preservation benefit should be demonstrated.

## Run

From the repository root, run the following checks:

- cargo fmt --manifest-path research/assure-dependency-projection-reference/Cargo.toml --check
- cargo check --locked --all-targets --manifest-path research/assure-dependency-projection-reference/Cargo.toml
- cargo test --locked --all-targets --manifest-path research/assure-dependency-projection-reference/Cargo.toml
- cargo clippy --locked --all-targets --manifest-path research/assure-dependency-projection-reference/Cargo.toml -- -D warnings
- python3 research/verify_assure_dependency_projection_cases.py research/assure_dependency_projection_cases_v0_1.json
- python3 research/benchmark_witness_dag_reference.py
- python3 research/verify_witness_content_address_reference.py
- python3 research/verify_assure_witness_dag_reference.py
- python3 research/verify_durable_circuit_format_v1.py
- python3 research/verify_assure_invalidation_reference.py
- python3 research/benchmark_assure_durable_cbor.py

The crate has no third-party Rust dependencies and pins Rust 1.98.1. The workflow separately validates the fixture schema under JSON Schema Draft 2020-12.

## Durable witness circuit archive

The v0.2 circuit now has an experimental portable binary package format:
- Implementation: src/durable_circuit.rs
- Format specification: DURABLE_WITNESS_CIRCUIT_FORMAT_V1.md
- Independent standard-library model: research/verify_durable_circuit_format_v1.py

The MYCIRCU1 v1 archive persists the complete CircuitContext commitments, declared role-root set, content-addressed Root/Extend/Choice gates, ScopeId and root/terminal index. It deliberately does not embed selected graph/source records; the full assurance package must preserve those separately and the attestation layer must bind the complete package or its immutable manifest.

The encoder writes deterministic topological gate order with ContentId tie-breaking, not build-local ExprId values. The strict decoder bounds input to 64 MiB, gates and terminal entries to 1,000,000 each, validates all references and endpoints, recomputes every gate ContentId and ScopeId, rejects noncanonical ordering and trailing bytes, and requires every gate to be reachable from a terminal entry. The binary format is application-specific and experimental, not a registered standard or signature envelope.

Seven authored Rust tests cover round-trip path/scope preservation, stable reserialization, a Python-derived golden vector, tampered terminal IDs, truncation, unsupported versions, wrong scope IDs, invalid magic and trailing bytes. The Python reference checks a fixed 1,153-byte sample archive, five terminal indexes, seven gates, and four malformed-package controls. These are authored/reference checks; exact-head Rust execution is still required.

## Deterministic CBOR comparison profile

The experimental binary archive is now compared against a deterministic-CBOR representation using the standard-library reference `research/benchmark_assure_durable_cbor.py` and the proposed CDDL schema `DURABLE_WITNESS_CIRCUIT_CBOR_V1.cddl`.

The profile uses fixed arrays, byte-string digests, explicit gate tags and application-defined sorted order. The reference comparator checks canonical shortest integer/length forms, gate digests, ScopeId, root set, topological order, terminal endpoints and reachability. The workflow runs the comparator alongside the binary-format verifier.

This is a **proposed CDDL profile**, not an IANA-registered media type. The file has not yet been validated by a separate CDDL parser or two independent CBOR implementations. No size or latency superiority claim is made until the exact-head comparator runs and an independent implementation confirms the profile.

## V0.2 path-provenance research

The compressed witness-DAG prototype now has an owner-receipt adapter. It consumes the exact ProjectionReceipt emitted by project() rather than creating a second graph traversal or independently interpreting LEX-NET relationships.

- Structural Root/Extend/Choice gates identify exact path families; Extend commits the parent expression, edge ID/version and target. Choice alternatives are sorted, and duplicate canonical alternatives fail closed.
- WitnessCircuit::build_from_projection accepts only a **Complete** owner binding. It checks the receipt header/time and owner-declared relation-policy digest, exact RoleBinding summary and root set, currentness and bitemporal validity of selected closure nodes/edges, and FollowAsDependency relation dispositions. It builds a deterministic topological order, rejects cycles and rejects any closure node not reachable from a declared role root.
- The receipt retains the complete RoleBinding record and the complete RelationPolicy used by the owner. The selected closure records are independently canonicalized with node identities/effect/currentness/intervals/evidence and edge IDs/versions/endpoints/relations/currentness/intervals/evidence; correlation and independence edges remain separate from dependency closure. A circuit cannot replace these source-evidence payloads.
- A higher-level build_from_projection_with_digest helper derives the circuit context from the receipt using an injected SHA-256 provider and the canonical record serializers below. It never verifies a signature or authenticates source bytes.
- Every terminal witness reference is (ScopeId, ContentId). ContentId identifies structural Root/Extend/Choice content; ScopeId binds that content to the exact role, header, graph, relation-policy identity and bitemporal query. The two IDs are deliberately not interchangeable.
- src/record_commitment.rs defines versioned, domain-separated canonical bytes for every SnapshotHeader field, every RoleBinding field, all 14 RelationPolicy rules and selected owner projection records. The v2 closure-record encoding also commits the full node records referenced only by correlation/independence edges in a separate non-traversable section; those endpoints are not promoted into dependency traversal. Edge IDs cannot appear in more than one semantic class. Root and evidence ordering is normalized; enum values have explicit tags; intervals distinguish unbounded from finite; root duplicates and incomplete relation policies are rejected.
- **Policy and record owner separation:** CircuitContext.relation_policy_sha256 preserves the upstream LEX-NET-declared digest. relation_policy_record_sha256 separately commits the complete policy under this reference's own canonical encoding. projection_records_sha256 commits the exact selected closure node/edge records plus the separate non-traversable correlation/independence endpoint records. Scope encoding version 3 binds all three values. The adapter checks that the owner-declared digest agrees with the SnapshotHeader but does not assume that LEX-NET uses this reference's canonical encoding.
- The SHA-256 provider remains injected. No home-grown hash implementation or production provider is bundled. Canonical serialization is reproducible; authentication and authorization of its source are separate requirements.

The owner receipt adapter is an integration boundary after project(), not a replacement for project(). The v0.1 exporter remains the audit-simple reference. The circuit does not perform relation filtering, source authentication, fault-domain classification or cut-set analysis itself; it must not upgrade incomplete input.

### Differential and identity checks

research/verify_assure_witness_dag_reference.py is an independent standard-library oracle comparing a compact Root/Extend/Choice model to explicit DFS across 10,000 deterministic irregular DAGs. A local model check passed **55,009 terminal comparisons**, covering **38,950 explicit paths**, with maximum 15 paths for one terminal. It also checked input-edge-order invariance on all 10,000 cases. This checks the algorithm model, not Rust execution.

The Rust suite contains a matching authored 10,000-DAG differential test. It also contains a 10,000-case owner-projection mutation test cycling through 32 fail-closed mutations: stale/revoked/superseded/unknown nodes and edges, bounded/unknown time, expired intervals, unknown/unsupported/correlation-only relations, partial/unknown coverage, missing evidence, invalid budgets, cycles, dangling edges, revoked/expired bindings, duplicate roots and owner-policy digest mismatches. Each case must be rejected or remain non-Complete. These Rust tests have **not been executed** in this authoring runtime. The exact-hosted workflow remains the qualification gate.

The 40-layer layered-DAG experiment remains a separate stress shape: 121 vertices, 160 edges, 201 expression nodes, and 2^40 represented routes, with three concrete witnesses expanded on request. These are representation-model counts, not measured Rust performance or an industry benchmark.

research/verify_witness_content_address_reference.py checks fixed Root/Extend/Choice/Scope SHA-256 vectors, the published SHA-256 abc vector, ordering and length-prefix controls, malformed inputs, and nine scope-mutation dimensions. The Scope encoding is now version 3 and includes the owner policy digest, independent canonical policy-record digest and selected closure-record digest. Rust unit tests pin the same canonical preimage layouts.

### Current limits

- The circuit still uses build-local u64 expression indexes internally. Durable circuit serialization/decode is not implemented.
- An incremental cache, reverse dependency-cone invalidation, local rebuild and stale-entry policy are not implemented.
- Caller/source authentication, signature verification and trust in the receipt producer are not implemented. Valid-looking digests do not establish source authenticity.
- The circuit adapter rejects incomplete bindings. It does not compute cut sets, probabilities, independence claims, authorization decisions or recovery evidence.

The current crate contains **85 authored Rust unit tests**: 30 owner exporter/receipt adapter, 13 witness-DAG, 11 content-addressing, 12 canonical-record, 7 durable-circuit, 4 full-rebuild circuit-diff and 8 dependency-invalidation tests. Four new owner-receipt integration tests compare every compressed terminal path against the explicit owner witness set and reject incomplete bindings, root mismatches and unreachable closure nodes. Authored tests are not executed.

## Full-rebuild circuit diff oracle

The new src/circuit_diff.rs module provides a typed, exact comparison between two fully rebuilt, content-addressed circuits:
- reused, added and removed structural ContentIds;
- previous and next ScopeIds and a separate scope-changed flag;
- changed/added/removed terminal families;
- an explicit reissue-all-terminal-references flag whenever the ScopeId changes.

This distinguishes structural reuse from attestation scope. A metadata-only snapshot change may preserve every structural ContentId while requiring every WitnessReference to be reissued under the new ScopeId. A local edge-version change can alter only the terminal path families that depend on that edge, while unaffected terminal ContentIds remain identical.

This is a **full-rebuild diff oracle**, not an incremental cache or partial rebuild engine. It is complemented by src/invalidation.rs, which computes a conservative dual-cone impact plan for path suffixes and upstream claim consumers. Neither module mutates a cache or applies a partial rebuild. Together they give the future incremental implementation exact output and invalidation oracles: its post-update circuit must equal the full rebuild, it must not miss any affected terminal/claim, and its reuse candidates must agree with the structural diff. Four authored Rust tests cover the circuit diff; eight cover dependency invalidation.

## Conservative dependency invalidation planner

The new src/invalidation.rs module separates two consequences of an evidence change:

1. **Witness path-family impact:** terminal paths that traverse the changed node or changed edge are included in a conservative dependency suffix cone.
2. **Upstream claim/consumer impact:** the reverse dependency cone identifies role roots and intermediate consumers whose closures depend on the changed record.

The planner builds a union of the previous and next dependency-edge snapshots. That deliberately errs toward conservative invalidation when an edge is inserted, removed or changes endpoint. It reports affected terminals and affected claim roots separately; it does not mutate caches or rebuild the circuit.

Scope-only changes have a separate reissue-all-bindings output and do not imply structural gate changes. Global semantic changes require a full binding rebuild. Unknown changed edge IDs and unknown scope bindings fail closed.

Eight authored Rust tests cover changed nodes, changed edges, endpoint replacement, role-scope reissue, global semantic rebuilds, unrelated nodes, unknown changes and input-order invariance. An independent standard-library model checks 10,000 generated previous/next DAG pairs against explicit path enumeration; the target is zero missed terminal families and zero missed affected claim roots. It is an algorithmic model check, not Rust execution or proof that an incremental cache has been implemented.

## Incremental proof maintenance protocol

The design note [ASSURE_INCREMENTAL_PROOF_MAINTENANCE_V0_1.md](https://github.com/Luminous-Dynamics/mycelix/blob/research/assure-dependency-projection-reference-v0-1/research/ASSURE_INCREMENTAL_PROOF_MAINTENANCE_V0_1.md) defines immutable evidence deltas, exact predecessor/base-snapshot checks, separate structural/scope/completeness/authentication states, and full-rebuild reconciliation. It is a protocol proposal, not an incremental delta engine. The existing circuit-diff and invalidation modules are correctness oracles; they do not mutate a cache or partially rebuild a circuit.

## Authentication and trust boundary

The current canonical digests bind the exact owner-projected bytes, but they do not authenticate the producer or prove source truth. That is a separate layer, tracked in [ASSURE-ATTESTATION-001 / #7093](https://github.com/Luminous-Dynamics/mycelix/issues/7093).

The current research direction is to compose with **DSSE / in-toto Statement**, use policy-driven multiple trusted signers where the use case requires it, and preserve **Sigstore Bundle** verification material and transparency/timestamp evidence for historical verification. Evaluate **COSE_Sign** for constrained or embedded deployments; do not implement custom signature formats or cryptographic primitives.

This distinction is mandatory:
- payload integrity means the signed bytes were not altered;
- signer identity means a known principal made the statement;
- authorization means that principal was allowed to attest to this graph, role, claim and snapshot;
- corroboration means another trusted party independently verified selected evidence;
- semantic completeness means the owner projection actually satisfied its graph, time, policy and coverage rules.

These are separate verdicts. A valid signature over a stale, incomplete or false receipt must never promote it to `Complete`. The signer must bind the exact canonical assurance package or an authenticated immutable manifest, not just the compact circuit while omitting the source/evidence records it summarizes.

## Evidence ceiling

This is a research reference exporter, not a production service. It validates graph structure, identifiers, digest shapes, relation-policy completeness, bitemporal selection, path closure and declared inventory semantics. It does not:

- hash/authenticate graph or source bytes;
- authenticate issuers, signatures, registries or source evidence;
- prove that the owner inventory is complete in reality;
- establish organizational or statistical independence;
- decide a consumer's property-to-dependency mapping;
- calculate minimal cut sets or probabilities;
- authorize remediation, migration, overwrite, source deletion or release;
- demonstrate physical preservation or production recovery.

The projection digest and supplied evidence IDs must be verified by the trusted caller against the exact graph snapshot and source records. A PASS means only that this finite input satisfied the declared v0.1 structural and projection rules.

## References

- ISO 14721:2025, OAIS Edition 3: https://www.iso.org/standard/87471.html
- OCFL 1.1: https://ocfl.io/1.1/spec/
- PREMIS 3.0, Library of Congress: https://loc.gov/standards/premis/v3/
- LOCKSS, How LOCKSS Works: https://www.lockss.org/use-lockss/how-lockss-works
- NDSA Levels of Digital Preservation v2.1: https://www.ndsa.org/publications/levels-of-digital-preservation/
- Ramusat, Maniu and Senellart, “Semiring Provenance over Graph Databases,” TaPP 2018: https://www.usenix.org/conference/tapp2018/presentation/ramusat
- ProvSQL overview: https://provsql.org/overview/
- ProvSQL publications (including its 2026 ICDE system paper): https://provsql.org/publications/
