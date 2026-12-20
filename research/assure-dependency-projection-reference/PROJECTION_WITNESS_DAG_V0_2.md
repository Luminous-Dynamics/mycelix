# ASSURE Dependency Projection v0.2 — Compressed Witness DAG / Provenance Circuit

**Parent:** ASSURE-DEPENDENCY-PROJECTION-001 / #6124  
**Reference implementation:** PR #7079 (v0.1 explicit path witness exporter)  
**Status:** research proposal; no implementation or benchmark superiority claimed.

## 1. The scaling limit in v0.1

The v0.1 exporter emits one explicit witness per admitted root-to-node path. This is easy to audit and ideal for small graphs, but a DAG can contain exponentially many distinct paths while having only linearly many vertices and edges. A fan-out/fan-in layered graph illustrates the problem: every layer doubles the number of routes, yet its graph size grows only linearly with the number of layers.

The current witness budget correctly prevents an incomplete traversal from becoming COMPLETE. It does not change the underlying output-size problem: high-path-count graphs can reach the budget even when the unique node/edge closure is small.

The v0.2 question is therefore:

> Can we preserve exact root-to-source path provenance, path multiplicity and reproducible witness expansion in a compact content-addressed circuit whose size is governed primarily by graph structure rather than the number of concrete paths?

The proposed answer is a **root-bound, hash-consed witness DAG** (a provenance circuit), with bounded concrete path expansion as a read operation rather than the storage representation.

## 2. Proposed circuit algebra

The design target is a DAG of immutable, content-addressed expression nodes. The first executable slice uses structural interning and local IDs; content-addressed export remains a follow-on.

### Leaf

`Root(root_node_id)`

This is the structural provenance origin. Its content ID depends only on the root node ID, so the same unchanged structural subgraph can retain its gate IDs across snapshots and role bindings. The root's scope is carried separately and is never inferred from the structural ID.

### Extend

`Extend(parent_expr_id, edge_id, edge_version, target_node_id)`

This represents appending one exact graph edge to every path represented by the parent expression. It preserves the ordered route. The edge ID/version and target node are part of the expression commitment.

### Choice

`Choice(sorted_unique_child_content_ids)`

This represents alternative derivations of the same terminal node. It is an OR over path families, not an assertion of statistical independence. Children are sorted canonically; duplicate content IDs are rejected rather than silently collapsed.

A concrete route is obtained by choosing one child at each Choice and following its Extend chain to a Root. A route remains an ordered sequence of edge IDs and node IDs; it can be materialized exactly on demand.

### Evidence references

The expression circuit is not a substitute for the selected node/edge tables. Node and edge records remain in the exact snapshot receipt. Each expression leaf/Extend gate points to its selected source records and their evidence references. A witness expansion must therefore resolve against the pinned snapshot ID/digest and relation-policy digest.

The circuit itself is structural provenance. It does not authenticate evidence or say that two paths are independent.

## 3. Construction algorithm for an acyclic dependency graph

The owner already validates a DAG and has a pinned bitemporal snapshot, relation policy, root binding and currentness state. For each binding:

1. Select the exact active/current graph under the requested valid-time and transaction-time instants.
2. Build the dependency adjacency using only relation kinds classified FollowAsDependency by the pinned relation policy. Preserve correlation and independence-evidence relations in separate relation sets.
3. Topologically order the reachable dependency subgraph.
4. For each root, create one Root expression.
5. For each admitted dependency edge (u ightarrow v), create or reuse `Extend(expr[u], edge, v)`.
6. For each target node (v), set its path expression to `Choice(all incoming Extend expressions)`. A root itself retains its Root expression.
7. Intern structurally equal expression nodes. Derive structural content IDs from canonical gate bytes; Root IDs contain only the root node, Extend IDs contain the parent content ID and exact edge/version/target, and Choice IDs contain sorted unique child content IDs.
8. Build a separate attestation-scope commitment over the binding ID, canonical digest of the complete SnapshotHeader, canonical digest of the complete RoleBinding, graph and relation-policy digests, both bitemporal coordinates, and sorted root/content-ID pairs.
9. Export every witness reference as the typed pair (scope_id, expression_content_id) alongside immutable node/edge/evidence tables and existing completeness/issues.
**Executable prototype status:** the Rust slice now includes canonical encoding, a SHA-256 provider interface, structural content IDs and a separate scope envelope. The crate does not implement SHA-256 or ship a production provider. Tests use a non-cryptographic test double. Stable structural IDs make safe reuse possible in principle, but incremental cache/update logic is not implemented. Incremental cross-snapshot reuse is a design target, not a current capability.

9. Retain the explicit v0.1 witness endpoint as a bounded expansion API: enumerate zero, one, k, or all routes up to a caller budget. Any bounded expansion says exactly how many results were returned and whether more remain.

Because a validated DAG is processed topologically, each edge contributes one Extend gate per distinct parent expression and target, and each node has at most one Choice gate per binding. With hash-consing, the expression representation should be O(V+E) for one root-binding over a graph with no duplicate semantic edge records; multiple roots scale with the number of distinct root-conditioned expression states. This is a design target to prove and measure, not an achieved bound for all possible policies or expression forms.

The representation MUST keep the root binding in the circuit identity. It must not union expressions from different role roots into one root-agnostic expression and later pretend that the original qualification context can be recovered.

## 3.1 Structural content IDs and attestation scope

The prototype separates identities that serve different purposes:

- **Structural ContentId:** identifies a Root/Extend/Choice expression independent of the snapshot envelope. It is derived from a domain-separated, versioned canonical encoding. Extend references the parent's ContentId; Choice sorts child ContentIds and rejects duplicate canonical alternatives.
- **ScopeId:** binds the structural expression set to one role and one exact projection context. Scope encoding version 3 commits the binding ID, canonical SnapshotHeader digest, canonical RoleBinding digest, graph snapshot digest, upstream owner-declared relation-policy digest, a local canonical digest of the complete relation-policy record, a canonical digest of the exact selected dependency closure node/edge records, both bitemporal coordinates and sorted root/content-ID pairs.
- **WitnessReference:** the only exportable terminal reference is the pair (ScopeId, ContentId). A ContentId without its ScopeId is not admissible evidence for a role, claim or historical snapshot.

The version-1 record serializers in src/record_commitment.rs define canonical bytes for every SnapshotHeader field, every RoleBinding field, all 14 RelationPolicy rules and the selected closure node/edge records. Fields use fixed schema order, domain separation, explicit enum tags, length-prefixed UTF-8 strings, big-endian integers, raw 32-byte digests and explicit optional-end tags. Role roots, identities and evidence records are normalized deterministically; duplicate roots and incomplete relation policies are rejected.

**Owner digest compatibility:** LEX-NET remains authoritative for its declared RelationPolicy.sha256. We preserve that digest as a separate field and do not assume that it is calculated using this reference's encoding. The local canonical policy-record digest is a second commitment over policy ID, version and all relation→disposition rules (excluding the digest field itself to avoid recursive hashing). The selected closure-record digest is a third commitment over the exact node and edge records used by this binding's dependency circuit. Both local commitments and the upstream owner digest are bound into ScopeId. The adapter checks that the owner digest in the header equals the owner digest on the policy record.

The selected closure-record digest includes node ID/type, all (fault-domain dimension, canonical identity digest) pairs, dependency effect, currentness, valid and recorded intervals, source-evidence references, edge ID/version/endpoints/relation/currentness/intervals and edge source-evidence references. Nodes and edges are ordered by stable ID; identities and evidence lists are normalized. Correlation-only and independence-evidence edges remain separate from dependency closure and are not traversed as dependency paths.

The header digest covers schema/graph identity and version, snapshot, source registry, claim, profile, subject, policy, time quality, closure policy, disclosure mode and resource budgets. The RoleBinding digest covers binding/role identity, sorted roots, currentness, valid and recorded intervals, and sorted source-evidence references.

The owner receipt retains the exact RoleBinding and RelationPolicy used by project(), plus the selected node and edge records. WitnessCircuit::build_from_projection_with_digest consumes that receipt only after the owner has produced a Complete binding. It checks summary identity, root-set equality, graph/time/policy context, currentness and bitemporal validity of selected closure records, FollowAsDependency relation semantics, topological acyclicity and reachability of all closure nodes. It does not re-traverse another graph or replace source/evidence records. A differential test compares expanded circuit paths with the explicit owner receipt's PathWitness set; a record mutation test verifies that changing a selected node record changes ScopeId without changing structural path expressions.

The SHA-256 implementation remains injected through Sha256Digest. This crate contains no home-grown crypto and no production provider. Canonical bytes/digests provide deterministic commitments, not source authentication, signature verification or authorization. The high-level receipt adapter cannot establish that the caller's receipt producer was trusted; those checks belong to the upstream evidence verification boundary.

This split permits exact structural reuse when unchanged paths recur, without replaying a path into a different evidence context. A new snapshot, role, claim/profile, policy, selected closure record or temporal query should change ScopeId while unchanged structural gate ContentIds can remain stable. Incremental cache lookup, reverse dependency-cone invalidation, local rebuild and stale-cache rejection remain future work.

## 4. Semantics and safety invariants

- **Exact path preservation:** every expanded witness must equal a path in the pinned active graph and every eligible graph path must be representable by the circuit.
- **Order preservation:** each expansion yields ordered nodes and ordered edge IDs/versions.
- **Root binding preservation:** a witness cannot cross from one role binding into another.
- **No relation laundering:** only pinned FollowAsDependency relations are extended into the dependency-path circuit. CorrelationOnly and IndependenceEvidence remain separately represented.
- **No alias erasure:** distinct paths remain distinct expansions even if they terminate at the same canonical fault-domain identity.
- **Identity deduplication is separate:** canonical inventory still deduplicates only (dimension, identity), retaining all source node IDs and path-expression references.
- **Bitemporal and role binding:** the scope envelope commits the complete header and role-binding digests, graph digest, both the owner-declared relation-policy digest and the local canonical relation-policy record digest, and both time coordinates. A different snapshot, role, claim/profile/policy header, role or temporal query must produce a different scope ID even when structural gate IDs remain unchanged.
- **Owner-receipt provenance:** v0.2 circuit construction consumes the exact owner ProjectionReceipt; it must not reconstruct or reinterpret a competing source graph. Only Complete bindings are eligible, and selected closure records must match the pinned root set, time and FollowAsDependency policy. Their complete canonical payload digest is part of ScopeId.
- **Incomplete closure stays incomplete:** Unknown, PartialKnownWithUnknownRemainder, stale/revoked/superseded nodes/edges, non-exact time and budget exhaustion remain visible and non-PASS. A compact circuit must not conceal an unresolved branch.
- **Bounded expansion is not completeness:** returning the first k witnesses is a presentation budget, not a proof that only k paths exist.
- **No probabilistic interpretation:** Choice does not imply independent alternatives, a path count is not an independence count, and no availability probability is inferred.

## 5. Useful circuit queries

The same representation can support:

- `explain(binding, terminal_node)`: one exact route plus provenance references.
- `enumerate(binding, terminal_node, k)`: at most k deterministic routes, with an explicit remaining-path indicator.
- `contains(binding, terminal_node, edge_id)`: determine whether a source edge occurs in any represented route.
- `affected(binding, set_of_edges)`: identify terminal dependencies whose every route is blocked by a specified edge-failure set. This must use exact circuit evaluation; it is not a cut-set calculation.
- `path_count(binding, terminal_node)`: optional exact count using arbitrary precision or a capped count with an explicit overflow status. Do not silently overflow u64/u128 or make counts mandatory for v0.2.
- `diff(snapshot_a, snapshot_b)`: identify expression subgraphs whose canonical commitments changed, while preserving each historical receipt.

These query APIs do not confer action authority or replace #5762's common-cause/cut-set receiver.

## 6. Relationship to published systems

This is adjacent research, not an attempt to relabel existing work.

| System / result | Relevant capability | What v0.2 should learn or test |
|---|---|---|
| ProvSQL 1.14.1 (3 Dec 2026) | PostgreSQL provenance circuits, semiring evaluation, regular-path-query provenance, temporal interval-union evaluation, persistent circuit storage, canonical circuit-structure reuse for compiled d-DNNFs, independent-component folding, bounded evaluation and cancellation. 1.14.1 reports `add_provenance` about 3× faster on one 500k-row/two-index workload. | Treat canonical-structure reuse, temporal provenance and circuit persistence as established capabilities. Benchmark our exact graph circuit against ProvSQL's canonical-form cache, independent-component fold and 64 MiB/session LRU, including misses and evictions. Our possible differentiator is the owner-native role binding, explicit unknown-remainder status, fault-domain interpretation and evidence/scope rules—not graph circuits or caching. |
| SPARQLcirc (2026 preprint) | Content-addressed Boolean provenance circuits with shared subexpressions for SPARQL query answers; exact probability via weighted model counting | Content addressing and subexpression sharing are directly relevant. Our v0.2 uses circuits for exact path provenance, not probabilistic tuple truth. |
| SPARSECALIB (2026) | Query-oriented, lossless provenance graph storage for POI, forward and backward tracing. Reports average storage reductions of 64.8% vs Dehydrator and 97.2% vs Neo4j, plus 63.3% derived process-parallel construction-makespan reduction vs Dehydrator. | Treat it as a serious compact-storage/query baseline. Its evaluation uses five graphs from one CADETS file family; its ratios are not transferable to other graph distributions or assurance semantics. Our circuit must be compared on identical inputs and queries, with complete source/evidence bytes included in the storage accounting. |
| IMP / Incremental Maintenance of Provenance Sketches (EDBT 2026) | Incrementally maintains compact over-approximating provenance sketches under updates; sketches can become stale when source data changes. | Compare update cost and stale-sketch detection, but do not equate safe data-skipping sketches with exact path witnesses. Our circuit update must preserve exact witness semantics and requalify claims whose inputs or scope changed. |
| Differential Dataflow (CIDR 2013) | Differential computation over changing collections; supports iterative queries and incrementally maintained graph analyses such as strongly connected components. | A candidate execution model for edge deltas, but its collection changes do not themselves encode source-owner authentication, role-bound bitemporal scope or non-monotonic assurance verdicts. |
| DBSP / Incremental View Maintenance (VLDB 2025) | General incremental computation for rich query programs, including recursive and non-monotone query classes. | Study delta algebra and full-recomputation equivalence. Completeness, revocation, scope and evidence authenticity still require an explicit assurance layer. |
| Fully Dynamic Transitive Reduction (ICALP 2025) | Dynamic directed-graph updates; reports an O(m + n log n) amortized algorithm for sparse graphs while preserving reachability. | A valuable graph-update algorithm baseline, but transitive reduction can remove edges that are redundant for reachability yet distinct for evidence identity, edge version or provenance. ASSURE must retain those semantics. |
| ProGQL (2025/2026 preprint/publication) | Domain-specific cyber-investigation graph language, incremental graph search and database-backed retrieval without full in-memory graph materialization. | Incremental graph search is not itself novel. Our test must measure exact invalidation/reuse while preserving bitemporal scope and false-COMPLETE invariants. Its workloads are attack investigation, not preservation assurance. |
| LEONARD / Dehydrator | Learned/compressed provenance graph storage | Compare compactness and exact reconstruction, but do not adopt a learned resolver for a normative proof path unless every mapping is exactly corrected and verifiable. |
| Semiring provenance over graph databases | Computes provenance for regular path queries, with algorithmic trade-offs over semiring properties | Use as the closest theoretical baseline for graph-path provenance. Compare algorithms only under matching query, graph and algebra assumptions. |


**Measured comparison caveat:** SPARSECALIB's reported storage and construction-makespan ratios are meaningful only for its five CADETS-derived graphs and defined workload. Its paper also reports (for example) 0.09 s for D1 POI filtering at batch size 10,000 and a 0.147 s mean backward-tracing latency at batch size 2,000 across its five graphs; these are specific resident query measurements, not directly comparable with our path expansion or projection construction. The published Dehydrator paper reports an 84.55% storage-space reduction across seven datasets containing more than one billion log entries. Before comparison, normalize the graph, edge semantics, source/evidence payloads, query shapes, cache state, output bytes, hardware and ingestion/training cost. A smaller index that omits source evidence is not a smaller equivalent assurance record.

Sources:
- ProvSQL overview: https://provsql.org/overview/
- ProvSQL releases, including 1.14.0/1.14.1: https://provsql.org/releases/
- IMP / EDBT 2026 extended paper: https://arxiv.org/abs/2505.20683
- Differential Dataflow / CIDR 2013: https://www.microsoft.com/en-us/research/publication/differential-dataflow/
- DBSP / Automatic Incremental View Maintenance: https://arxiv.org/abs/2203.16684
- DBSP VLDB 2025 paper: https://mihaibudiu.github.io/work/budiu-vldb25.pdf
- Fully Dynamic Transitive Reduction / ICALP 2025: https://drops.dagstuhl.de/entities/document/10.4230/LIPIcs.ICALP.2025.92
- IMP project/acceptance note: https://www.cs.uic.edu/~bglavic/dbgroup/2025/06/04/EDBT-incremental.html
- ProvSQL provenance-circuit documentation: https://provsql.org/docs/user/introduction.html
- ProvSQL system paper (2025): https://arxiv.org/abs/2504.12058
- ProvSQL v1.3.0 software release (4 May 2026): https://zenodo.org/records/20025688
- ProvSQL temporal/provenance functions: https://provsql.org/docs/user/querying.html
- SPARSECALIB (2026): https://link.springer.com/article/10.1007/s44443-026-01439-2
- SPARQLcirc (29 October 2026 preprint): https://arxiv.org/abs/2611.00128
- SPARSECALIB (published 19 November 2026): https://doi.org/10.1007/s44443-026-01439-2
- ProGQL (2025 preprint): https://arxiv.org/abs/2510.22400
- Dehydrator (2025 preprint): https://arxiv.org/abs/2501.00446
- LEONARD / USENIX Security 2023: https://www.usenix.org/conference/usenixsecurity23/presentation/ding-hailun-provenance
- Semiring Provenance over Graph Databases / TaPP 2018: https://www.usenix.org/conference/tapp2018/presentation/ramusat

### Digital-preservation industry baseline — complementary layers

The v0.2 circuit is not an archive format, preservation-metadata vocabulary, certification scheme or replica-repair protocol. The closest practical baseline is a layered stack:

| Standard / system | What it already does | Gap this owner-side projection could complement |
|---|---|---|
| [OAIS / ISO 14721:2025](https://www.iso.org/standard/87471.html) | Reference model for organizational and system responsibilities across ingest, archival storage, data management, access, dissemination and migration; defines the Designated Community and preservation responsibilities. | Exact machine-readable cross-owner dependency closure and role/time-scoped path evidence for a particular preservation claim. It must not be presented as OAIS conformance. |
| [OCFL 1.1](https://ocfl.io/1.1/spec/) | Application-independent object-at-rest layout with completeness, parsability, versioning, robustness, fixity, storage diversity and repository rebuildability. | Cross-object dependency graph, shared fault-domain/correlation projection, source-role binding and bitemporal assurance. OCFL inventories and fixity records remain first-class inputs, not something to replace. |
| [PREMIS 3.0](https://www.loc.gov/standards/premis/v3/) | Preservation metadata model for Intellectual Entities, Objects, Events, Rights and Agents, including environment and preservation-action context. | Deterministic graph traversal and compact path-provenance representation across records owned by multiple systems. PREMIS events should remain the source of preservation-action evidence. |
| [LOCKSS](https://www.lockss.org/use-lockss/how-lockss-works) | Distributed peer comparison, periodic audits and repair of missing or damaged content under a cryptographic protocol and repair thresholds. | Cross-domain dependency and common-cause analysis that explains whether replicas are genuinely independent; it does not substitute for LOCKSS audits or its repair protocol. |
| [NDSA Levels v2.1](https://www.ndsa.org/publications/levels-of-digital-preservation/) | Organizational program-maturity assessment across preservation functional areas; v2.1 adds environmental sustainability guidance. | More precise, reproducible technical evidence for selected assertions. It must not collapse a maturity assessment into a binary code-level proof. |
| [ISO 16363 / TRAC](https://www.lockss.org/use-lockss/industry-standards) | Audit and certification criteria for trustworthy digital repositories, informed by OAIS and organizational/process controls. | A technical evidence generator can help assemble traceable evidence, but cannot certify governance, staffing, finances, risk management or the repository as a whole. |

**Positioning:** the value proposition is not “replace OAIS/OCFL/PREMIS/LOCKSS.” It is a portable assurance projection connecting preservation object inventories, PREMIS events, repository/system dependencies, role-bound source evidence and correlated failure domains to explicit, replayable claims. A restore claim remains unproven until a separate restore drill succeeds and the Designated Community can use the result.

### What would constitute a genuine improvement over the current frontier?

1. **Correctness before compression:** exact differential agreement with explicit enumeration, with no false COMPLETE under mutation.
2. **Reusable structure without evidence replay:** structural ContentIds may be shared, but all use is scope-bound by the full header and role commitments; changed scope cannot silently reuse old authority.
3. **Incremental proof of what changed:** dependency-cone invalidation identifies exactly which path expressions and claims must be rebuilt after an edge, source, policy or temporal correction. This is not yet implemented.
4. **Restoration evidence, not proxy metrics:** distinguish byte fixity, successful object reconstruction, execution of required environments, semantic acceptance and designated-community usability. A passing hash audit does not establish those later layers.
5. **Correlated failure, not replica count:** explicitly model common repositories, operators, execution providers, trust roots, source feeds and upstream data. Multiple copies or paths are not independent merely because identifiers differ.
6. **Sustainability and operational cost:** include energy, storage amplification, migration/repair labor and long-term format/toolchain burden alongside latency and compression.

No superiority claim is supported yet. ProvSQL and other provenance systems establish that compact provenance circuits and gate identifiers are known techniques. The proposed differentiator is the combination of role-bound and bitemporal assurance scope, evidence-owner separation, fail-closed completeness, correlated fault domains and independently tested incremental invalidation. The matched benchmark below is required to determine whether that combination is faster, smaller or safer in practice.

### Matched baseline configuration required by current SOTA

The ProvSQL baseline must be configured from the current release rather than approximated as a plain provenance DAG. Record PostgreSQL and ProvSQL versions, enabled semirings, \`provsql.prob_cache\` and \`provsql.prob_cache_size\`, canonical circuit forms, independent-component folding (\`provsql.idp_fold\`), cache hit/miss/eviction statistics, external compiler budgets, and whether each measurement includes query rewriting and provenance persistence. ProvSQL 1.14.0 reuses compiled d-DNNFs for circuits with the same canonical structure even when input tuples/probabilities differ; 1.14.1 improves shared-circuit d-tree evaluation and bounded interruption behavior. A fair benchmark includes cold-cache and warm-cache runs, memory pressure beyond the default 64 MiB/session cache, repeated structures with different tuple IDs, and structures changed by one edge.

IMP is an update-heavy baseline, but its provenance sketches are deliberately coarse over-approximations used for safe data skipping. A compact sketch is not a materialized exact witness set. Measure sketch maintenance, query-result preservation and staleness detection separately from exact circuit update and witness-set agreement.

## 6.1 Attestation authenticity is a separate trust plane

Canonical ContentIds and ScopeIds establish deterministic byte identity; they do not establish who produced the receipt, whether the producer is authoritative, or whether source acquisition was honest. A signature over a false or incomplete receipt remains a signed false or incomplete statement. Do not collapse cryptographic integrity into source truth or semantic completeness.

The candidate interoperable model is:

- **in-toto Statement v1** for the subject/predicate boundary: the subject identifies the complete assurance package or authenticated immutable manifest by digest; a versioned predicate carries the owner projection, claim/profile, role binding, graph and source materials, bitemporal context, policy and completeness outcomes.
- **DSSE v1.0 / ITE-5** for signature envelope semantics. ITE-5 recommends authenticated payload type, verification before parsing, avoidance of security dependence on canonicalization and multiple signatures. Its envelope guidance requires the authenticated payload type and payload; multi-party quorum must count unique trusted principals, not duplicate keys or certificates.
- **Sigstore Bundle v0.3.2** for preserving verification material such as the certificate/public-key material, transparency-log entry and signed timestamp. Short-lived certificates need a retained log SET or RFC3161 timestamp to establish that the signing event occurred within the certificate's validity window.
- **SLSA Provenance v1.2** as a model for describing the transitive trust closure of a builder and recording materials. Its Build track separates provenance completeness, authenticity and accuracy. This is a model to adapt for a receipt producer; it does not make SLSA Build Level a certification of the correctness of a preservation graph.
- **COSE_Sign** as an alternative envelope to evaluate for constrained or embedded deployments; do not default to single-signer COSE_Sign1 where the policy requires multiple independent authorities.

The verifier policy must independently check: accepted issuer and signer identity; authorized role/claim/profile/graph/snapshot scope; builder/process identity and version; required source-registry and evidence material digests; signer threshold; transparency/timestamp evidence; key rotation/revocation/supersession; and expected ScopeId/bitemporal coordinates. Preserve policy version and historical verification material.

Keep four separate verdict dimensions: **authenticated** (the signed bytes are intact and signer identity is known), **authorized** (that principal may attest to this claim/scope), **corroborated** (an independent trusted source or verifier confirms the evidence), and **semantically complete** (the owner projection passes its own fail-closed rules). A valid signature must never convert an incomplete receipt to Complete.

The next implementation is tracked in [ASSURE-ATTESTATION-001 / #7093](https://github.com/Luminous-Dynamics/mycelix/issues/7093). This PR does not implement signing or verification and must not grow a custom cryptographic envelope.

Relevant specifications:
- DSSE protocol: https://github.com/secure-systems-lab/dsse/blob/master/protocol.md
- in-toto envelope / ITE-5: https://github.com/in-toto/attestation/blob/main/spec/v1/envelope.md
- in-toto validation model: https://github.com/in-toto/attestation/blob/main/docs/validation.md
- SLSA Provenance v1.2: https://slsa.dev/spec/v1.2/build-provenance
- SLSA Build requirements v1.2: https://slsa.dev/spec/v1.2/build-requirements
- Sigstore Bundle v0.3.2: https://docs.sigstore.dev/about/bundle/
- COSE: https://www.rfc-editor.org/rfc/rfc9052

## 7. Matched benchmark protocol

Do not compare headline numbers from unrelated datasets. Build one frozen graph corpus, and run all candidate representations over the same bytes, edge semantics, snapshots, roots and query set.

### Corpus families

- Layered fan-out/fan-in DAGs where concrete path count grows exponentially but V/E grow linearly.
- Shared-prefix and shared-suffix DAGs.
- High-alias graphs where many node IDs collapse to one canonical (dimension, identity) key.
- Multiple roots/bindings sharing large subgraphs.
- Multi-valued identities in one canonical dimension.
- Sparse and dense DAGs, long chains, wide shallow graphs and high-degree hubs.
- Bitemporal snapshots with edge/node insertions, supersession, revocation and retroactive valid-time changes.
- Adversarial cycles, dangling edges, unknown relations and incomplete dimensions.

Freeze generators, graph hashes, relation-policy hashes, root sets, as-of queries, seeds and graph sizes.

### Representation baselines

1. v0.1 explicit witness enumeration.
2. v0.2 hash-consed witness DAG/circuit.
3. A simple topological dynamic-programming path expression without interning.
4. ProvSQL-style semiring provenance circuit where the graph/path semantics can be mapped without changing the theorem.
5. SPARQLcirc-style content-addressed gate interning for graph-query derivations.
6. A graph database / indexed adjacency baseline that enumerates routes on demand.

SPARSECALIB and ProGQL are useful storage/query-system baselines, but their workload and data-model differences must be declared. They are not direct substitutes for a role-bound assurance projection.

### Metrics

- Circuit nodes/edges per graph edge; bytes per unique dependency and per represented path family.
- Compression ratio relative to explicit materialization, with source/evidence tables included in both denominators.
- Build time and time to first circuit/root.
- Query p50/p95/p99 for one witness, k witnesses, route membership and snapshot diff.
- Peak RSS, CPU time, allocation count and disk footprint.
- Exact equivalence: expanded circuit witness set equals explicit path set on enumerable small graphs.
- Duplicate/missing/invalid paths, lost root binding, edge-version mismatch and stale-record laundering count.
- Number of concrete paths represented, with overflow-safe path-count status.
- Incremental rebuild cost after one edge/node/temporal update; percent of circuit nodes reused.
- Bounded enumeration completeness indicator and deterministic order across input permutations.

### Owner projection fail-closed mutation panel

The Rust owner-side reference now contains an authored deterministic 10,000-case mutation property test. It cycles through 32 fault classes and requires each case to be rejected or retain a non-Complete top-level and per-binding disposition:

- node currentness: Stale, Revoked, Superseded and Unknown;
- edge currentness: Stale, Revoked, Superseded and Unknown;
- non-exact time quality: Bounded and Unknown;
- unknown/unsupported dependency relation and a relation-policy disposition changed to Unknown or CorrelationOnly;
- PartialKnownWithUnknownRemainder and Unknown coverage;
- node/edge valid-time and recorded-time expiration at the half-open boundary;
- missing node/edge source evidence;
- zero witness/depth budget;
- dependency cycle and dangling edge;
- revoked/expired role binding;
- duplicate role root;
- mismatch between owner-declared policy digest and the header.

The property test is authored but **not executed**. It must not be reported as zero false-Complete achieved until the exact Rust test runs on the exact PR head and the fixture/adversarial oracle receives independent review. The 10,000-DAG witness differential test is a separate graph-algebra gate; it does not substitute for this projection-status mutation panel.

### Proposed acceptance targets (prospective, not achieved)

- 100% exact witness-set equivalence on exhaustive small graphs and at least 10,000 deterministic generated DAGs.
- Zero false COMPLETE in at least 10,000 adversarial stale/revoked/unknown/partial/cycle/budget mutations.
- For layered graphs with path count above 10^9, circuit expression size no more than 3×(V+E) per binding, excluding source-record payloads; report the actual expression node count and exact graph.
- At least 100× lower output/storage size than explicit enumeration on the deliberately exponential-path panel, while expanding any requested witness exactly.
- p95 one-witness query below 10 ms on a declared 10k-node/50k-edge benchmark runner with warm resident expression data.
- p95 k=100 witness expansion below 100 ms on that same runner when output paths are length ≤64; separately report output bytes.
- After a single-edge update in a frozen 10k/50k graph, at least 90% content-addressed expression-node reuse when the changed edge is local and does not affect the remaining DAG.
- No regression in exact bitemporal snapshot reconstruction or privacy/disclosure boundaries.

These are ambitious design goals for a controlled benchmark, not present performance claims. If the 3×(V+E), 100× or latency targets fail, report why and adjust the representation based on measured graph shape rather than weaken correctness.

## 8. Proposed staged implementation

- **V0.2a — completed as a research reference:** canonical Root/Extend/Choice bytes, structural ContentIds, ScopeId encoding v3, complete header/role/policy and selected closure-record serializers, and owner-receipt context derivation.
- **V0.2b — initial owner bridge implemented:** consume a Complete ProjectionReceipt, reconstruct a deterministic topological closure from its selected records, and expand path witnesses. The bridge has fixed-diamond differential and fail-closed mutation tests; hosted Rust execution remains pending.
- **V0.2c — partially implemented:** multi-root isolation and exact bounded expansion exist in the stand-alone circuit. Durable MYCIRCU01 v1 binary serialization and strict decoding are now implemented as an experimental package. It stores circuit structure/scope but not selected source records or evidence payloads. Cross-binding cache sharing and incremental reverse-cone invalidation remain unimplemented.
- **V0.2d — in progress:** add adversarial relation/currentness/bitemporal/role/scope mismatch cases, including 10,000 deterministic DAG differential comparisons and zero false-COMPLETE mutation gates.
- **V0.2e — partially advanced:** a typed full-rebuild circuit-diff oracle computes structural ContentId reuse candidates, added/removed gates, changed terminal families and ScopeId reissue requirements. A conservative invalidation planner now separately reports (a) path-terminal suffixes that traverse changed records and (b) upstream consumer/claim roots that depend on those records, using the union of previous and next edge snapshots. It does not mutate caches or implement immutable snapshot-delta application, partial rebuild or stale-cache rejection; those remain open in #7082.
- **V0.2f — prospective:** matched benchmark against explicit enumeration, current ProvSQL canonical-form/d-DNNF cache, IMP provenance-sketch maintenance, graph-database retrieval and a simple topological DP baseline.
- **V0.2g — newly opened:** compare the experimental fixed binary archive against RFC 8949 core deterministic CBOR with a versioned CDDL schema. Measure byte size, encode/decode p95, memory, cross-language support, schema evolution and malformed-input handling. Keep the binary format experimental until interop and maintenance costs are understood.

Keep v0.1 as the audit-simple reference and compatibility reader until v0.2 has exact differential agreement and a reviewed proof of the expression construction/expansion invariants.
