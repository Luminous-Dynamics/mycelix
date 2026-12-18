# Knowledge ORSE-18 Dependency Workbench

## What this page proves — and what it does not

The Knowledge app route `/dependencies` runs the same typed dependency assessment function used by the SDK. It loads a frozen synthetic evidence graph, an OIRB-style base profile and two claim-specific dependency policies. The selected policy changes which failure modes are relevant; the graph itself remains unchanged.

The page demonstrates one central point:

> The number of distinct evidence origins is not the number of independent evidence origins for every claim.

The shared-availability fixture contains two named evidence origins. They use distinct sensors and have a shared gateway that creates a common availability failure mode. Both also use a common protocol marked `independently_replicated_under`, with no failure mode attached. That last relationship is contextual provenance and must not be confused with a failure dependency.

## Claim-profile switch

| Claim profile | Required failure modes | Expected result | Reason |
|---|---|---|---|
| Static pump temperature measurement | `measurement_value` | Sufficient · lower bound 2 | The shared gateway is an availability dependency, outside this claim profile. |
| Pump observability / availability resilience | `measurement_value`, `availability` | Insufficient · lower bound 1 | Both origins depend on the same gateway for a claim-relevant availability mode. |

The fixture expected outcomes are a contract to test against the Rust evaluator. They are not themselves evaluator output. CI validates their shape and cross-references; the Leptos page invokes the actual host-independent evaluator at runtime.

## Architecture: one evaluator, two runtimes

The original ORSE-18 evaluator was part of the SDK DKG module. The evaluator now lives in the small host-independent crate:

`mycelix-workspace/sdk/crates/orse18-dependency-core`

Its only non-standard dependencies are `serde` and `thiserror`. The SDK retains stable re-export paths from `mycelix_sdk::dkg`, while the Knowledge WASM app depends directly on the portable crate. This keeps Holochain runtime, custom randomness and signing dependencies out of the browser dependency graph without forking or reimplementing graph semantics.

The data path is:

1. **OIRB base profile** — claim digest, canonical origin assertions, verifier context, lineage coverage and authenticated support upper bound.
2. **Typed dependency graph** — evidence origins, instruments, gateways, protocols and attested edges.
3. **Claim dependency policy** — required failure modes, minimum independent origins, evaluation time and policy attestation.
4. **Evaluator** — validates the profile/graph/policy bindings, constructs the claim-scoped conflict graph, and searches for an independent set.
5. **Assessment** — lower bound, possible upper bound, decision, selected origin set, pairwise conflicts, shared dependency witnesses, unresolved origins, exactness and search effort.

The browser loads fixtures with `include_str!` and deserializes them into the same Rust types used in the SDK. It does not implement a parallel graph algorithm.

## Why the base OIRB profile is separate

Typed graph structure does not authenticate evidence assertions. The base OIRB profile carries its own canonical origin assertions, evidence references, lineage references, verification observations and verifier profile. The dependency evaluator checks the base profile alongside the dependency graph.

In this workbench the fixture records two synthetic supporting assertions with complete lineage and a fixture-authenticated upper bound of two. This is deliberately not presented as live cryptographic verification. Production adapters must verify exact evidence bytes, signature suite, signer identity/fingerprint, canonical origin resolution and lineage proof before constructing verified assertions.

## Interpretation boundaries

- Provenance independence is not statistical independence.
- A graph edge is not automatically a causal dependency: the edge must intersect a failure mode required by the selected claim policy.
- A contextual or governance relationship is not silently converted into a common-cause dependency.
- An origin count is not an independence count.
- The independent-set result is exact only when the evaluator says it is exact. Otherwise the selected set is a verified lower bound, not a proven maximum.
- An insufficient or indeterminate dependency assessment does not prove the underlying claim false.
- A sufficient assessment does not prove the claim true, accurate, safe or physically measured.

## Industry and research comparison

The design should compose with existing standards rather than replace them:

- **W3C PROV-O** provides a general vocabulary for entities, activities, agents and derivation. ORSE-18 should map provenance references to PROV-O-compatible identifiers where possible, then add explicit claim-scoped failure-mode semantics as a separate assessment layer.
- **OpenLineage** captures operational lineage among jobs, runs and datasets. It is a useful source for production data-pipeline lineage adapters, but a job/dataset lineage edge is not automatically an authenticated evidence-origin or a claim-relevant common-cause dependency.
- **W3C SHACL** can validate RDF graph shape and cardinality constraints. It complements the typed Rust evaluator: SHACL can establish structural conformance, while the evaluator computes policy-scoped dependency and independence bounds.
- **Reliability engineering** provides common-cause and shared-component dependency models. ORSE-18 should import those domain failure taxonomies where applicable rather than treating all shared infrastructure as one undifferentiated dependency.
- **Causal inference and evidence aggregation** warn against treating correlated observations as independent support. The system should retain verifier, method, timebase and common-cause context rather than outputting a generic confidence score.

Sources:
- [W3C PROV-O](https://www.w3.org/TR/prov-o/)
- [OpenLineage specification](https://openlineage.io/docs/spec/)
- [W3C SHACL](https://www.w3.org/TR/shacl/)

## Benchmark programme

### Correctness gates

| Failure mode | Target |
|---|---:|
| Shared in-scope failure dependency omitted | 0 |
| Out-of-scope dependency creates a false conflict | 0 |
| Context-only relation creates a failure dependency | 0 |
| Unverified/partial/unknown lineage counted as verified independent origin | 0 |
| Duplicate canonical origin counted twice | 0 |
| Conflict pair omitted from the reported conflict graph | 0 |
| Inexact search result reported as exact maximum | 0 |
| Lower bound exceeds an independently verified upper bound | 0 |
| Claim/profile/graph digest mismatch accepted | 0 |
| Policy evaluation time differs from graph evaluation time without explicit policy | 0 |

### Adversarial and metamorphic cases

- Add a shared gateway edge with `availability` outside the static measurement profile: result must remain unchanged.
- Add the same shared dependency inside the availability profile: the appropriate conflict must appear.
- Add an `independently_replicated_under` edge with an empty failure-mode set: no conflict may be inferred from that edge.
- Permute node, edge, origin and assertion order: assessment semantics must remain invariant.
- Duplicate an assertion or canonical origin: do not increase the independent count.
- Change a verified edge to unverified, unknown or partially resolved: do not count it as a verified independence relation.
- Remove an origin's coverage for a required mode: lower-bound confidence must decrease or become indeterminate.
- Rebind the graph to another claim digest or verifier profile: reject the mismatch.
- Increase graph size past the exact-search budget: mark the result as a lower bound, never as exact.

### Performance profile

Measure 10, 100, 1k, 10k and 100k evidence origins; graph density and edge distributions; number of failure modes; and exact-search node budgets. Record p50/p95/p99 runtime, memory, allocations, vertices/edges, conflict-pair count, explored search nodes, exactness and lower/upper bounds. A proposed initial target is p95 below 25 ms for 1,000 origins and sparse dependency graphs on a fixed reference host. This is a target, not a measured result. Exact maximum-independent-set search is exponential in the worst case; preserve correctness labeling rather than hiding that cost behind a heuristic.

### Comparative baselines

Compare ORSE-18 against:
1. naive unique-origin counting;
2. an undirected graph that treats every shared relationship as a conflict;
3. a policy-insensitive graph that includes failure modes outside the claim profile;
4. a deterministic greedy independent-set lower bound;
5. the exact evaluator on graphs small enough to exhaustively solve.

The goal is not to claim that ORSE-18 always returns a larger independent set. The goal is to minimize **false independence**, preserve claim relevance and expose uncertainty/exactness. A lower but defensible bound is preferable to an inflated unsupported count.

## Validation status

The dedicated CI workflow validates the graph schema, policy schemas, OIRB profile schema, cross-file claim/verifier/time binding, and the original ORSE-18 conformance fixtures. It also formats/tests the portable Rust core, compiles the SDK re-export, and builds the Knowledge Leptos app for `wasm32-unknown-unknown`.

The Python contract validator does not execute the Rust evaluator or cryptographically verify evidence. Actual Rust/WASM CI results must be read from the PR checks; no pass is inferred merely because the workflow exists.
