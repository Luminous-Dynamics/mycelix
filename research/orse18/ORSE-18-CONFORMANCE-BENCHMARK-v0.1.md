# ORSE-18 typed dependency graph — conformance and benchmark plan v0.1

**Status:** test design and synthetic fixtures; no empirical or SOTA result claimed.

## Research question

Can a claim-specific typed dependency graph avoid both errors made by simple origin counting and over-conservative connected-component merging?

- False independence: two origins share a required failure dependency but are counted separately.
- False over-merging: two origins share infrastructure that is irrelevant to the claim's required failure dimensions and are collapsed anyway.
- Transitive over-merging: A conflicts with B and B conflicts with C, but A and C do not share a required dependency. A connected-component count would merge all three; a conflict-graph independent-set analysis can retain A and C.
- Unknown-lineage optimism: missing, stale or unverified completeness claims are treated as proof of independence.

## Comparators

1. OIRB v0.5 canonical-origin count only.
2. Distinct observer / publisher / organization ID count.
3. Conservative all-dependencies connected-component merge.
4. Claim-specific typed conflict graph with bounded maximum-independent-set search.
5. Exact synthetic oracle over fully known typed graphs.
6. Expert-adjudicated industrial dependency maps, with disagreements retained.

All baselines must use identical canonical origin sets, dependency records, claim profile, evaluation instant, compute budget and acceptance threshold.

## Frozen scenario families

- shared physical sensor under different observer IDs;
- shared calibration artifact and reference standard;
- copied observations through different repositories/vendors;
- shared dataset, preprocessing pipeline, model/checkpoint or training corpus;
- shared operator, organization or collection session;
- common power, environment, clock, gateway or storage;
- time-bounded dependency edges and expired coverage statements;
- missing, partial, contradictory, unverified and invalid lineage;
- fabricated issuer/signature references;
- Sybil aliases with identical canonical origin;
- distinct failure dimensions where a shared availability gateway must not collapse a measurement-only claim;
- shared protocol context recorded by independently_replicated_under without becoming a dependency edge;
- non-transitive conflicts (A-B share source X, B-C share source Y, A-C share no required source);
- conflict graph topologies: path, star, clique, bipartite, clustered, sparse random and dense random.

## Metrics

Report separately:

- false-independence rate on known shared-dependency cases;
- false-dependence / over-merging rate on irrelevant-shared-infrastructure cases;
- unknown-to-independent coercion rate;
- dependency-edge precision and recall against adjudicated graph truth;
- pairwise conflict precision and recall;
- independent-set lower-bound size and exactness rate;
- gap between returned lower bound and exact oracle on small graphs;
- upper-bound validity and abstention rate;
- graph-validation rejection/defer reasons;
- latency, peak memory and graph-size scaling;
- cross-language replay agreement (Rust, Python/schema fixtures, Symtropy E01/E03).

## Prospective gates

These are proposed goals, not current results:

- 0 false-independent decisions across frozen severe dependency negatives;
- 0 independence claims when required lineage coverage is missing or unverified;
- 100% preservation of the distinction between provenance validity and statistical correlation;
- 100% agreement with the exact oracle on all fully resolved graph fixtures within the exact-search limit and search budget;
- 100% pairwise conflict-free returned sets for both exact and greedy modes;
- 0 over-merges caused only by dependencies outside the claim profile;
- 100% deterministic output under node, edge and origin input permutations;
- disclose exact-search completion; never label a heuristic lower bound as optimal;
- at least 30 independently sourced scenario families before a comparative performance claim;
- at least 3 industrial sites before claiming operational generality.

## SOTA comparison discipline

Do not compare ORSE-18 to a generic graph library only by throughput. Compare semantic correctness against:
- naive distinct-origin counting;
- all-shared-root union-find;
- claim-specific graph oracle;
- human-maintained dependency matrices;
- domain-specific common-cause / FMEA analysis where applicable.

A high-level graph query benchmark cannot prove correct dependency semantics. Industrial safety analysis remains a separate qualified process; ORSE-18 is not a substitute for IEC 61508 / IEC 61511 or functional-safety engineering.

## Cross-project boundary

- Mycelix owns authenticated identity, canonical origin assertions, dependency attestations and revocation.
- Symthaea consumes the typed assessment beside the claim and performs selective revalidation; cognitive/process metrics do not add evidence.
- Symtropy owns deterministic simulation, synthetic graph generation and benchmark oracle separation.
- Sol-Atlas contributes spatial and temporal context, sensor and asset identity, but does not independently infer source truth.
- Symtropy WORLD-EXPERIMENT-CONTRACT-001 remains the experiment-manifest/comparability join. ORSE-18 outputs should be referenced as artifacts rather than copied into a parallel world-state store.

## Limitations

The Rust SDK module validates declarations and graph shape. The production OriginVerifier adapter must independently authenticate evidence bytes, issuer identities, signatures, lineage completeness, revocation and claim binding. Low residual correlation does not prove provenance independence; high correlation does not alone prove a common cause. Statistical dependence modelling is a separate research profile.


## Knowledge claim-profile metamorphic demonstration

The shared-availability-gateway fixture is now consumed by the Knowledge Leptos route `/dependencies` through the host-independent `mycelix-orse18-core` crate. This is a reference demonstration, not a replacement for the conformance benchmark.

The required metamorphic property is:
- With only `measurement_value` required, a common availability gateway is out-of-scope and the expected independent-origin lower bound remains two.
- When `availability` is added to the required failure modes, both origins depend on the same gateway and the expected lower bound becomes one.
- The `independently_replicated_under` protocol edges remain contextual and do not create a conflict by themselves.

The OIRB base profile, typed graph, claim-specific policies and expected outcomes are independently schema/cross-reference validated. These contract checks do not execute the Rust assessment. The Leptos page invokes the Rust evaluator; Rust tests and the WASM compile are separate CI gates.

Additional browser-facing benchmarks: profile-switch result correctness, result-order invariance, exact-vs-lower-bound labeling, graph rendering at 10/100/1k/10k origins, and no “truth score” or unsupported probability display. See `KNOWLEDGE-WORKBENCH.md`.
