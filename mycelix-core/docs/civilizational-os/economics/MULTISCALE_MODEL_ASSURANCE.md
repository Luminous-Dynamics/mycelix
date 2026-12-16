# Multiscale Economic Model Assurance

**Status:** Research architecture / non-normative technical note  
**Scope:** Mycelix Economic Framework and MIP-E-005 integration boundary  
**Version:** 0.1  
**Date:** 2026-12-16

## 1. Purpose

This note defines an evidence and assurance boundary for economic models used alongside Mycelix. It does not amend the Economic Charter, change currency rules, authorize interventions, or create governance weight. It complements the existing [Economic Framework](./ECONOMIC_FRAMEWORK.md) and [MIP-E-005 Temporal Economics](../../06-mips/MIP-E-005_TEMPORAL_ECONOMICS.md).

The objective is to make model outputs interpretable and reviewable across households, firms, communities, sectors and institutions while preventing a statistical result from being mistaken for an empirical fact, causal conclusion, or authorization to act.

## 2. Core design principles

1. **Question before model.** Declare the estimand, population, unit, outcome dimensions and horizon before selecting a representation.
2. **Plural representations.** A system may use Markov, semi-Markov, finite-memory, factor-graph, network, agent-based or hybrid models. No family is universally preferred.
3. **Hard support is not probability.** A structurally feasible state remains feasible even if a chosen probabilistic prior assigns it zero mass.
4. **Conditioning is not intervention.** Observations, likelihood evidence, structural revisions and `do()`-style interventions have distinct semantics.
5. **Uncertainty stays plural.** Sampling, measurement, initial-population, parameter, reduction, network, common-shock and misspecification uncertainty are reported separately. They must not be added as scalar radii unless dependence and metric assumptions justify that operation.
6. **Exactness is scoped.** “Exact” means exact relative to the declared model, representation, arithmetic and assumptions—not that the model is a true description of the world.
7. **Abstention is a valid result.** Unsupported, resource-limited, underidentified or assumption-incompatible queries must not be forced into point estimates.
8. **Models do not govern.** A discovered boundary, prediction, score or optimization result cannot itself authorize a transfer, policy change, eligibility decision or governance action.

## 3. Typed evidence semantics

The SDK's `economics::model_assurance` module defines four deliberately separate updates:

| Update | Meaning | Effect on a compiled model |
|---|---|---|
| `HardCondition` | An observed value is imposed | Restricts the feasible state set; may reuse a plan if the backend supports conditioning |
| `SoftLikelihood` | Evidence changes relative support | Reweights feasible states; zero likelihood does not rewrite hard-feasible support |
| `StructuralIntervention` | A named mechanism is changed under a declared design | Requires causal estimand, mechanism, assignment/design reference and assumptions; not a generic likelihood update |
| `StructuralRevision` | The model's graph, factor scope or mechanism inventory changes | Invalidates the structural fingerprint and normally requires recompilation |

A context fingerprint should bind the ordered updates and their semantics. A compiled-plan fingerprint should bind at least the model structure, variable domains, factor scopes, elimination/compilation plan, query scope, backend/version and numeric semantics. The SDK descriptor exposes a full-identity reuse check; a structural revision must not be treated as a cacheable soft-evidence update.

## 4. Query and claim contract

Every query declares:

- stable query identifier and estimand;
- target population and inclusion scope;
- outcome and unit of analysis;
- time horizon, when applicable;
- distinct outcome dimensions that must remain visible.

Every receipt identifies the claim kind:

- **Descriptive:** what is observed or reconstructed;
- **Predictive:** what is expected under a declared observational process;
- **Mechanistic:** what follows inside a declared structural model;
- **Causal:** what follows under a named intervention/assignment design and identification assumptions.

An exact computation inside a structural model is not, by itself, empirical validation. An `EmpiricallySupported` receipt must cite a versioned validation protocol (for example, a preregistered rolling-origin evaluation or independent replication), and synthetic known-truth evidence cannot satisfy that status. Computational verification method and empirical validation protocol are separate fields. A predictive result is not automatically causal. A causal claim cannot use an “exact within model” status as a substitute for design-based identification.

## 5. Assurance statuses

The SDK receipt uses schema version `1`; enum values and evidence-update tags serialize in `snake_case` so Python reference fixtures and Rust Serde share the same wire vocabulary. Unsupported schema versions are rejected. The SDK enum distinguishes:

- `ExactWithinDeclaredModel`
- `EmpiricallySupported`
- `CausalIdentifiedWithinDeclaredDesign`
- `PartiallyIdentified`
- `SensitivityDependent`
- `NotIdentified`
- `ResourceLimited`
- `Unsupported`

These are result statuses, not maturity badges. In particular, `ExactWithinDeclaredModel` requires an exhaustive oracle, independent checker or applicable analytic bound. `SyntheticKnownTruth` cannot support an `EmpiricallySupported` claim. Empirically supported receipts must include a versioned validation-protocol reference (for example, a preregistered rolling-origin evaluation or external replication protocol). `VerificationMethod` describes how the computation itself was checked; it is not a substitute for empirical validation. A sensitivity-dependent result must list the sensitivity assumptions that define its scope.

## 6. Uncertainty and provenance

Receipts preserve uncertainty components separately:

- sampling and survey-design uncertainty;
- measurement and missingness uncertainty;
- initial population uncertainty;
- transition/parameter estimation uncertainty;
- approximation/reduction uncertainty;
- network/exposure uncertainty;
- common-shock and shared-regime uncertainty;
- structural/model-misspecification uncertainty.

A vector of uncertainty components is not automatically a joint confidence region. Combining components requires a stated dependence model, probability metric and coverage argument.

Each data provenance record should identify the source, release/vintage, population scope, sampling design, source reference and relevant time window. Preprocessing code/configuration should be fingerprinted. Direct personal identifiers must not be included in model receipts; individual-level records remain in their authorized data systems.

## 7. Persistent inference and cache invalidation

A persistent inference plan may be reused only when the structural fingerprint and query contract match. Context updates can be applied incrementally only when their semantics are supported by the compiled backend.

- Soft likelihood changes may use weight propagation if the circuit/factor plan supports it.
- Hard conditioning may use conditioning operations if the backend preserves exact support semantics.
- Structural interventions require an explicit mechanism-specific operation and causal design; they are not equivalent to setting an observed variable.
- Structural revisions invalidate affected plans and derived receipts.

An incremental update must be tested against a fresh recomputation on the same model and context. Cached results must carry the plan fingerprint and context fingerprint that produced them.

## 8. Model families and reduction boundaries

Candidate model families include finite Markov chains, CTMCs, semi-Markov processes, finite-memory closures, latent mixtures, switching regimes, common-factor models, network-interference models, factor graphs and agent-based models.

Reduction methods include trace chains, strong lumpability, query-specific projection, factor elimination, ROBDD/TDD/d-DNNF/SDD compilation and policy-preserving abstraction. Their guarantees are not interchangeable:

- Trace chains preserve first-return dynamics on a retained state set under their recurrence/transience conditions.
- Strong lumpability governs when a state partition yields an exact Markov quotient.
- Markov blankets are conditional-independence statements and do not themselves establish causal or governance boundaries.
- Factor elimination preserves declared factor semantics but can be exponential in induced width.
- Boolean projection preserves existential feasibility; weighted marginalization additionally requires a correct weight semantics.

A receipt must name the method and the exact functional(s) claimed to be preserved.

## 9. Benchmark protocol

Every backend comparison must use matched model semantics, variable domains, query outputs, numeric precision, hardware, time limits and memory limits. Report compilation time separately from query time and include total workload cost across a declared query count.

Required benchmark families:

1. chain, cycle, star, grid, community, bipartite and bounded-treewidth graph families;
2. shared-shock panels where more agents do not create more independent macro realizations;
3. persistent mixtures and within-trajectory regime switching;
4. missing and uncertain network edges, alternative exposure mappings and network interference;
5. exact versus non-lumpable state aggregations and horizon-dependent reduction error;
6. dynamic evidence, hard conditioning, soft likelihood propagation and structural invalidation;
7. adversarial controls: zero prior mass, contradictory hard conditions, unsupported intervention, hidden confounding, weak instruments, model misspecification and resource exhaustion.

Report exactness, semantic equivalence, calibration/coverage, identification/abstention rates, subgroup performance, compilation/query latency, peak RSS, cache hit rate, invalidation cost and artifact-verification results. A smaller representation is not automatically faster; a narrower interval is not better unless coverage is matched.

## 10. Research frontier and external comparators

The following work informs the next implementation and benchmark cycle:

- Zaiser et al., *Incremental Computation for Efficient Programmable Inference in Probabilistic Programs*, PLDI 2026, DOI: [10.1145/3808316](https://doi.org/10.1145/3808316). It provides a compositional approach to reusing intermediate computations in probabilistic inference, with modular correctness arguments.
- Li et al., *Incremental Inference for Probabilistic Datalog*, CAV 2026, DOI: [10.1007/978-3-032-32537-2_8](https://doi.org/10.1007/978-3-032-32537-2_8). It reuses derivation graphs and compiled decision diagrams for incremental probabilistic queries.
- Capelli et al., *A Canonical Generalization of OBDD*, SAT 2026, DOI: [10.4230/LIPIcs.SAT.2026.10](https://doi.org/10.4230/LIPIcs.SAT.2026.10). It introduces Tree Decision Diagrams and analyzes their succinctness and tractable operations.
- Xu et al., *A Distributed Framework for Compiling and Reasoning with d-DNNF*, KR 2026, DOI: [10.24963/kr/2026/74](https://doi.org/10.24963/kr/2026/74). It is a comparator for distributed compilation and repeated reasoning.

These are comparators, not claims that Mycelix or MTE has reproduced or surpassed them.

## 11. Mycelix integration boundary

This proposal is a non-normative SDK and research layer. It does not change MIP-E-002 currency semantics, MIP-E-005 commitment or governance mechanics, MIP-E-006 ecological verification, the Economic Charter, or any hApp's authority model.

The SDK contract is intended to make model outputs auditable. An application may display a receipt or submit it for an authorized human/community review. No receipt status triggers automatic payments, demurrage, eligibility, governance weighting or intervention.

Before production use, the Rust module must pass the SDK's exact-head CI, formatting, Clippy, unit tests, documentation tests, serialization compatibility review and security review. Empirical use additionally requires a data governance review and an independently reviewed statistical protocol.

## 12. Next work

1. Compile and validate the SDK contract in GitHub CI.
2. Add serialization/versioning tests and explicit schema compatibility rules.
3. Build a fresh-versus-incremental equivalence harness for persistent factor inference.
4. Add a cache-invalidation state machine with tests for evidence versus structural updates.
5. Reproduce external incremental inference and knowledge-compilation baselines under matched semantics.
6. Add empirical population/sector pilots only after data access, privacy, sampling and estimand protocols are approved.
