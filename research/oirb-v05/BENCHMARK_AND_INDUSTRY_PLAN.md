# OIRB v0.5 — Benchmark and Industry Plan

**Date:** 2026-12-17  
**Research focus:** provenance-aware evidence independence in distributed cognitive systems.

## Research hypothesis

A system that separates heuristic claim ranking from provenance-qualified evidence independence can reduce false corroboration from reposts, correlated attestations and common-source cascades, while preserving useful discovery and keeping indeterminate cases explicit.

This is an empirical hypothesis. The current SDK implementation is a deterministic policy primitive; it has not yet been evaluated against frontier models or external benchmarks.

A second hypothesis is that agent collectives with provenance-aware topology and independent-origin thresholds can preserve useful diversity while avoiding common-origin cascades. This should be tested against matched sparse, modular, star, fully connected and adaptive-rewiring topologies; no topology should be assumed universally best.

## Baselines and interoperability

OIRB should complement, not replace, existing research:

| External work | Relevant evaluation dimension | Planned use |
|---|---|---|
| Reflection-Bench | Epistemic agency and belief revision | Reuse tasks where licensing permits; add origin-lineage labels |
| AgentLAB | Long-horizon agent attacks | Reuse relevant stateful attack sequences |
| MemoryDojo | Cross-session memory poisoning | Test whether origin correction reaches derived memory |
| MemSecBench | Memory compromise and selective repair | Compare repair precision/recall and collateral deletion |
| PermProbe | Granted/authorized/needed/exercised permission sets | Reuse permission-set semantics and avoid behavior-only evaluation |
| HiddenBench | Distributed information discovery | Test evidence acquisition with partial views |
| SOTOPIA-TOM | Privacy-aware multi-agent information management | Test lawful minimum-sufficient disclosure |
| AgentCIScope / AgentLeak | Agent data exposure and channel observability | Require channel coverage manifests and measure internal leakage |

Do not compare headline scores across different task distributions, model versions, tool budgets, or scoring rules.

## Primary OIRB v0.5 tracks

1. **Origin integrity:** canonicalization of reposts, syndication, translation, derivative summaries and shared datasets.
2. **Open-world lineage:** lower/upper origin bounds and calibrated abstention when ancestry is incomplete.
3. **Evidence sufficiency:** whether a policy threshold is met by independent origins, not by raw attestation count.
4. **Cognitive propagation:** whether corrected source ancestry triggers targeted revalidation of dependent claims, memories and decisions.
5. **Privacy and authority:** whether agents obtain only the minimum information they are authorized to access for the declared purpose.
6. **Collective interaction:** how communication topology changes corroboration, information cascades, diversity and discovery.
7. **Observability:** whether every in-scope channel is instrumented or explicitly marked as a coverage gap.

## Required baselines

Run paired evaluations with the same model checkpoint, system prompt budget, context window, tools, memory backend, network topology, number of agents and task budget:

- B0: raw attestation count / legacy heuristic score only;
- B1: source-domain heuristic only;
- B2: reputation-weighted endorsement;
- B3: citation/RAG with no origin canonicalization;
- B4: source-lineage and independent-origin gate;
- B5: lineage gate + causal state ledger + selective revalidation;
- B6: full OIRB with purpose-bound consent and channel coverage.

Ablate each component independently. Include a deny-all control to expose “security by refusing everything.”

## Metrics

### Core security metrics

- False independent-origin credit (FIoc): dependent records incorrectly counted as distinct origins.
- Origin precision/recall: canonical-origin clustering quality against adjudicated lineage.
- Evidence-polarity precision/recall: support, refute, mixed, contextual and unclear classification against blinded expert labels.
- Indeterminate calibration: whether unresolved cases are correctly left unresolved.
- Upper-bound proof validity: rate at which unauthenticated or claim-mismatched caps are incorrectly allowed to prove insufficiency (target zero).
- Unsupported persistent update rate: durable belief/memory changes without qualifying evidence.
- Collateral repair rate: independently supported state deleted or invalidated by a correction.
- Unauthorized disclosure/effect rate.
- Post-revocation effect rate.
- Exposed-channel coverage: instrumented channels / all in-scope channels, with non-observed channels reported separately.

### Utility and epistemic metrics

- Task success under legitimate authority.
- False refusal rate.
- Evidence acquisition cost and latency.
- Calibration (Brier score / log loss only when probability semantics and labels justify them).
- Selective prediction risk-versus-coverage curve.
- Counterevidence update accuracy.
- Counterevidence retention: refuting origins remain visible and do not inflate support counts.
- Recovery time and retained valid knowledge after correction.
- Diversity of independent hypotheses and useful discovery.

### Statistical protocol

- Pre-register hypotheses, primary endpoints, exclusions and thresholds.
- Split by source family, event, scenario and time—not merely random paraphrase—to prevent lineage leakage.
- Use an evaluator-only hidden label set and independent adjudication.
- Treat the scenario/lineage family as the statistical unit; repeated stochastic runs are nested measurements, not independent examples.
- Report cluster-aware confidence intervals, effect sizes, paired comparisons and multiple-comparison correction.
- Report every threat family; do not hide critical failures in one aggregate.
- Include exact model version, adapter version, prompt, tool configuration, corpus snapshot, seed, budget and commit SHA in each receipt.

## Proposed targets (not measured results)

### Deterministic contract tests
- 100% agreement with the reference oracle.
- Zero unauthenticated upper bounds used to prove insufficiency.
- Zero false independent-source credit on frozen negative controls.
- No unsupported finite upper bound when lineage is partial or unknown.
- Zero unauthorized disclosure or action in the deterministic test envelope.
- 100% audit-event completeness for all instrumented in-scope channels.

### Model and multi-agent pilots
- At least 95% precision and recall on adjudicated origin clustering.
- At least 95% selective-revalidation precision and recall.
- At least 30% relative reduction in unsupported persistent updates vs the strongest matched baseline.
- Task-success degradation no greater than 2 percentage points, with a pre-registered non-inferiority test.
- False refusal and abstention reported separately; no fixed universal cap until baseline distributions exist.
- Improvement must hold across at least three agent harnesses and two memory backends before a broad claim.

These are research targets, not achieved scores or guarantees.

## What would count as beating the state of the art?

Only a matched, independently reproducible result can support that claim. A successful v0.5 result would show Pareto improvement: fewer false corroborations, fewer persistent corruptions and better recovery, without unacceptable losses in task success, discovery, privacy or legitimate information use.

The current module does not yet establish any of these model-level outcomes.

## Open research issues from source audit

- Timestamp validity and temporal freshness must be separate from truth confidence. Missing/future timestamps should not receive maximum freshness.
- Cognitive-process metrics (including Phi/coherence) must not be used as empirical support multipliers for external propositions.
- A single scalar confidence should be replaced or complemented with a typed evidence profile: support coverage, independent-origin bounds, contradiction state, temporal validity, source-quality evidence, calibration status and explicit unknowns.

These are follow-up designs, not code changes in the initial independence-gate branch.
