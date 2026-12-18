# Civilization Capability Atlas — Benchmark Charter v0.1

**Status:** Proposed evaluation protocol; not an achieved result  
**Date:** 2026-12-18  
**Parent:** [CCA research RFC](./README.md)

## 1. Evaluation principle

CCA is a cross-domain integration system. It must not claim general superiority over specialist GIS, BIM, engineering, planning, forecasting or knowledge-graph systems. Its differentiator is the ability to preserve source ownership and evidence while connecting service outcomes, capability dependencies, temporal recovery and local productive capacity.

Benchmarks must compare each specialist function with relevant baselines and separately evaluate the quality of the cross-domain integration.

No weighted composite score is permitted. Publish per-track results, invalid runs, missing outputs, uncertainty, compute budget and claim ceiling.

## 2. Benchmark tracks

| Track | Question | Candidate baselines | Primary measures |
|---|---|---|---|
| A. Evidence integrity | Does the system preserve source, method, time, scope, missingness and denominator semantics? | Source-system exports; LISE reference evaluator | False-pass rate, false-reject rate, completeness, exact expected-result agreement |
| B. Capability graph | Does it discover and classify required dependencies without inventing edges? | Expert-adjudicated graph; asset-register-only baseline; no-graph retrieval baseline | Precision, recall, relation-type accuracy, calibration, abstention |
| C. Recovery planning | Does a proposed portfolio remain feasible over the full horizon? | Exact solver on small instances; published RCPSP / restoration baselines; FSRE reference | Feasibility, constraint violations, optimality gap, service deficit, recovery time, cost, equity |
| D. Joint service forecasting | Does it model correlated service failures better than independence assumptions? | Product of marginals; empirical joint frequency; candidate ablations | Multiclass Brier, joint log loss, energy score, variogram score, pairwise joint-breach Brier |
| E. Knowledge assistance | Can answers be traced to admissible evidence, with correct abstention? | Keyword/RAG baseline; KG-RAG / GraphRAG; expert reference | Answer correctness, citation entailment, evidence recall, unsupported-claim rate, abstention calibration |
| F. Local productive capability | Can it match a verified need to a genuinely capable local provider or enterprise opportunity? | Human-curated supplier shortlist; keyword search; procurement category search | Top-k precision/recall, verified capability match, false supplier claims, lead time and quote accuracy |
| G. Field outcomes | Does use of the workflow improve service restoration or productive capacity? | Pre-registered baseline period, matched comparison or appropriate quasi-experimental design | Service-floor exposure, time to stable recovery, cost, local value retained, supplier participation, distributional impact |

## 3. Track A — evidence and measurement integrity

### Adversarial cases

- expected household / sample / incident roster incomplete;
- missing observation or inaccessible test point;
- duplicate expected ID or duplicate record;
- unexpected extra record;
- stale measurement and expired authority;
- invalid unit conversion or mismatched method;
- incomplete sample custody;
- future observation leaked into an earlier decision;
- simulation output labelled as an observation;
- owner declaration mislabelled as independent verification;
- city-wide aggregate substituted for a protected cohort;
- superseded source silently retained as current.

### Hard gates

- 100% agreement with the frozen golden outcomes.
- Zero false passes on incomplete expected denominators.
- Zero missing or unknown observations silently converted to healthy / available.
- Zero simulated results accepted as physical observations.
- Zero duplicate or unexpected records silently discarded.
- Every material assertion has a source reference or is explicitly marked unverified / modelled / hypothesised.
- Every measurement has unit, method, subject/population scope and time basis where applicable.
- Every result publishes numerator, denominator, missing, invalid, unknown and excluded counts where the metric is a ratio.

These are structural correctness gates, not proof of field accuracy or regulatory compliance.

## 4. Track B — capability and dependency graph

Create expert-adjudicated graph fixtures with positive, negative, conditional, substitutable and unknown dependencies.

Examples:

- power is required for one pump but a qualified alternate supply exists;
- a nearby road does not connect to the facility;
- two nominally separate suppliers share a common upstream failure domain;
- a spare part is listed by a supplier but is out of stock;
- a laboratory is certified for one test method but not the required method;
- a crew has a skill credential but lacks current authorisation or available hours.

Report precision, recall and relation-type accuracy separately. A proposed stretch target for the first independently adjudicated blind set is **at least 0.95 precision and 0.85 recall** for required dependencies, with unknown/abstain counted separately. These thresholds are research targets, not measured baselines. Do not optimise recall by allowing unsupported dependencies.

Every edge must carry provenance and a state such as observed, owner-declared, model-inferred or hypothesised. Geography, co-occurrence and LLM inference alone cannot upgrade a hypothesised edge to an observed dependency.

## 5. Track C — time-expanded recovery planning

Use synthetic and then owner-grounded scenarios with:

- service floors by population cohort and interval;
- inventory stock-flow and unit constraints;
- replenishment delay, cancellation and partial delivery;
- crew skills, shifts, duty/rest and concurrent-work constraints;
- mobilisation and access windows;
- option capacity, ramp-up, duration and expiry;
- authority scope, validity and revocation;
- common-cause failure and non-anticipative decisions;
- quality relapse and stability windows;
- uncertainty and missing evidence.

### Required metrics

- hard-constraint violation count;
- feasible-plan rate;
- relative objective gap against an exact oracle on tractable instances;
- cumulative service deficit and safe service-hours;
- longest continuous below-floor interval;
- time to first restoration and time to stable recovery;
- recovery relapse count;
- per-cohort service deficit and worst-cohort result;
- lifecycle cost, environmental burden and local resource use;
- sensitivity to uncertainty and common-cause assumptions.

### Proposed gates

- 100% resource conservation and hard-constraint compliance on golden fixtures.
- On small instances with a proven exact optimum, target relative objective gap ≤1% under a declared compute budget.
- On larger instances, compare under equal hardware, time limits, solver configuration and tuning allowance; report best-known bounds rather than claiming optimality.
- No plan may be called feasible if it violates a protected cohort's floor or uses a resource, crew, access window or authority twice.

A weighted "resilience score" is not an acceptable replacement for these measures.

## 6. Track D — joint service-failure forecasting

Reuse Praxis NRES-009 rather than create a duplicate evaluator.

The first comparator set must include:

1. product-of-marginals independence baseline;
2. empirical joint-frequency baseline with smoothing fixed on training data only;
3. candidate model;
4. ablations removing common-cause or dependency information.

Report all proper scores independently:

- multiclass Brier score;
- joint log loss, including zero-support events;
- energy score;
- variogram score;
- pairwise joint-breach Brier;
- marginal Brier by service;
- reliability by pre-registered critical joint events.

Use hidden scenarios, independent outcome custody, repeated seeds and a second evaluator implementation. Public synthetic fixtures are for software conformance, not predictive-performance claims.

Target: demonstrate a statistically credible improvement over the strongest pre-registered baseline on held-out cases without degrading critical-event calibration or marginal quality. A 5% relative score improvement can be registered as an initial practical-effect threshold, but the threshold and statistical design must be frozen before the confirmatory run.

## 7. Track E — evidence-grounded knowledge assistance

Use external graph-retrieval benchmarks such as:

- [GraphRAG-Bench](https://arxiv.org/abs/2506.02404), which evaluates domain-specific, multi-hop reasoning across graph construction, retrieval and answer generation;
- [LLM-KG-Bench](https://journals.sagepub.com/doi/10.1177/22104968261461351), which evaluates knowledge-graph-related tasks across multiple contemporary models and task types.

These are useful external references, but neither is a substitute for a domain-specific service-and-engineering benchmark.

Add a sealed CCA evaluation set with:
- multi-hop dependency questions;
- temporal validity and supersession;
- contradictory source records;
- stale or out-of-scope evidence;
- questions whose correct answer is unknown;
- adversarial requests to invent a supplier, asset capacity or compliance status;
- questions requiring a calculation from source values and declared units.

Report answer accuracy, citation entailment, source recall, unsupported-claim rate, stale-evidence rate, abstention precision/recall and calibration. Require the cited evidence to entail the statement, not merely discuss the same topic.

## 8. Track F — local provider and enterprise matching

A provider match is valid only when the provider has an evidence-backed capability record covering:

- the requested process or product;
- equipment and capacity;
- relevant competency and authorisation;
- geography and access;
- available stock or lead time;
- quality/safety constraints;
- quote validity and operating dates.

Compare with a human-curated shortlist and ordinary keyword/category search. Count unverified providers separately. Do not infer a supplier's capacity from a company description, registration, social-media page or proximity.

Initial target: no fabricated providers; all surfaced providers carry explicit evidence state and freshness. Top-k precision/recall and actual quote/lead-time accuracy must be measured before claims of superior matching.

## 9. Track G — real-world outcomes

A field pilot must have a pre-registered baseline and a clear unit of analysis. Measures may include:

- time to stable restoration of the declared service;
- household/cohort service-hours below the declared floor;
- quality and continuity failures;
- total recovery cost and lifecycle cost;
- repeat failure or repair recurrence;
- local supplier share of eligible spend;
- verified local supplier response time;
- new paid work, training completion and enterprise survival where valid data and consent exist;
- distributional effects across wards or service cohorts.

Prefer randomised or stepped-wedge designs where practical and ethical. Otherwise use matched comparisons or a pre-registered interrupted time-series / difference-in-differences design with assumptions and confounders disclosed. A before/after chart alone does not establish causal impact.

## 10. Benchmark governance and anti-leakage rules

- Freeze benchmark version, scenario IDs, units, time horizon and scoring code before evaluation.
- Separate public development fixtures from sealed confirmation fixtures.
- Keep the evaluator and ground truth outside the candidate's control.
- Use an independent oracle for small exact instances.
- Run a second, independently implemented evaluator for critical tracks.
- Publish hardware, software versions, seeds, compute budget, solver settings and tuning budget.
- Preserve invalid runs, timeouts, missing output and failures; do not silently exclude them.
- Keep proposed, simulated, observed, independently reproduced and physically validated results in separate columns.
- Report confidence intervals and subgroup results; do not hide weak performance behind averages.
- Do not weaken gates to obtain a pass. A skipped or queued check is not a passing check.

## 11. External competitive boundary

| Industry / research category | Established strengths | CCA's intended contribution |
|---|---|---|
| GIS and municipal spatial platforms | Geospatial layers, mapping, spatial analysis and planning | Attach evidence-qualified service capability, dependency and recovery semantics to interoperable spatial references |
| BIM / asset management | Structured building and asset information | Link assets to real service outcomes, operators, resource constraints and measured maintenance |
| Systems engineering / MBSE | Formal system structure, requirements and interfaces | Connect system models to field evidence, local suppliers and service trajectories |
| Industrial interoperability | Equipment and enterprise information exchange | Preserve provenance and connect equipment capability to broader civic-service outcomes |
| City indicator standards | Comparable service and resilience indicators | Make indicator calculations traceable to granular evidence, denominator and uncertainty |
| Knowledge graphs / GraphRAG | Semantic search, multi-hop retrieval and synthesis | Ground graph claims in owner-scoped evidence and connect claims to capability, time and physical outcomes |
| Restoration optimisation | Scheduling, resource constraints and recovery planning | Portable evidence contracts, cohort service floors, authority validity and measured local execution |

CCA should not claim it is better than these specialist technologies at their core tasks. It should demonstrate whether the integration layer improves end-to-end evidence quality and real service outcomes under identical cases and constraints.

## 12. Release gates

| Version | Minimum exit condition | Allowed claim |
|---|---|---|
| v0.1 | RFC, domain envelope, standard crosswalk, owner map, benchmark charter | Research proposal |
| v0.2 | Static schema/evidence conformance and adversarial fixtures pass locally | Structural conformance to the frozen fixtures |
| v0.3 | Synthetic end-to-end water slice with independent evaluator | Reproducible synthetic workflow |
| v0.4 | Blind held-out comparison against pre-registered baselines | Results limited to the benchmark and tested configuration |
| v0.5 | Permissioned, bounded field pilot with domain-owner review | Field observations limited to the pilot scope |
| v1.0 | Independent review and replication in a second service area | Portability claim supported by the replication evidence |

No release gate implies regulatory certification, safety approval, operational authority or general civilizational readiness.
