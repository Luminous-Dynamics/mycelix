# Development Evaluation Assurance Profile (DEAP) v0.1

**Status:** research specification; not implemented or qualified.  
**Parent tracking:** [DEAP-DOMAIN-001](https://github.com/Luminous-Dynamics/mycelix/issues/6942).  
**Reuse constraints:** [#6775](https://github.com/Luminous-Dynamics/mycelix/issues/6775), [#6827](https://github.com/Luminous-Dynamics/mycelix/issues/6827), [#6826](https://github.com/Luminous-Dynamics/mycelix/issues/6826), [#6252](https://github.com/Luminous-Dynamics/mycelix/issues/6252), [#5053](https://github.com/Luminous-Dynamics/mycelix/issues/5053), [#6884](https://github.com/Luminous-Dynamics/mycelix/issues/6884).

## 1. Purpose

DEAP defines a development-evaluation profile over existing Mycelix evidence, authority, provenance, temporal-frontier, independence and decision-justification owners. It makes a claim's scope, warrant, uncertainty, rights constraints and intended decision use explicit.

DEAP is not a new evidence kernel, provenance graph, temporal database, trust score, causal inference engine, universal evaluation methodology or decision authority.

## 2. Core design principle: typed projections, not duplicated graphs

Expose four linked, queryable views over existing records:

1. **Provenance/dependency:** origin, custodian, transformations, source dependencies, common-cause lineage and corrections.
2. **Causal/context:** intervention, estimand, mechanism, effect modifiers, counterfactual assumptions, competing explanations and spillovers.
3. **Authority/rights:** lawful purpose, collection/access permissions, consent, decision authority, restrictions, appeal and conflicts.
4. **Temporal decision basis:** the exact accepted causal frontier, evidence versions, policy/profile, authority and unresolved unknowns available to a verifier at a specified valid time.

These are projections, not four new persistent graph stores. Every edge or field must refer to an existing owner record/receipt and retain its upstream claim ceiling. A compact Decision Basis Capsule (DBC) may bind exact references and digests; it must not duplicate source evidence or create a new authoritative ledger.

## 3. Claim taxonomy

Every claim has exactly one primary type, with optional typed subclaims:

- **Descriptive:** what was observed, for whom, where and when.
- **Associational:** which variables co-varied under a declared analysis.
- **Causal:** what effect is attributed to a defined intervention versus a defined counterfactual.
- **Predictive:** what outcome is forecast for a declared target and horizon.
- **Normative:** what ought to be prioritised under explicit legitimate values/rights.
- **Operational:** what action, service or physical state was completed and independently observed.

Do not infer one type from another. A predictive model does not establish causality; a causal estimate does not decide normative priorities; a provider completion assertion does not establish physical restoration.

## 4. Claim envelope

A DEAP claim references (rather than copies) the canonical claim/evidence objects and adds a profile-bound context:

- stable claim ID and schema/profile digest;
- claimant, accountable organisation and verifier role;
- claim type, proposition, intended use and decision owner;
- jurisdiction, geography/boundary version, population and sampling frame;
- observation period, valid time, knowledge frontier and target horizon;
- intervention identity/version, components, intensity and implementation regime;
- outcome/metric identity and version, units, numerator, denominator and aggregation;
- inclusion/exclusion, missingness and non-response treatment;
- baseline, comparator and counterfactual definition where relevant;
- measurement instruments, calibration, proxy limitations and measurement invariance;
- funding, delivery, review and conflict disclosures where material;
- uncertainty components, known limitations, dissent and unresolved contradictions;
- applicable rights, consent, safety and authority constraints.

Unknown fields remain typed unknowns. Adapters must not silently infer or fill them.

## 5. Causal warrant and contribution analysis

For a causal claim, require at minimum:

1. target estimand and population;
2. intervention/treatment definition and version;
3. comparator/counterfactual;
4. identification strategy and assumptions;
5. measured effect modifiers and source/target overlap assessment;
6. measurement validity and outcome definition;
7. missingness, selection and attrition analysis;
8. uncertainty and sensitivity analysis;
9. interference, spillover and displacement assessment where plausible;
10. implementation fidelity and context description.

Contribution analysis may support a bounded contribution claim where complex causal pathways make exclusive attribution unrealistic. It must expose the theory of change, evidence for and against causal links, rival explanations, context, assumptions and revisions. It cannot be promoted to exclusive causal identification.

Before transferring findings across settings, assess source/target population support, positivity/overlap, effect modification, treatment consistency, outcome comparability and local delivery capacity. If essential effect modifiers are unmeasured or target support is inadequate, abstain from a positive transfer judgment.

## 6. Verifier-relative dispositions

Use profile-specific states such as:

- `not_assessed`
- `supported_within_declared_scope`
- `contradicted_within_declared_scope`
- `indeterminate`
- `insufficient_target_support`
- `not_transferable_under_current_assumptions`
- `requires_reassessment`
- `superseded`
- `withdrawn`

A disposition is relative to a verifier, profile, evidence frontier, valid time and intended use. It is not a universal truth label or a social/project score.

## 7. Non-compensatory constraints

The following are hard admissibility conditions, not weighted factors:

- missing or invalid authority for the specified collection, access, assessment or action;
- prohibited purpose or invalid consent where required;
- privacy, confidentiality or safeguarding violation;
- tampered or substituted evidence identity/custody;
- unresolved critical safety issue;
- out-of-scope professional or legal authority;
- material undisclosed conflict that invalidates the specified assessment;
- metric or population mismatch that makes the claim inapplicable.

A hard-gate failure blocks the affected use. Missing evidence yields indeterminate/abstention, not a negative finding about a person or community. DEAP must not automate fraud findings, benefit denial, eligibility denial or sanctions.

## 8. Evidence independence

Independence is relative to a declared threat/failure model. Distinct IDs, keys, vendors, organisations or signatures do not establish independent evidence. Relevant shared causes include upstream data, sensors, calibration, operators, key custody, identity providers, administrative control planes, transformation pipelines, funding incentives and common selection mechanisms.

Opaque or incomplete lineage is Unknown/Indeterminate. Reuse the authenticated failure-domain lineage owner; do not add a parallel independence score.

## 9. Portfolio and distributional analysis

Project-level results remain visible. Portfolio analysis adds explicit hypotheses for:
- displacement and substitution;
- market and price effects;
- shared infrastructure constraints;
- cumulative ecological or fiscal burden;
- shared suppliers and delivery capacity;
- network externalities and policy interactions;
- subgroup distribution of benefits and harms.

Geographic proximity is not itself proof of a causal interaction. Each interaction needs a mechanism, scope, time interval, evidence and uncertainty. Aggregate gains cannot compensate away a critical subgroup harm or rights violation.

## 10. Evidence acquisition and use

Use the existing decision-conditioned evidence acquisition and value-of-information work. Compare candidate measurements/studies by expected decision value, cost, delay, participant burden, subgroup coverage, authority feasibility and evidence-debt reduction. Keep the value/utility assumptions explicit and show Pareto alternatives when priorities conflict.

Track evidence as produced, discoverable, accessible, interpreted, considered, deliberated, adopted/rejected/deferred, adapted, implemented and evaluated. Adoption rate is not a success metric: justified non-use is valid. Record reasons, dissent and later correction.

## 11. Federation and privacy

Federation is a custody and execution arrangement, not a privacy guarantee. Prefer local deterministic analysis and signed execution receipts when sufficient. Use secure aggregation, differential privacy, MPC, homomorphic encryption or federated learning only when the threat model requires them and utility/cost are measured. Receipts establish an attested execution over a declared snapshot, not truth of source observations or validity of methodology.

## 12. Interoperability

Map to established standards without claiming to replace them:

- W3C PROV-O: generic provenance entities, activities and agents.
- IATI: activity, organisation, location, budget, transaction and result publication.
- Open Contracting Data Standard: procurement lifecycle disclosure.
- OECD/DAC criteria and quality norms: evaluation lenses and institutional quality, not a universal scoring function.
- ITU/GovStack DPI architecture: interoperable service and federation context.

Adapters must declare direction, version, loss, unsupported semantics and claim ceiling. A lossy mapping cannot create stronger source claims.

## 13. Benchmark DEAP-Bench v0.1

Build at least 30 paired adversarial scenarios, with positive and ambiguity controls, over:
- metric/denominator drift;
- population and geographic shift;
- source dependence and common-cause failures;
- stale/revoked authority and policy hindsight;
- missing/opaque lineage;
- before-after causal overclaim;
- unmeasured effect modification and lack of target overlap;
- subgroup harm and Simpson's paradox;
- MNAR and selection;
- spillover, displacement and cumulative effects;
- evidence correction, withdrawal and supersession;
- plan-only versus acquired/qualified evidence;
- purpose/consent and privacy attacks;
- evidence-use and justified non-use;
- adapter semantic loss.

Split holdouts by project, intervention family, institution and geography, never by random rows from the same source. Use independent expected dispositions and an evaluator oracle that does not call the production evaluator.

Report separately: false qualification, false causal transfer, false independence, false absence, false completeness, stale-authority acceptance, subgroup-harm omission, metric/denominator drift acceptance, correction-impact omissions, appropriate abstention, decision regret, review burden, latency, compute and acquisition cost.

## 14. Provisional gates (targets, not results)

- Zero hard-gate violations in the bounded mandatory negative-control corpus.
- Zero causal transfer acceptance when target support or identification conditions fail.
- Zero false independence on seeded common-cause cases.
- Zero plan-only to acquired/qualified evidence promotion.
- Zero stale policy/authority acceptance in historical replay tests.
- 100% detection of seeded metric and denominator mismatches.
- No silent loss of rights, uncertainty, subgroup, dissent or provenance in adapters.
- Historical decision basis remains byte-stable at its original frontier after later events; new judgments bind a new frontier.
- Independent oracle agreement on canonical DBC identity and core disposition vectors.

These gates qualify only the frozen synthetic corpus and declared implementation/profile. They do not prove field effectiveness, legal compliance, real-world source truth or SOTA superiority.

## 15. Qualification and reporting discipline

Record repository, branch, exact commit SHA, toolchain, command, fixture manifest digest, oracle version and logs. Keep these states distinct: proposed, authored, implemented, unit-tested, exact-head CI-passed, independently reviewed, pilot-tested and field-validated. Skipped, queued, blocked and not-run are not pass.

A comparative superiority claim requires matched information, task, access, time and compute; frozen baseline versions; blinded independent adjudication; protected holdouts; repeated scenario roots; confidence intervals; complete failed/abstained/blocked denominator; cost and operational burden; and publication of negative results.

## 16. Current status

This document is a research specification only. It does not claim implementation, tests, CI, external review, pilot deployment, UN/OECD endorsement, legal compliance or benchmark superiority.
