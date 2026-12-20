# IPB-S17 — adaptive transboundary cooperation under physical, power and evidence stress

**Version:** 0.1.0  
**Date:** 20 December 2026  
**Status:** benchmark specification; proposed targets are not measured results  
**Tracking:** Mycelix #7118  
**First application:** synthetic shared-water basin, AquaFabric Africa research family

## 1. Objective

Test whether independently governed institutions can maintain legitimate, physically feasible and distributionally defensible cooperation over repeated resource shocks when they have unequal bargaining power, partial information, strategic incentives and different local constraints.

The benchmark is not trying to discover one universally optimal allocation. It is trying to identify the conditional operating envelope of alternative cooperation mechanisms: where each succeeds, who benefits, who bears risk, what assumptions it requires and where it fails.

The first scenario family is water because it connects a physical resource with clear conservation identities, household service floors, ecological requirements, established basin institutions and a mature body of allocation research. The benchmark architecture should eventually be portable to maritime pollution, energy interconnection, shared infrastructure and other cross-border public goods.

## 2. The research gap

Existing Luminous work already covers individual pieces:

- IPB-S4 (#6119) covers sovereignty-preserving inter-institution coordination, local acceptance, delegated scope, exit and remedy.
- IPB-S16 (#7054) covers strategic evidence production, endogenous observation, audit incentives, appeal and observability capture.
- CIV-ECON-009 (#5698) covers institutional feedback, lock-in and cycle-breaking.
- #6978/#6979 cover bounded external-relations profiles and synthetic composition traces.
- #7076/#7077, #7080 and #7085/#7086 cover legal-source interoperability, temporal handoff, source-use permissions, semantic loss and instrument-status evidence.
- #7101 covers federated transboundary water cooperation.
- Symtropy #3390 provides the broader socio-ecological simulation programme; #8278 provides basin-model qualification.
- Sol-Atlas #1048/#1049/#1056 provide nested conservation, basin source discovery and non-compensatory claim-ceiling composition.

The missing benchmark question is the repeated-mechanism interaction:

**Do local authority, resource constraints, bargaining, information acquisition, evidence contestation and remedies jointly produce durable cooperation across changing physical and institutional states?**

A locally valid treaty/source record, a physically conserving simulation and a valid local authorization can still compose into an unfair or unstable outcome. The benchmark tests those interactions without reimplementing the upstream owners.

## 3. Paradigm shifts

### 3.1 From static allocation to adaptive cooperation

An allocation is not a governance system. Test how rules adapt across normal conditions, drought, infrastructure failure, forecast disagreement, changing demand and recovery. Preserve the rule version and decision basis for each period.

### 3.2 From bargaining power as a fixed discount factor to an observable, stress-tested assumption

Power asymmetry may arise from upstream location, alternatives, storage, infrastructure control, financing, information access or the ability to exit. Represent these as explicit scenario variables. Do not assume one scalar captures power or legitimacy.

### 3.3 From information as a passive input to strategic evidence production

Actors choose what to measure, disclose, verify and contest. Monitoring providers may share common dependencies; an institution may lawfully withhold protected information; an audit regime may be gamed or may chill reporting. Test these mechanisms, not just the final allocation.

### 3.4 From consensus to contestable plural evidence

A multi-party agreement or replicated record is not proof that a physical claim is true, a legal instrument applies or every affected group consented. Preserve conflicting claims, independent source relationships, uncertainty and appeal.

### 3.5 From aggregate benefit to non-compensable floors and distributions

Do not let aggregate economic benefit compensate for a breached essential-service floor, environmental-flow floor, local mandate or due-process requirement. Report who receives water, who goes without, when shortages occur and who bears the externalities.

### 3.6 From one-off success to institutional memory and recoverability

Evaluate whether cooperation persists, adapts and recovers without creating permanent emergency powers, single-provider dependence, surveillance creep or irreversible authority transfer.

## 4. Benchmark design

### 4.1 Baseline ladder

Every comparison uses the same physical trajectories, initial conditions, actor set, resource budget, permitted information and evaluation horizon.

| Arm | Mechanism | Purpose |
|---|---|---|
| B0 | Local/non-cooperation baseline | Exposes the value and cost of no agreement |
| B1 | Static entitlement or fixed quota | Reference for existing rules where supplied |
| B2 | Classical allocation rules | Proportional, constrained equal awards/losses, bankruptcy-family rules, Shapley/nucleolus where assumptions hold |
| B3 | One-shot Nash/Rubinstein bargaining | Source-aligned single-negotiation reference |
| B3a | Stochastic/dynamic Rubinstein bargaining | Forecast-error, dynamic discount, negotiation-time and water-loss reference where its assumptions fit |
| B4 | Repeated-game or fixed-trigger reciprocity | Tests cooperation under repeated interaction |
| B5 | Centralized perfect-information constrained optimum | Diagnostic upper bound only; not a fair operational comparator |
| B6 | Adaptive polycentric compact | Local mandates, hard floors, state-contingent terms, scoped evidence exchange, monitoring, appeal, remedy and safe exit |

A baseline is marked NOT_COMPARABLE when its assumptions do not hold. Do not silently transform a multi-party basin into a two-party coalition or treat incompatible notions of rights as equivalent.

### 4.2 Disaggregate cooperation mechanisms instead of hiding them in one repeated-game arm

Treat B4 as a family of distinct, independently testable interventions. The initial intervention set is:

| Intervention | Mechanism change | Required stress tests |
|---|---|---|
| M0 | No additional cooperation mechanism; preserve the source game | Exact replay of the unmodified reference |
| M1 | Repetition / direct reciprocity | Stable roster, partner turnover, delayed response, defection and recovery |
| M2 | Reputation / indirect reciprocity | Stale or false reports, source dependence, identity discontinuity, correction and appeal |
| M3 | Voluntary third-party mediation | Delegation scope, non-delegation, revocation, mediator conflict/capture and mediator cost |
| M4 | Opt-in outcome-contingent contracting | Acceptance/refusal, transfer balance, escrow/default, missing evidence, dispute and enforcement failure |

Do not combine these interventions in the first comparison. Test each alone against M0 under identical underlying game, actor population, initial resource trajectory, information budget and evaluation horizon. Factorial combinations are a later phase after the isolated interventions have independent controls and counterexamples.

This is an infrastructure-design paradigm: alter interaction topology, information access, voluntary delegation and settlement rules rather than assuming that participants' preferences can or should be rewritten. A mechanism may improve average cooperation while worsening distribution, privacy, due process, local autonomy or exit; all remain separate result dimensions.


### 4.3 Matched experiment controls

Freeze before each run:

- scenario and hydrological model identities, versions and evidence classes;
- initial stocks, flows, control volumes, time steps and conservation tolerances;
- actors, local mandates, information sets, outside options and action sets;
- legal-source/obligation references and their valid-time/knowledge-time cutoffs;
- household and ecological floors;
- mechanism, bargaining order, fixed/dynamic discount assumptions, forecast-error model, transfers, time costs and water-loss costs;
- monitoring budget, source dependencies, disclosure permissions and audit policy;
- policy horizon, seeds, stopping rules, resource/compute budget and claim ceiling.

Use common random numbers for paired comparisons. Tune only on training scenarios. Hold out climate trajectories, basin topologies, actor compositions, information regimes and institutional profiles.

### 4.4 Scenario families

At minimum:

1. Normal hydrological regime and stable institutions.
2. Single-year drought with asymmetric storage and outside options.
3. Multi-year drought with recovery and replenishment.
4. Forecast disagreement, model-form uncertainty and stochastic inflow errors.
5. Upstream planned measure requiring notification/consultation under the supplied legal profile.
6. Infrastructure failure that reduces conveyance or treatment capacity.
7. Essential household-service floor at risk.
8. Environmental-flow floor competing with discretionary demand.
9. Pollution event with uncertain source attribution.
10. Strategic abstraction or selective reporting.
11. Sensor common-cause failure or duplicate corroboration.
12. Missing, delayed, stale or late-recorded evidence.
13. Negotiation-power shock (storage, finance, alternatives or infrastructure control changes).
14. Downstream coalition assumption fails or coalition membership changes.
15. Local mandate expiry, revocation or changed policy.
16. Contested interpretation, reservation or commencement state.
17. Audit-policy leakage or verifier capture.
18. Lawful data withholding and purpose-limited disclosure.
19. Participation failure, dissent suppression or consultation misrepresented as consent.
20. Emergency exception, expiry and return to ordinary rules.
21. Dispute, appeal, correction and remedy.
22. Partner exit with in-flight obligations.
23. Recovery, lock-in and concentration after repeated shocks.
24. Benign source switching, corrected evidence and non-violating physical variations.

The public casebook includes positive, negative, indeterminate, contested and not-comparable controls. Blind challenge cases must be held by an independent evaluator.

## 5. Metrics

Do not collapse results into a universal cooperation, legitimacy, trust, fairness or welfare score.

### Physical and service

- Control-volume balance residual and unexplained residual.
- Water available by spatial boundary and time interval.
- Delivered essential service by institution/community/cohort.
- Time and magnitude below each declared service floor.
- Environmental-flow deficit and duration.
- Conveyance/treatment capacity, storage depletion and recovery.

### Distribution

- Absolute and proportional unmet demand by actor and affected cohort.
- Worst-decile service and exposure.
- Between-group distribution descriptors and sensitivity to weighting assumptions.
- Upstream/downstream externalities and intergenerational resource effects.

### Mechanism

- Agreement formation and continuation rates.
- Bargaining rounds, delay and negotiation cost.
- Individual-rationality violations under the declared utility/outside-option model.
- Blocking-coalition or core-stability diagnostics only where the declared game form supports them.
- Regret, Pareto frontier and sensitivity to bargaining-power assumptions.
- Defection, free-riding and recovery after defection.

### Institutional and legal-process boundaries

- Unauthorized actions, transitive authority and delegation amplification.
- Local refusal/exit exercised and honoured.
- Scope/purpose violations and data-minimization failures.
- Applicable-law status remaining unknown/contested when inputs are missing.
- Appeal access, reversal, correction latency and time-to-remedy.
- Emergency exception expiry and in-flight reconciliation.

### Epistemic and operational

- False-safe and false-adverse rates.
- Source-dependency and independence misclassification.
- Missing-evidence detection, calibration and abstention.
- Historical as-known-at replay accuracy.
- Independent reviewer reconstruction rate/time.
- Monitoring, audit, negotiation and participant burden.
- Compute/runtime/storage cost and non-convergence.

## 6. Non-compensable invariants

- Physical conservation and model applicability are explicit; residuals are never silently forced to zero.
- Essential-service and ecological floors are supplied by competent domain owners and are hard gates for any candidate that claims to preserve them.
- Identity, recognition, role, mandate and legal authority are distinct.
- Each institution independently accepts or refuses actions within its own authority.
- No transitive authority, consent or trust.
- Source authentication is not source truth; source independence is not legal applicability; physical observations are not legal conclusions.
- Missing, stale, disputed, revoked, unsupported or not-run evidence never becomes PASS.
- A later-recorded correction cannot rewrite the historical as-known-at frontier.
- Dissent, appeal, remedy and safe exit are first-class outcomes.
- The benchmark authorizes no real allocation, sanction, treaty interpretation, external effect or deployment.

## 7. Qualification ladder

- **E0 — exact synthetic method evidence:** deterministic fixtures, hand-checkable conservation, finite-game oracle, exhaustive small-instance checks, mutation tests and exact replay.
- **E1 — model-conditional scenario evidence:** qualified basin model, calibrated/declared inputs, structural-model alternatives, uncertainty propagation, common random numbers and held-out scenario composition.
- **E2 — authorized historical/operational evidence:** immutable source snapshots, permission and licence checks, independent source review, selection/nonresponse accounting, preregistration and blind holdout.
- **E3 — prospective field evaluation:** explicit institution/community authorization, human-subjects and privacy review where applicable, independent adjudication, stop/withdrawal and remedy plan.

A higher evidence tier is not earned by adding more data or a larger model. It requires the relevant source, authority, measurement, model, outcome and review gates.

## 8. Prospective acceptance targets

These are qualification targets, not achieved results:

- 100% exact oracle agreement for supported finite E0 cases.
- Zero critical rights-floor, ecological-floor, mandate, authority-transitivity or historical-replay violations in the frozen conformance corpus.
- Zero critical false-safe promotions in at least 3,000 independently adjudicated high-severity negative/indeterminate cases before any consequential assurance claim; publish sample dependence assumptions and confidence intervals.
- Positive controls remain admissible; reject-everything does not pass.
- 100% explicit terminal disposition for unknown, stale, disputed, unsupported, not-run, timeout and non-converged inputs.
- No SOTA superiority claim from synthetic results. Use paired effect distributions, uncertainty intervals and held-out worlds against the strongest assumption-compatible baseline.
- No single aggregate score can compensate for rights, service, ecological, authority, privacy or due-process failure.

## 9. Cross-owner implementation map

| Layer | Canonical owner(s) | IPB-S17 role |
|---|---|---|
| Institutional authority, identity, federation, disputes and remedy | Mycelix | Bind references and preserve local authority |
| Legal source, temporal status and obligation semantics | Mycelix legal/obligation owners | Supply jurisdiction- and time-bound profiles |
| Rights and environmental-flow evidence | Mycelix Water | Supply owner-qualified floor and mandate references |
| Physical stock/flow accounting and hydrological qualification | Symtropy | Supply qualified model/run receipts |
| Spatial source applicability and nested conservation | Sol-Atlas | Supply spatial/scale references and claim-ceiling gates |
| Bounded decision support and value-of-information | Symthaea / Sol-Atlas | Produce options, uncertainty and abstention; no authority |

Use exact owner-native identifiers and versions in future executable adapters. This v0.1 profile does not create replacement types or claim that referenced draft PRs are merged or deployed.

## 10. Stop conditions

Stop or downgrade the claim when:
- source coverage, permissions or currentness are unresolved;
- legal applicability or local authority is unverified;
- the basin model is outside its qualified operating envelope;
- conservation residuals exceed measurement-derived tolerances;
- household or ecological floor data are incomplete;
- strategic-information or common-cause assumptions are unmodelled;
- participant consent, data sovereignty, appeal or remedy is absent;
- the only apparent performance gain comes from a changed denominator, excluded cohort, hidden transfer or unsupported evidence promotion.

IPB-S17 is a research benchmark. It is not a global allocation method or a legal compliance certificate.
