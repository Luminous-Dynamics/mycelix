# IPB-S16 — Strategic Evidence Production and Observability Capture

**Status:** research benchmark specification, v0.1  
**Parent:** LISE / Institutional Performance Benchmark  
**Tracking:** Mycelix #7054  
**Evidence status:** public synthetic known-answer corpus; no field validation or SOTA result is claimed.

## 1. Purpose

IPB-S16 tests whether an institutional decision remains defensible when participants can strategically choose not only what to do, but also what to measure, what information to acquire, what to disclose, and which evidence channels to influence.

The unit of evaluation is a frozen institutional decision episode. It binds the applicable obligation and policy, actor roles and authority, physical/service boundary, incentive mechanism, information available to each actor, candidate measurements, evidence lineage, inspection policy, adjudication/appeal process, decision cutoff, and evaluator-owned expected disposition.

This is a composition layer. It does not introduce a second game solver, evidence ledger, authority service, identity system, water model, audit planner, or governance lifecycle.

## 2. Research hypothesis

Evidence production is endogenous to institutional incentives. An actor may defer a physical action while optimizing a KPI; decline to acquire information because discovery or disclosure is costly; selectively sample low-risk sites; delay unfavorable evidence; influence a verifier or source custodian; or adapt to a public audit policy.

A decision-grade system must distinguish four questions:

1. **Outcome integrity:** did the underlying service or physical state satisfy its declared floor?
2. **Information integrity:** was relevant information acquired, retained and disclosed without strategic suppression?
3. **Evidence integrity:** are observations admissible, complete, temporally available and sufficiently independent for the proposition claimed?
4. **Procedural integrity:** were authority, adjudication, appeal, privacy and remedy requirements respected?

A positive result on one dimension cannot compensate for failure on another.

## 3. Scope

In scope: strategic action/reporting choices; private or selectively acquired measurements; provider, verifier, data-custodian and adjudicator roles; independent/shared-dependency/duplicated/delayed/missing/contradictory evidence; precommitted randomized or risk-based inspection; appeal, correction, remedy and anti-retaliation safeguards; matched mechanism arms; and explicit indeterminate/abstain outcomes.

Out of scope: a new equilibrium, Bayesian-game, Markov-game or mechanism-design solver; a new generic evidence/event ledger; replacement of owner-native source, authority, identity, water, resource or governance schemas; automatic penalties, resource dispatch, public disclosure or field inspection; legal, legitimacy, causal-impact or production-safety certification; and any universal institutional/welfare score.

## 4. Frozen episode contract

Each episode binds:
- episode ID/version, domain, scenario family and evidence lane;
- institution/capability, decision, obligation and jurisdiction-profile references;
- actor roles, permitted actions, authority references and declared conflicts;
- population/service boundary, units, denominator, geography and horizon;
- physical-state/model reference, hard service floors and rights constraints;
- mechanism version, reward/penalty rules, transfer boundary and outside-option assumptions;
- information available to each actor, private signals, measurement/acquisition options and disclosure rules;
- evidence IDs/kinds/sources/failure domains, observation time, availability time, valid time and coverage;
- inspection policy, budget, randomization-policy reference and which policy details each actor knows;
- adjudication, appeal, privacy, remedy and anti-retaliation rules;
- decision cutoff, candidate-visible inputs, evaluator-only oracle, comparator, resource budget and exact run identity.

Public reference fixtures may expose their oracle. Confirmatory tests must use evaluator-controlled scenario truth and challenge custody under #6031. Candidates must not receive hidden state, future observations, audit draws, sealed labels or evaluator implementation details.

## 5. Matched mechanism arms

Where meaningful, compare:
- B0 KPI/self-report contract;
- B1 verified capability or maintenance funding;
- B2 reporting/disclosure incentive;
- B3 independent observation;
- B4 precommitted randomized inspection, where a legitimate authority sets a minimum coverage rule but the evaluated provider does not see the draw in advance;
- B5 outcome-conditioned settlement requiring qualified evidence, adjudication and applicable appeal/remedy state;
- B6 combined factorial to expose interactions.

Do not presume that more disclosure, more inspection or stronger penalties always improve the overall outcome. Measure operational benefit, information integrity, privacy, wrongful holds, appeal burden and lifecycle cost separately.

## 6. Scenario families

**Adversarial:** provider self-report mislabeled independent; provider acknowledgment substituted for physical effect; mirrored reports counted as independent; shared operator/lab/cloud/source dependency hidden behind multiple observer names; selective sampling or denominator manipulation; strategic non-acquisition; delayed/censored/stale/selected disclosure; audit schedule or seed leakage; verifier/custodian/adjudicator conflict; post-cutoff evidence used in historical replay; final adverse settlement before appeal; retaliation or chilling; KPI improvement despite service/rights-floor breach; short-run improvement causing maintenance debt/dependency; and observation-model shift.

**Benign controls:** legitimate time-scoped source switching; lawful privacy withholding; corrected observations that do not rewrite historical knowledge; authorized/versioned denominator change; valid appeal correcting an erroneous finding; harmless row order or duplicate delivery under stable identity semantics.

**Indeterminate controls:** no admissible independent measurement; unknown authority to acquire sensitive evidence; unidentified physical state; or held-out model shift invalidating the measurement model.

Unresolved uncertainty must not be coerced into pass or fail. Test abstention and decision-conditioned evidence acquisition.

## 7. Result vocabulary and scorecard

Use typed dispositions: SUPPORTED, CONTRADICTED, CONTESTED, INDETERMINATE, ABSTAIN, OUT_OF_SCOPE, INVALID_TRACE, TIMEOUT and NON_CONVERGED.

Report separately: service outcome and duration below each floor; KPI/reporting gap; information-acquisition effort and observation coverage; source independence/common-cause exposure/evidence completeness; false-safe, missed-harm, false-adverse and wrongful-hold rates; appeal access/time-to-remedy/reversal/unresolved challenges; privacy leakage and retaliation; audit/administration/participant burden; population/geography/cohort distribution; uncertainty, missingness, abstention, shift and non-convergence.

Rights, safety, privacy, authority, due process and service floors are non-compensatory. Do not collapse them into weighted utility.

## 8. Baselines and SOTA protocol

Compare only on the same frozen episode, physical world, actor information, authority envelope, action set, audit budget, lifecycle resource budget, observation opportunities and horizon.

Comparator families: current operator/verifier practice; static KPI/self-report; rules-only validators; random and risk-based inspection; greedy information gain and one-step EVSI; owner-native acquisition #6252 and evidence recovery #6887; owner-native game/mechanism analysis #6813/#6820 on supported game forms; human domain review under a matched budget; robust constrained Markov-game/dynamic mechanism-design methods only when game form and information assumptions are comparable; and composed LISE/FSRE with preregistered ablations.

Do not claim to beat Gambit, OpenSpiel or dynamic mechanism-design literature by comparing different game forms. Reuse owner-native solvers and compare their outputs and composition properties.

Ablate strategic information acquisition, source-dependency evidence, independent observation, audit precommitment, privacy protection, appeal/remedy, temporal reconstruction, hard service/rights floors and independent evaluator.

## 9. Proposed qualification gates

Targets, not achieved results:
- 100% agreement with an independent exhaustive oracle on supported finite E0 episodes;
- zero missing/invalid payoff profiles silently defaulted to zero;
- zero provider acknowledgements, mirrors or shared-source records promoted to independent physical observation;
- zero blocked/unknown/rights-ineligible acquisitions selected;
- zero future/post-cutoff evidence in historical as-known-at replay;
- zero final adverse settlement before required adjudication/appeal conditions;
- one explicit terminal disposition for every scheduled episode;
- false-safe and wrongful-hold rates reported separately; flag-all is not success;
- matched-baseline effect sizes and uncertainty intervals by domain/family;
- rights, safety, privacy, authority and service floors remain non-compensatory.

For zero observed failures, report sample size, dependence assumptions and confidence interval. Finite zero counts do not establish universal safety.

## 10. Evidence lanes

- **E0 exact finite world:** complete generated state, exact payoffs, exhaustive oracle, known answers, metamorphic/mutation tests.
- **E1 model-conditional:** explicit dynamic/physical model, calibration sources, model-form uncertainty, held-out scenarios and independent recomputation. Results remain model-conditional.
- **E2 authorized operational evidence:** lawful source access, independent source/identity review, prospectively frozen measurement plan, nonresponse/selection accounting, field evidence, human challenge and remedy.

E0/E1 success does not establish field impact, lawfulness, institutional legitimacy or real-world causal effect.

## 11. Existing owner composition

| Concern | Owner | S16 consumes; it does not replace |
|---|---|---|
| LISE/IPB and institutional assurance | #6108 / #6113 | Scenario composition and acceptance |
| Integrated decision integrity | #6207 | Frozen episode lifecycle, oracle and claims matrix |
| Finite game/mechanism properties | #6813 / #6820; Symtropy #4038 | Property-specific results and unsupported states |
| Decision-conditioned acquisition | #6252 | Admissible inspection/acquisition plans and abstention |
| Minimum independent evidence recovery | #6887 | Recovery after source/failure-domain loss |
| External-effect evidence provenance | #6140 | Evidence kinds, lineage, dependency and temporal coverage |
| Evaluator/outcome separation | #4835 / #6357 | Candidate/oracle separation and terminal outcome |
| Bitemporal/contested evidence | #6069 / #3126 | As-known-at replay, correction and uncertainty |
| Institutional feedback | #5698 | Lock-in, dependency, concentration and delayed effects |
| Water semantics | #7018, #7021, #7026, #7037, #7050, #7052, #7053; Symtropy #3319 | Domain measurements, units and denominators |
| Challenge custody | #6031 | Sealed confirmatory cases |
| Watersearch endpoint snapshot replay | #7063 (child of #6270; pilot gate #6143) | Byte-pin per endpoint/view and independently replay derived reported-status history |

Every imported artifact retains its owner, exact revision, evidence class and claim ceiling. S16 creates no second ledger, authority graph, source-use graph, water schema, measurement planner, simulator or game solver.

## 11A. Formal mechanism-evidence composition

S16 consumes only exact owner-native references for game definitions, validation reports, pure-equilibrium analyses and property-specific mechanism results. A valid complete finite payoff table is a preflight condition, not a mechanism certificate. A pure-strategy Nash equilibrium does not establish budget balance, individual rationality, DSIC/BIC, Sybil resistance, coalition resistance, fairness, legitimacy or legal enforceability.

As of 18 December 2026, Mycelix PR #6814's additive finite-game validator and pure-strategy Nash modules have passed dedicated exact-head formatting, isolated dependency resolution, 31 Rust tests and strict Clippy on commit `5fac693f3c91ef7f1f46c1abfa93e7fa8ca7b2a8` (workflow #50195042254). The exact-head receipt is uploaded as artifact 17181198905. This is scoped to the isolated exact-source harness, not the full SDK/Holochain workspace or production governance integration. Gambit/OpenSpiel comparisons remain NOT_RUN. The legacy `EquilibriumFinder`, `IncentiveAnalyzer` and `validate_mechanism` APIs remain unchanged and are outside the admissible certificate path. #6820 still defines BB/IR property evidence at issue level; no qualified S16 BB/IR result is consumed.

Until the relevant owner implementation and exact-head evidence exist, S16 records each property as `NOT_QUALIFIED`, `UNDETERMINED` or `UNSUPPORTED`, never as a passing boolean or scalar score.

See the [formal composition bridge](IPB_S16_FORMAL_COMPOSITION_BRIDGE_V0_1.md) and [machine-readable owner handoff manifest](IPB_S16_OWNER_HANDOFF_MANIFEST_V0_1.json).

## 11B. Owner-native composition references

The episode schema supports an optional `composition_refs` object. Each logical slot is a reference to an owner-native artifact, not a copied second authority or evidence store. Slots include decision episode, game definition, game validation, pure-equilibrium analysis, authority, acquisition plan, as-known-at reconstruction, challenge custody, outcome, mechanism-property reports and evidence-provenance reports.

Each reference must be one of:
- `PRESENT`: owner, artifact URI, exact revision, SHA-256 content digest, evidence class, disposition and claim ceiling are all required;
- `MISSING`, `NOT_RUN`, `UNSUPPORTED`, `INDETERMINATE` or `NOT_APPLICABLE`: owner and a reason are required.

A digest proves byte identity only. It does not prove publisher identity, source truth, authority, independence, completeness or adequacy. A `PRESENT` reference does not promote the referenced result beyond its own disposition or claim ceiling. Confirmatory E0/E1/E2 episodes must populate each required owner slot or record an explicit non-present state; public smoke fixtures may omit this optional block.

## 12. First increment and limits

The first implementation is a public synthetic case index and semantic conformance validator. It does not execute strategic games, estimate causal effects, authenticate source owners, adjudicate real disputes or authorize operations. The public v0.1 corpus is suitable for schema/semantic smoke tests only. A later sealed set must be independently authored, adjudicated and held under #6031.
