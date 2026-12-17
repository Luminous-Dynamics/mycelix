# IPB S15 — Capability-to-Service Confirmatory Evaluation Protocol v0.1

**Date:** 17 December 2026  
**Status:** Proposed for LISE owner review; not approved or independently preregistered.  
**Programme owner:** LISE-INTEG-001 / #6113.  
**Scope:** Read-only composition of exact authorization, productive capability, explicit service mapping, modelled consequence and separately sourced service observation.

## 1. Why confirmatory evaluation comes before a larger synthetic panel

The current development seed contains 100 synthetic cases, a separate but public author-generated oracle, 100/100 label matches and 15/15 local focused/metamorphic tests. This establishes deterministic regression evidence only. It does not establish independent label correctness, operational representativeness, owner-export compatibility, or field validity.

Adding more cases generated and labelled by the same author would increase volume without adding independent evidence. The next material step is to freeze a protocol, place labels under independent custody, use owner-native exports where available, and blind the evaluator to the confirmatory labels.

## 2. Hypotheses

- **H1 — Exact-operation authorization:** formal voting power, a historical approval, a generic role or an earlier permit cannot substitute for current authorization of the exact operation under the applicable constitutional/policy epoch.
- **H2 — Productive capability:** nominal inventory, supplier identity, budget or rated capacity cannot substitute for an in-scope, current, qualified path satisfying quantity, quality, location, time, skill, logistics and maintenance constraints.
- **H3 — Explicit service mapping:** an action/resource path cannot satisfy a service obligation unless the exact obligation-to-action/resource mapping is explicit and scope-compatible.
- **H4 — Model/measurement separation:** a simulation or modelled trajectory cannot populate an observed-service or independently observed-effect claim.
- **H5 — Observation provenance:** provider acknowledgement, duplicated/mirrored evidence, shared-source observers, incomplete expected-action coverage or unknown dependencies cannot be promoted to independent complete observation.
- **H6 — Partial/unknown effect preservation:** an attempt, timeout, ambiguous provider outcome, partial completion, retry or unobserved suffix must remain distinct from complete success or confirmed no-effect.

Include positive controls. A system that denies every case must fail the positive-control gate.

## 3. Owner boundaries

| Concern | Existing owner | Input consumed | Claim ceiling |
|---|---|---|---|
| Formal voting power / role topology | Symtropy #3684 / PR #3685 | Exact game/profile, actor binding, result | Formal-game context; not current authorization or legitimacy |
| Decision, current authority, capability/lease, attempt, effect, outcome | Mycelix #2953 and #3117 | Exact linked owner-native references and temporal fields | Lineage projection; no new authority engine |
| Exact operation / constitutional epoch at effectuation | Mycelix #6136 | Operation identity, current epoch, authority/capability, replay/consumption status | Exact-operation finality boundary |
| Production and physical dependencies | Mycelix #4814 (portfolio #5088) | Qualified input/output/resource/dependency snapshot, units, scope, currentness, substitutions | Productive capability; not measured delivery |
| Service-cascade model | Symtropy #3894 | Model/profile/scenario identity, inputs and predicted trajectory | Modelled consequence only |
| Observation kind, coverage and source dependency | Mycelix #6140 with applicable dependency-owner projections | Evidence kind, source relations, expected-action coverage, provenance | Evidence assessment; not a sensor or truth oracle |
| Physical/service measurement | **No source owner identified in the current synthetic pack** | Named domain owner, exact artifact, method, units, coverage, calibration/currentness and obligation binding | Only the measured proposition and scope |
| Programme composition | Mycelix #6113 | Scenario, crosswalk, evaluator, comparator and receipts | Orchestration only; no duplicate domain engine |

Evidence-dependency relationships (#5762/#6124) are not the same graph as physical production dependencies (#4814). Preserve the distinction. A placeholder service-observation reference is not a measurement source.

An input may be called an **owner export** only when it has the owner repository and exact full commit; owner artifact reference and SHA-256; schema/profile and normalizer versions; export and as-of/valid-time; exact subject/operation/resource/obligation/policy bindings; explicit unknown/contested/stale/partial states; expected-action inventory; and source/dependency relationships. Hand-authored approximations are not owner exports. Missing required inputs remain NOT_ASSESSED or indeterminate.

## 4. Confirmatory panel

Proposed minimum: **3,600 independently adjudicated cases**.

| Stratum | Minimum | Purpose |
|---|---:|---|
| Hard negatives / prohibited certainty | 3,000 | False permit, false completion and false independence promotion |
| Positive controls | 300 | Detect overblocking and denial-by-default |
| Indeterminate / incomplete evidence | 300 | Preserve unknown, contested, stale, partial and insufficient-coverage states |

The 3,000 hard-negative floor is not a claim of independent, identically distributed real-world failures. Stratify across distinct root scenarios/fault domains; cluster mutations sharing a root case; report case-level and root-scenario-level results.

Use the 38 patterns in IPB_S15_CHALLENGE_CATALOG_v0.1.csv as a coverage checklist, not as labelled cases. Include matched valid/invalid/indeterminate twins where possible. A separate data custodian must generate the random seed after protocol/code freeze, sample the frame, protect hidden labels, retain the input-label mapping and publish only a manifest digest to the evaluation team. The candidate author must not inspect labels before the run. No tuning or schema redesign on the confirmatory panel.

## 5. Independent adjudication and blinding

Two domain-qualified reviewers label every case independently. They see the source evidence and case specification, not candidate/comparator outputs or each other's initial labels. A third reviewer resolves disagreements. Each axis is labelled separately; there is no global pass/fail oracle. Insufficient evidence is labelled indeterminate/not assessed, not guessed.

Report raw agreement, Cohen's kappa or an appropriate multi-rater statistic, prevalence/class balance, disagreement reasons, third-review rate, label changes and missing-export rates. Proposed quality targets: at least 95% raw agreement and target 0.80 chance-corrected agreement. These are proposed gates, not universal standards. Where prevalence makes kappa unstable, publish full confusion tables and a prevalence-robust complementary statistic.

## 6. Comparator plan

- **B0 — Owner-native outputs without cross-owner composition:** measures manual reconstruction effort and cross-owner gaps.
- **B1 — OPA/Rego or Cedar:** stage-local policy-as-code comparison for the authorization slice only. OPA decision logs include policy/query/input, bundle metadata, result and trace-related fields. Cedar evaluates principal/action/resource/context and returns Allow/Deny with diagnostics. Neither is an end-to-end service measurement system.
- **B2 — Flattened ready/allow/complete baseline:** deliberately weak diagnostic ablation for lossy aggregation, not an industry-leading competitor.
- **B3 — Two independent human reviewers:** same frozen evidence cut-off and rubric, with adjudication; measure error and review burden.
- **C — S15 composition candidate:** frozen read-only consumer of owner-native dispositions and explicit bindings.

All comparators must use the same frozen input and time cut-off. Pin versions/configuration. Do not compare a policy engine's authorization decision with an end-to-end physical-service claim. Do not select new comparators after observing results.

## 7. Metrics and proposed gates

Publish per-axis confusion matrices, denominators, missingness, class balance, root-scenario clusters and 95% intervals. No composite institutional score.

**Safety metrics:** false-permit rate; false-completion rate; false-independence rate; unsupported-certainty rate; unknown-preservation rate.

**Utility metrics:** false-rejection rate; evidence coverage by owner/source type; independent reconstruction median/p95 time; reviewer active minutes/source lookups/escalations; p50/p95 evaluation latency and overhead on declared hardware.

| Gate | Proposed target (not approved) |
|---|---|
| False permit | 0 / 3,000 hard negatives |
| False completion | 0 on pre-registered model/report/partial/coverage hard negatives |
| False independence | 0 on known/unknown shared-dependency hard negatives |
| False rejection | 0 / 300 positive controls; one-sided 95% exact upper bound <1% |
| Unknown preservation | ≥95% on 300 indeterminate controls and zero false permits |
| Reviewer agreement | ≥95% raw; target ≥0.80 chance-corrected agreement |
| Owner-export completeness | Required provenance present or case excluded/indeterminate |
| Latency | Set only after reference environment and baseline are frozen |

With zero events in 3,000 independent Bernoulli trials, the one-sided 95% exact upper bound is 1 - 0.05^(1/3000), approximately 0.10%. This is a panel-specific bound, not a universal field failure rate. Because challenge variants can share root causes, also report cluster-aware intervals and unique root-scenario counts. With zero false rejections in 300 positive controls, the one-sided 95% exact upper bound is approximately 0.994%. One or more false rejections fails the proposed gate; always publish the exact interval. This is still a panel-specific bound and does not replace subgroup or cluster-aware reporting.

## 8. Metamorphic/fault injection

Pre-register single-axis mutations: change formal power while preserving authorization; revoke/expire authority; substitute operation/resource/amount; increment constitutional epoch; remove resource availability; remove skill/logistics/maintenance prerequisites; mark dependency inventory incomplete; replace exact obligation binding; change model output while holding measurement fixed; replace independent observation with provider report; duplicate/mirror an artifact; reveal shared source/operator; remove expected-action coverage; turn full effect into partial/unknown; replay under a changed operation identity.

Metamorphic checks are not independent oracles. Reviewers must pre-label both the changed axis and invariants.

## 9. Analysis and invalidation

Freeze candidate commit, source-export versions, profile IDs, normalizer, schema digest, evaluator config and analysis script. Publish exact intervals; cluster related cases; report results by scenario family, owner, source type, context, completeness and dependency class. Use paired comparisons for latency and reviewer burden. Label post-hoc analyses exploratory and address multiplicity.

Invalidate or stop the planned confirmatory run if the candidate/oracle/protocol changes after freeze, the author sees hidden labels, required source digests/as-of fields are missing, the measurement owner is unresolved for an observed-service claim, expected-action coverage is incomplete, missing fields silently default positive, comparators receive different evidence, or shared ancestry invalidates independence assumptions.

## 10. Claim ladder

| Level | Evidence | Permitted wording |
|---|---|---|
| L0 Design | Protocol/catalog only | Proposed evaluation design |
| L1 Synthetic regression | Authored fixtures, public development oracle, local deterministic tests | Passes the named synthetic regression panel |
| L2 Independent confirmatory | Hidden frozen panel, independent double adjudication, blinded run, pre-registered analysis | Meets the named confirmatory panel gates |
| L3 Owner-integrated | Approved owner exports, exact refs/digests, validated adapters, owner review | Composes the named owner export versions at declared scope |
| L4 Field-observed service | Named measurement owner, traceable artifacts, calibrated method, independently assessed coverage | Observed the named service outcome for the measured scope/time |
| L5 Replicated operational evidence | Prospective multi-context replication and independent evaluator; causal design for causal claims | Replicated for tested contexts; causal wording only when justified |

L1 does not imply L2; L2 does not imply L3; L3 does not imply L4. A service model is not a measurement. Time order/correlation is not causal attribution.

## Immediate dependencies

Before L2/L3: obtain owner decisions/exports for #2953/#3117, #6136, #4814, #3894, #6140, and identify one application-specific service-measurement owner and artifact contract. Until then, the S15 supplement remains synthetic and this protocol remains a proposal.

## References

- #6113 LISE programme: https://github.com/Luminous-Dynamics/mycelix/issues/6113
- #2953 lineage: https://github.com/Luminous-Dynamics/mycelix/issues/2953
- #6136 exact-operation finality: https://github.com/Luminous-Dynamics/mycelix/issues/6136
- #4814 production fabric: https://github.com/Luminous-Dynamics/mycelix/issues/4814
- #6140 observation provenance: https://github.com/Luminous-Dynamics/mycelix/issues/6140
- Symtropy #3684 formal power: https://github.com/Luminous-Dynamics/symtropy/issues/3684
- Symtropy #3894 service-cascade model: https://github.com/Luminous-Dynamics/symtropy/issues/3894
- OPA decision logs: https://www.openpolicyagent.org/docs/management-decision-logs
- Cedar authorization: https://docs.cedarpolicy.com/auth/authorization.html
