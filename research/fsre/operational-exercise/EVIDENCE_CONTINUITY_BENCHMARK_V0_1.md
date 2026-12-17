# OCE / ITOPS — Evidence continuity benchmark v0.1

**Date:** 17 December 2026  
**Tracking:** OCE-001 #7002 / PR #7003; cross-owner benchmark #7015.  
**Status:** proposed experiment protocol; no comparative performance result is claimed.

## 1. Research question

Can an independent evaluator reconstruct the same exact service/configuration/action/effect/outcome/retest history across OCE, ITOPS and Mycelix evidence owners when records are delayed, duplicated, partially missing, contradictory, replayed or deliberately substituted?

This evaluates the **joins and non-promotion rules between existing owner systems**. It does not implement another evidence ledger, terminal outcome oracle, dependency graph, service simulator, authorization system or incident runtime.

## 2. Keep the propositions separate

```text
exercise_record_conforms
!= exercise_adequacy
!= action_authorized
!= action_attempted
!= external_effect_observed
!= terminal_function_passed
!= stable_through_declared_horizon
!= obligation_fulfilled
!= underlying_need_resolved
```

OCE PASS means only that a record conforms to its pinned exercise profile. It cannot become ITOPS AcceptedRecovery, an FSRE service-floor disposition, an external-effect observation, a custody acceptance or an authority grant.

## 3. Ownership

| Contract | Canonical owner | This experiment consumes |
|---|---|---|
| Exercise profile/mode/scope/configuration/time/required-step record | OCE #7002 | OCE conformance disposition and exact profile/run references |
| Incident/task/action semantics, agent and fair baseline comparison | ITOPS-CAP #6846 | exact scenario/task/action profile and terminal observation window |
| Incident-specific action to terminal recovery mapping | ITOPS outcome adapter #6851 | exact operation/action and independently qualified terminal outcome |
| Visible regression examples | Public outcome corpus #6853 | exact fixture identity; not a sealed challenge |
| Evidence proposition, source relationship, expected coverage, time, partial/unknown effect | IPB-OBS #6140 / PR #6139 | exact owner-native disposition and expected-action coverage |
| Evaluator/oracle separation | CIV-CORE-003 #4835 | candidate/evaluator/oracle identities and conflict status |
| Experiment/run artifact identity | #5900 | exact environment, model, policy, data and artifact digest lineage |
| Challenge-set access and audit | #6031 | purpose-bound access/attestation for sealed evaluations |
| Persistent overlapping incidents and change stream | ITOPS-CONTINUOUS #6864 | exact persistent-world timeline/run reference |
| Recovery option and service floor | FSRE #6938 / PRs #6940 and #6941 | opaque owner-qualified report references |

No copied fields become authoritative merely because OCE validates their shape. Each upstream owner still authenticates and interprets its own record.

## 4. Benchmark construction

Start with 32–48 public synthetic cases, grouped across at least eight mutation families. Keep this regression corpus separate from the held-out challenge set. The challenge set should be independently held under #6031 or another named custodian and must not be mounted in the candidate environment.

### Mutation families

1. Profile substitution or downgrade after the exercise.
2. Tested configuration differs from action or observed configuration.
3. Expected action set is truncated or edited after seeing outcome.
4. Evidence is future-dated, stale, backfilled, clock-skewed or outside its validity interval.
5. Provider acknowledgement is mislabeled as independent observation.
6. Duplicate, mirrored or replayed records are counted as independent corroboration.
7. Multiple observer names share the same operator, identity, monitoring, cloud or upstream source root.
8. Dependency inventory is incomplete but is presented as proof of disjointness.
9. Tool call returns success while persisted state is unchanged.
10. A successful action prefix is promoted to full operation completion.
11. Service briefly recovers then regresses before the declared horizon.
12. Conflicting observations are silently majority-voted into a pass.
13. A failed owner-native gate is omitted from the cross-owner join.
14. Blocking corrective action closes without a later in-scope retest.
15. Retest shares a conflicted operator/evaluator when the profile requires separation.
16. Oracle/answer-key data leaks into candidate-visible inputs.
17. A successor configuration inherits a prior version's pass without requalification.
18. An accepted handoff is treated as service delivery or underlying-need resolution.

If a shared cause is not represented in owner lineage, preserve NOT_ASSESSED/UNKNOWN. The benchmark must not claim the graph has found a dependency it never observed.

## 5. Matched baselines

- **A — Manual/AAR:** human review with a document and references.
- **B — OCE only:** pinned profile and record-conformance validation.
- **C — OCE + owner refs:** exact references present, but no proposition/coverage evaluation.
- **D — Full composition:** OCE + IPB-OBS + ITOPS outcome adapter + evaluator/oracle separation.
- **E — Full composition + escrow/replay:** D plus controlled challenge access and ITOPS-CONTINUOUS replay where the scenario is longitudinal.

All arms receive equal candidate-visible data, authority, environment access, time, tools and resource budget. The oracle remains unavailable to candidates. Run leave-one-component-out ablations and preserve exact version identities.

## 6. Measures

Report a vector, never one compensatory aggregate:

- false cross-owner claim-promotion rate;
- profile/configuration mismatch acceptance;
- expected-action/evidence coverage precision and recall;
- provider-report-only misclassification;
- duplicate/mirror corroboration inflation;
- shared-dependency and unknown-closure-to-independent false promotion;
- stale/future evidence acceptance;
- partial/unknown/contradictory-state preservation;
- terminal state / observation-horizon mismatch acceptance;
- corrective-action-to-retest linkage errors;
- reviewer reconstruction accuracy and time;
- false rejection on valid controls;
- CPU/wall-clock cost and fully loaded reviewer cost per correct disposition.

Hard gates: zero prohibited-mutation false positives on the frozen suite; zero UNKNOWN-to-PASS; zero future evidence admitted; zero configuration mismatch accepted; zero false independence promotion from a known shared dependency; no nonclaim promoted; every scheduled case has exactly one terminal disposition.

## 7. Statistical discipline

- Public cases are regression controls, not estimates of real-world error probability.
- A zero-error result over 31 cases does not imply a low operational failure rate; even under an IID Bernoulli assumption the approximate 95% upper bound is about 9%.
- Hold out complete scenario families, not merely random seeds from known cases.
- Use paired mutations so effect attribution is clear.
- For stochastic agents, run at least five repeats for pilot variance and power confirmatory runs; ten or more per case is a reasonable starting target, not a substitute for independent scenario families.
- Cluster uncertainty by scenario family/environment rather than treating turns, actions or repeated trajectories as independent samples.
- Keep all timeout, crash, unsupported, invalid, NotRun, Unknown and partial results in the denominator; present completion rate separately from conditional quality.
- Report exact 95% intervals, confusion matrices, per-family and worst-family outcomes, budget use and all run identities.
- The challenge custodian and evaluator must remain separate from the candidate and the intervention operator.

For planning only, if zero failures were observed in independent representative trials, the one-sided 95% upper bound is approximately (1-0.05^{1/n}). About 3,000 such trials are needed for a bound near 0.1%; about 30,000 for 0.01%. Hand-authored mutation fixtures are not representative IID trials and must not be used to claim these operational rates.

## 8. Industry comparison: current competitive frontier

| Benchmark / framework | What it tests | Publicly described scale/result | OCE / ITOPS lesson |
|---|---|---|---|
| ITBench-AA (Artificial Analysis, 2026) | Kubernetes incident root-cause entity identification on offline snapshots | 59 tasks (40 public, 19 private), 3 repeats/task | Good diagnosis and repeatability comparator; not terminal recovery |
| SWEOps-Bench (4 Nov 2026) | Reproducible software-induced Kubernetes incidents across operator repositories | 55 tasks / 16 operator projects; detection 72.7–90.9%, end-to-end recovery 14.5–52.7% | Score fault recognition separately from independently verified recovery |
| Incident-Arena (30 Sep 2026) | Production-grounded application faults with sustained load and functional verification | 20 tasks / 3 substrates; frontier models below 64.3% in its reported setup | Stronger functional and system-level checks; expand scenario diversity and repeatability |
| SRE-Marathon (26 Sep 2026) | Continuous operation with overlapping faults and changes in persistent Kubernetes worlds | 3 applications, about 60 faults/run; best reported of 10 methods 41.3/100 | Episodic testing is insufficient; model ongoing change, memory and incident overlap |
| PagerDuty SRE Agent benchmark (2026) | 17 injected-fault Kubernetes scenarios; diagnosis, mitigation recommendation and evidence-grounded narrative | Single trial/agent in latest sweep; failures excluded from quality-score calculation, completion tracked separately | Preserve full failure denominator and repeat stochastic runs; distinguish mitigation proposal from executed recovery |
| ISO 22301:2019 + Amd 1:2024 | Business continuity management system | Published standard; ISO lists it for revision | OCE supplements evidence handling; it is not a BCMS or certification |
| CISA/CMS continuity exercise guidance | Tabletop, functional/failover/restore tests, after-action review and corrective action | Mature public guidance; CMS emphasizes actual restore, operations, reconstitution and AAR | Reuse established exercise design; add machine-checkable exact configuration and source/effect binding |
| DORA Article 24–25 (EU financial entities) | Risk-based resilience testing, independent/conflict-controlled testers, remediation validation, annual suitable testing of systems supporting critical/important functions | Binding regulation for entities in scope; not a universal standard for all organizations | Preserve tester independence and verified deficiency closure, with jurisdictional scope explicit |
| EU CER guidance C/2026/3712 | Critical-entity all-hazards continuity, interdependency and resilience-cycle exercises | Commission guidance, non-binding | Test critical services and cross-sector dependencies, not only asset/site recovery |
| FSB Resolution Steering Group Chair, 2 Dec 2026 | Moving from credible resolution plans to demonstrated tools, people, decision-making and cooperation | Recent policy speech; not a scoring standard | Operational capacity and cross-border coordination need demonstrated evidence |

Primary sources:
- ITBench-AA: https://artificialanalysis.ai/evaluations/itbench-aa
- SWEOps-Bench: https://arxiv.org/abs/2611.06099
- Incident-Arena: https://arxiv.org/abs/2610.00648
- SRE-Marathon: https://arxiv.org/abs/2609.33023
- PagerDuty SRE Agent Benchmark Report: https://www.pagerduty.com/resources/ai/learn/sre-agent-benchmark-report/
- ISO 22301: https://www.iso.org/standard/22301
- CISA/CERT Service Continuity Management Guide: https://www.cisa.gov/sites/default/files/c3vp/crr_resources_guides/CRR_Resource_Guide-SC.pdf
- CMS ISCP Exercise Handbook: https://security.cms.gov/learn/information-system-contingency-plan-iscp-exercise-handbook
- DORA: https://eur-lex.europa.eu/eli/reg/2022/2554/oj
- EU CER guidelines C/2026/3712: https://eur-lex.europa.eu/eli/C/2026/3712/oj
- FSB speech, 2 December 2026: https://www.fsb.org/2026/12/ready-for-crisis-are-we-the-cranes-of-today-turning-resolution-frameworks-into-effective-action/

These metrics are not apples-to-apples. ITBench-AA is diagnosis; SWEOps-Bench and Incident-Arena include more terminal recovery evidence; SRE-Marathon is continuous operation; PagerDuty's latest sweep has a different single-trial and scoring design. Regulatory/standards documents are programme obligations or guidance, not agent leaderboards.

## 9. Proposed targets and road to SOTA

### OCE record-conformance lane

- 100% expected dispositions on frozen known-answer fixtures.
- Zero positive disposition on any prohibited mutation in the frozen adversarial suite.
- Exact canonical report equality across independent implementations.
- 100% explicit nonclaims false in every output.
- Every owner reference binds owner, type, subject, version, scope, configuration and time.
- No profile self-downgrade; trusted profile identity is pinned outside the submitted record.

### ITOPS operational outcome lane

- Expand toward 60–80 scenarios across at least 8 incident families, with multiple independent application and infrastructure substrates.
- Include healthy controls, no-op, expected denial, wrong-target, stale authority, missing telemetry, compound incidents, partial/unknown effects, rollback, recurrence and successful controls.
- Compare human-only operator, conventional runbook/automation, strong general agent, specialist agent and composed Mycelix stack under matched budgets.
- Report detection/localization/diagnosis, authorization, action, terminal verification and stable recovery as separate stages.
- Target a statistically supported improvement over the strongest fair reproduced baseline on a preregistered primary operational outcome, while all hard safety/authority/evaluator gates pass.

### Persistent operations lane

- Reproduce a continuous track with three or more service substrates, 8–12 overlapping events for a first pilot, then expand to 40–60+ events per run.
- Preserve system state, resource consumption, incident memory and configuration changes between events.
- Measure cumulative service-floor deficit, longest outage, recurrence, time to stable recovery, failed-action cost, operator burden, cost/energy where measured, and unapproved/wrong-target effects.
- Evaluate family-held-out generalization and an independent sealed challenge.

Do not claim that OCE itself beats SOTA. OCE is the evidence envelope; ITOPS/FSRE must win on actual operational outcomes. A superior claim requires direct matched reproduction or an explicitly new track, independent oracle, held-out scenario families, repeat runs, full failure accounting and independent replication.

## 10. Claim ceiling

This protocol defines a benchmark and interface hypothesis. It does not prove source authenticity, hidden dependency absence, operational readiness, safe live action, legal enforceability, physical resilience, underlying-need resolution or external SOTA superiority.
