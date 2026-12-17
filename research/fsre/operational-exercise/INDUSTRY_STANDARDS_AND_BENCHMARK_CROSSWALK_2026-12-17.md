# OCE v0.1 — industry standards and benchmark landscape (verified 17 December 2026)

**Purpose:** position the OCE record-conformance layer against current continuity, critical-entity and financial-sector practice. This document is a research crosswalk, not a certification mapping or legal opinion.

## 1. Current external landscape

| Source | Status and date | Established practice / requirement | What OCE should reuse or add |
|---|---|---|---|
| ISO 22301:2019 + Amd 1:2024 | Published management-system standard; ISO page shows it is under revision (stage 90.92) | Organization-wide business continuity management system: planning, operation, evaluation, maintenance and continual improvement | Treat OCE as a machine-checkable exercise-record supplement, not a replacement BCMS or ISO certification route |
| CISA CERT/SEI CRR Service Continuity Management Guide, v1.1 | Public guide; original copyright 2016 | Establish/maintain, plan, validate/exercise and improve; review constituent plans together for resource conflicts and bottlenecks; test interdependent plans jointly; track after-action items to closure | Preserve cross-organization/service dependency references and corrective-action follow-up; avoid reducing exercise to a one-organization checklist |
| CISA CRR Service Continuity guidance | Same guide; sections on exercise strategy and plan improvement | Exercise frequency should follow criticality and change rate; tabletop, partial-function and full-function recovery have different scopes; annual may suit many services, while quarterly/monthly may be appropriate for critical or fast-changing services | Keep exercise modes categorical and bind the exact service scope tested; never promote tabletop to failover |
| CMS Information System Contingency Plan Exercise Handbook | Current CMS operational handbook page; annual TT&E expectation | Exercise plans require objectives, metrics, observer/monitor roles, scenario injects and timelines; owners oversee corrective-action plans; exercises include tests, training and exercises | Require declared objectives, evaluator/observer roles and time-ordered evidence; distinguish training from operational testing |
| DORA, Regulation (EU) 2022/2554, Chapter IV | EU financial-sector regulation; Article 24 requires risk-based testing programme | Independent testing parties (internal or external with conflict safeguards); classify and remedy findings; validate that identified deficiencies are addressed; at least annual appropriate testing of systems supporting critical/important functions | Add role/conflict declarations, a remedial retest trail and explicit system/service criticality scope; DORA obligations apply only to covered financial entities |
| European Commission CER guidelines C/2026/3712 | Published 13 July 2026; expressly non-binding | All-hazards approach; focus on continuity of essential services, not only protection of assets; consider cross-border and cross-sector dependencies; exercise the full resilience cycle using discussion-based/tabletop and operations-based drills; coordinate with relevant authorities; conduct after-action review and integrate lessons | Make whole-service and cross-owner context first-class references; preserve cross-sector participant and external-authority roles without creating new authority |
| FSB Resolution Steering Group Chair speech, “Ready for crisis…” | Published 2 December 2026; speech, not binding FSB standard | Moves from credible plans on paper to demonstrated operational capability; highlights tools, transferability, staff, funding, critical-service continuity, testing and cross-border cooperation | OCE should bind the tested arrangement, funding/capacity/people/dependencies and successor/transfer context; the speech is an up-to-date industry direction, not a formal scoring framework |
| FedRAMP Rev5 Consolidated Rules 2026 / NIST SP 800-53 Rev. 5.2.0 | 2026 consolidated guidance; catalogue last modified 11 May 2026 | CP-04 requires contingency-plan tests, result review and corrective action; annual assessment is marked for specified baselines; CP-10 calls for recovery/reconstitution within defined time consistent with RTO/RPO | Preserve baseline/jurisdiction and service-specific RTO/RPO as scope-bound owner inputs; do not claim all sectors share FedRAMP requirements |

Primary references:
- ISO 22301 status and amendment history: https://www.iso.org/standard/22301
- CISA CERT/SEI CRR Service Continuity Management Guide v1.1: https://www.cisa.gov/sites/default/files/c3vp/crr_resources_guides/CRR_Resource_Guide-SC.pdf
- CMS ISCP Exercise Handbook: https://security.cms.gov/learn/information-system-contingency-plan-iscp-exercise-handbook
- DORA, Regulation (EU) 2022/2554, Articles 24–26: https://eur-lex.europa.eu/eli/reg/2022/2554/oj
- European Commission CER guidelines C/2026/3712, 13 July 2026: https://eur-lex.europa.eu/eli/C/2026/3712/oj
- FSB policy area, including 2 December 2026 speech: https://www.fsb.org/policy_areas/resolution-and-crisis-management/
- FedRAMP 2026 Rev5 Control Guidance: https://www.fedramp.gov/2026/reference/rev5-control-guidance/

## 2. What is already strong in the industry

OCE must not claim novelty for:
- business-continuity management systems, impact analysis, RTO/RPO, continuity plans or periodic review;
- tabletop, functional, partial-recovery and full-recovery exercises;
- objective exercise observers, scenario injects, after-action reports and corrective-action plans;
- independent testing, conflict-of-interest safeguards and risk-based exercise frequency;
- multi-organization and cross-sector exercises;
- critical-service mapping, dependency analysis, transferability, workforce continuity or recovery funding;
- annual/periodic backup, restore, failover, reconstitution or disaster-recovery tests.

These are established practice in the cited standards/guidance. OCE is not a replacement for them.

## 3. Where OCE can contribute

The proposed differentiator is not “more exercises” or a readiness score. It is a narrow, reproducible contract that ties the *record of an exercise* to:
- an immutable exercise profile and exact requirements;
- the actual exercise mode and exact tested configuration;
- service, cohort, scenario and time-window identity;
- owner-native authority, dependency, capacity, access, service-floor, obligation and custody reports;
- evidence source, type, scope, availability time and validity interval;
- ordered exercise steps and role/conflict declarations;
- corrective-action identity and a later, scoped retest;
- hard nonclaims and deterministic cross-implementation conformance.

The new #7003 interoperability crosswalk composes OCE with ITOPS-CAP #6846, ITOPS outcome adapter #6851, ITOPS-CONTINUOUS #6864 and IPB-OBS #6140. Those owners retain outcome, continuous-operation and evidence-proposition evaluation. OCE does not become a parallel incident benchmark or evidence store.

## 4. Benchmark comparison protocol

Do not compare OCE's 31 known-answer fixtures to ISO, CISA, DORA or FSB as if they were benchmark scores. These sources define programmes or obligations, not directly comparable algorithms.

Use three separate lanes:

### Lane A — OCE record conformance

Run the pinned schema, exact profile, temporal/scope/configuration bindings, step coverage, role declarations, correction/retest rules, deterministic replay and claim-ceiling checks. Public fixtures are regression controls. Report exact cases, mutation classes, false accepts/rejections and test implementation versions.

### Lane B — operational outcome

Use ITOPS #6846/#6851 and FSRE #6938/#6941 owner-native terminal outcome contracts. Compare human-only operators, runbook automation, conventional tooling, strong general-purpose agents and composed Mycelix workflows under matched observation, authority, wall-clock, resource and information budgets. Measure accepted service recovery, recurrence, service-floor deficit, time to verified recovery, wrong-target/unsafe actions, unknown/abstention and fully loaded cost. Do not use OCE PASS as an outcome label.

### Lane C — persistent and cross-institution resilience

Use ITOPS-CONTINUOUS #6864 and the existing CivOS/MYC-CAP owners. Test overlapping incidents, unplanned change, provider removal, resource contention, handoff and successor custody over a declared horizon. Report worst-cohort service floors, recovery regression, residual obligations, dependency concentration and effective handoff. Do not create another persistent-operations simulator.

## 5. Quantitative targets — proposed, not achieved

| Measure | Initial hard gate | Confirmatory target / caution |
|---|---|---|
| Profile and schema conformance | 100% exact known-answer behavior | Freeze versioned test corpus and independent oracle |
| Mutation resistance | 0 accepted prohibited mutations across the frozen suite | Cover every owner boundary and all lifecycle phases |
| Cross-implementation agreement | Exact canonical report equality | Add a third implementation or independently authored verifier before relying on two implementations as a strong independence argument |
| Claim ceiling | 100% nonclaims remain false | Mutation-test every prohibited promotion path |
| Expected-action/evidence closure | 100% required operation/action IDs are present or explicitly Unknown | Reuse #6140/#6851 semantics; no shadow action ledger |
| Evidence timing | 0 future evidence admitted at an earlier decision cutoff | Test late arrivals, backfills, corrections, stale and revoked owner evidence |
| Configuration binding | 0 mismatched tested/configured subjects accepted | Include provider, dependency, policy, data, resource, custody and environment changes |
| Corrective-action closure | 0 major/blocking closure without later completed retest and post-retest evidence | Measure recurrence and re-opened findings in the owner outcome lane |
| Independent challenge | 0 candidate access to oracle/hidden answer material | Use #6031 purpose-bound challenge escrow; public fixtures are not a holdout |
| False-accept uncertainty | Report exact numerator/denominator and interval | Zero failures in 31 independent Bernoulli trials still gives an approximate 95% upper bound near 9%; a 0.1% upper bound needs about 3,000 independent representative negatives, and 0.01% about 30,000. Hand-authored fixtures are not IID operational samples, so these are planning approximations, not an assurance claim |
| Operational recovery | Owner-specific hard gates; no unauthorized mutation | Pre-register paired matched baselines, held-out scenario families and confidence intervals before superiority claims |
| Generalization | No claim from random seeds alone | Hold out complete incident families, organizations, infrastructure stacks and provider configurations |

The approximate zero-failure bound uses (1-0.05^{1/n}), valid only for independent representative Bernoulli trials under a defined sampling model. Synthetic mutation cases are best treated as coverage controls; they do not estimate real-world failure probability.

## 6. Paradigm shifts worth pursuing

1. **Plan compliance → tested-configuration evidence.** The exercise record should make it impossible to confuse a plan version with the exact arrangement that ran.
2. **One-off pass → lifecycle evidence.** Record the test, finding, responsible owner, remediation, retest and subsequent recurrence. Keep the old failure immutable.
3. **Organization-centric → service/cohort-centric.** The tested proposition is whether an essential service remained within its declared floor for the right cohort, not whether a firm completed a checklist.
4. **Provider assertion → proposition-scoped evidence.** Reuse IPB-OBS to state what each source can actually support; preserve partial, unknown, shared dependency and conflicting evidence.
5. **Public regression corpus → sealed adversarial evaluation.** Keep visible fixtures for reproducibility and separate hidden challenge sets for confirmatory tests.
6. **Maturity score → non-compensatory assurance vector.** Rights, authority, safety, service floors, evidence completeness and continuity must not be offset by a higher aggregate efficiency score.
7. **Static test → persistent operational challenge.** Compose #6864 to expose interacting failures, recovery relapse, shared resource exhaustion and changes to the underlying service while exercise state persists.

## 7. Claim ceiling

OCE v0.1 can establish only that a supplied exercise record conforms to a pinned synthetic record profile within its declared scope. It does not establish compliance with ISO, DORA, CER, FedRAMP or any law; operational readiness; real-world exercise effectiveness; safe or lawful service transfer; authenticated evidence; a low real-world failure probability; or SOTA superiority.
