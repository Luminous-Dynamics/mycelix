# OCE / ITOPS — Industry standards and SOTA landscape (17 December 2026)

**Scope:** current continuity practice and agent/SRE benchmark contracts. This is a research comparison, not a legal opinion, certification mapping or claim that all scores are comparable.

## 1. Existing continuity and resilience practice

| Reference | Established scope/practice | Correct OCE relationship |
|---|---|---|
| ISO 22301:2019 + Amd 1:2024 | Business continuity management system; ISO lists the 2019 edition for revision | OCE can supply machine-readable exercise evidence; it does not replace a BCMS or confer certification |
| CISA CERT/SEI CRR Service Continuity Guide | Continuity plans, interdependent service planning, resource conflicts, exercising, after-action and improvement | Reuse exercise and service-dependency practice; OCE adds exact record/configuration binding |
| CMS ISCP Exercise Handbook | Tabletop and functional recovery exercises, actual restoration/operational support, observer roles and AAR | Keep exercise modes categorical and ensure an exercise record distinguishes discussion from actual functional recovery |
| DORA Articles 24–26 | For EU financial entities in scope: risk-based digital resilience testing, independent/conflict-controlled testers, remediation and internal validation, yearly appropriate tests for critical/important systems | Add scope, tester conflict and validated corrective-action references; DORA is not a universal obligation for all organizations |
| EU CER guidelines C/2026/3712 | Non-binding 2026 guidance; essential-service continuity, all-hazards and cross-sector dependency, exercises and after-action learning | Test the critical service and its dependencies, not merely an asset or single organization's checklist |
| FSB Resolution Steering Group Chair speech, 2 Dec 2026 | Argues for moving from resolution plans on paper to demonstrated tools, institutional capability, staff, funding, cooperation and action under incomplete information | Strong current industry signal, but a speech—not an FSB benchmark or binding rule |
| FedRAMP Rev5 / NIST 800-53 CP-4/CP-10 | Contingency-plan testing, results review/corrective action and recovery/reconstitution objectives for applicable baselines | Bind applicable baseline and RTO/RPO; don't generalize sector-specific requirements |

These frameworks already establish continuity planning, impact analysis, RTO/RPO, tabletop/functional/failover exercise, observer roles, AAR, corrective action, independent test and cross-sector coordination. OCE must not claim to invent these practices.

Primary sources:
- ISO 22301 status: https://www.iso.org/standard/22301
- CISA continuity guide: https://www.cisa.gov/sites/default/files/c3vp/crr_resources_guides/CRR_Resource_Guide-SC.pdf
- CMS ISCP Exercise Handbook: https://security.cms.gov/learn/information-system-contingency-plan-iscp-exercise-handbook
- DORA Articles 24–26: https://eur-lex.europa.eu/eli/reg/2022/2554/oj
- EU CER Guidelines C/2026/3712: https://eur-lex.europa.eu/eli/C/2026/3712/oj
- FSB speech, 2 December 2026: https://www.fsb.org/2026/12/ready-for-crisis-are-we-the-cranes-of-today-turning-resolution-frameworks-into-effective-action/
- FedRAMP 2026 Rev5 control guidance: https://www.fedramp.gov/2026/reference/rev5-control-guidance/

## 2. Operational-agent benchmark landscape

| Benchmark | Native question | Published scale/result snapshot | What Mycelix should learn |
|---|---|---|---|
| ITBench-AA | Can an agent identify root-cause Kubernetes entities from an offline snapshot? | 59 tasks (40 public, 19 private), 3 repeats/task | Diagnosis and repeatability; not terminal remediation |
| SREGym | Can an agent diagnose and mitigate failures in a live, noisy cloud-native stack? | 90 realistic SRE problems; paper reports up to 40 percentage-point variation in E2E across fault types. The current SREGym-Lite-1004 page contains 17 faults and has several 100% E2E entries | Use full suite and hard/family holdouts; treat the 17-fault Lite cohort as saturated for top systems, not as proof the whole 90-case suite is solved |
| SWEOps-Bench | Can an agent repair real software/configuration faults in Kubernetes operators and verify recovery? | 55 tasks across 16 operator projects; detection 72.7–90.9%, recovery 14.5–52.7% | Keep fault recognition separate from independently verified restoration |
| Incident-Arena | Can agents fix production-grounded application faults under sustained load with functional verification? | 20 tasks / 3 application substrates; reported frontier below 64.3% | Functional verifiers and system-level load matter; expand across task families |
| SRE-Marathon | Can an agent operate continuously through overlapping incidents and changes? | 3 applications; about 60 faults/run; best of 10 methods 41.3/100 | Persistent state, overlap, cumulative consequences and change streams are required |
| PagerDuty SRE Agent benchmark | Can an agent localize, diagnose, recommend mitigation and ground explanations in injected-fault cases? | 17 scenarios; latest report uses one trial per agent, excludes failed runs from quality scoring and reports completion separately | Do not hide failures; repeat stochastic runs and distinguish recommendations from executed recovery |
| EvoHarnessBench | Can agents retain competence and adapt as tools, skills and specialist agents change? | 17 multi-stage streams, 802 tasks, 520 tools, 42 skills and 62 agents | Bind exercise evidence to exact harness/policy version and invalidate stale qualifications after breaking changes |

Primary sources:
- ITBench-AA: https://artificialanalysis.ai/evaluations/itbench-aa
- SREGym paper: https://arxiv.org/abs/2605.07161
- SREGym-Lite leaderboard: https://www.sregym.com/leaderboard
- SWEOps-Bench: https://arxiv.org/abs/2611.06099
- Incident-Arena: https://arxiv.org/abs/2610.00648
- SRE-Marathon: https://arxiv.org/abs/2609.33023
- PagerDuty SRE Agent benchmark report: https://www.pagerduty.com/resources/ai/learn/sre-agent-benchmark-report/
- EvoHarnessBench: https://arxiv.org/abs/2609.04280

Do not average these results or rank them as a single league table. SREGym is live and has a wider fault portfolio; ITBench-AA is diagnosis-focused; SWEOps and Incident-Arena include terminal functional recovery; SRE-Marathon studies continuous operations; EvoHarnessBench isolates harness evolution.

## 3. Where OCE fits

OCE itself is **not** an agent benchmark. It is a machine-checkable exercise-record and cross-owner identity-binding envelope. It can make it easier to trust the provenance of an exercise record, but it does not establish that the exercise was realistic or that the service recovered.

Three separate benchmark lanes should remain distinct:

1. OCE record conformance and cross-owner binding.
2. ITOPS operational outcome and terminal service recovery (#6846/#6851).
3. Persistent operations and world/harness drift (#6864/#6877).

The scenario curation, action-history, continuous timeline, compound-fault and harness-evolution owners are #6873, #6883, #6868, #6872 and #6877. OCE must join those exact records, not clone their benchmark engines.

## 4. Paradigm shifts and measurable targets

- **Plan compliance → tested configuration:** bind exact environment, scenario, provider, policy, resource, service cohort and time window.
- **One-off pass → lifecycle proof:** immutable failures, corrective action, later retest and recurrence monitoring.
- **Organization-centric → service/cohort-centric:** a service-floor breach for one cohort is not offset by surplus elsewhere.
- **Provider assertion → proposition-scoped evidence:** reuse IPB-OBS and #6883 to distinguish acknowledgement, attempted action, effect evidence, independence and unknown.
- **Static test → continuous operation:** reuse #6864 and #6877 to cover overlap, changing world, tool/harness changes and requalification.
- **Public examples → independent challenge:** retain public regressions while #6873/#6031 govern separate sealed evaluation.
- **One score → non-compensatory vector:** authority, rights, safety, evidence completeness, service floors and recurrence must not be offset by efficiency.

### OCE / binding lane
- 100% expected disposition on frozen known-answer cases.
- 0 accepted cross-owner binding mutations.
- 0 UNKNOWN/FAILED-to-PASS promotions and 0 future evidence at an earlier frontier.
- 100% exact owner, subject, version, scope, configuration and temporal binding.
- Exact report agreement across independently authored verifiers; agreement remains consistency evidence, not truth proof.

### ITOPS outcome lane
- Reproduce the native task contracts of SREGym, SWEOps, Incident-Arena and ITBench-AA where licenses/data allow.
- Use >=8 incident families and multiple infrastructure/application substrates; 60–90 scenario target is appropriate only after reusing the 55–90 cases in existing public suites and adding justified new families.
- Compare human operator, runbook/automation, specialist agent, strong general agent and composed system under matched information/authority/tool/time budgets.
- Separate detection, localization, diagnosis, authorization, action success, terminal functional recovery, stability horizon and recurrence.
- Count timeouts, failures, unknown, unsupported, invalid and partial outcomes. Never exclude failures from the denominator.
- Use 5+ repeats for pilot variance and power confirmatory tests by scenario-family uncertainty; 10+ may be a practical initial target for stochastic agents, not a substitute for independent cases.
- Report worst-family outcomes and 95% intervals; no SOTA superiority claim without matched reproduction and held-out families.

### Continuous / harness-evolution lane
- Compose #6864's persistent timeline and #6877's 2x2 frozen/changing world × frozen/changing harness design.
- Keep a fixed anchor cohort, active frontier and immutable versioned successor scenarios; saturated cases remain regression tests rather than silently changing.
- Measure old-task retention, new-capability gain, breaking-change detection, false requalification invalidation, cumulative service-degraded minutes, recurrence, time-to-stable recovery and cost.

## 5. Claim ceiling

None of the sources establishes that OCE, Mycelix, Symthaea or any composed agent currently beats SREGym, SWEOps, Incident-Arena, SRE-Marathon, ITBench-AA or commercial SRE systems. OCE can establish record conformance only. ITOPS and FSRE must demonstrate outcome superiority using independent terminal oracles, fair matched baselines, repeated runs, held-out task families and full failure accounting.