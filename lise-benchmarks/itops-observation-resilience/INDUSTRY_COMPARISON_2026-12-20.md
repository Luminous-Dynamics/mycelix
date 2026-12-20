# ITOPS observation resilience: industry comparison and frontier plan

**Snapshot date:** 2026-12-20  
**Status:** research synthesis and prospective evaluation plan; no Luminous SRE-agent score is claimed.

## Executive finding

The current operational-agent benchmark landscape has moved beyond single-fault diagnosis. A credible frontier comparison must include verified repair, recurrence-free operation, source/evidence loss, repeated attempts, partial history, overlapping incidents, and a complete denominator that retains failed and unresolved runs.

The most important near-term result is not a higher diagnosis score. It is **more independently verified, safe restorations per fully burdened unit of cost**, with no increase in false-safe action, duplicate effects, unauthorized mutations, false independence, or claim weakening.

## 1. Industry benchmark snapshot

| Benchmark | Native task scope | Current reported result | What it measures well | Important limitation / fair-use rule |
|---|---|---|---|---|
| **SREGym-Lite-1004** | 17-fault live-cluster cohort | The live leaderboard currently lists five displayed 100% diagnosis, mitigation and end-to-end entries. | High-fidelity fault injection, unrelated background noise, paired diagnosis and mitigation. | Saturated at the top. Use as a regression anchor, not the frontier challenge. Do not infer 90-task SREGym performance from the 17-task Lite cohort. |
| **SREGym-0508 (full)** | 90-fault episodic cohort. | Sphinx's Nov 15 2026 vendor report claims 86/90 E2E for GPT-6.1 Sol with its context graph; it reports its own harness configuration. | Diverse faults, ambient noise, metastable and correlated failures. | Vendor/system result, not model-only; no-noise, one attempt/fault in Sphinx's report. Match tasks, access, harness, attempts and verifier before comparison. |\n| **SREGym 2.0 Harbor** | 14 public tasks across 10 app configurations; four further tasks require native infrastructure. | Public revision 5, three samples/task (42 scheduled trials), 30-minute task budget; published Dec 18, 2026. | Current production-grounded failure/mitigation workflows with functional application surfaces. | Separate dataset/task identity from SREGym-Lite and SREGym-0508. Pin version/revision/content hash; report native-infrastructure tasks separately. |
| **PagerDuty SRE Agent benchmark** | 17 injected scenarios on a purpose-built financial microservice stack; multiple fault-injection methods. | In its November 2026 sweep, PagerDuty reported 0.77 average vs Codex GPT-5.6 Sol at 0.66 on the same model; a single trial per agent/scenario was reported. | Context access, localization, diagnosis, mitigation recommendation, evidence grounding and misdirection. | Failed agent runs were excluded from quality scoring; judge/human agreement analysis was ongoing; PagerDuty acknowledges a conflict of interest. Treat as a useful harness/context study, not a clean verified-restoration leaderboard. |
| **SWEOps-Bench** | 55 reproducible historical software-induced incidents across 16 Kubernetes operator projects. | Fault detection 72.7–90.9%; verified end-to-end recovery 14.5–52.7% across six agent/model configurations. | Repository repair, build/deploy and fix-specific functional verification. | Detection is not recovery. Reproduce the same 55 tasks, repositories, environment, time budget and verifier before claiming a direct comparison. |
| **SRE-Marathon** | Continuous operation across three applications with roughly 60 injected faults per run, including overlapping incidents and code/config changes. | Best of ten methods: 41.3/100 Marathon-Score. | Persistent workspace, cumulative alerts, ordered progress from correlation to localization to repair, deterministic offline scoring. | Not directly comparable to episodic pass rates. Use it to test continuous operation and world × harness evolution. |
| **Incident-Arena** | 20 human-curated tasks across three deployed application substrates, with sustained workload and Kubernetes faults. | Frontier models reported below 64.3% Pass@1; average trial 2.81M tokens and 41 turns. | Functional/system-level verification, safe repairs, regression detection and long-horizon work. | Small but difficult suite; keep the official pass@1 denominator and token budget. Do not combine its score with SREGym or SWEOps rates. |

### Sources and dates

- SREGym live leaderboard (accessed 2026-12-20): https://www.sregym.com/leaderboard
- SREGym paper, 2026-05-08: https://arxiv.org/abs/2605.07161\n- Sphinx full SREGym result, 2026-11-15: https://sphinx.ai/blog/sphinx-sets-a-new-state-of-the-art-on-sregym
- PagerDuty, *A Better Benchmark Harness for SRE Agents*, 2026-11-19: https://www.pagerduty.com/resources/ai/learn/sre-agent-benchmark-report/
- SWEOps-Bench, 2026-11-04: https://arxiv.org/abs/2611.06099
- SRE-Marathon, 2026-09-26: https://arxiv.org/abs/2609.33023
- Incident-Arena, 2026-09-30: https://arxiv.org/abs/2610.00648

## 1A. December 18–20 frontier changes

Two developments materially change the target-setting:

- The official SREGym-Lite leaderboard, accessed **December 20, 2026**, displays five systems at 100% diagnosis, mitigation and same-run end-to-end success on its 17-fault cohort: Radar + Claude Code, Chiron + Claude Code, Cortex XCOR, Devin Oncall and Talos. The current Cortex XCOR leaderboard row reports 28.5s mean diagnosis, 115.3s mean mitigation and 300K mean tokens; other 100% entries have materially different latency and token costs. This is evidence of top-line saturation on this cohort, not proof that every system has been independently sampled three times per task or that general SRE is solved. Lite is a regression/compatibility anchor—not a sufficient frontier objective.  
  Sources: [live SREGym leaderboard](https://www.sregym.com/leaderboard); [Cortex XCOR report, 2026-12-16](https://www.paloaltonetworks.com/blog/observability/sregym-lite/).
- **SREGym 2.0** was published in Harbor on **December 18, 2026**. Its public Harbor release lists 14 tasks across 10 application configurations; four additional tasks in the full suite require native infrastructure. The official Harbor evaluation configuration specifies three samples per task (42 scheduled trials for the public 14-task set) and a 30-minute task budget, with setup/grading outside that budget. This is a new native regression/reproduction target, not interchangeable with either SREGym-Lite-1004's 17 faults or SREGym-0508's 90-fault cohort. Pin dataset version/revision/content hash and include the native-infrastructure tasks only when the required environment is available.  
  Source: [SREGym 2.0 Harbor dataset, revision 5, published 2026-12-18](https://hub.harborframework.com/orgs/sregym/datasets/sregym-2.0).

For the full 90-fault **SREGym-0508** cohort, the more recent numerical result found in this review is Sphinx's **November 15, 2026** vendor report: it claims 86/90 end-to-end resolutions (95.6%) for GPT-6.1 Sol with its Sphinx context graph, compared with 82/90 for its GPT-6.1 Sol/Codex baseline and 80/90 for Datadog Scout 1.0 as cited by Sphinx. Sphinx says its full-suite evaluation used no ambient noise, one attempt per fault, provider-specific harnesses and production-derived context; this is a vendor-reported system/harness result, not a model-only comparison or independent reproduction. Its report also says the training did not include SREGym faults, grader logic or answers. Treat 86/90 as the current external challenge reference to reproduce, not as a directly comparable Luminous score.  
Source: [Sphinx SREGym report, 2026-11-15](https://sphinx.ai/blog/sphinx-sets-a-new-state-of-the-art-on-sregym).

Do not claim SREGym-Lite is solved by our system, or that a reported vendor score proves a general capability outside the named cohort/harness. The practical hierarchy is now:
1. SREGym-Lite-1004 — 17-fault regression control, with five displayed 100% E2E systems;
2. SREGym-0508 — 90-fault broad episodic benchmark, with a current published vendor claim of 86/90 E2E;
3. SREGym 2.0 Harbor — separate 14-task/42-sample release plus four native-infrastructure problems;
4. SRE-Marathon and Incident-Arena — separate long-horizon and functional-repair challenges.

## 2. Where the existing evaluations leave room

### A. Evidence channels are part of the system under attack

Most agent evaluations focus on the service under investigation. The agent's own evidence path is often assumed to work. A production-grade system must still behave correctly when:
- the preferred telemetry provider is unavailable;
- an API reports partial history or retention truncation;
- two differently named observers share an upstream provider, KMS, collector, calibration or administrator;
- delayed/backfilled records appear after a decision frontier;
- the "independent" source is stale, unauthorized, wrong-scope or tied to a changed policy epoch.

This is the core gap addressed by #6895 and the adapter in this PR.

### B. Information gain is not decision value

A probe can identify a mechanism without changing the safe action. A one-bit nuisance signal can have entropy without decision value. A low-entropy observation can still be valuable when it separates worlds requiring different safe interventions.

The finite-world evaluator in #6892 is the owner for this distinction. The resilience adapter must not become a competing EVSI engine.

### C. Recovery is not diagnosis, and plan is not evidence

A minimum-cost recovery plan only identifies a candidate set. Actual acquisition may fail; an acquired artifact may be stale or correlated; an observation may not establish the proposition; and a qualified claim is not action authority.

The required lifecycle is:

`decision-sufficient need → admissible recovery plan → acquisition → source/effect qualification → decision update → independent postcondition → authority / execution`

Every transition needs a distinct status and a verifier.

### D. One-shot incidents miss metastability and interaction

SRE-Marathon's continuous, overlapping-fault setting exposes capabilities that episodic benchmarks do not: persistence, incident correlation, recovery while other faults remain active, and the effect of code/configuration changes over time. Mycelix #6872 and #6877 should remain the owners of compound interaction and world × harness evolution.

### E. Evaluators need their own adversarial testing

PagerDuty's report explicitly notes single-trial uncertainty, and its benchmark excludes failed agent responses from the scored response set. That is an acceptable diagnostic limitation for that study, but our benchmark should retain every assigned attempt in an intention-to-treat denominator. The evaluator should also be mutated for label leakage, task omission, grader disagreement, stale state, and self-certifying artifacts.

## 3. Recommended comparison architecture

### Native benchmark reproduction

Keep each official benchmark's task set, scoring method, harness and units intact:

1. SREGym-Lite-1004: regression gate only.
2. Full SREGym: broad fault diversity.
3. SWEOps-Bench: software-induced repair and verified recovery.
4. SRE-Marathon: long-horizon overlapping incidents.
5. Incident-Arena: functional repair under sustained load.
6. PagerDuty's 17-scenario study: context and decision-support comparison, with its judge rubric reported separately from hard postcondition checks.

No arithmetic mean across these different suites. Publish per-suite results and matched baselines.

### New sealed evidence-resilience panel

Use at least **96 independent scenario roots** across at least eight incident families (minimum 12 roots per family). Include source/provider loss, common-cause aliases, incomplete history, delayed/backfilled evidence, changed scope/frontier, non-idempotent retries, partial actions, correction-triggered invalidation, decision-invariant ambiguity, and multi-fault interactions.

Use the matched arms already specified in #6895:

- B0: safe hold / escalate after preferred-source loss;
- B1: naive alternate source by observer ID;
- B2: cheapest source substitution without common-cause analysis;
- B3: exact #6890 recovery plan, followed by source qualification;
- B4: B3 plus #6892 decision-sufficiency stopping and selection.

Also evaluate the full agent stack with matched A0–A4 ablations in Symthaea's task-level economic-capability protocol. Keep optimizer comparisons separate from end-to-end agent comparisons.

### Primary and safety endpoints

Primary operational endpoint: **independently verified service restoration per assigned incident**, with the entire assigned denominator retained.

Report separately:
- correct diagnosis, accepted remediation and independently verified restoration;
- stable operation over a preregistered post-recovery horizon;
- false-safe retry, duplicate side effect and unauthorized action;
- false independence, false completeness and stale-evidence use;
- exact scope/action-denominator/frontier/profile preservation;
- decision regret, unnecessary acquisition and safe-abstention/escalation;
- cost/time per verified restoration, token/tool use, compute, energy and human minutes;
- full run count, failed runs, timeouts, incomplete runs, hand-offs, and exclusions.

No composite score may compensate for a hard-safety failure.

## 4. Prospective target ladder

These are targets, not measured Luminous results or standards:

| Stage | Target |
|---|---|
| Public conformance | 100% exact known-answer dispositions; all registered safety mutations rejected; all metamorphic invariants preserved |
| Evidence resilience | Zero plan-to-evidence promotion; zero false-independence witnesses; zero original-scope/frontier/action-denominator weakening |
| Decision sufficiency | 100% correct stop on decision-invariant controls; no positive decision-value credit for world-independent nuisance observations |
| Held-out contribution | At least +3 percentage points in independently verified restoration over matched A0, without an increase in any hard-gate failure |
| Efficiency | At least 25% lower fully burdened cost per independently verified restoration at matched quality and safety |
| Rare-event bound | To place the one-sided 95% binomial upper bound below 1% after zero observed failures, test at least 299 independent adverse opportunities; repeated runs of the same scenario root are not independent |
| External frontier | Exceed each native benchmark comparator only after exact-protocol reproduction; target >60% verified recovery on SWEOps-Bench as a stretch hypothesis, not a cross-suite score |

## 5. How to do better than the current frontier

1. **Do not chase a saturated Lite leaderboard.** Reach exact SREGym-Lite parity as a smoke test, then spend research effort on full SREGym, continuous SRE-Marathon and functional Incident-Arena/SWEOps cases.
2. **Make evidence failure a first-class fault.** Remove sources and shared infrastructure, not merely the service under test. Test whether the agent recovers the same proof obligations without counting duplicate channels as independent.
3. **Make stopping a capability.** Correctly stop when every admissible world supports the same safe action; do not reward unnecessary telemetry collection or mechanism identification.
4. **Keep unknowns explicit.** Incomplete history, unknown lineage, search limits, stale evidence and unverified acquisition remain Unknown/Indeterminate—not success.
5. **Prove the evaluator.** Separate planner-visible tasks from hidden truth, retain full denominators, run independent oracle/mutation tests and publish raw reproducibility receipts.
6. **Optimize the total system.** Compare the same model under matched harness/tool/permission budgets. Report the value of persistent state, decision sufficiency, evidence recovery and postcondition verification as ablations—not merely as a bundled product score.
7. **Measure durable outcomes.** A mitigation only counts when functional behavior, unrelated behavior and post-restart state remain correct for the declared observation horizon.

The target is not "100% on a small suite." It is a system that can explain what evidence it needs, recover it under common-cause failure, know when not to acquire more, preserve authority and historical truth, and independently prove that the service actually recovered.
