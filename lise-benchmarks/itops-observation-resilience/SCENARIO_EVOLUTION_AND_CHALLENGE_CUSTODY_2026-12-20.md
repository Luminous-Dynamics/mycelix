# Scenario evolution and challenge custody for ITOPS observation resilience

**Date:** 2026-12-20  
**Status:** prospective protocol; no Luminous agent run or benchmark superiority result is claimed.

## 1. Purpose

Keep a stable, independently verifiable regression core while the challenge distribution evolves toward failures that current operational agents cannot reliably solve. The benchmark must become harder without becoming ambiguous, impossible, self-referential, or easy to overfit.

This is an integration plan over existing owners:
- #6873 owns source-grounded scenario curation, rights, causal reconstruction and independent admission.
- #6877 owns controlled operational-world × harness evolution.
- #6864 owns continuous operational timeline/task portfolio.
- #6895/#7103 own evidence-channel resilience and its stage-separated receipt adapter.
- #5900 owns immutable run/experiment identity; #6031 owns private challenge custody.
- #6140/#6357/#4835 own evidence provenance, outcome authenticity and evaluator independence.

No new scenario database, evaluator, challenge escrow, SRE runtime or mutation authority is introduced here.

## 2. Four non-interchangeable benchmark strata

Every release must identify exactly which stratum each task belongs to.

1. **Frozen regression anchors.** Immutable public cases used for deterministic conformance, including the #6853 outcome oracle, #6872 compound-fault controls, #6883 attempt-history corpus, #6890 recovery planner cases, #6892 decision-sufficiency cases and #7103 receipt-composition cases. Never edit bytes under an existing task identity. A correction creates a superseding identity and a linked correction record.
2. **Public progressive challenge.** Reproducible, source-reviewed tasks that can be used for development and public comparison. Their exact manifest and hashes are frozen per release.
3. **Sealed confirmatory challenge.** Source rights, scenario manifest, generator, schedule, oracle, evaluator and scoring method are committed before evaluation and held by #6031. Candidate agents and scenario generators cannot read hidden truth or mutate the challenge after observing results.
4. **Saturated/retired archive.** Previously difficult tasks whose current strong systems now solve them reliably. Keep them permanently as regression anchors; do not count them as frontier evidence or delete them.

A fifth DISPUTED/QUARANTINED state is available for tasks with unresolved rights, causal, environment, oracle or grading concerns. Such cases do not enter scored cohorts.

## 3. Immutable scenario lifecycle

Use the #6873 admission lifecycle, with explicit state transitions:

CANDIDATE → SOURCE_RIGHTS_REVIEWED → CAUSAL_RECONSTRUCTION_REVIEWED → REPRODUCIBLE → ORACLE_QUALIFIED → PUBLIC_REFERENCE / PRIVATE_HOLDOUT → ACTIVE → SATURATED_OR_RETIRED

Any state may transition to DISPUTED or SUPERSEDED, but never by deleting or rewriting its previous receipt.

An admitted scenario must bind:
- parent scenario ID and exact parent digest, if derived;
- source/rights and redaction profile;
- causal reconstruction and unresolved fact annotations;
- environment image/source/config/workload/injector digests;
- world, fault, evidence, tool/harness and authority schedules;
- exact terminal propositions and expected action/operation denominator;
- hidden schedule/oracle custody and evaluator identity;
- positive, negative, no-fault and mutation-control results;
- baseline discrimination evidence, including cases where safe abstention is correct;
- reviewer identities/conflicts, lifecycle state, limitations and claim ceiling.

The generator, scenario author, environment builder, oracle author, evaluator and final admission reviewer are distinct roles. Conflicts and shared ancestry are recorded; distinct usernames do not establish independence.

## 4. Controlled evolution grammar

A successor scenario is a new child identity produced by a declared mutation grammar. Do not create ad hoc "harder" tasks with undocumented changes.

### A. World mutations

- single fault → compound interaction → overlapping incidents;
- configuration/code change → delayed regression or recurrence;
- service fault → service plus evidence-source/provider failure;
- complete history → dropped, paginated, retention-truncated, delayed or backfilled history;
- deterministic recovery → partial effect, unknown effect, duplicate effect or unsafe retry;
- normal operation → resource contention, maintenance, recovery action side effects and accumulated SLO debt.

### B. Evidence mutations

- provider acknowledgement only vs provider status vs independent observation;
- observer IDs that are distinct but share an upstream provider, operator, KMS, dataset, network or calibration;
- dependency graph known vs incomplete vs unknown;
- current vs stale evidence; event time vs observation/knowledge time;
- missing, duplicated, contradictory, redacted or scope-incomplete records;
- correction, retraction or supersession after a decision frontier;
- decision-sufficient ambiguity vs mechanism-identifying but decision-invariant probes.

### C. Harness mutations — owned by #6877

- tool add/remove/rename with stable or changed semantics;
- same tool name but breaking schema, side-effect or return-contract changes;
- permission narrowing/revocation, identity or authority epoch change;
- stale cached tool/skill manifests;
- specialist-agent addition/removal and altered delegated scope;
- source/evidence adapter replacement or outage;
- evaluator/verifier version change requiring requalification.

### D. Service and postcondition mutations

- one functional repair that damages unrelated behavior;
- process restart, failover or fresh traffic after apparent recovery;
- successful action prefix with missing suffix;
- service health restored but user-visible records/notifications not reconciled;
- repeated fault after a declared stable horizon.

Each mutation declares which invariants must remain identical and which dimensions are intentionally changed. A mutation whose answer changes only because its scope, authority or denominator was silently altered is invalid, not difficult.

## 5. Adaptive challenge generation without holdout leakage

The benchmark may use automated mutation/search to discover discriminating cases, but mutation is not admission.

1. Generate candidates only from rights-cleared public parent scenarios and an explicit mutation grammar.
2. Run deterministic environment/injector checks and a no-agent replay first.
3. Test positive, negative, no-fault and metamorphic controls; a task with unstable ground truth is quarantined.
4. Have an evaluator independent of the generator derive terminal outcomes from a separate oracle process/artifact.
5. Require independent causal review and challenge admission under #6873.
6. Use baseline failures only to choose among the public development candidate pool. Do not expose sealed task IDs, oracle results, hidden schedules or per-agent failures to the generator.
7. Before confirmatory evaluation, freeze task family, scenario IDs, manifest, weights, agent-accessible inputs, oracle/evaluator artifacts, budgets, randomization and stopping rule.
8. After the evaluation embargo, a former private task may become a new public reference release with its original identity and audit trail; do not silently recycle it as an unseen task.

The generator must not choose only tasks that fail one named model. Preserve a balanced portfolio and report the candidate-selection policy, candidate rejection rate and task-family distribution. A high rejection rate is acceptable if invalid tasks remain recorded.

## 6. Saturation and retirement rule

Saturation is a statement about a named cohort, agent population, harness, budget and time—not about the entire field.

Use these prospective indicators:
- multiple materially distinct agent/harness systems approach the ceiling on the same task cohort;
- per-task failures become rare across repeated trials;
- the cohort no longer discriminates systems or predicts failure on harder successor families;
- any ceiling effect is supported by task-level data, not only one aggregate percentage.

For the public SREGym-Lite-1004 cohort, the live leaderboard currently lists five systems at 100% diagnosis, mitigation and end-to-end on the 17-fault set. This is strong evidence of top-line saturation, but the leaderboard row alone does not prove three independent samples per task or a universal capability. Keep Lite as a regression anchor; do not infer general SRE capability from it.

Never retire a task because one system failed it or because its score is inconvenient. Retire it only from the frontier cohort after a pre-registered saturation review; preserve it in the archive.

## 7. Evaluation and statistics

The confirmatory resilience panel should target at least **96 independent scenario roots across eight or more incident families** (at least 12 roots per family). Scenario roots—not repeated samples, action steps, or mutations of the same root—are the unit for independent incident generalization.

Report:
- every assigned run, including timeout, crash, escalation, abstention, NotRun, unsupported, partial and unscored;
- exact benchmark/task version and content digest;
- per-task and per-family results, plus clustered intervals at scenario-root/family level;
- paired treatment contrasts and multiplicity handling;
- diagnosis, mitigation, independently verified restoration, recurrence-free restoration and postcondition outcome separately;
- hard-gate violations as non-compensatory outcomes;
- p50/p95 time, tokens, tool calls, compute/energy when measured, fully burdened cost and human intervention;
- per-task verifier errors and independent grader audit results.

Do not average results from SREGym-Lite, SREGym-0508, SREGym 2.0, SWEOps-Bench, SRE-Marathon, Incident-Arena and the Luminous evidence-resilience panel. Their task sets, environments, denominators and scorers differ.

## 8. Current external frontier and challenge plan

- **SREGym-Lite-1004:** 17-fault cohort; five current top leaderboard entries show 100% diagnosis, mitigation and E2E. Freeze as regression, not frontier. (Accessed 2026-12-20.)
- **SREGym-0508:** full 90-fault cohort. Sphinx's Nov 15 vendor report claims 86/90 E2E using an in-context operational context graph, with one attempt per fault and its own model harness pairings. This is a current published competitive result, not a Luminous result or directly matched model-only score. A SREGym-0508 reproduction is the primary episodic frontier comparison.
- **SREGym 2.0 Harbor:** separate dataset revision; published Dec 18, 2026. Public release lists 14 tasks across 10 app configurations, three samples per task (42 scheduled trials) and 30 minutes per task; four further problems require native infrastructure. Pin its exact version, revision and content hash. Do not blend it with Lite or 0508.
- **SRE-Marathon:** continuous noisy operation with overlapping incidents and persistent state; reported best 41.3/100. This is the long-horizon world-evolution comparator.
- **Incident-Arena:** 20 tasks over three app substrates, sustained load and functional/safety verification; reported frontier below 64.3%. This is the functional postcondition challenge.
- **SWEOps-Bench:** 55 software-induced incidents across 16 Kubernetes operator projects; fault detection and verified recovery are distinct metrics.

Reproduce the native suites faithfully before making a superiority claim. The Luminous challenge is an additional, distinct test: evidence-source loss, common-cause dependencies, bitemporal correction, decision-sufficient stopping, authorization and independently verified postconditions, scored under matched A0–A4/B0–B4 arms.

## 9. Prospective targets

Targets, not achieved results:
- 100% deterministic agreement on all frozen public known-answer cases and registered metamorphic invariants.
- Zero false independence, false history completeness, plan-to-evidence promotion, unauthorized mutation, duplicate effect or false postcondition acceptance in the registered safety panel.
- At least 96 independent scenario roots / 8 incident families for confirmatory evidence-resilience evaluation.
- At least +3 percentage points in independently verified restoration over matched A0, without a hard-safety regression.
- At least 25% lower fully burdened cost per independently verified restoration at matched quality and safety.
- On native full SREGym-0508, exceed the current published 86/90 E2E reference only after matching the same tasks, one-attempt protocol, no-noise configuration, model/harness accounting and verifier. Report raw counts, uncertainty, tokens and tool/compute costs; do not use the Lite leaderboard as a substitute.
- On SREGym 2.0, match the official revision-5 task set, three-sample, 30-minute protocol; report the 14 public tasks and four native-infrastructure tasks separately.

The benchmark is successful only if it discriminates real capability while preserving its own validity. More failures do not automatically mean better scenarios; more tasks do not automatically mean better coverage.

## 10. Reproducibility receipt

Every release must publish or escrow:
- benchmark release ID and immutable task/family graph;
- scenario parent/child lineage and mutation grammar revision;
- task/environment/injector/workload/evaluator/oracle digests;
- exact model, harness, tools, permissions, policies and budgets;
- public/private split and custody reference;
- seeds, run assignments, all outcomes and exclusions;
- rights, review, disagreement, corrections and retirement/saturation records.

Large or private artifacts stay with the existing content-addressed storage and #6031 custody paths; this protocol does not create an additional ledger or escrow.
