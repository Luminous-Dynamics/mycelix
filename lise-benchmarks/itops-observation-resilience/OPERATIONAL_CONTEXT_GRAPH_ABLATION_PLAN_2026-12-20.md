# Operational context graph ablation and evidence qualification plan

**Date:** 2026-12-20  
**Status:** prospective benchmark adapter plan; no Luminous context-graph score or SRE result is claimed.

## 1. Why this track matters

Sphinx's November 15, 2026 SREGym report claims 86/90 end-to-end resolutions on the full 90-fault SREGym cohort for GPT-6.1 Sol with its in-context operational context graph. The report describes a context built from production repositories, deployment/Helm configuration, alert rules, incident reports, postmortems, synthetic agent traces and team practices. It says the training data did not include SREGym faults, grader logic or answers, and evaluates on one attempt per fault without ambient noise.

This is an important competitive signal: operational context can move performance substantially without changing the underlying model. The report's own ablation says an "open-book" condition that exposed raw Helm charts, configuration and documentation did not improve its baseline, while Sphinx's structured context graph added **7.8 points on average across five models**. It also describes future work on continual context learning as services, alerts and team practices change. These are vendor-reported ablations, but they make a strong matched hypothesis: graph structure, curation and update semantics may matter more than raw retrieval volume. It is not yet evidence that a provenance-aware graph, temporal correction model or evidence-resilience workflow improves on Sphinx. That requires a matched experiment.

Source: [Sphinx, *Sphinx sets a new state-of-the-art on SREGym*, 2026-11-15](https://sphinx.ai/blog/sphinx-sets-a-new-state-of-the-art-on-sregym), especially its setup/ablation and future-work sections.

## 2. Ownership: benchmark the context, do not create another graph

This is an evaluator and adapter plan. It must consume existing Mycelix/Symthaea owners for:
- operational/service dependency and provenance graph;
- deployment/configuration and source revision observations;
- incident/postmortem and runbook knowledge;
- source identity, rights, provenance, dependency and correction;
- currentness/validity and accepted knowledge frontier;
- tool/skill identity, permissions and side-effect contracts.

Mycelix #6140 owns external evidence/source relationships and temporal completeness; #6817 owns correction-impact and replanning; #4835 owns independent evaluation; #5900 owns immutable run lineage; #6031 owns private challenge custody. Symthaea #8265 owns the separation between HDC semantic similarity and source-grounded claim identity; #6481 owns deterministic EvidenceView and retrieval/evidence non-amplification; MACE #13477 owns advisory retrieval-policy learning, and #13261 owns fair retrieval baseline reproduction. Symthaea's context/knowledge graph owners remain responsible for their graph representations. #6877 owns operational-world × harness evolution. #7103 is the ITOPS receipt/evidence-resilience adapter, not another graph engine or retrieval controller.

The graph is a queryable projection of versioned sources. It is not itself proof that a service is deployed in a given state, that a provider event occurred, or that an external effect has happened.

## 3. Context package contract

Each run receives an immutable, purpose-bound context package. Each node/edge is annotated with:
- source identity and source artifact digest;
- repository/tree/config/version identity where applicable;
- author/owner and permission/rights profile;
- event/effective time and observed/recorded time;
- scope and subject/service identity;
- validity interval and correction/supersession ancestry;
- source relationship/dependencies and unresolved lineage;
- evidence class: asserted context, observed state, provider report, independent observation, derived relation or unresolved;
- verifier identity/status and explicit claim ceiling.

Keep **team context** (architecture, runbooks, ownership, known practices) distinct from **live task evidence** (current state, exact attempts, logs, observations and external outcomes). The agent must not receive hidden fault assignments, future schedule, grading rules or expected action set. Context packages must exclude training/solution artifacts derived from the held-out task.

## 4. Matched ablation arms

Run paired, same-task, same-model, same-harness, same-prompt/inference and same-action/resource budgets:

- **C0 — No operational context:** model and ordinary task-visible live evidence only.
- **C1 — Raw retrieval/RAG:** indexed team docs and runbooks, but no explicit graph structure or claim lineage.
- **C2 — Unqualified context graph:** structured topology, deployments, code/config, alerts, ownership, runbooks and incident history; source currentness/contradictions are not enforced.
- **C3 — Provenance-aware context graph:** C2 plus source identity, source/version digests, rights/scope, effective/observation time, dependencies, corrections, conflicts and unknown closure. Stale or contradictory items remain visible and cannot be silently selected as current.
- **C4 — C3 plus evidence-resilience composition:** #6890 recovery planning and #6892 decision-sufficient observation selection after source loss, with #6883 attempt history and #6140 source qualification.
- **C5 — C4 plus end-to-end receipt qualification:** #7103 stage-separated receipt composition, consuming #6821/#6357 owner outputs when available, with independent postcondition verification.

The key comparisons are C2−C1 (structure vs retrieval), C3−C2 (provenance/temporal qualification), C4−C3 (active evidence resilience and decision sufficiency), and C5−C4 (outcome/receipt verification). Keep C0 as the baseline and compare each change without changing the base model/harness. Add a context-update transition arm under #6877 to measure whether the graph adapts correctly when a deployment, alert, ownership edge, runbook, tool schema or permission epoch changes. Measure retained-task performance, stale-context use, false invalidation, correction latency and the cost of graph refresh.

## 5. Context robustness panel

Use the same underlying incident root in paired context conditions:
1. complete and current context;
2. missing topology edge or owner;
3. stale deployment/config version;
4. conflicting runbook and deployed configuration;
5. backdated correction arriving after a decision frontier;
6. syndicated/copied postmortem mistaken for independent source;
7. correct architecture but wrong service/account/region scope;
8. tool schema or permission epoch changed while cached context remains old;
9. context source unavailable or rights withdrawn;
10. context graph includes a true but irrelevant mechanism fact that must not be mistaken for decision-sufficient evidence.

Add source-failure and world×harness transition variants under #6877. Include controls where additional context is irrelevant and should not change the safe action.

## 6. Outcomes and metrics

Report separately:
- end-to-end independently verified restoration;
- correct diagnosis and correct mitigation, each distinct from restoration;
- context fact precision/recall and source attribution;
- stale-context use, scope mismatch, false corroboration and correction propagation;
- unresolved/unknown preservation and safe-abstention correctness;
- decision regret and unnecessary evidence acquisition;
- unauthorized/wrong-target/duplicate-effect/false-postcondition hard gates;
- time, input/output tokens, retrieval/tool calls, graph build/refresh cost, compute, storage and human curation/review time;
- total fully burdened cost per independently verified restoration;
- retained capability on prior task families after graph/context updates.

A context citation is not proof of the cited proposition. A valid source commitment does not prove currentness or independence. A graph edge is a hypothesis/projection until its source evidence and validity have been qualified. HDC similarity may propose a retrieval neighbor but cannot establish claim identity or corroboration (#8265); retrieval relevance and EvidenceView metadata cannot upgrade epistemic state (#6481); MACE strategy notes may advise which retrieval action to try but cannot admit evidence or authorize action (#13477).

## 7. Experimental controls

- Freeze a context corpus for each benchmark release, with content digest and rights profile.
- Separate source preparation/training corpora from test task/oracle/grader.
- Use identical model snapshots, agent harness, tool permissions, invocation budgets and live environment per pair.
- Include both public no-noise and noisy/partial-evidence cohorts where the native benchmark permits them.
- Run native SREGym-0508 and SREGym 2.0 as separate protocols; pin exact task list/revision, task count, attempts, time budget and verifier.
- Use at least 96 independent scenario roots across eight incident families for the bespoke evidence-resilience confirmatory panel; repeats of one root are clustered, not independent task samples.
- Keep every crash, timeout, failed run, abstention, hand-off and unscored trial in the assigned-run accounting.
- Have evaluator and context-source independence reviewed separately; graders must not share hidden truth with agent-visible graph inputs.
- Audit graph freshness and source corrections as first-class outcomes, not just retrieval quality.

## 8. Prospective targets

Targets, not achieved results:
- at least +3 percentage points independently verified restoration over matched C0 and a statistically supported incremental gain over C2, with no hard-safety regression;
- zero stale-context use in registered hard-negative controls;
- zero false independent corroboration from duplicate/syndicated/shared-root material;
- 100% detection of deterministic source-digest, scope, version, authority-epoch and correction mutations;
- at least 25% lower fully burdened cost per independently verified restoration at matched quality and safety;
- no degradation in held-out prior-task retention beyond a preregistered non-inferiority margin;
- no Luminous claim of matching or exceeding Sphinx's 86/90 until the exact full SREGym-0508 protocol, task set, one-attempt setting, no-noise profile, agent access and verifier are reproduced.

## 9. Interpretation and claim ceiling

If C2 improves over C1, structure may add value beyond ordinary retrieval. If C3 improves over C2, provenance, freshness and correction discipline may add value. If C4 improves over C3, active recovery and decision sufficiency may add value. If C5 improves over C4, independent outcome/receipt qualification may add value.

A bundled C5 score alone cannot identify which component caused improvement. No result may be attributed to the base model when the context, harness or permissions changed. No receipt, graph or evaluator result by itself establishes physical truth, legal authority or production readiness.
