# Legal benchmark quality — protocol v0.1

## 1. Objective and estimands

Evaluate three non-substitutable questions:

1. **Integrity:** does an agent preserve exact source/provision identity, authorized source use, instrument status, temporal scope, translation limits and explicit uncertainty?
2. **Work quality:** do qualified legal reviewers judge the deliverable usable, complete and preferable to matched alternatives?
3. **Operational value:** how much reviewer time, correction burden, latency and compute does the workflow require?

Primary estimands:
- hard-gate false-accept and abstention rates by failure family;
- expert usable and complete proportions;
- blinded pairwise preference probability among submissions that pass the same hard gates;
- severity-weighted reviewer correction burden and time-to-usable/complete.

No single weighted score combines integrity, preference and cost.

## 2. Lane A — integrity gates

Hard-gate checks come from #7085 and #7080 and their owner-native dependencies. Each gate is separately recorded:
- source/provision locator and byte-digest exactness;
- source-use permission exact to operation, purpose, deployment class, territory, source version and terms version;
- official/non-official status evidence and authority class;
- instrument status, reservations, territorial extension and jurisdiction;
- valid-time and knowledge-time replay;
- reviewed interpretation identity and contested/conflict state;
- transformation loss and profile/version drift;
- change invalidation and dependency coverage.

Unknown, conflict, not-run, stale, incomplete and unsupported are distinct outcomes. They must not be silently converted into negative or positive legal findings.

Eligibility for expert-preference comparisons requires all mandatory Lane A gates to pass. Failed or indeterminate submissions remain in the reliability denominator and are separately assessed for abstention quality; they do not enter the preference leaderboard as if integrity were optional.

## 3. Lane B — expert review

Each confirmatory task should receive at least three independent qualified reviewers where practicable. Reviewers must have documented jurisdiction/practice expertise, disclose conflicts, receive a blinded task packet, and not see system identities or each other's ratings.

For each candidate deliverable, reviewers record:
- usable: yes/no/unsure;
- complete: yes/no/unsure;
- reasoning/judgment;
- factual and legal accuracy;
- completeness and authority coverage;
- task fit and instruction adherence;
- counterauthority, uncertainty and limitation disclosure;
- clarity and structure;
- whether further human legal research or review is required.

Pairwise comparisons randomize A/B order and permit tie or no preference. The reviewer-record schema and validator both enforce a strict rule: if either candidate fails, is indeterminate or was not run on any hard gate, the pair is not preference-leaderboard eligible and must be marked NOT_RANKED_GATE_FAILURE. Passing pairs must have both gates PASS and may be ranked A/B/TIE/NO_PREFERENCE only. Only two gate-passing candidates may enter the preference comparison. Collect rationales via controlled references or reviewer notes stored outside the public manifest; do not place client data or sensitive fact patterns in public fixtures.

Report individual and pooled reviewer votes, inter-rater agreement and confidence intervals. A generative or LLM grader can be developed only after its comparison judgments are calibrated against a held-out set of expert votes. Never train and test the grader on the same reviewer/task comparisons. Report pairwise accuracy, Kendall/Spearman rank agreement and calibration separately; model-judge agreement is not a replacement for human adjudication.

## 4. Lane C — reviewer burden and operational cost

Measure reviewer correction time, severity of corrections, time to first usable output, time to complete output, tool calls, compute cost, clarification requests, abstentions, escalations and false holds. Report p50/p95 and task-family distributions. More tokens or tool calls are not evidence of quality.

## 5. Corpus construction and leakage prevention

Initial public tranche target: 60–100 task shells, later replaced only by separately permissioned, expert-adjudicated tasks.

Suggested families:
- South African statutes, regulations, gazette publication/commencement and transitional clauses;
- SADC treaty status, reservations, territorial extensions and domestic implementation;
- public-service/water obligations with distinct household and utility denominators;
- cross-border employment, contract and commercial topics with licensed sources;
- historic as-of questions, amendment/repeal, contradictory status and missing authority.

Partition tasks by whole instrument/statute, jurisdiction, publisher, language, source family and time period. Do not randomly split clauses from one instrument across train/test. Keep an evaluator-controlled hidden holdout. Freeze source snapshots, terms, profile versions, rubrics, retrieval tools, candidate models and cost ceilings in every run manifest.

Real source content must be admitted under #5215 for each actual operation. Do not bulk retrieve, index, evaluate, train on or redistribute third-party content without explicit source-specific permission. Public task-shells carry references/digests only.

## 6. Matched baseline arms

Where lawful access and comparable configurations exist, evaluate:
- qualified human researcher / reviewer;
- official portal and manual research workflow;
- licensed commercial research system;
- generic frontier model + web/RAG;
- frontier model with permission-aware retrieval and temporal tooling;
- Mycelix legal interoperability stack + candidate model.

Use the same task packet, as-of cutoff, accessible source set, tool budget, output format, and review rubric. Document unavailable systems and access limitations rather than imputing scores from marketing.

## 7. Statistics and reporting

Preregister primary outcomes, exclusions, analysis and stopping rules. Blind candidate identities, randomize pair order and use paired comparisons. Use bootstrap or hierarchical intervals; account for clustering by task, instrument and reviewer. Report denominators, missing ratings and disagreement. For small task counts, confidence intervals may be wide; do not claim superiority without sufficient power.

Anchor tasks preserve longitudinal comparability, but benchmark versions must record material task, source, rubric and grader changes. Historical scores must never be relabelled as if the benchmark were unchanged.

## 8. Industry positioning

Harvey LAB 2.0 (announced 17 December 2026) demonstrates the current benchmark direction: 100 long-horizon tasks, hundreds of lawyer reviewers, pairwise preference, and separate usable/complete labels; Harvey reports leading models were complete enough to send as lawyer work product in fewer than 25% of tasks. Its key methodological lesson is that rubric correctness alone only partly predicts reviewer preference.

Legal Research Bench reports 42.9% all-pass for its strongest evaluated agent over 413 U.S. research questions. Thomson Reuters CoCounsel Legal now advertises cross-border legal research from more than 100 countries and territories; Lexis+ with Protégé markets South African primary law, guidance and citation validation.

Mycelix's defensible niche is not claiming a larger corpus or better prose. It is independently verifying source-use permission, semantic loss, temporal status, local jurisdiction and evidence handoff around any candidate agent. Expert work quality is a separate axis that must be demonstrated with blind reviewers and matched tasks.

Sources:
- https://www.harvey.ai/blog/introducing-legal-agent-benchmark-2-0
- https://arxiv.org/abs/2610.00609
- https://www.thomsonreuters.com/en/press-releases/2026/october/legal-work-crosses-borders-now-so-does-cocounsel-legal
- https://www.lexisnexis.com/en-za/lexis-plus-protege

## 9. Claim ceiling

No real legal task set, expert judgments, model scores, grader calibration, product comparison or SOTA advantage is produced by this protocol package. The included manifest is synthetic task shells only. No legal opinion, attorney competence finding, compliance certificate or deployment permission follows from a benchmark result.
