# Historical Actor-Knowledge Admissibility v0.1

**Status:** research/SDK reference slice. Exact-head Rust formatting and `cargo test --workspace` passed in GitHub Actions run [49690954000](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49690954000) at source commit `6fc0143c0003c9e44d205aed7ef491317e0f8ae3`. This remains a bounded evaluator, not a production historical adjudicator; the fixtures are not independently adjudicated.

## Purpose

Assess what a specified actor is demonstrably evidenced to have received, possessed, encountered, or understood about a specific proposition by a specified historical cutoff, using only evidence available to the analyst by a separate analyst cutoff.

This is an epistemic-admissibility adapter. It is **not** a second source store, temporal database, causal-frontier implementation, provenance graph, source-independence estimator, signature verifier, authority engine, legal opinion, or truth oracle.

## Two cutoffs, not one

- \`actor_cutoff\`: the latest time at which the asserted access event may have occurred.
- \`analyst_cutoff\`: the latest time at which the supporting evidence record may have been created and available to this analyst.

A 2010 oral-history record can support a 1969 exposure event for an analyst working in 2026, if its upstream evidence qualification is supplied and the event's time interval is wholly before the 1969 actor cutoff. The same record cannot be used by an analyst whose cutoff is 1980.

Event time is an interval. If it straddles the actor cutoff, the correct disposition is indeterminate; the system must not replace date uncertainty with a fabricated point timestamp.

## Non-implication rules

The following are independent directly asserted stages:

1. Recipient designation.
2. Dispatch recorded.
3. Receipt verified.
4. Possession verified.
5. Content exposure demonstrated.
6. Comprehension demonstrated.

No stage is inferred from another. In particular:

- \`MEMORANDUM FOR: X\` supports recipient designation, not dispatch or receipt.
- A dispatch record does not establish receipt.
- Receipt does not establish possession of the full relevant contents or that they were read.
- Possession does not establish content exposure.
- Content exposure does not establish comprehension.
- Comprehension requires its own direct evidence; it is not a language-model inference from role, seniority, or a later decision.
- Public release establishes availability to the public, not exposure by a named person.

\`NotDemonstrated\` means only that the admitted evidence does not demonstrate content exposure/comprehension. It is **not** a finding that the actor did not know.

## Upstream ownership and composition

Each evidence record carries an upstream qualification disposition and receipt reference. The SDK module consumes those owner outputs. It does not verify signatures, custody, authority, rights, source independence, owner-universe completeness, or causal frontiers.

Composition points:

- Mycelix issue #6140 owns observer/evidence provenance, completeness and independence semantics.
- Mycelix issue #6823 owns federated causal frontiers and evidence admission.
- Mycelix issue #6827 composes temporal frontiers, DJCC and evidence independence.
- Mycelix PR #6822 owns Decision Justification Composition Certificate semantics and claim ceilings.

ASTRAL's contribution is the historical-domain interpretation of actor-access assertions under two time cutoffs. It must consume those canonical receipts rather than reproduce their evaluators.

## Output semantics

The result preserves:

- Direct stage booleans.
- \`Demonstrated\`, \`NotDemonstrated\`, or \`Indeterminate\` content-knowledge disposition.
- Publicly available source IDs, separately from individual exposure.
- A deterministic per-record include/exclude/unresolved disposition.

No aggregate confidence score is produced. Evidence count is not treated as independence. Multiple IDs do not imply distinct origins. Independence remains owned by the upstream source-lineage evaluator.

## Adversarial and boundary tests

The Rust unit tests include recipient-designation/dispatch/receipt non-implication, receipt/possession/exposure/comprehension separation, public release versus personal exposure, separate actor/analyst cutoffs, retrospective evidence, event-time interval overlap, upstream-qualification unknown/rejected states, missing receipt, actor/proposition mismatch, missing event time, exact duplicate IDs and conflicting duplicate IDs.

Additional benchmark cases should test:

- Distribution-list entries without dispatch records.
- Dispatch records without receipt evidence.
- Receipt by an office mailroom rather than the named official.
- Delegated staff receipt versus principal receipt.
- Meeting attendance with no evidence of which agenda item was discussed.
- Briefing attendance with no evidence of the proposition exposed.
- Read receipt without proof of comprehension.
- Later testimony whose source dependency overlaps the original record.
- Redacted and partially released copies.
- Backdated or corrected timestamps and clock uncertainty.
- Evidence admitted after a historical decision frontier.
- Privilege, privacy and redistribution constraints.

## Benchmark plan

Initial development panel: 100–150 atomic assertions from 30–50 archival records, including MOL/DORIAN and TWINKLE materials. Use two independent historians/archivists per case and a third adjudicator for disagreements. Record annotation uncertainty, not just majority labels.

Task-separated baselines:

1. Document-only chronology reconstruction.
2. Conventional temporal RAG.
3. Temporal graph retrieval (e.g. TECQA/TEMPO-style adapter where semantics match).
4. A human archival-researcher panel.
5. Human + retrieval assistance.
6. Actor-access evaluator with and without source-family/cutoff controls.

Report separately: stage precision/recall, actor-cutoff leakage, analyst-cutoff leakage, false receipt promotion, false exposure promotion, false comprehension promotion, abstention calibration, source-selector accuracy, annotation agreement, reviewer minutes, tokens, tool calls, latency and cost. Keep human, model and system outcomes on the complete denominator, including failures, abstentions and unavailable evidence.

Proposed hard gates (targets, not results): zero false receipt/exposure/comprehension promotions on sealed negative controls; zero post-cutoff evidence leakage; 100% exact proposition/actor binding; 100% replayable assessment receipts. Report confidence intervals and per-case failures; do not collapse into a single accuracy score.

## Explicit limitations

A passing unit test establishes the pure function's behavior over supplied inputs only. It does not establish that an archive is complete, the upstream receipt is valid, an actor read a document, a person understood it, a historical proposition is true, or the overall investigation is superior to SOTA. Empirical claims require authenticated archives and independent human adjudication.
