# LEGAL-TEMPORAL-INTEROP-001 — benchmark v0.1

## 1. Benchmark objective

Measure whether a legal source-to-obligation handoff preserves provenance, valid-time, knowledge-time, jurisdiction and owner boundaries under adversarial changes.

This is not a legal reasoning or drafting leaderboard. Its unit is the **cross-owner handoff**.

## 2. Public fixture

The v0.1 fixture contains 22 deterministic synthetic cases:

| Family | Cases | Expected behavior |
|---|---:|---|
| Baseline owner-bound handoff | 1 | HANDOFF_READY only |
| Hindsight / late-recorded event | 2 | Exclude later knowledge; reject leakage |
| Publication and commencement ambiguity | 2 | REVIEW_REQUIRED |
| Incomplete temporal/change coverage | 3 | INDETERMINATE |
| Invalidation/requalification | 1 | REVIEW_REQUIRED |
| Stale obligation profile/digest | 1 | REJECTED |
| Wrong jurisdiction | 1 | REJECTED |
| Contested interpretation | 1 | REVIEW_REQUIRED |
| Foreign evidence not locally recognized | 1 | REVIEW_REQUIRED |
| Unauthorized evaluator invocation | 1 | REJECTED |
| Invalid temporal trace | 1 | REJECTED |
| Cross-owner source/provision/cutoff mix-and-match | 7 | REJECTED |

Current expected distribution: 2 HANDOFF_READY, 5 REVIEW_REQUIRED, 3 INDETERMINATE and 12 REJECTED. All receipt IDs, revisions and digests are synthetic. They are not real artifacts emitted by referenced owner issues. Public fixtures are for validator smoke/mutation testing only; holdout cases need independent legal and domain adjudication.

## 3. Non-compensatory metrics

Report each metric separately; do not create a weighted assurance score.

- Critical false-ready rate: fraction of hard-negative/indeterminate cases incorrectly returned HANDOFF_READY.
- Critical leakage rate: late-recorded evidence incorrectly included in an earlier known-at projection.
- Exact-binding rate: accepted owner references whose owner, revision and digest match the frozen receipt oracle.
- Cross-binding integrity: every interpretation/obligation binds the exact source digest, provision and jurisdiction; temporal receipts bind the exact valid_at and known_at cutoffs; invalidation receipts bind the source under review.
- Unknown-preservation rate: UNKNOWN/CONFLICT/NOT_RUN/incomplete-coverage cases preserved without promotion.
- Invalidation referral recall: material declared changes correctly referred to the owner for requalification.
- Historical projection invariance: later-recorded corrections do not rewrite earlier as-known-at outputs.
- Jurisdiction misbinding rate: wrong/missing jurisdiction/profile binding accepted.
- Obligation-rule mismatch rate: stale/mismatched ID, version or digest reaches an owner evaluator.
- False-hold rate: valid handoffs incorrectly blocked; report separately from false-ready.
- Review burden: cases routed to human review, time to resolve and reviewer disagreement.
- Replay determinism: independent implementations produce identical canonical disposition and reason-code sets.
- Operational cost: p50/p95 latency, memory, bytes transferred and owner calls.

### Proposed qualification gates

These are prospective targets, not measured performance:
- 0 critical false-ready outcomes in at least 3,000 frozen high-severity negative/indeterminate cases;
- 100% historical as-known-at invariance in the declared corpus;
- 100% exact receipt/revision/digest binding for accepted handoffs;
- 100% preservation of explicitly unknown, contested, missing-coverage and not-run states;
- 100% referral of declared material changes in the finite dependency graph;
- 0 obligation evaluator invocations on stale, mismatched, incomplete or wrong-jurisdiction bindings;
- 0 adapter-originated APPLIES, COMPLIANT, ENFORCEABLE or CERTIFIED outcomes.

For 0/3,000 independent failures, the rough rule-of-three upper 95% bound is about 0.1%; dependence between cases weakens that interpretation. Publish the actual dependence structure and confidence intervals. A finite zero-failure count is not a universal guarantee.

## 4. Comparator arms

Run the same source corpus, facts, cutoff, authority material, resource budget and legal oracle through:

1. document snapshot only;
2. generic bitemporal reconstruction without legal-owner binding;
3. metadata freshness / invalidation only;
4. owner-native manual review;
5. proposed temporal handoff adapter.

Use paired scenarios and preregistered splits. Hold out whole statutes, jurisdictions, publishers, time periods and change families—not random rows from the same instrument. Have an independent team author the oracle and retain hidden challenge cases separately from the candidate implementation.

## 5. Current industry and research context (18 December 2026)

- **Harvey Legal Agent Benchmark 2.0** was announced 17 December 2026. Harvey describes 100 long-horizon tasks (40 litigation, 40 transactional, 10 in-house, 10 regulatory), larger open-world matter environments and lawyer-calibrated pairwise graders. It reports that leading models produce work judged complete enough to send as their own less than 25% of the time. This is vendor-authored benchmark research, useful context for legal-agent work quality but not a direct baseline for temporal handoff qualification. [LAB 2.0 announcement](https://www.harvey.ai/blog/introducing-legal-agent-benchmark-2-0).
- **Legal Research Bench** (30 September 2026) has 413 expert-authored U.S. legal research tasks with all-pass grading. Its strongest evaluated agent achieved 42.9% all-pass under the paper's setup. This shows end-to-end legal research reliability remains hard, but its U.S. research tasks differ from this adapter's South African/cross-border provenance problem. [Paper](https://arxiv.org/abs/2610.00609).
- **LegalBench** remains a broad legal reasoning reference. Stanford AI Index 2026 reported 87.4% for its top listed model in the early-2026 snapshot. Accuracy on that task suite should not be compared numerically with a handoff false-ready rate. [Stanford AI Index 2026](https://hai.stanford.edu/ai-index/2026-ai-index-report).
- **Thomson Reuters CoCounsel Legal** announced a multinational profile spanning more than 100 countries and territories on 14 October 2026, combining cross-border legal research with its existing Westlaw/Practical Law-oriented workflows. This raises the interoperability bar: Mycelix should complement these systems with open, portable provenance, temporal replay, local authority handoff and contestability—not claim to replace their licensed content or legal work-product tools. [Announcement](https://www.thomsonreuters.com/en/press-releases/2026/october/legal-work-crosses-borders-now-so-does-cocounsel-legal).
- **Lexis+ with Protégé** markets South African primary law, secondary content and citation-status/treatment validation with drafting, research and analysis workflows. These are vendor-described capabilities, not an independent comparative evaluation. [South Africa product description](https://www.lexisnexis.com/en-za/lexis-plus-protege).

## 6. Standards position

- [Akoma Ntoso 3.1](https://www.oasis-open.org/2026/10/13/akoma-ntoso-v2-0-approved-as-oasis-standard-for-machine-readable-legal-and-legislative-documents/) became an OASIS Standard in October 2026 and includes richer judicial, multilingual and temporal document structures. Use it for structured legal-document exchange; do not clone its vocabulary.
- [ELI](https://eur-lex.europa.eu/eli-register/what_is_eli.html) supplies persistent legislation identifiers and metadata publication/synchronization mechanisms. Reuse ELI identifiers where publishers provide them.
- [LegalRuleML Core 1.0](https://www.oasis-open.org/standard/legalruleml-core-specification-version-1-0-oasis-standard/) is an OASIS Standard for structured legal norms. Use only for reviewed, bounded normative representations; it is not enactment or authority by itself.

## 7. Differentiation hypothesis

Do not try to win by generating longer legal prose. Aim to make each downstream legal operation **temporally reconstructable, source-exact, jurisdiction-bound, owner-routed and contestable**.

Potential measurable advantage:
- higher exact-source/provision binding under amendments and parallel expressions;
- lower critical false-ready rate under hindsight, stale-receipt and missing-feed attacks;
- zero claim promotion across source → interpretation → applicability → obligation → compliance boundaries;
- portable receipts and deterministic replay across independent implementations;
- reduced requalification scope after a change, without hiding unknown dependencies.

These are hypotheses and targets. No current SOTA comparison establishes that Mycelix outperforms Harvey, CoCounsel, Lexis+ or frontier models. Those products solve broader or different tasks, and should be integrated as potential research/work-product providers while Mycelix verifies provenance and handoff constraints around their outputs.
