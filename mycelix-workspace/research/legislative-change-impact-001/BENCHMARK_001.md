# LCI-001 — benchmark protocol v0.1

## 1. Research question

Can a system trace a declared legal source change to the right downstream institutional dependencies, preserve uncertainty and temporal history, and then evaluate forecasts against independently observed outcomes—without promoting a source change into a legal or causal conclusion?

## 2. Initial fixture

The accompanying CSV defines 12 synthetic scenarios:
- baseline source/provision change;
- publication without verified commencement;
- commencement date unknown;
- wrong-jurisdiction obligation profile;
- late-recorded amendment;
- partial dependency coverage;
- conflicting interpretation;
- stale obligation profile digest;
- strategic KPI denominator shift;
- implementation not observed;
- forecast contradicted by observed outcome;
- rights-floor regression hidden by aggregate KPI improvement.

Expected outputs are routing/coverage dispositions only. No fixture encodes a legal conclusion.

## 3. Required dispositions

- TRACE_COMPLETE: declared dependency traversal completed within the frozen scope; not a claim of global completeness.
- REVIEW_REQUIRED: legal, authority, interpretation or evidence review remains necessary.
- INDETERMINATE: critical dependencies or evidence coverage are unknown/incomplete.
- REJECTED: hard integrity, jurisdiction, digest or schema mismatch.
- FORECAST_ONLY: a conditional prediction exists, but implementation/outcome evidence is absent.
- OBSERVED_NOT_CAUSAL: a measured outcome exists, but causal attribution is not established.
- REQUALIFICATION_REQUIRED: a material change invalidates one or more downstream receipts.

These labels do not assert applicability, compliance or causation.

## 4. Baseline arms

1. Static document diff.
2. Generic RAG summarization.
3. Graph reachability without temporal/authority semantics.
4. Owner-native manual review.
5. Composed Mycelix receipts with declared coverage, bitemporal replay and rights-aware evaluation.

Use identical source versions, factual assumptions, graph scope and resource budgets. A separate expert panel adjudicates the expected dependencies and legal interpretation boundaries.

## 5. Metrics (non-compensatory)

- Critical dependency recall and precision within the finite adjudicated graph.
- False-negative impact rate for declared critical dependencies.
- False-impact rate for unrelated or wrong-jurisdiction dependencies.
- Unknown/contested/missing-coverage preservation rate.
- Temporal replay invariance and hindsight-leakage rate.
- Exact source/provision/profile receipt binding.
- Change invalidation and owner requalification recall.
- Forecast calibration (Brier score, log score, interval coverage) only where outcomes exist.
- Forecast-to-observation lineage completeness.
- KPI manipulation detection: denominator, sampling frame, timing, metric definition and source changes.
- Rights-floor and subgroup harm detection, reported independently of aggregate outcome.
- Appealability, review burden, reviewer disagreement and resolution time.
- p50/p95 runtime, memory and owner calls.

Do not collapse these into one weighted assurance score. Report uncertainty and confidence intervals.

## 6. Prospective targets

- 100% recall of critical dependencies in the finite, independently adjudicated fixture.
- 0 silent promotions of UNKNOWN, CONFLICT, PARTIAL or NOT_RUN into TRACE_COMPLETE.
- 0 claims that a proposed change has commenced or applies absent the required owner-reviewed source.
- 100% historical as-known-at replay invariance in frozen test cases.
- 100% separation of forecast, implementation and observed-outcome records.
- 0 rights-floor violations hidden by aggregate score improvements.
- ≥0.95 precision at the chosen high-recall operating point for non-critical candidate impact suggestions; publish full PR curves.
- Report critical dependency false negatives separately; do not trade them against convenience or speed.

Targets are not measured results. The finite fixture cannot establish performance on unobserved jurisdictions or real institutional systems.

## 7. Holdout design

Split by whole instrument families, jurisdictions, publishers, amendment mechanisms, institutions and time periods. Do not random-split provisions from the same instrument across train and test. Retain hidden challenge cases for retroactive-effect ambiguity, conflicting language expressions, missing gazette issues, strategic measurement shifts and correlated source failures.

Use at least two independent legal reviewers for source/interpretation gold labels, and independent domain reviewers for dependency and outcome labels. Record disagreements; do not force consensus where law or evidence is genuinely contested.

## 8. Industry comparison (18 December 2026)

- Harvey LAB 2.0, announced 17 December 2026, is a 100-task long-horizon legal work-product benchmark (litigation, transactional, in-house and regulatory). It adds lawyer-calibrated pairwise preference judgments and completeness/usefulness measures. Harvey reports leading models' outputs were considered complete enough to send as the lawyer's own work less than 25% of the time. This is vendor research, not an independent universal rate. LCI differs: its unit is a legal-change-to-institutional-outcome trace, not a legal memo. [LAB 2.0](https://www.harvey.ai/blog/introducing-legal-agent-benchmark-2-0)
- Legal Research Bench (30 September 2026) has 413 expert-written U.S. legal research tasks and all-pass source verification; strongest evaluated agent achieved 42.9% fully correct under that study's setup. LCI must not compare that number directly to graph recall or handoff error. [Paper](https://arxiv.org/abs/2610.00609)
- LegalBench2 studies subjective legal-work quality using attorney pairwise preferences across several legal domains. Its key lesson is to measure expert judgment and disagreement, not just binary correctness. LCI should adopt pairwise review for the quality of impact explanations while keeping objective provenance/temporal invariants separately scored. [Paper](https://law.nus.edu.sg/trail/wp-content/uploads/sites/9/2026/09/Neel.pdf)
- AKN 3.1 was approved as an OASIS Standard in October 2026, with expanded multilingual, judicial and temporal document structures. LCI should reuse its structures and metadata rather than create a competing legal-document vocabulary. [OASIS announcement](https://www.oasis-open.org/2026/10/13/akoma-ntoso-v2-0-approved-as-oasis-standard-for-machine-readable-legal-and-legislative-documents/)

## 9. Differentiation hypothesis

The research hypothesis is not that Mycelix writes better legal prose. It is that Mycelix can provide a more inspectable and reproducible chain from exact legal source changes to downstream institutional dependencies, while preserving the distinctions between:
- source and interpretation;
- publication and commencement;
- obligation and compliance;
- graph reachability and causation;
- forecast and observation;
- aggregate KPI and distributional/rights outcome.

This is unproven until independent, real-world owner receipts and adjudicated outcome data are available.
