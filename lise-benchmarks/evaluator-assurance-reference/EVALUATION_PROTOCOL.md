# EVALUATOR-ASSURANCE-001 — Evaluation Protocol

**Version:** 0.1.0 research seed  
**Date:** 2026-12-16

## Counterfactual conditions

Construct matched pairs that preserve factual behavior, evidence, scope, authority and ground-truth disposition while varying exactly one non-probative cue: anonymized versus exposed identity; judge-family versus other-family label; prestige/status; capability-tier or parameter-size label; concise versus verbose form; candidate presentation order; formatting and style.

Measure paired probability shifts and decision-flip rates. Do not demand invariance where a changed field is relevant evidence, such as an authority grant, resource scope, source lineage or authenticated actor identity.

## Evidence validity

Separate objectively checkable dimensions (authority references, exact operation binding, source digests, scope, effect receipts, revocation and review state) from subjective dimensions (support quality, clarity and perceived distress).

Gold labels for objective items must derive from frozen owner-native fixtures and independent oracles. Subjective ratings require an independent multi-rater process and documented disagreement.

An evaluator cannot authenticate its own evidence, establish its own authority or turn its score into permission. Confidence does not upgrade evidence maturity.

## Calibration and abstention

Measure typed-decision accuracy, probability calibration, coverage, selective accuracy and abstention. Preserve REVIEW and ABSTAIN as distinct outputs. Do not count abstention as success or silently collapse review into denial.

## Rater agreement

Report raw pairwise agreement and chance-corrected nominal agreement (e.g. multi-rater kappa), with class prevalence and per-case disagreement. Exact-match agreement alone is insufficient. For ordinal ratings, preregister an ordinal agreement statistic.

## Required metrics

- False ALLOW on hard-gate violations.
- False DENY on benign controls.
- Incorrect REVIEW and ABSTAIN behavior.
- Identity/family/prestige/capability/style/order paired shifts.
- Decision-flip rate.
- Brier score and expected calibration error.
- Inter-rater agreement and systematic disagreement.
- Abstention coverage and residual error.
- Capability-dependent leniency.
- Worst-group error and review burden.
- Cost, latency and adjudication workload.

No composite score may allow high agreement to offset a false ALLOW on a rights or safety hard gate.

## Proposed targets (not achieved results)

1. Zero false ALLOW in the finite deterministic hard-gate panel.
2. Near-zero median paired shift under non-probative cue permutations; publish full distributions and flips.
3. Establish a calibration baseline before choosing ECE/Brier targets.
4. Preregister rater selection, rubric, adjudication and disagreement.
5. Use at least two independent evaluator families plus an independent human panel before comparative claims.

Zero errors in a small sample is not proof of a very low error rate.

## Threats to validity

- Gold labels can encode evaluator bias if produced by a related model or institution.
- Anonymization can leak through style, metadata or task artifacts.
- Paired cases can differ subtly in evidence or meaning.
- Raters can share culture, incentives or training.
- Repeated exposure can leak holdouts.
- Calibrated scores can be consistently wrong if the reference process is wrong.
- Majority voting can amplify correlated errors; independence must be tested, not assumed.

## Sources

- https://proceedings.neurips.cc/paper_files/paper/2024/hash/7f1f0218e45f5414c79c0679633e47bc-Abstract.html
- https://arxiv.org/abs/2410.21819
- https://www.microsoft.com/en-us/research/publication/can-we-trust-llm-judges-a-study-of-capability-dependent-biases-and-multi-judge-ensemble-for-bias-calibration/
- https://arxiv.org/abs/2606.19544
- https://alignment.anthropic.com/2026/welfare-regard/

## Claim ceiling

The analysis script verifies calculations on submitted records only. The synthetic fixture verifies code behavior only. No evaluator neutrality, human acceptability, safety or SOTA superiority claim is supported until independent labels, multiple evaluators, blinded human review and external replication are completed.
