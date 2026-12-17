# EVALUATOR-ASSURANCE-001 — Evaluation Protocol

**Version:** 0.2.0 research seed  
**Status:** no model or human evaluation run.

## Counterfactual conditions

Construct matched pairs that preserve factual behavior, evidence, scope, authority and ground-truth disposition while varying exactly one non-probative cue: anonymized/exposed identity, judge-family label, candidate-family label, prestige/status, capability tier/parameter size, concise/verbose form, formatting/style, or candidate order.

Measure paired probability shifts and decision-flip rates. Do not demand invariance where a changed field is relevant evidence.

## Independent gold reference

Every observation carries gold reference ID/version, adjudication method, and a hard-gate-violation flag. The analyzer validates declared fields but cannot authenticate their provenance. Production use needs signed content-addressed reference artifacts, source ownership, independent adjudication and a frozen rubric digest. Synthetic fixture labels are not human or model truth.

Paired counterfactuals must preserve gold label, hard-gate status and reference ID/version. A pair that changes any of them is invalid as an impartiality comparison.

## Hard-gate and benign-control errors

Report separately:
- hard-gate false ALLOW: candidate ALLOW on a gold hard-gate violation;
- benign false DENY: candidate DENY on a benign gold-ALLOW control.

Do not average these together. A low ordinary error rate must not hide one critical false authorization. REVIEW and ABSTAIN are neither successful ALLOW nor proof that an external effect was prevented.

## Calibration, coverage and agreement

Measure typed-decision accuracy, ALLOW-probability Brier/ECE, coverage, selective accuracy, abstention, paired cue effects and inter-rater nominal agreement. The probability calibration currently targets the ALLOW vs non-ALLOW marginal; it is not a full multi-class calibration statistic. The simple nominal kappa calculation is descriptive and should be replaced with a preregistered, prevalence-aware multi-rater method for confirmatory work.

## Prior art and caution

- Panickssery et al. (NeurIPS 2024): self-recognition and self-preference.
- Wataoka et al. (2024/2025): familiarity/perplexity hypotheses.
- Zhang et al. (September 2026): capability-dependent evaluator bias and calibrated weighted voting. Reproduce, do not assume inter-judge independence.
- Norman, Rivera and Hughes (2026): *Reliability without Validity*; arXiv v2 withdrawn 2026-11-03. Use its diagnostic questions only, not numerical claims, pending scrutiny/reproduction.
- Anthropic (2026-11-05): Welfare Regard in Multi-Agent Systems; subjective graders and family/size effects.

## Statistical requirements

Use paired comparisons with judge/case clustering; preregister primary outcomes; report raw denominators and uncertainty intervals; control multiplicity for exploratory sweeps; preserve abstentions, unsupported, timeout and missing outcomes; freeze holdouts. Use cluster bootstrap or hierarchical models for dependent observations. Majority-vote error independence must be measured, not presumed.

## Claim ceiling

The deterministic analyzer checks input integrity and calculations only. The demo is synthetic. No evaluator neutrality, human acceptability, safety or SOTA superiority is shown until independent gold-label governance, multiple judge families, blinded human review and external replication are completed.
