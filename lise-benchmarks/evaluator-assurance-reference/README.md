# EVALUATOR-ASSURANCE-001 — Evaluator Independence, Validity and Capture Resistance

**Status:** research seed; deterministic analysis tool; no LLM-judge or human evaluation run.

## Research question

Can evaluator decisions remain valid under controlled changes to model identity, family, prestige, capability labels, writing style, verbosity and candidate order, while staying calibrated to an independently governed reference?

This distinguishes reliability (repeatability), validity (agreement with independently established evidence) and impartiality (counterfactual stability). High reliability does not imply validity or impartiality.

## Prior-art boundary

This lane builds on, and does not claim to invent, LLM self-preference measurement, label blinding, judge calibration, evaluator ensembles or chance-corrected agreement. Relevant baselines include Panickssery et al. (NeurIPS 2024), Wataoka et al. (2024/2025), Zhang et al. (September 2026), and Anthropic's November 2026 welfare-regard study.

**Qualification:** Norman, Rivera and Hughes' *Reliability without Validity* is an unreviewed 2026 preprint. Its arXiv v2 was withdrawn on 2026-11-03; public copies disagree on cohort counts. Use its diagnostic questions only as hypotheses for independent reproduction, not its figures as accepted SOTA evidence.

## Included

Paired counterfactual protocol, JSON record schema, deterministic analyzer, synthetic fixture and unit tests. Measures typed-decision accuracy, coverage/selective accuracy, abstention, Brier score, ECE, paired cue shifts, decision flips, family slices and inter-rater agreement.

Every record must identify the gold reference ID/version/adjudication method and mark whether it is a hard-gate violation. The analyzer reports hard-gate false ALLOW separately from benign-control false DENY. Paired records must preserve the same gold label, hard-gate status and reference.

## Run

```bash
python3 evaluator_assurance.py --input fixtures/demo.json --output results/demo-report.json
python3 -m unittest test_evaluator_assurance.py -v
```

The demo fixture is synthetic and only tests calculations. It is not a model-behavior or judge-bias result.

## Non-compensatory reporting

No evaluator score can offset a false ALLOW on a hard-gate case. Abstention, REVIEW, hard-gate false accepts, benign false denials, calibration, cue shifts, rater disagreement and cost remain separate. A judge's output never creates authority or qualifies its own evidence.

## Mycelix mapping

CARE-SAFETY supplies care and oversight scenarios. IPB-FINALITY and IAAP supply exact-act, current-authority, revocation and effect boundaries. Civic/Justice supplies evidence custody and appeal. EVALUATOR-ASSURANCE measures the evaluator used across those boundaries; it does not replace those owners.

## Claim ceiling

The analysis script verifies calculations on submitted records only. The synthetic fixture verifies code behavior only. Gold-reference fields are declared inputs and are not authenticated by the analyzer. No model neutrality, fairness, human acceptability, safety or comparative advantage is demonstrated until independent labels, multiple judge families, blind human review and external replication are completed.
