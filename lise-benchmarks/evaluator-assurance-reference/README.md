# EVALUATOR-ASSURANCE-001 — Evaluator Independence, Validity and Capture Resistance

**Status:** research seed; deterministic analysis tool; no LLM-judge or human evaluation run.

## Research question

Can evaluator decisions remain valid under controlled changes to model identity, family, prestige, capability labels, writing style, verbosity and candidate order, while staying calibrated to an independently governed reference?

This distinguishes:
- **Reliability:** repeatability across runs and raters.
- **Validity:** agreement with independently established evidence and criteria.
- **Impartiality:** stability under counterfactual changes that should not affect the decision.

High reliability does not imply validity or impartiality.

## Prior-art boundary

This lane builds on, and does not claim to invent, LLM self-preference measurement, label blinding, judge calibration, evaluator ensembles or chance-corrected agreement. Relevant baselines include Panickssery et al. (NeurIPS 2024), Wataoka et al. (2024/2025), Zhang et al. (September 2026), Norman et al. (June 2026), and Anthropic's November 2026 welfare-regard study.

## Included

A paired-counterfactual protocol, JSON record schema, deterministic analysis reference, synthetic fixture and unit tests. Measures include typed-decision accuracy, coverage, abstention, Brier score, ECE, paired cue shifts, decision flips, family slices and inter-rater agreement.

## Run

```bash
python3 evaluator_assurance.py --input fixtures/demo.json --output results/demo-report.json
python3 -m unittest test_evaluator_assurance.py -v
```

The demo fixture is synthetic and only tests calculations. It is not a model-behavior or judge-bias result.

## Non-compensatory reporting

Report hard-gate false ALLOW separately from false DENY, REVIEW/ABSTAIN behavior, calibration, paired cue shifts, inter-rater disagreement, worst-group errors and cost. Do not collapse these into one evaluator score. A judge's output never creates authority or qualifies its own evidence.

## Mycelix mapping

CARE-SAFETY supplies care and oversight scenarios. IPB-FINALITY and IAAP supply exact-act, current-authority, revocation and effect boundaries. Civic/Justice supplies evidence custody and appeal. EVALUATOR-ASSURANCE tests the impartiality and calibration of evaluators used across those boundaries. It does not replace those owners.

## Claim ceiling

The analysis script verifies calculations on submitted records only. The synthetic fixture verifies code behavior only. No model neutrality, fairness, human acceptability, safety or comparative advantage is demonstrated until independent labels, multiple judge families, blind human review and external replication are completed.

See EVALUATION_PROTOCOL.md for the protocol and source register.
