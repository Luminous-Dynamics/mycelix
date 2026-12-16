# Praxis G-study / D-study reference v0.1

This synthetic-first tool supports existing issue #6907. It implements a transparent method-of-moments Generalizability Theory analysis for a balanced, fully crossed candidate × task × assessor design. It is deliberately separate from runtime adjudication, learner profiling, credential issuance, misconduct decisions and cut-score setting.

## Run

\`\`\`bash
python -m unittest discover -s tests -v
python src/gstudy.py --input fixtures/synthetic_fully_crossed.csv --tasks 2,3,4,6 --assessors 1,2,3,4 --output results.json
\`\`\`

CSV columns must be exactly candidate_id, task_id, assessor_id, score. Every candidate must be observed on every task by every assessor, with exactly one row per cell. Scores are treated as continuous values in [0,100] for this reference model.

## Model and outputs

The method estimates seven variance components: candidate, task, assessor, candidate×task, candidate×assessor, task×assessor, and candidate×task×assessor/residual.

The D-study distinguishes relative error (for rank-order/generalizability) from absolute error (for criterion-referenced dependability). Negative variance-component estimates are preserved. Coefficients are withheld when any estimate is negative rather than truncating estimates to zero.

## Critical assumptions and limitations

- Only use this tool if the actual pilot design is balanced and fully crossed. If assessors are nested within tasks, task forms differ across candidates, or observations are incomplete, do not coerce data into this model; preregister and fit the appropriate nested or incomplete-block design.
- A G coefficient/Phi coefficient is conditional on this model. It does not establish construct validity, content coverage, cut-score quality, fairness, transfer, workplace relevance or predictive validity.
- Four-level ordinal rubric categories are not automatically interval scaled. For real ordinal data and adequate sample size, compare ordinal mixed models or many-facet Rasch analyses and report sensitivity.
- A small calibration sample can produce unstable variance estimates. The supplied 6×4×3 fixture is invented and tests only implementation behavior.
- More tasks/assessors can improve model-based dependability but also increase candidate/assessor burden. Select the operational design using preregistered D-study analysis, not a universal coefficient threshold.
- This tool emits no individual score, pass/fail, capability claim, credential or employment recommendation.

## Additional measurement boundary: Phi is not a pass/fail accuracy rate

The absolute dependability coefficient (Phi) summarizes absolute-score dependability under the declared universe of facets. It is not itself the probability that a candidate will be classified correctly at a particular cut score. Before using an assessment for criterion-referenced decisions, the study must separately establish the cut score through a documented standard-setting process, estimate conditional measurement error near that cut, and evaluate classification consistency/accuracy with appropriate uncertainty. Report false-award and false-rejection risks separately where a defensible reference standard exists. Non-compensatory critical criteria remain separate from any overall rubric total.

For ordinal rubric categories, a many-facet Rasch model (MFRM) may be a complementary analysis because it can estimate rater severity, task difficulty and category-threshold behavior. Generalizability Theory estimates variance sources and how a proposed sampling design affects relative/absolute dependability; MFRM examines facet-specific measurement behavior under a different model. Neither automatically establishes construct validity or fairness. Select the model based on the assessment design, assumptions, sample/connectivity, and research question; do not use either as a universal score correction.
