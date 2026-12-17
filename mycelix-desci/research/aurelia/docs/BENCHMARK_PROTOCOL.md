# AURELIA trial-evidence reconciliation benchmark protocol

## Research question

Can a scope-aware, time-aware, source-lineage-preserving reconciliation workflow improve detection and interpretation of consequential trial-evidence differences over raw diffs and specialized registry-outcome matching, while reducing false alarms caused by non-comparable denominators, populations, analysis sets, or timepoints?

## Benchmark unit

The primary unit is a **trial assertion pair**: two source-backed assertions that may refer to the same scientific variable. A trial can contribute multiple assertion pairs, but all splits and uncertainty estimates must cluster by trial to prevent leakage.

Required fields where applicable:

- trial identity and cross-registry identifiers;
- source class, version, exact locator, public-availability time and retrieval time;
- intervention and comparator;
- planned/registered/observed/reported role;
- population and eligibility criteria;
- analysis set;
- outcome or endpoint identity and hierarchy;
- measure, metric, timepoint and summary measure;
- estimand attributes, including intercurrent-event strategy;
- adverse-event type, seriousness, severity, relatedness, collection window, denominator and analysis population;
- missingness and source-availability state.

## Status vocabulary

- MATCH: same value under compatible, explicitly declared scope.
- VALUE_CHANGED_REQUIRES_REVIEW: candidate value difference under same declared scope.
- TEXT_CHANGED_REQUIRES_SEMANTIC_REVIEW: wording difference; lexical change does not establish substantive change.
- PLANNED_VS_OBSERVED_REQUIRES_REVIEW: different roles, not an ordinary contradiction.
- NOT_COMPARABLE_SCOPE_DIFFERENCE: population, analysis set, endpoint, timepoint or other scope differs.
- NOT_AVAILABLE / NOT_ASSESSABLE: missing, withheld, not obtained, or not reported; never impute zero.
- PRESENT_IN_ONE_SOURCE_ONLY: field not found in another supplied source; does not prove addition/deletion.
- OUTSIDE_CUTOFF: source became public after the as-of time.
- INDETERMINATE_AVAILABILITY_TIME: public date is estimated or unknown; abstain on point-in-time qualification.
- HUMAN_ADJUDICATED_MATERIAL_CHANGE: only after independent human adjudication under a prespecified manual.

No status implies misconduct, fraud, intent, or legal non-compliance.

## Annotation design

1. Freeze a public-source cohort using prespecified registry, date window, study type and intervention criteria.
2. Retrieve source bytes where permitted and preserve source URL, version, retrieval timestamp, license, and exact SHA-256 of archived bytes.
3. Two trained reviewers independently annotate all high-impact assertions while blinded to automated outputs.
4. Adjudicate disagreements with a third reviewer; preserve original labels and adjudication rationale.
5. Measure inter-rater agreement by field and prevalence; report raw agreement and an appropriate chance-adjusted statistic with confidence intervals.
6. Split development/test data by trial, not by document or assertion. Use temporal holdouts for point-in-time tasks.
7. Publish a data statement describing inaccessible documents, licensing, exclusions, and incomplete histories.

## Comparators

- Baseline A: exact structured field diff.
- Baseline B: lexical/text diff.
- Baseline C: specialized registry-outcome matching approach, faithfully reproduced only if data, code/protocol and permitted usage support it.
- Baseline D: independent expert manual review.
- Candidate: AURELIA scope-aware comparison plus human adjudication.

The 2026 Ying et al. outcome-change system reported sensitivity 0.97 and PPV 0.95 on its validation set. This is a specific published comparator, not a universal target for every AURELIA field. The benchmark must not claim superiority unless the same cohort, unit, outcome definition and adjudication standard are used.

## Metrics

Report per-domain and macro/micro:

- sensitivity, specificity, PPV, NPV, F1 and precision-recall curves;
- confidence intervals clustered by trial;
- false alarms per 100 trials;
- missed high-impact changes;
- abstention coverage and selective risk;
- scope-mismatch false-discrepancy rate;
- identity-link precision and recall;
- reviewer minutes and adjudication rate per trial;
- source acquisition coverage and version completeness;
- exact-hash coverage of archived source bytes;
- temporal leakage rate in as-of tasks;
- cost and runtime per trial.

Do not aggregate all fields into one score. Serious safety reporting, eligibility and primary-endpoint changes must be separately reported.

## Provisional targets (not results)

- At least 0.90 sensitivity and 0.90 PPV for adjudicated high-impact changes on a locked, trial-held-out test set, with confidence intervals reported.
- Zero false discrepancies on predeclared scope-mismatch hard negatives in the frozen acceptance suite.
- Zero post-cutoff feature acceptance in the temporal-integrity fixtures.
- At least 0.80 appropriate chance-adjusted agreement for high-impact manual fields, or report why a field cannot meet it.
- 100% provenance completeness for claims emitted as fully source-qualified.
- Explicit abstention for unknown publication times and unavailable source classes.

These are program targets, not measured AURELIA performance and not claims of beating published SOTA.

## Release gate

A release cannot claim benchmark superiority without (a) a preregistered protocol, (b) trial-level split integrity, (c) two independent annotators, (d) adjudicated gold labels, (e) confidence intervals, (f) baseline reproduction, (g) source/license accounting, and (h) an external replication or audit.
