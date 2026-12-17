# HCEVO comparative evaluation protocol

**Status:** preregistration template; no empirical result claimed
**Version:** 0.1-draft · 16 December 2026

## Primary research claims

1. Transformation accounting improves detection of retained, transformed, transferred, induced, released and untraced work versus firm-only/task-only accounting.
2. System integration reduces false claims that local task savings imply increased throughput or lower total resource use.
3. Incidence and agency accounting identifies who receives time, money, control and burden shifts without reducing people to a score.
4. Versioned opportunity terms reduce ambiguity in compensation, time commitment, data use and algorithmic management versus legacy postings.

## Comparators

Use matched evidence and boundaries across: firm-only accounting; process-mining outputs (XES/OCEL 2.0 with established tools such as PM4Py); job-quality/worker surveys; SVI-aligned stakeholder impact assessment; WTDL/TTG only; OCCL only; PDIL/CNOC only; integrated HCEVO; and ablations removing worker evidence, beneficiary evidence, boundary transfer, quality adjustment, uncertainty or incidence.

Do not use straw-man baselines. Record comparator version, configuration, inputs, evaluator instructions and implementation date.

## Benchmark construction

Build an independently authored and adjudicated set, not a self-authored synthetic set presented as ground truth.

- Target 600 evidence-rich cases, with at least 20% held out and sealed by an independent steward.
- Include positive, negative, ambiguous and rights-gated cases.
- Include source artifacts or traceable synthetic generators, contradictory evidence, missingness, boundary transfers, simultaneous care, induced work, capacity constraints, changing quality, market power and non-cash compensation.
- Use public process-mining logs only under their terms and after privacy review. OCEL 2.0/PM4Py is an input pathway, not an HCEVO substitute.
- Use at least two independent adjudicators per high-impact claim and document third-party resolution of disagreements.

## Primary metrics

Macro precision/recall for material boundary-transfer classification; false-positive rate for essential/preventative/reserve/care/resilience activities labelled avoidable; false-negative rate for transferred/induced work; calibration and selective risk/coverage; quality-adjusted output per total system person-hour; bottleneck identification against observed capacity/throughput; incidence reconciliation error by stakeholder boundary; difference between firm-only/system-wide estimates; opportunity disclosure completeness and terms-version binding; worker/beneficiary burden, participation cost, contestability and agency.

## Proposed targets (not achieved)

- Material boundary-transfer macro precision and recall: point estimate >=0.95 on held-out adjudicated cases; publish exact confidence intervals and subgroup results.
- Any headline claim: lower 95% confidence bound >0.90 where sample supports it; no claim if underpowered.
- Designated ambiguous cases: 100% abstention where no defensible classification exists.
- Material claims: 100% source/assumption/boundary traceability.
- Designated rights/privacy/safety negative controls: zero false passes.
- Report Krippendorff alpha and disagreement types; target alpha >=0.80 for categorical coding without hiding systematic disagreement.
- No scalar score may offset a failed rights, privacy, safety, quality or worker-voluntariness gate.

Targets are research objectives, not current performance. Preregister thresholds before evaluation; change them only through a documented amendment.

## Causal field evaluation

Use cluster-randomized, stepped-wedge or credible quasi-experimental design where feasible. Preregister outcomes, comparisons, time window, exclusions, treatment fidelity, costs, attrition and spillovers. Measure complementary investment (training, data preparation, model evaluation, workflow redesign, governance and coordination) and the productivity J-curve. Pre/post differences alone do not establish causal effects.

Co-primary domains: quality-adjusted output and total resources; service quality/error/rework/safety; worker hours/schedule control/autonomy/job quality; compensation/benefits/profit and gain incidence; supplier/customer/household/public-sector effort shifted; capability development/opportunity access; environmental/resource consequences where material.

A 30-60 person convenience sample is feasibility only, not impact estimation or national prevalence.

## Data governance and stop rules

Raw logs/respondent-level data stay with authorized controllers. No covert telemetry, keystrokes, screenshots, webcam/audio, private messages or continuous precise location. No HCEVO score in hiring, firing, compensation, promotion or eligibility. Suppress small groups. Participation is voluntary, paid where appropriate, revocable and not a condition of employment/opportunity. Stop for coercion, purpose creep, service-quality/safety regression or unobserved workload transfer.

Report null/adverse outcomes. Separate observed, reported, estimated, simulated and causal claims. Software property tests and synthetic cases are not benchmark accuracy, SOTA, causal evidence or societal impact.
