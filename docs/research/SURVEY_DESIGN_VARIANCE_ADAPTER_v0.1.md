# Complex survey design and variance adapter v0.1

**Status:** Design contract and research plan; no standard error or confidence interval is calculated by this artifact.  
**Issue:** [LISE-GLOBAL-SURVEY-001](https://github.com/Luminous-Dynamics/mycelix/issues/7044)  
**Schema:** `research/lise-w3-measurement-admission/global/schemas/complex_survey_design_profile_v0.1.schema.json`

## 1. Why this layer must be separate

The global W5 and XW5–XW9 evaluators currently compute weighted descriptive point estimates and missing-data bounds. They intentionally report:
- `design_variance_status=NOT_ESTIMATED`;
- `confidence_interval(s)=null`;
- the Kish effective sample size as a descriptive weighting diagnostic only.

This is the correct claim boundary. A final weight alone does not reveal the variance of a complex sample. Household WASH surveys may use stratification, primary sampling units (PSUs), multistage selection, unequal selection probabilities, finite-population corrections, nonresponse adjustments, calibration and replicate weights. The estimator must preserve the design that generated the weights.

Kish effective sample size is not a substitute for a survey-design standard error. A naïve binomial interval is not a substitute either.

## 2. External method comparators

### R `survey` package

The R `survey` package is a mature public comparator for stratified, clustered, multistage and unequal-probability survey samples. It supports Taylor-series linearization and replicate-weight variance methods, along with domain analysis, calibration/post-stratification and related design-aware functions.

Use it as an executable oracle for supported designs rather than rewriting a complete national statistics stack before an independent benchmark exists.

### Official statistical systems

Where a survey agency publishes official microdata tabulations, variance outputs, replicate weights or syntax, those outputs take precedence as the validation oracle for that survey. Stata `svy`, SAS survey procedures and other established systems may provide additional cross-checks, but compare like-for-like design definitions, degrees of freedom, finite population corrections, singleton PSU policy and confidence interval conventions.

Statistics Canada's survey sampling guidance describes Taylor linearization and resampling methods (including jackknife/bootstrap), and emphasizes stratification, clustering and multistage/multiphase design. The method is design-dependent; do not assume all methods are interchangeable.

## 3. Survey-design profile contract

`complex_survey_design_profile_v0.1.schema.json` describes:
- survey round and questionnaire/instrument digest;
- target population, estimand unit and sampling-frame coverage;
- sample design type and explicit selection stages;
- stage-level PSU, strata, inclusion-probability, base-weight and FPC variables;
- final weight construction, nonresponse adjustment, calibration/post-stratification and household-size handling;
- variance method, with optional Taylor or replicate-weight settings;
- domain/subpopulation policy, missingness/imputation policy and privacy restrictions;
- software/version and independent-oracle references;
- an explicit claim ceiling: `SURVEY_DESIGN_DECLARATION_ONLY_UNTIL_ORACLE_VALIDATED`.

The example profile is synthetic and uses `variance_method=NOT_ESTIMATED`. It is a declared design contract, not a validated survey design.

## 4. Estimator adapters

### Taylor linearization

Only implement a Taylor adapter for explicitly supported designs. The minimum supported subset should be declared before coding, for example:
- single-stage stratified cluster sample with one ultimate PSU per stratum;
- declared final analysis weight;
- declared stratum and PSU identifiers;
- explicit singleton-PSU handling;
- optional FPC only where the source design provides the correct stage-specific values;
- explicitly defined domain analysis.

Do not silently flatten multistage designs to a one-stage design. If the available input lacks the stage or FPC information needed by the chosen method, return `UNSUPPORTED` or `INDETERMINATE`, not an interval.

### Replicate weights

Where the survey instrument/agency supplies official replicate weights, implement a replicate adapter with:
- complete replicate weight columns;
- named method (BRR, Fay-BRR, jackknife, bootstrap or other);
- method-specific scale and replicate scaling factors;
- Fay coefficient, if relevant;
- MSE convention and replicate degrees of freedom;
- exact column set and data digest.

Never infer the method from naming conventions or number of columns. A set of replicate weights without method/scaling metadata is not a usable variance design.

## 5. Common output contract

For each indicator and analysis domain, return:
- weighted numerator, denominator and point estimate;
- variance, standard error, degrees of freedom and confidence interval;
- design effect and Kish ESS as separate diagnostics;
- unweighted respondent count, household count, PSU and stratum counts, and replicate count;
- named method, software/version, method options, FPC and singleton-PSU policy;
- domain/subpopulation definition, missingness policy and warnings;
- oracle comparison ID and status.

When the design is unsupported or the exact estimator inputs are missing, emit:
- `variance_status=NOT_ESTIMATED` or `UNSUPPORTED`;
- `standard_error=null`;
- `confidence_interval=null`;
- a machine-readable reason.

No "approximate standard error" fallback should be emitted by default.

## 6. Benchmark gates

1. **Oracle agreement:** point estimates, variance, SE, degrees of freedom and interval agree with a named independent oracle within a preregistered tolerance on frozen public fixtures.
2. **Design mutation negatives:** 100% rejection of missing PSU/strata, invalid nesting, incorrect FPC, unknown replicate method, incomplete replicate columns, wrong scale/rscales, incorrect Fay coefficient and invalid singleton-PSU configuration.
3. **Domain estimates:** match an established package's subpopulation/domain variance, not a re-designed restricted sample unless the official methodology prescribes that.
4. **Determinism:** row-order permutation and stable sorting do not change estimates or variance beyond stated numerical tolerance.
5. **Unsupported designs:** 100% avoid emitting a confidence interval for unsupported or incomplete designs.
6. **Cross-platform:** frozen fixture results reproducible with exact package version, code digest and options.

## 7. Implementation roadmap

1. Preserve the current v0.1 point estimators and their no-CI claim ceiling.
2. Collect a small set of public survey teaching datasets with known stratified/clustered design and published reference results.
3. Reproduce a simple design in R `survey` first; freeze the output and script.
4. Implement the same restricted design in a dedicated variance adapter and compare every statistic.
5. Expand one design family at a time (replicate weights, multistage, FPC, domains, certainty PSUs, lonely PSUs), each with its own reference fixture.
6. Only expose `VARIANCE_VALIDATED` when the exact design profile, code version and oracle fixture pass; otherwise leave variance not estimated.
7. Validate against national statistical office/JMP-compatible estimates when legally accessible and methodologically comparable.

## 8. How this improves SOTA and industry practice

The goal is not to invent another proprietary survey-variance formula. It is to build a transparent semantic and reproducibility boundary around established survey statistics:
- preserve the source survey's exact design and questionnaire;
- produce population-level point estimates without dropping unknown responses;
- make the sampling variance pathway explicit and independently reproducible;
- prevent a descriptive Kish ESS or unweighted CI from being presented as design-based uncertainty;
- retain a clear claim ceiling until an external oracle agrees.

This makes LISE interoperable with official survey systems rather than a replacement for them.

## References

- Statistics Canada, *Sampling error* — Taylor linearization and resampling methods for complex sample designs: https://www150.statcan.gc.ca/n1/edu/power-pouvoir/ch13/5214898-eng.htm
- R `survey` package manual — complex designs, Taylor linearization and replicate-weight variance: https://cran.r-project.org/web/packages/survey/survey.pdf
- R `survey` package official site: https://r-survey.r-forge.r-project.org/survey/
- WHO/UNICEF JMP estimation methods: https://washdata.org/topics/methods/estimation-methods
- UN SDG 6.1.1 metadata (weighting and safely-managed service components): https://unstats.un.org/sdgs/metadata/files/Metadata-06-01-01.pdf

**No design-based variance, standard error or confidence interval is claimed in v0.1.**
