# JMP W5 household sufficiency evaluator v0.1

**Status:** Research microdata summary method; not an official JMP estimate, national statistical release, legal compliance result or complete SDG 6.1.1 estimator.  
**Code:** `research/lise-w3-measurement-admission/src/global_household_w5.py`  
**Tests:** `research/lise-w3-measurement-admission/tests/test_global_household_w5.py`

## 1. Why this is separate from operational uptime

The JMP 2018 household core question W5 asks:

> In the last month, has there been any time when your household did not have sufficient quantities of drinking water when needed?

Its response categories are Yes, at least once; No, always sufficient; and Don't know. JMP notes that W5 assesses sufficiency of water available relative to need.

This is a household-reported proposition. It does not directly measure an interval uptime fraction. It can capture the effect of intermittency, inadequate quantity, source failure, cost or access barriers as experienced by a household. An operational sensor may help explain the experience but must not replace the respondent's answer.

The global scheduled-window evaluator in `src/global_service_availability.py` measures something else: qualified AVAILABLE/UNAVAILABLE time inside predeclared expected-service windows at a declared service boundary. Keep the methods separate.

The expanded JMP household questionnaire also contains supplementary questions on frequency of availability, reasons for insufficient access, hours of piped supply, days without water and household storage. These variables should remain separate fields; do not silently recode W5 into XW5/XW7/XW8 or vice versa.

## 2. Population and denominator

This evaluator summarizes W5 responses for the declared improved-source population in a single survey round. The expected household roster is an independent input; it must not be reconstructed from observed response rows.

The estimator accepts two explicit weighting bases:

1. `HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE`: population weight = final household survey weight × de jure household size.
2. `DIRECT_POPULATION_WEIGHT`: use a supplied direct population weight without multiplying by household size again.

The selected basis is mandatory. Never multiply a population weight by household size a second time. Do not substitute household or connection counts for people represented by the sample.

Each roster row must carry a reviewed `source_classification` of `IMPROVED`, `UNIMPROVED` or `SURFACE_WATER`, produced by a versioned source-category crosswalk. This evaluator does not infer the classification from free text or from a jurisdiction's service rule. Unknown classifications block the result.

The denominator comprises the population weights of all eligible improved-source households in the complete declared roster. Non-improved and surface-water-source households are reported separately and are not included in the W5 improved-source denominator. Eligibility follows the declared, versioned JMP source crosswalk; it is not a determination of safely managed service.

## 3. Response classification and conservative bounds

For each in-scope household:
- `NO_ALWAYS_SUFFICIENT`: known sufficient throughout the reference month;
- `YES_AT_LEAST_ONCE`: known insufficiency at least once;
- `DONT_KNOW`, `NOT_ASKED`, `REFUSED`, missing response row or future interview: unknown.

Unknowns remain in the denominator. They are not silently deleted and are not coded as always sufficient.

Let:
- (D) be the improved-source population-weight denominator;
- (S) be the weight of `NO_ALWAYS_SUFFICIENT`;
- (F) be the weight of `YES_AT_LEAST_ONCE`;
- (U) be the unknown-response weight.

Then (D=S+F+U) and the evaluator reports:
[
	ext{known response coverage}=rac{S+F}{D}
]
[
	ext{lower bound of sufficient share}=rac{S}{D}
]
[
	ext{upper bound of sufficient share}=rac{S+U}{D}
]

The interval expresses uncertainty from unknown responses. It is not a confidence interval. A missing response remains a possible insufficient household and cannot increase the lower bound.

The output also includes response counts and a Kish effective sample size:
[
n_{eff}=rac{(sum_i w_i)^2}{sum_i w_i^2}
]

This is a descriptive unequal-weight diagnostic only. It is **not** a design-based variance estimate and does not account for stratification, clustering, multistage sampling or replicate weights.

## 4. Survey design and uncertainty

Each run binds the survey-design profile ID/digest as well as the survey round, assessment cutoff, source-classification profile ID/digest, response-mapping profile ID/digest, explicit weight basis and complete expected household roster. The current synthetic examples are pinned to a declared survey-design profile with `variance_method=NOT_ESTIMATED`; this does not enable a confidence interval.

The input method binds:
- survey round ID and assessment cutoff;
- survey-design profile ID/digest;
- source-classification profile ID/digest, using the versioned `global/jmp_drinking_water_source_crosswalk_v0.1.json`;
- response-mapping profile ID/digest, using `global/jmp_w5_response_mapping_v0.1.json`;
- explicit weight basis;
- complete expected household roster.

The source crosswalk distinguishes improved, unimproved, surface-water and review-required codes, and records source-location/skip-pattern notes. Source class does not imply on-premises access: for example, a neighbour's piped source or public standpipe is improved but off-premises, while delivered water requires separate evidence that it was delivered to the household. Code 96 ("Other") is review-required, never automatically improved.

The evaluator checks that each binding contains a profile ID and syntactically valid SHA-256 digest. It does not load and verify arbitrary profile bytes during calculation. The upstream profile/authority resolver must verify the supplied source-classification and response-mapping digests against the frozen artifacts and applicable survey instrument before the evaluator result is used as an authoritative claim. The repository bundle validator checks the committed example against the actual frozen artifact bytes; that is a development consistency check, not runtime authentication.

The survey-design package should preserve strata, PSU/cluster, replicate weights, non-response adjustments, calibration/post-stratification, sample inclusion probabilities and the official microdata data dictionary. These are not all interpreted by this v0.1 evaluator. The output therefore fixes `design_variance_status=NOT_ESTIMATED` and `confidence_interval=null`.

A later, independently reviewed survey-estimation component should implement the appropriate design-based variance method (Taylor linearization, replicate weights or another method justified by the design) and test it against official statistical software or authoritative survey tabulations. Do not present a naïve binomial interval as a survey-design interval.

## 5. Fail-closed rules

- Duplicate or missing household IDs in the expected frame block.
- Duplicate response IDs, multiple W5 responses for one household, out-of-frame responses or malformed rows block.
- Invalid source classifications, survey-round mismatches, invalid profile bindings and invalid timestamps block.
- Booleans, strings, NaN, infinity, zero/negative weights, non-positive household size and overflowed population weights block.
- A direct population weight is not multiplied by household size.
- Interviews recorded after the as-of cutoff are ignored; their expected households remain unknown in the denominator.
- Incomplete roster or no eligible improved-source households is INDETERMINATE.
- Don't-know, not-asked, refused and absent responses remain unknown; they are not converted into a pass.
- Unsupported or missing national source classifications are not inferred.

## 6. Claim ceiling: W5 is not complete SDG 6.1.1

This evaluator outputs a weighted household response distribution for W5 only. It does not calculate:
- the complete JMP safely managed drinking-water indicator;
- on-premises accessibility;
- drinking-water quality free from faecal and priority chemical contamination;
- official national or regional estimates using JMP's regression and data integration methods;
- collection burden, affordability, acceptability or quantity by a separate litres-per-person-day measure;
- a jurisdiction-specific legal compliance status.

JMP's safely managed drinking-water method combines improved source, on-premises access, availability when needed and water quality. Its official data integration/estimation method may use original microdata, population weights or household weights multiplied by de jure household size, and data from surveys, censuses and administrative sources. W5 alone is only one component.

This evaluator does not purport to duplicate the JMP's regression process, its country data reviews, its quality integration or its official estimates.

## 7. Synthetic test programme

The committed test module covers:
- household-weight × de jure size and direct population-weight paths;
- exact source classification and binding to the versioned W1 source crosswalk and W5 response mapping;
- one improved-source and non-improved-source population;
- W5 yes/no/don't-know/not-asked/refused/no-response;
- missing and future interviews;
- incomplete roster and empty eligible population;
- duplicate IDs, unknown source classes and out-of-frame respondents;
- malformed rows, invalid survey round and profile digests;
- bool/string/zero/negative/non-finite/oversized weights;
- invalid household sizes and invalid timestamps;
- Kish effective sample size and explicit non-estimation of design variance.

These fixtures are synthetic regression controls, not survey microdata, a representative sample or a blinded independent oracle.

## 8. Next research requirements

Before field/statistical use:
1. Obtain a published, versioned mapping from each country survey's W1 source codes into JMP improved/unimproved/surface-water classes.
2. Verify the exact survey skip patterns and respondent eligibility for each instrument/version.
3. Match the correct design weight, household-size variable and de jure/de facto convention.
4. Add missingness, non-response and survey-design metadata from actual questionnaire and sample-design documentation.
5. Implement a design-based variance estimator with an independent statistical oracle.
6. Compare W5 household summaries to official JMP-compatible microdata tabulations where data access permits.
7. Test translation, respondent interpretation, seasonality and modality-specific differences across countries.
8. Keep the operational uptime evaluator, XW7 continuity and W5 sufficiency as separate dimensions.

## References

- WHO/UNICEF JMP, *Core questions on drinking water, sanitation and hygiene for household surveys* (2018 update), W5 and drinking-water module: https://data.unicef.org/wp-content/uploads/2020/04/JMP-2018-core-questions-for-household-surveys-1.pdf
- WHO/UNICEF JMP, core question methods and expanded household questions: https://washdata.org/topics/methods/core-questions
- UN Statistics Division, SDG 6.1.1 metadata (updated 27 September 2024), weighting and safely-managed criteria: https://unstats.un.org/sdgs/metadata/files/Metadata-06-01-01.pdf
- WHO indicator metadata, population using safely managed drinking-water services: https://www.who.int/data/gho/data/indicators/indicator-details/gho/population-using-safely-managed-drinking-water-services-%28-%29
- WHO/UNICEF JMP estimation methods: https://washdata.org/topics/methods/estimation-methods
