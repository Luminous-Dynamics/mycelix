# JMP expanded household drinking-water experience evaluator v0.1

**Status:** Research descriptive-statistics component; not an official JMP estimate or statistical production tool.  
**Code:** `research/lise-w3-measurement-admission/src/global_jmp_expanded_water.py`  
**Tests:** `research/lise-w3-measurement-admission/tests/test_global_jmp_expanded_water.py`  
**Questionnaire profile:** `research/lise-w3-measurement-admission/global/jmp_expanded_household_water_mapping_v0.1.json`

## 1. Purpose and claim boundary

This component preserves the JMP expanded household drinking-water questions as separate weighted fields. It does not create a composite water-service score, infer an entitlement threshold, implement the official JMP statistical estimation pipeline, estimate design-based variance, or certify national representativeness.

It complements, but does not replace:
- W5 household-sufficiency evaluator;
- scheduled-window operational availability evaluator;
- network continuity / supply-hour metrics;
- water-quality measurements, including W6 source-water testing and XW12 point-of-consumption testing;
- jurisdiction-specific law, regulation and remedy.

The official JMP questionnaire explicitly distinguishes the source from which water is collected, whether it is on premises, how long collection takes, whether enough water was available when needed, and water quality. It also notes that national survey adaptations may add country-specific response categories. Each instrument version therefore needs its own reviewed mapping.

## 2. Questions and separate outputs

| Field | Question | Output representation | Interpretation boundary |
|---|---|---|---|
| W3 | Where is the source collected? | In dwelling / in yard or plot / elsewhere | Premises location; not a generic “access score.” |
| W4 | Time to go, get water and return | Round-trip minutes, or members do not collect / don't know | Includes queuing. Do not code “members do not collect” as zero minutes. |
| XW1 | Other drinking-water sources used | Multi-select source codes | Each other source is preserved; not a replacement for W1 main source. |
| XW2 | Person primarily responsible for collection | Adult woman / adult man / girl / boy | Aggregate role only; do not export member names or line IDs. |
| XW3 | Trips made by that person last week | Count | Trip count, not time or volume. |
| XW4 | Type of piped network | Utility / community / household network | Applies to piped users; for packaged-water main source, follows W2 if piped connection exists. |
| XW5 | Is water always available from main source? | Always / most / some / rarely / don't know | Categorical perception/frequency, not a percentage of uptime. |
| XW6 | Main reason unable to access sufficient quantities | Source unavailable / too expensive / inaccessible / other | Follow-up to W5 insufficiency; “too expensive” is not a full affordability estimate. |
| XW7 | Average hours per day supplied | Ordinal hour bands | Typically applies to piped supplies; categories are not precise telemetry or a numeric midpoint. |
| XW8 | Days unavailable when needed in past month | Days / don't know | A reported monthly count, separate from W5's yes/no sufficiency response. |
| XW9 | Large storage tank presence, capacity, fill count/reference period and storage insufficiency | Separate fields | Storage is an adaptation to intermittent supply, not evidence of continuous source service. |
| XW10 | Small-container storage observation | Not stored / covered / uncovered / unable to observe | Household observation, not a laboratory test. |
| XW11 | Main source in wet season and dry season | Two separate W1 source codes | Seasonal source switching must remain visible. |

XW12, which records E. coli testing at point of consumption, belongs to a separate water-quality testing module and is intentionally not folded into this questionnaire summary.

## 3. Official questionnaire skip routing preserved

The v0.1 mapping is based on the WHO/UNICEF JMP 2018 expanded questionnaire. The normalized routing used by this evaluator is:

- **W1 11/12** (piped into dwelling / yard or plot): W3 and W4 are skipped.
- **W1 13/14, 61/62, 72, 91** (piped to neighbour, standpipe, delivered water, kiosk, surface water): W3 is skipped; W4 is asked.
- **W1 21, 31, 32, 41, 42, 51, 96**: W3 is asked; when W3 says in dwelling or yard/plot, W4 is skipped; when elsewhere, W4 is asked.
- **W1 81/82** (bottled/sachet packaged water): W2 asks the main source for other purposes. That W2 source then determines whether W3/W4 or W5 follows.
- **W4 000** is “members do not collect”; it is a valid response, not zero minutes. XW2 and XW3 follow W4 and are not applicable when collection is not performed.
- **XW4** applies only to piped users and, for packaged-water households, can follow W2 when the household has a piped connection.
- **XW5 and XW8** follow W1, or W2 if packaged water is the main drinking-water source.
- **XW6** is a follow-up to W5 “Yes, at least once”; no substantive reason should be recorded for W5 No or Don't know.
- **XW7** is a continuity measure that typically applies to piped supplies.
- **XW9** is intended for contexts with intermittent supplies; the fill count must remain linked to whether the reference period was last week or last month.

A structural skip is distinct from Don't know. The evaluator blocks substantive answers to fields that the known source/response makes structurally skipped. It does not infer structural skips when the source identity needed for routing is unknown. National adaptations can change routing and categories; they require a separate versioned mapping and cannot reuse this profile by assumption.

## 4. Weighting and question-specific denominators

The module accepts:
- `HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE`: survey household weight multiplied once by de jure household size;
- `DIRECT_POPULATION_WEIGHT`: direct population weight used without multiplying by household size again.

Each question has its own eligible population-weight denominator. `NOT_ASKED` and `NOT_APPLICABLE` are reported separately and excluded from that question's eligible denominator. `NO_RESPONSE` and `DONT_KNOW` remain within the eligible denominator as unknown. Missing household response rows are represented as no response, not dropped.

For categorical questions, output includes weighted distributions, known-response coverage and unknown weights. Numeric fields report a weighted mean among numeric observations and weighted sum/min/max. However, XW9 refill counts are explicitly **not pooled across reference periods**: the evaluator reports separate weighted means for LAST_WEEK and LAST_MONTH and suppresses a combined numeric mean/sum/range.

This module does not calculate standard errors or confidence intervals. The correct survey design variance requires strata, PSUs/clusters, sample inclusion probabilities, non-response adjustments and possibly replicate weights, all interpreted according to the survey design.

## 5. Privacy and equity

XW2's original questionnaire note allows recording the respondent's name and household line number so roles can be linked to member attributes. This evaluator intentionally takes only the category (adult woman, adult man, girl, boy), not any person name or line identifier. Household microdata remain sensitive even when the collector's name is omitted.

Public outputs should suppress small cells and avoid publishing household-level location, tenure, displacement, age or gender combinations that could re-identify vulnerable families. Household roles and collection burden should be disaggregated only with a lawful basis, safe sample sizes and local review.

The metric itself should be reported as burden distributions, not as a ranking of women/girls or a moral inference about households.

## 6. Non-equivalence rules

- W5 is household-reported sufficiency when needed; XW5 is reported frequency; XW7 is a binned average of piped-supply hours; XW8 is reported days unavailable. They are distinct.
- W4 round-trip time includes queuing and is not equivalent to straight-line distance.
- W4 “members do not collect” is not zero minutes and is not a failed measurement.
- XW6 “too expensive” identifies a reported main barrier, not total water expenditure, price burden relative to income, or affordability.
- XW7 category bins must not be converted to an exact hour value using invented midpoints.
- XW9 tank capacity/fill count/insufficiency does not prove source continuity or quality. Refill counts with different reference periods cannot be combined.
- XW10 container observation is not E. coli or chemical quality evidence.
- XW11 wet/dry season sources must not be collapsed into an annual source.
- W1 improved/unimproved source category does not by itself establish on-premises access, availability or safely managed status.
- Operational interval uptime, distribution-network supply hours, household survey response and lab water-quality measurements are separate evidence.

## 7. Benchmark and test programme

The committed test file currently defines 40 synthetic regression cases, covering:
- weighted categorical and numeric fields;
- direct population weight vs household weight × de jure household size;
- multiple drinking-water sources;
- W4 no-collection, trip burdens and on-premises skip;
- XW4 network category; XW5 unknown; XW6 follow-up; XW7 categorical bands and piped-only applicability; XW8 days;
- XW9 tank skips, fill period and non-pooled week/month summaries;
- XW10 observed container categories;
- XW11 wet/dry source distinction;
- packaged-water W2 routing;
- missing/future responses, duplicate/out-of-frame households, invalid weights and invalid profile digest;
- no composite score.

Required external validation:
1. Test against the exact original JMP questionnaire and each chosen national survey adaptation, including enumerator instructions and skip patterns.
2. Reproduce official survey-tabulated weighted category totals using independent survey software where legally accessible microdata permit.
3. Run leave-one-country, survey-round, season and source-modality holdouts.
4. Have a survey statistician review weights, skip logic, missingness and design variance before making any population-level interval claim.
5. Keep national statistical office/JMP estimates as comparators; do not call this an official JMP result.

All current cases are author-generated synthetic controls. No field sample, official microdata, national survey estimator or design-based variance is included.

## References

- WHO/UNICEF JMP, *Core questions on drinking water, sanitation and hygiene for household surveys: 2018 update*, especially W1/W2/W3/W4/W5 and expanded questions W3/W4, XW1–XW12, pp. 8–10 and 17–19: https://data.unicef.org/wp-content/uploads/2020/04/JMP-2018-core-questions-for-household-surveys-1.pdf
- WHO/UNICEF JMP, *Progress on household drinking water, sanitation and hygiene 2000–2024: special focus on inequalities* (2025), Annex 1, country and regional estimation methods: https://data.unicef.org/wp-content/uploads/2025/08/jmp-2025-wash-households-launch.pdf
- WHO/UNICEF JMP estimation methods: https://washdata.org/topics/methods/estimation-methods
