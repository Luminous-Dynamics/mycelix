# JMP expanded household drinking-water evaluator XW5–XW9 v0.1

**Status:** Research survey-summary method; not official JMP software, a national statistical release, a full SDG 6.1.1 estimate or legal compliance determination.  
**Code:** `research/lise-w3-measurement-admission/src/global_household_expanded.py`  
**Tests:** `research/lise-w3-measurement-admission/tests/test_global_household_expanded.py`

## 1. Source and exact question semantics

This implementation follows the WHO/UNICEF JMP 2018 expanded household questionnaire, printed pages 17–18 (PDF pages 17–18). The expanded question list is illustrative and intended to be used where resources and country survey design permit; it is not a universal mandatory question module.

| Variable | Question / response scale | Scope and important note |
|---|---|---|
| XW5 | “Is water always available from your main water source [W1]?” Always / most of the time / some of the time / rarely / don't know. A binary yes/no/don't-know variant is also allowed. | Follows W1, or W2 when packaged water is the main drinking-water source. This is a household-perceived frequency measure, not core W5 sufficiency or telemetry uptime. |
| XW6 | “What was the (main) reason you were unable to access sufficient quantities of water when needed?” Select one: source unavailable / too expensive / source inaccessible / other. | Follow-up to core W5. The JMP note says cost can be identified as a reported main barrier, but XW6 alone is not sufficient to assess affordability. |
| XW7 | “How many hours per day is water supplied on average [W1]?” 24 hours / 18–24 / 12–17 / 6–11 / less than 6 / don't know. | Typically only applies to piped supplies; national response categories may vary. Applicability must be mapped by the actual survey instrument. These are ordinal bands, not exact hours. |
| XW8 | “In the past month, for how many days was water from this source [W1] unavailable when needed?” Number of days / don't know (98). | Household-reported day count, not a precise outage event ledger. Follows W1, or W2 if packaged water is the main source. |
| XW9 | Whether the household has a large storage tank; tank capacity in litres / don't know (9998); number of fills in the last week/month / don't know (98); whether storage was insufficient to meet needs at any time in the last week/month (yes/no/don't know). | Used in contexts with intermittent supplies. The survey-wide storage reference period (week or month) is fixed and bound once per survey round. Tank absence makes tank follow-ups not applicable. |

## 2. Why these are separate measures

The global system preserves:
- **Core W5:** did the household lack sufficient quantities of drinking water when needed at least once in the last month?
- **XW5:** how frequently is water available from the main source?
- **XW6:** what is the one main reported reason for insufficiency?
- **XW7:** which ordinal band describes average piped-supply hours per day?
- **XW8:** how many days in the past month was the source unavailable when needed?
- **XW9:** does the household have a large tank, how large/how frequently filled, and was stored water ever insufficient?

They may be analysed together, but must never be substituted for one another. In particular, XW5 “always available” cannot overwrite core W5, XW7 cannot be converted into exact uptime, XW8 cannot be treated as a full outage log, and XW6 “too expensive” cannot be turned into a complete affordability indicator.

## 3. Survey input and source binding

Each run also binds a survey-design profile ID/digest and matching survey-round ID. The synthetic example uses a `NOT_ESTIMATED` variance profile, not an active variance estimator.

Each expected household binds:
- exact household ID;
- main availability source question (W1 or W2) and two-digit source code;
- versioned source classification (improved, unimproved, surface water, or review required);
- XW7 applicability from an approved survey-instrument mapping;
- XW9 applicability from the survey's intermittent-supply/storage module design;
- population weight or final household survey weight × de jure household size.

Each response binds response ID, household ID, survey round and timezone-aware interview time. Future interviews are ignored at the historical cutoff; the household remains in the expected denominator as missing-response evidence.

The survey-round input binds the exact source classification profile and the expanded response mapping profile by ID and SHA-256 digest. The response mapping also freezes the XW5 scale and the XW9 week/month reference period. The evaluator checks digest syntax and profile identifiers; upstream profile resolution must verify authoritative bytes and survey-instrument applicability.

## 4. Per-question eligibility and denominator

- **XW5:** every household in the declared W1/W2 frame. The selected survey round uses one fixed scale (five-level or binary); scales are not mixed.
- **XW6:** only households whose core W5 answer is YES_AT_LEAST_ONCE. Core W5 NO makes XW6 not applicable; core W5 don't-know/missing leaves reason eligibility unknown. XW6 is select-one.
- **XW7:** only households pre-classified APPLICABLE by the survey mapping. NOT_APPLICABLE and REVIEW_REQUIRED populations are reported separately, not silently added to its denominator.
- **XW8:** all in-scope W1/W2 households, with reported integer days (0–31), don't-know (98), not-asked and no-response kept distinct.
- **XW9:** only households where the survey mapping says the storage module applies. Within that population, tank yes/no/don't-know/not-asked is recorded. Tank follow-ups apply only to tank owners; no-tank weight is reported as not applicable. Review-required and unknown tank eligibility remain visible.

Every question publishes its own eligible weighted denominator, category weights/shares or numeric summary, response coverage and unknown weight. There is no cross-question imputation.

## 5. Numeric fields and bounds

### XW8 days unavailable

The evaluator preserves the reported integer day count from 0 to 31. Code 98 and missing/not-asked responses remain unknown. It reports a weighted mean lower bound with unknown responses treated as zero days and an upper bound with unknown responses treated as 31 days. These are missing-data bounds, not confidence intervals or an uptime percentage.

### XW9 capacity and fill counts

- Capacity: 1–9,997 litres; 9,998 is don't know.
- Fill count: 0–97; 98 is don't know.
- Fill count unit: fills per WEEK or per MONTH, fixed at survey-round level and included in the response mapping digest.
- Storage sufficiency: yes at least once / no / don't know.

The weighted numeric output reports lower/upper means with unknown values bounded by the maximum reportable value. These are conservative missing-data bounds, not design-based confidence intervals.

## 6. Failure and skip-pattern controls

The evaluator blocks:
- invalid/missing/duplicate household IDs, duplicate response IDs and out-of-frame respondents;
- unknown source classification or malformed W1/W2 source binding;
- invalid weight, household size or survey-round mismatch;
- invalid core W5 state used to determine XW6 eligibility;
- XW6 reason when the core W5 follow-up is not eligible;
- multi-select XW6 (the question is select-one);
- XW7 answer where the survey mapping says not applicable or unresolved;
- XW9 answer where the module is not applicable or its applicability is unresolved;
- tank capacity/fill/storage answer for a household that has no tank or whose tank status is unknown;
- malformed sentinels, out-of-range day counts, capacity and fill counts;
- mismatch between the survey-round storage period and the frozen mapping profile;
- non-timezone-aware/future/duplicate or unjoinable evidence.

NOT_APPLICABLE, NOT_ASKED, DONT_KNOW and NO_RESPONSE are not interchangeable. They remain separately reported or bounded.

## 7. Claim ceiling and limitations

This evaluator produces weighted descriptive summaries for the expanded XW5–XW9 survey variables only. It does not:
- calculate complete JMP safely managed drinking-water status or SDG 6.1.1;
- infer water quality, physical on-premises access, affordability or quantity sufficiency;
- reproduce JMP's national estimation, regression, quality integration or country consultation;
- calculate survey-design variance or confidence intervals;
- establish a nationally representative sample or legal compliance;
- replace event-level operational availability, network telemetry or field evidence.

Survey-design variance remains `NOT_ESTIMATED`. A separate validated design-based variance method needs strata, PSU/cluster IDs, final weights, sample design assumptions, finite population corrections or replicate weights as appropriate, and independent statistical review.

## 8. Benchmark suite

The 38 synthetic unittest controls include:
- frequency vs binary XW5 mapping, and explicit non-equivalence to core W5;
- XW6 W5 follow-up eligibility, select-one behaviour, don't-know, unknown eligibility and affordability claim ceiling;
- XW7 applicability and review-required scope, ordinal-band preservation and invalid skip;
- XW8 code 98, invalid day counts, unknown bounds and day-vs-hour distinction;
- XW9 tank presence with separate don't-know, not-asked and no-response states; module-level and no-tank skip handling; capacity/fill sentinels; interval binding; storage sufficiency and applicability;
- missing/future interviews, survey weights, duplicate/out-of-frame responses, source/applicability mapping and incomplete rosters.

Proposed gates:
- 100% rejection of frozen skip-pattern and variable-substitution negatives;
- zero silent conversion of unknown, not-asked or not-applicable into a favorable response;
- exact reproducibility of weighted response tables;
- per-question denominator, coverage, unknown weight and source/subgroup disaggregation published for every result;
- no global or SDG-compliance claim from XW5–XW9 alone.

These are proposed research gates, not achieved benchmark results.

## References

- WHO/UNICEF JMP, *Core questions on drinking water, sanitation and hygiene for household surveys: 2018 update*, expanded questions for drinking water, printed pages 17–18 (PDF pages 17–18): https://data.unicef.org/wp-content/uploads/2020/04/JMP-2018-core-questions-for-household-surveys-1.pdf
- JMP core question methods and expanded household question resources: https://washdata.org/topics/methods/core-questions
- JMP estimation methods: https://washdata.org/topics/methods/estimation-methods
