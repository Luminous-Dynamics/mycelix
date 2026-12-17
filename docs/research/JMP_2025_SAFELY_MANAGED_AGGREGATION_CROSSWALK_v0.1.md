# JMP 2025 safely-managed drinking-water aggregation crosswalk v0.1

**Status:** Method crosswalk and bounded arithmetic component; not an official JMP implementation, national estimate or SDG indicator release.  
**Method profile:** `global/jmp_2025_safely_managed_method_v0.1.json`  
**Code:** `src/global_jmp_safely_managed.py`  
**Tests:** `tests/test_global_jmp_safely_managed.py`

## 1. Why this is a separate workstream

The 2025 WHO/UNICEF JMP report's Annex 1 describes the statistical method used to estimate household WASH service levels. It is not equivalent to running the household questionnaire against a single year's microdata.

For country-level indicators, the JMP fits trend models to input data from 2000 onward:
- With one data point, or two data points less than five years apart, it uses a simple average extended four years beyond the latest data point.
- With at least two data points spanning five years or more, it uses ordinary least squares linear regression, extrapolating up to two years forwards and backwards from the last data point and extending estimates up to four additional years.
- Country-level estimates are only published when data are available for at least 80% of the relevant population.

These procedures require the original observation history, source selection, population projections, geography, urban/rural strata and the JMP's estimation decisions. The LISE household microdata summaries do not recreate them.

## 2. Safely managed drinking-water criteria

The JMP separately estimates, among people using improved drinking-water sources, the proportions whose service is:
1. accessible on premises;
2. available when needed;
3. free from contamination.

Each criterion proportion is multiplied by the estimated proportion of the total population using improved drinking-water sources. That produces three population-share estimates:

[
P_{on_premises}=P_{improved}	imes R_{on_premisesmid improved}
]

[
P_{available}=P_{improved}	imes R_{availablemid improved}
]

[
P_{quality}=P_{improved}	imes R_{qualitymid improved}
]

The safely-managed estimate is the **minimum of these three population shares**. This is non-compensatory: a high quality percentage cannot compensate for a smaller on-premises or availability share.

The report says the JMP only produces a country-level safely-managed drinking-water estimate where water-quality data and at least one of the other two criteria (accessibility or availability) are available. The full country data/estimation workflow is responsible for handling the source evidence and any incomplete-component case. This v0.1 arithmetic helper intentionally does **not** guess, impute, set to zero or set to one when one of the three criterion estimates is missing; it returns an incomplete state.

## 3. Regional/global coverage rules are different

Do not confuse these reporting rules:
- Regional/global **basic** WASH estimates are only reported where actual data cover at least 50% of the relevant regional or global population.
- Regional/global **safely-managed elements** are calculated where actual data cover at least 30% of the relevant population.
- For safely-managed drinking-water criteria, the report calculates weighted averages among urban, rural and national populations where data cover at least 30% of the regional population using improved drinking water. Those criterion ratios are then multiplied by the improved-source population share and combined using the minimum-of-three rule.

The 80% country-level gate, 50% basic regional/global gate and 30% safely-managed regional criterion gate have different scopes and denominators. They are not interchangeable. None of them is a global legal entitlement or a universal sample-size requirement for every local study.

## 4. What the LISE component implements

`aggregate_jmp_2025_safely_managed_components` is a bounded arithmetic cross-check. It accepts:
- declared scope (country or regional/global);
- improved-source population share;
- three conditional criterion proportions among improved-source users;
- per-criterion data availability;
- the relevant coverage metadata;
- exact method-profile ID and SHA-256 syntax binding.

It validates the simplified country 80% or regional/global 30% coverage gate, multiplies each conditional criterion proportion by the improved-source population share and takes the minimum. It rejects boolean/string/non-finite/out-of-range proportions and invalid method bindings.

It does not:
- fit the JMP OLS regressions or simple averages;
- choose or adjudicate input data sources;
- calculate survey design weights or variance;
- implement urban/rural modelling and combination;
- perform country consultation, population projections or official imputation;
- resolve incomplete criteria through the official JMP data process;
- calculate basic service estimates or apply their separate 50% gate;
- claim to produce an official JMP or SDG 6.1.1 result.

The output claim ceiling is `JMP_2025_SAFELY_MANAGED_COMPONENT_ARITHMETIC_CROSSCHECK_ONLY`.

## 5. Test gates

The committed synthetic tests exercise:
- three population shares are computed separately;
- minimum-of-three versus weighted-average mutation;
- country coverage at and below 80%;
- regional coverage at and below 30% by criterion;
- no swapping country and regional coverage gates;
- the published condition of water-quality data plus at least one of access or availability;
- incomplete three-component input is not imputed by this helper;
- finite, non-boolean and bounded shares;
- exact method profile binding and valid scope.

A wider external benchmark should compare the final official estimates with published JMP country and regional values for the same reference year. It must preserve the source vintages, strata, regression/extension method, data availability coverage and the published scope. A method component match is not enough to claim full trend reproduction.

## References

- WHO/UNICEF JMP, *Progress on household drinking water, sanitation and hygiene 2000–2024: special focus on inequalities* (2025), Annex 1, especially “Data analysis and country estimates” and “Regional and global estimates”, pp. 105–110: https://data.unicef.org/wp-content/uploads/2025/08/jmp-2025-wash-households-launch.pdf
- WHO/UNICEF JMP estimation methods: https://washdata.org/topics/methods/estimation-methods
