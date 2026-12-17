# LISE S15 W3 Measurement Admission — Research Reference

A fail-closed structural validator for candidate water-service measurement packages, with exact binding to a frozen statutory-obligation registry.

## Claim ceiling

The validator emits READY_FOR_OWNER_REVIEW, BLOCKED or INDETERMINATE. Every output hard-codes `w3_admitted=false`. It does not authenticate publishers, prove physical truth, authenticate calibration labs, establish source independence, decide legal applicability, or verify service delivery.

## Local run

Install `jsonschema` using `python3 -m pip install -r requirements-dev.txt`, then run:

```bash
./run_all.sh
```

The 27-case W3 development panel is synthetic with a public author-generated oracle. The test suite includes the structural-admission, obligation-metric, exact-binding and strictness suites, plus 25 global scheduled-availability evaluator tests, 26 JMP W5 household-sufficiency evaluator tests and 39 expanded XW5–XW9 household survey tests and 40 drinking-water sampling coverage tests and 34 W3/W4 accessibility and collection-burden tests. All are synthetic development controls, not field validation.

## Global service-availability evaluator

`src/global_service_availability.py` measures qualified AVAILABLE/UNAVAILABLE time only inside predeclared expected-service windows at one declared modality and service boundary. Missing time and unqualified observations remain UNKNOWN; future-observed evidence is excluded from historical as-of results. It reports time-weighted, equal-service-unit and worst-unit bounds.

The evaluator has **no global pass threshold**. It returns MEASURED_NOT_EVALUATED unless a local threshold binding supplies a profile ID, profile digest, rule ID, threshold fraction and explicit aggregation mode. The digest is syntax-checked by this module; upstream registry resolution must verify it against authoritative profile bytes and local applicability.

This operational interval measure is not the JMP household-reported "available when needed" criterion, which concerns whether households can access sufficient quantities when needed. It also does not establish water quality, sufficiency, collection burden, affordability, legal compliance or physical truth.

The input contract is `global/schemas/scheduled_window_availability_input_v0.1.schema.json`; a sample is at `global/examples/scheduled_window_availability_input_example_v0.1.json`. The bundle validator checks this schema and example. The evaluator's unittest module is automatically discovered by `run_all.sh`.

## JMP W5 household sufficiency evaluator

`src/global_household_w5.py` summarizes the JMP W5 household-reported sufficiency response among households mapped to improved drinking-water sources. It supports either a household survey weight multiplied by de jure household size, or a direct population weight (never both), and keeps don't-know, not-asked, refused, missing and future interview responses in the unknown part of the population-weight denominator.

The evaluator reports known-response coverage, conservative lower/upper sufficient-share bounds and a descriptive Kish effective sample size. It does not estimate design-based variance, produce a confidence interval, implement the official JMP national estimation/regression process, or calculate complete SDG 6.1.1.

The W5 input contract and example are at `global/schemas/jmp_w5_household_sufficiency_input_v0.1.schema.json` and `global/examples/jmp_w5_household_sufficiency_input_example_v0.1.json`. The versioned W1 source mapping is `global/jmp_drinking_water_source_crosswalk_v0.1.json`; normalized W5 response mapping is `global/jmp_w5_response_mapping_v0.1.json`. The bundle validator checks the schemas, examples, code uniqueness and exact profile digests. Operational scheduled-window availability, JMP household sufficiency, XW7 continuity and network-supply hours remain separate measures.

See [JMP W5 evaluator method](../../docs/research/JMP_W5_HOUSEHOLD_SUFFICIENCY_EVALUATOR_v0.1.md).

## JMP expanded household drinking-water questions XW5–XW9

`src/global_household_expanded.py` summarizes the 2018 JMP expanded questions separately:
- XW5 categorical perceived availability frequency (five-level or binary profile);
- XW6 single main reason for insufficiency, only after core W5 = YES_AT_LEAST_ONCE;
- XW7 ordinal piped-supply hours band, only with a survey-mapped applicable population;
- XW8 reported days unavailable in the past month, with code 98 as don't know and conservative missing-data bounds;
- XW9 large tank presence/capacity/fill frequency/storage sufficiency, with WEEK or MONTH fixed at survey-round level and explicit applicability for intermittent-supply survey contexts.

Each question has a separate eligible denominator and unknown-state treatment. W5, XW5, XW7, XW8, network uptime and interval telemetry are not interchangeable. XW6 "too expensive" alone does not establish affordability. The expanded method does not calculate design-based variance or SDG 6.1.1.

The input schema/example are at `global/schemas/jmp_expanded_household_water_input_v0.1.schema.json` and `global/examples/jmp_expanded_household_water_input_example_v0.1.json`; the mapping profile is `global/jmp_expanded_response_mapping_v0.1.json`. See [XW5–XW9 method specification](../../docs/research/JMP_EXPANDED_XW5_XW9_EVALUATOR_v0.1.md).

## JMP W3/W4 household accessibility and collection burden

`src/global_household_accessibility.py` follows the versioned W1/W2 source-code skip paths for:
- W3 source location (own dwelling / own yard-plot / elsewhere);
- W4 total single round-trip collection time including queuing;
- members-do-not-collect (000), don't-know (998), numeric minutes and no-response states.

The skip mapping is keyed by both W1/W2 and source code: W1 codes 13/14 route directly to W4, while W2 13/14 ask W3 and then W4 when W3=ELSEWHERE. W1 bottled/sachet codes 81/82 route to W2; their W2 source is a separate secondary-use measure and cannot be used to infer premises for the W1 drinking-water source. The source skip map is keyed by both W1/W2 and source code: W1 codes 13/14 route directly to W4, while W2 codes 13/14 ask W3 and then W4 when W3=ELSEWHERE. W1 packaged sources 81/82 route to W2; W2 observations are a separate secondary-use scope and cannot establish premises for the W1 drinking-water source. Valid instrument skips are excluded from the missing-response list. The evaluator distinguishes source-category on-premises (codes 11/12) from a household's reported W3 location, and leaves W4-only and W3/W4-skip paths as `NOT_ESTABLISHED_BY_W3`, not off-premises. It reports conservative population bounds, W3/W4 eligible denominators, and W4 round-trip minutes. “Members do not collect” is not zero minutes.

The mapping/input schemas and example are `global/schemas/jmp_w3_w4_accessibility_mapping_v0.1.schema.json`, `global/schemas/jmp_w3_w4_household_accessibility_input_v0.1.schema.json`, `global/jmp_w3_w4_accessibility_mapping_v0.1.json` and `global/examples/jmp_w3_w4_household_accessibility_input_example_v0.1.json`. The bundle validator checks exact survey-design, source-crosswalk and skip-mapping profile bindings, source-code classes and survey round.

See [W3/W4 accessibility method](../../docs/research/JMP_W3_W4_HOUSEHOLD_ACCESSIBILITY_EVALUATOR_v0.1.md) and [issue #7049](https://github.com/Luminous-Dynamics/mycelix/issues/7049).

## Complex household survey design and variance contract

Survey point estimators preserve population weights, question eligibility and unknown responses. They do **not** estimate design-based variance or confidence intervals. A weight alone is insufficient to reconstruct sampling variance for a stratified, clustered or multistage survey.

The design profile schema is `global/schemas/complex_survey_design_profile_v0.1.schema.json`, with a synthetic declaration at `global/examples/complex_survey_design_profile_example_v0.1.json`. It binds sampling frame, estimand unit, stages, strata/PSUs, inclusion probabilities, FPC, weight construction, missing-data policy, domain handling and either Taylor or replicate-weight method metadata. The example deliberately sets `variance_method=NOT_ESTIMATED` and has no variance settings.

See [survey design variance adapter specification](../../docs/research/SURVEY_DESIGN_VARIANCE_ADAPTER_v0.1.md) and [issue #7044](https://github.com/Luminous-Dynamics/mycelix/issues/7044). A future variance adapter must be compared against an independent survey-statistics oracle (e.g. R `survey` or official agency output) on frozen design fixtures before any standard error or confidence interval is emitted.

## Global multi-source household water-use graph

`global/schemas/source_use_graph_v0.1.schema.json` defines household-to-source-use relationships as separate, time-scoped edges. A household may have W1 primary drinking water, W2 secondary domestic-use water, an emergency source, seasonal rainwater and stored water without creating extra household denominators.

The frozen role/purpose mapping is `global/source_use_role_purpose_mapping_v0.1.json`; the synthetic example is `global/examples/multi_source_household_water_use_graph_example_v0.1.json`. The bundle validator checks mapping/profile digests, household/source/relation references and unique identifiers.

The graph preserves MAIN/SECONDARY/ALTERNATIVE/EMERGENCY/SEASONAL/STORED roles; DRINKING/COOKING/HYGIENE/OTHER_DOMESTIC/LIVESTOCK/AGRICULTURE purposes; valid-time and recorded-time; and separate use, availability, collection/delivery, premises and evidence states. W2 secondary sources never substitute for W1 drinking-water claims. Multiple edges do not multiply households or people in the population denominator.

See [Global multi-source household water-use graph](../../docs/research/GLOBAL_MULTI_SOURCE_HOUSEHOLD_WATER_USE_GRAPH_v0.1.md) and issue #7052.

## Global drinking-water sampling-plan coverage

`src/drinking_water_sampling_coverage.py` reconciles actual sample records against predeclared expected slots (system × sampling point × parameter × unit × planned time window × analytical method × required replicates). It separately reports observed, qualified, unqualified, missing, partial and QC-incomplete/failed coverage by system, point, parameter and period.

QC records never count as sampling slots. Extra samples are retained but cannot inflate coverage beyond the plan's required count. Samples must match the declared point, parameter, unit, method and time window; historical assessments ignore records recorded after the cutoff. The evaluator does not apply global health limits or issue a safe/compliant result; `safety_disposition` is always `NOT_EVALUATED`.

The input schema is `global/schemas/drinking_water_sampling_plan_v0.1.schema.json`, with a semantic profile at `global/drinking_water_sampling_plan_profile_v0.1.json` and a synthetic example at `global/examples/drinking_water_sampling_coverage_example_v0.1.json`. The profile explicitly defines no universal sampling frequency or numeric limit. The repository bundle validator checks the example's exact plan-profile digest, slot references, sample joins and QC references.

See [Global drinking-water sampling coverage evaluator](../../docs/research/GLOBAL_DRINKING_WATER_SAMPLING_COVERAGE_EVALUATOR_v0.1.md).

## Obligation registry v0.3

`obligations/sa_water_obligations_v0.3.json` contains 50 separate obligation records spanning Regulations 2–5, 16–17 and 27. The exact profile version and SHA-256 digest, stable obligation ID, metric code, unit and scope level are bound in each measurement package. Stale profile IDs, digest mutations, unknown obligations, mismatched metric/unit and invalid spatial aggregation are blocked.

Only three metric codes currently have generic executable evaluators:
- household-month delivered volume;
- leak repair elapsed time;
- burst isolation elapsed time.

Every other obligation resolves to `UNSUPPORTED`, not a pass. The W3 validator always keeps admission false. The profile is a benchmark crosswalk, not a legal compliance certificate.

See [v0.3 full obligation crosswalk](../../docs/SA_SERVICE_OBLIGATION_PROFILES_v0.3.md), [registry binding design](../../docs/OBLIGATION_REGISTRY_BINDING.md), [dataset crosswalk](../../docs/CIVBENCH_WATER_DATASET_CROSSWALK_v0.1.md) and [operational benchmark protocol](../../docs/OPERATIONAL_BENCHMARK_PROTOCOL.md).


Each W3 package now binds exact obligation ID, profile ID and registry SHA-256, plus metric, unit and spatial scope. Unsupported evaluator status is explicit and never becomes PASS.
