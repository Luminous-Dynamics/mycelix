# LISE S15 W3 Measurement Admission — Research Reference

A fail-closed structural validator for candidate water-service measurement packages, with exact binding to a frozen statutory-obligation registry.

## Claim ceiling

The validator emits READY_FOR_OWNER_REVIEW, BLOCKED or INDETERMINATE. Every output hard-codes `w3_admitted=false`. It does not authenticate publishers, prove physical truth, authenticate calibration labs, establish source independence, decide legal applicability, or verify service delivery.

## Local run

Install `jsonschema` using `python3 -m pip install -r requirements-dev.txt`, then run:

```bash
./run_all.sh
```

The 27-case W3 development panel is synthetic with a public author-generated oracle. The test suite includes the structural-admission, obligation-metric, exact-binding and strictness suites, plus 25 global scheduled-availability tests, 26 JMP W5 household-sufficiency tests, 40 JMP expanded-household-water tests and 16 JMP 2025 safely-managed aggregation tests. All are synthetic development controls, not field validation.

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

## JMP expanded household water experience

`src/global_jmp_expanded_water.py` summarizes W3/W4 and XW1–XW11 as separate survey variables. It preserves household weight × de jure household size versus direct population weights, question-specific eligible denominators, distinct structural skips, not-asked/not-applicable/no-response/don't-know states, and weighted category/numeric summaries. W4 "members do not collect" remains distinct from zero minutes. XW9 refill-count means are split by last-week versus last-month reference period; no pooled mean is emitted.

The module is bound to `global/jmp_drinking_water_source_crosswalk_v0.1.json` and `global/jmp_expanded_household_water_mapping_v0.1.json`, with schema-validated example input and exact SHA-256 digests checked by the bundle validator. The JMP 2018 source mapping covers W3/W4 and XW1–XW11. XW12 point-of-consumption water-quality testing remains a separate method. This is not official JMP estimation, a full SDG 6.1.1 indicator, design-based survey inference, or an affordability assessment.

See [expanded JMP evaluator method](../../docs/research/JMP_EXPANDED_HOUSEHOLD_WATER_EVALUATOR_v0.1.md).

## JMP 2025 safely-managed component cross-check

`src/global_jmp_safely_managed.py` implements only the arithmetic crosswalk from three already-estimated criterion proportions among improved-source users to three population shares and their minimum. It validates the simplified JMP 2025 country coverage gate (80%) and regional/global safely-managed criterion coverage gate (30%) separately. It does not run the JMP trend regressions, source selection, imputation, urban/rural combination, country consultation or official estimates, and it does not implement the distinct regional/global 50% basic-service data-coverage gate. The helper intentionally requires all three component estimates to calculate the minimum; missing components remain INDETERMINATE even though the official JMP country method has a more detailed availability rule (quality data plus at least one of accessibility/availability).

The method profile and example are `global/jmp_2025_safely_managed_method_v0.1.json` and `global/examples/jmp_2025_safely_managed_aggregation_input_example_v0.1.json`. The bundle validator checks the schemas and exact method-profile digest. Incomplete components remain INDETERMINATE; this helper never invents or imputes a missing criterion.

See [JMP 2025 aggregation crosswalk](../../docs/research/JMP_2025_SAFELY_MANAGED_AGGREGATION_CROSSWALK_v0.1.md).

## Obligation registry v0.3

`obligations/sa_water_obligations_v0.3.json` contains 50 separate obligation records spanning Regulations 2–5, 16–17 and 27. The exact profile version and SHA-256 digest, stable obligation ID, metric code, unit and scope level are bound in each measurement package. Stale profile IDs, digest mutations, unknown obligations, mismatched metric/unit and invalid spatial aggregation are blocked.

Only three metric codes currently have generic executable evaluators:
- household-month delivered volume;
- leak repair elapsed time;
- burst isolation elapsed time.

Every other obligation resolves to `UNSUPPORTED`, not a pass. The W3 validator always keeps admission false. The profile is a benchmark crosswalk, not a legal compliance certificate.

See [v0.3 full obligation crosswalk](../../docs/SA_SERVICE_OBLIGATION_PROFILES_v0.3.md), [registry binding design](../../docs/OBLIGATION_REGISTRY_BINDING.md), [dataset crosswalk](../../docs/CIVBENCH_WATER_DATASET_CROSSWALK_v0.1.md) and [operational benchmark protocol](../../docs/OPERATIONAL_BENCHMARK_PROTOCOL.md).


Each W3 package now binds exact obligation ID, profile ID and registry SHA-256, plus metric, unit and spatial scope. Unsupported evaluator status is explicit and never becomes PASS.
