# LISE S15 — Johannesburg Water Vertical: Evidence Admission and Claim Boundaries v0.1

**Date:** 17 December 2026  
**Status:** Proposed cross-owner binding; owner review pending.  
**Programme owner:** LISE-INTEG-001 / #6113.  
**Vertical owner:** CivBench / Symtropy #3319.  
**Scope:** Admit public aggregate water evidence and model-owner artifacts into the S15 benchmark without conflating accounting, simulation, utility reporting, or measured service.

## Decision

Johannesburg water-resilience is a suitable first S15 **evidence-classification and model-conformance vertical**. It is not yet a field-observed service benchmark.

The current owner work supplies three useful evidence classes:

1. **Independent accounting reference:** CivBench water-core PR #3320, a small, one-settlement, one-tick stock-flow oracle. Its exact-head dedicated research-crate workflow and repository CI have passed at head `40bf3ad0acd2e1f70b15e0ca598a12333a494483`. It checks declared accounting identities and event semantics. It is not a hydraulic solver or a sensor.
2. **Synthetic model-path evidence:** CivDyn causal-path PR #3803 and integrity extension PR #8152. The latest #8152 head `312543a49a64d623ae3f7e85f22c1db729e735df` passed its exact-head workflow run #50024902412. Its output receipt binds an exact synthetic one-tick scenario and output bytes. The verifier itself says its claim ceiling is synthetic model-path conformance only. A digest proves byte identity, not publisher identity or truth.
3. **Public aggregate utility/regulatory evidence:** CivBench Johannesburg evidence pack PR #3371. Its evidence register currently contains 58 observations and 18 source records. All source records are marked `content_digest_status: not_snapshotted`. PR #3371 is still draft/open at head `d3c968f000d897b54bc976165e7584f7fde92338`; its CI pass is not an owner-approved source contract or field validation.

There is currently no owner-approved operational telemetry export or independently sampled field-measurement artifact in the reviewed package. Therefore no case may be scored as a directly observed household/zone delivery outcome merely because one of the above artifacts exists.

## Four-tier claim model

| Tier | Evidence | Permitted proposition | Not permitted |
|---|---|---|---|
| W0 — accounting reference | #3320 water-core | The reference arithmetic preserves its declared stock-flow and demand accounting under its specified event-order profile | Hydraulic correctness, real supply, household service |
| W1 — synthetic model path | #3803/#8152 | The declared synthetic model path was executed under matched declared inputs and its output bytes match the receipt | Empirical causal effect, calibrated Johannesburg performance, real service delivery |
| W2 — public aggregate report | #3371 evidence register and its cited official reports | A named institution/regulator reported a named aggregate metric for a defined period, subject to that metric's stated assurance and source limitations | Per-household continuity, zone pressure, independently observed delivery, or causal effect |
| W3 — operational/field measurement | Not supplied in the current pack | A measurement source supports a bounded proposition at a specified place, time, unit, method and coverage | Extrapolation beyond measured geography/time/population, or causal attribution without a design |

The tiers are **not a simple linear trust ranking**. Each source is admissible only for the proposition it actually measures or reports. An official report can be authoritative about what the utility reported while not independently proving the physical event that the report summarizes.

## Public aggregate evidence: useful, but carefully scoped

The source-backed Johannesburg register includes the following examples:

| Observation | Reported value | Correct interpretation | Claim ceiling |
|---|---:|---|---|
| FY2022/23 DWS Johannesburg water balance | NRW 48.2%; SIV 634,461,668 m³/year; revenue water 328,709,771 m³/year; NRW volume 305,751,897 m³/year; 280 L/capita/day; ILI 9.3 | Regulator-published municipal water-balance values for that reporting period | Aggregate water-balance reference; not household continuity |
| FY2023/24 Johannesburg Water annual-report financial statement | NRW 46.18%, with physical losses 24.83%, commercial losses 9.66%, and unbilled authorised consumption 11.69% | A decomposition of different water-balance components; NRW is not synonymous with physical pipe leakage | Utility-reported annual aggregate under the source register's financial-statement assurance class |
| FY2024/25 Johannesburg Water report | NRW 44.79% in the financial high-level note; service-delivery chapter explicitly calls the rounded 44.8% value unaudited | Treat this as a utility-reported management value, not as a like-for-like audited observation | Reported annual NRW only, with that assurance caveat |
| FY2024/25 consumption table | 632,176,326 kL | Reported customer consumption, not system input volume | Utility-reported consumption, not a system-wide water balance |
| FY2024/25 meter-reading submission | 90.29% | Percentage of actual meter readings submitted for billing | Billing-process indicator, not meter coverage, accuracy or continuity |
| FY2024/25 installed leak-detection sensors | 125 sensors | Reported installation output | Not sensor accuracy, detected leaks or verified repairs |
| FY2024/25 pressure management | 51 smart pressure controllers installed to date | Reported installed equipment | Not pressure compliance or reduced leakage |
| FY2024/25 minimum-night-flow savings | 5,918 ML/year potential | Utility-reported potential estimate | Not achieved or independently measured savings |
| 2021/22 No Drop audit | Johannesburg score 72% | Regulatory assessment score for water conservation / demand-management capability | Not NRW, leakage, water quality or service-availability percentage |

The DWS 2023 benchmarking material says 88 water-services-authority datasets (61%) were received for 2022/23; the national report reports confidence classes across the received data. This means the register must preserve source-specific completeness and confidence instead of assuming every municipality's input has equal precision. The Johannesburg table row does not receive an explicit separate confidence grade in the cited summary.

The two Johannesburg Water annual-report periods are not interchangeable. The FY2024/25 service-delivery chapter explicitly describes the 44.8% NRW value as unaudited. Its monthly consumption table must not be relabelled as system input. Installed sensors, controllers, expenditure, replacement lengths and potential savings are inputs/outputs/activity indicators—not proof of the downstream service outcome.

## What the current S15 scenario may test

### Admissible immediately

- Exact preservation of source, reporting period, units, geographic/system scope and assurance class.
- Rejection of incompatible comparisons (for example, NRW versus physical losses; customer consumption versus system input; No Drop score versus NRW).
- Arithmetic cross-checks where all components and denominators are present and definitions align.
- The #3320 reference accounting identities under each explicitly named event-order profile.
- Deterministic replay and integrity of the #3803/#8152 synthetic model-path artifacts.
- Whether the S15 composer keeps modelled service, public reported aggregate metrics and field observations in separate claim slots.
- Explicit `NOT_SNAPSHOTTED`, `NOT_ASSESSED`, `UNAUDITED`, `PARTIAL` and `INDETERMINATE` states; never default a missing source digest or assurance field to a positive status.

### Not admissible yet

- Claims that the modeled reservoir-to-household transfer reflects Johannesburg's real hydraulic network.
- Claims of improved supply continuity, pressure, water quality, household access or equitable distribution.
- Claims that installing sensors caused the reported NRW change.
- Claims that a modelled cascade is an observed disruption or recovery trajectory.
- Claims of causal institutional impact, unless a pre-registered intervention/counterfactual and suitable measured outcomes exist.

## Minimum W3 measurement contract

Before a service outcome is labelled independently observed, the application-specific measurement owner must supply:

1. **Owner and authority:** source organization, named system/asset boundary, lawful basis for sharing, responsible data custodian and exact export reference.
2. **Artifact provenance:** raw/immutable source artifact, cryptographic digest, export time, measurement time range, schema/profile version, extraction and normalization method, and custody history.
3. **Measurement semantics:** metric, unit, sign convention, aggregation rule, sampling interval, calibration/verification status, instrument identity and uncertainty.
4. **Spatial/temporal coverage:** zone/DMA/asset or population scope; start/end and timezone; gaps, missing intervals, estimated values and known outages.
5. **Expected-action coverage:** the independently declared set of required service obligations/actions and how each maps to the observed series. A complete-looking log cannot define its own expected coverage.
6. **Source dependencies:** common sensor, meter, operator, communications, clock, data platform, upstream source and verifier dependencies; unknown relationships remain unknown.
7. **Claim mapping:** exact obligation version, service threshold, quantity/quality/continuity criterion, resource path, operation identity and evaluation cutoff.

For a first bounded **quantity/continuity** study, useful records would include system-input and district-metered-area volumes, reservoir/zone levels, pressure and flow traces, outage/interruption intervals, customer/zone coverage, and independently maintained service-obligation windows. For a **drinking-water quality** study, use sampling location/time, analyte, method, detection limit, laboratory competence, chain of custody, applicable standard and the exact regulatory monitoring record. These are different measurement programmes and should not be fused into one generic service score.

Do not ingest identifiable household meter data by default. Prefer zone-level or appropriately aggregated records, documented access controls and retention limits. If the utility will not supply the source artifacts, mark W3 unavailable; public aggregate W2 data remain useful for a retrospective descriptive benchmark.

## Ownership and composition

- Symtropy #3319 owns CivBench scenario cross-check and matched policy conditions.
- Symtropy PR #3320 / #3361 owns the small water-accounting reference and event-order semantics.
- Symtropy PR #3803 / #8152 owns the synthetic matched causal-path and artifact-integrity slice.
- Symtropy PR #3371 owns the source-grounded Johannesburg public evidence register.
- Symtropy #378 / PR #3391 remains the production resource-ledger state owner.
- Sol-Atlas #139/#144/#147/#174 owns the relevant EPANET, water-power and field/localisation reference work; the one-tick water core must not be presented as a hydraulic model.
- Mycelix #4814 owns physical production/input-output dependencies; #2953/#3117 and #6136 own authority/operation lineage; #6140 owns evidence provenance/coverage assessment.
- Mycelix #6113 owns LISE programme composition and benchmark orchestration.

LISE consumes these artifacts through explicit, version-pinned references. It must not create a competing water ledger, hydrology solver, sensor service, evidence store or authority engine.

## Proposed acceptance gates for the water vertical

1. **W0 conformance:** both event-order profiles preserve stock conservation, demand accounting, non-negative quantities, capacity bounds, determinism and failure atomicity; use the existing independent oracle and exact-head CI evidence.
2. **W1 reproducibility:** all model-path arms bind identical exogenous snapshots; exact output artifact digest verifies; the synthetic claim ceiling remains attached to every receipt.
3. **W2 source fidelity:** every imported observation retains original source ID, publication and reporting periods, metric definition, units, assurance, denominator, coverage and snapshot status; no invalid cross-period or cross-metric aggregation.
4. **W3 admission:** no observed-service label until the measurement owner and artifact meet the seven-part contract above and #6140 evidence-coverage/dependency checks are supplied.
5. **Causal claim:** no effect claim from a model-only path or aggregate before/after comparison; require an explicit intervention, counterfactual, exogenous controls, pre-registered analysis and independently measured outcome.

No single aggregate water/institution score is permitted.

## Current exact-head evidence snapshot

| Artifact | Current status | Exact evidence |
|---|---|---|
| Symtropy PR #3320 | Open draft; exact-head research-crate and CI runs passed | Head `40bf3ad0acd2e1f70b15e0ca598a12333a494483`; PR workflow runs #24 and #9362 |
| Symtropy PR #3803 | Open draft; exact-head run passed | Head `61363bd8f334a55bbb125ce1fbd9f08d2913c4c4`; run #98 |
| Symtropy PR #8152 | Open draft; exact-head integrity run passed | Head `312543a49a64d623ae3f7e85f22c1db729e735df`; run #115 / GitHub run #50024902412 |
| Symtropy PR #3371 | Open draft; exact-head CI passed | Head `d3c968f000d897b54bc976165e7584f7fde92338`; CI run #9219; source documents not snapshotted |
| Mycelix PR #6108 | Open; latest LISE exact-head Mycelix CI queued at time of this note | Head `8501cd1ea1bef4538f31f713b89f44bf6b395a5c`; run #50076648332 queued |

A completed workflow pass proves only the checks actually executed on that exact head. It does not imply merge, owner approval, field measurement or empirical validity.

## References

- LISE composition programme: https://github.com/Luminous-Dynamics/mycelix/issues/6113
- Mycelix PR #6108: https://github.com/Luminous-Dynamics/mycelix/pull/6108
- Symtropy CivBench #3319: https://github.com/Luminous-Dynamics/symtropy/issues/3319
- Water accounting oracle PR #3320: https://github.com/Luminous-Dynamics/symtropy/pull/3320
- Water event-order semantics #3361: https://github.com/Luminous-Dynamics/symtropy/issues/3361
- Synthetic causal path PR #3803: https://github.com/Luminous-Dynamics/symtropy/pull/3803
- Output integrity PR #8152: https://github.com/Luminous-Dynamics/symtropy/pull/8152
- Johannesburg public evidence pack PR #3371: https://github.com/Luminous-Dynamics/symtropy/pull/3371
- DWS No Drop report: https://www.dws.gov.za/Projects/wueew/documents/webinfo/ND_2023_Report.pdf
- Johannesburg Water FY2024/25 Integrated Annual Report: https://www.johannesburgwater.co.za/wp-content/uploads/2026/05/Annual-Report-2425.pdf
