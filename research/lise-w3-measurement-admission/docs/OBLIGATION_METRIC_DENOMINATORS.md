# Service-obligation metric definitions and denominator protocol v0.1

This document defines a conservative evaluation contract for selected requirements in the South African revised compulsory water-service standards (Government Gazette 52814, 6 June 2025). It is a benchmark crosswalk, not legal advice, a regulator-issued interpretation, or a compliance certificate.

## Non-negotiable denominator rules

1. Freeze the expected household-connection roster, incident roster, sample-point roster or sensor/test roster independently of the measured outcome.
2. Publish the roster version, scope, reporting period, inclusion/exclusion rules and custodian.
3. Missing meters, missing timestamps, inaccessible test points, unclosed incidents and incomplete observation intervals remain visible. They are not silently removed from denominators.
4. For every reported fraction, publish numerator, denominator, missing/unknown count, invalid count, coverage, and the lower/upper bound implied by unknowns.
5. Unexpected records are not silently discarded; they signal an incomplete or inconsistent expected roster.
6. Preserve household/connection, DMA/supply-zone and city-wide aggregation as separate layers. City or zone averages must not imply each household meets a basic-service obligation.
7. A work-order closeout, an operator statement and an independent observation are separate evidence propositions.
8. These statutory thresholds are not interchangeable and must not be summed into one composite score.

## Exact obligation profiles

### 6 kL per household per month — clause 2(2)(a)

For each eligible active household connection and calendar month, evaluate delivered volume in kL. The expected denominator is the independently maintained active-connection roster multiplied by the reporting month. A qualified observation of at least 6 kL meets this specific volume threshold. A missing/unqualified meter record is indeterminate, not a zero-volume assertion and not a pass. Report the volume distribution and proportion of expected household-months with complete evidence separately.

### 10 L/min minimum flow — clause 2(2)(b)

Use a declared test protocol at the user connection. The denominator is the predeclared test roster, including failed, inaccessible and missed tests. A pressure reading is not a flow measurement. Report instrument, calibration, test duration, method, quality and any selection bias in tested connections.

### 358 availability days — clause 2(2)(c)

Use a connection-scoped service-state series and full calendar-year roster. The meaning of an available service day, partial-day interruptions and any permitted exclusions must be fixed by the competent owner/regulator before testing. Unknown intervals remain unknown, not available. Publish connection-level and distributional results.

### No interruption longer than 48 consecutive hours — clause 2(2)(d)

Retain every outage interval and its start/end or censoring state. Missing event start/end or incomplete state coverage is indeterminate. Do not use an annual availability percentage to hide an outage exceeding 48 consecutive hours.

### Applicable SANS 241 quality requirements — clause 2(2)(e)

Keep parameter-specific sample-point/time/method results. The required SANS 241 edition, limits, methods, sampling frequency, detection limits, laboratory competence and chain of custody must be specified. This benchmark does not invent a single quality score or calculate compliance without the applicable standard's detailed parameter criteria and qualified lab evidence.

### Leak repair within 48 hours of awareness — clause 16(1)

t0 is the documented awareness time, not an inferred physical leak-start time. Evaluate repair_completion_reported_at - aware_at <= 48h over the complete detected/reported leak cohort. Keep reported work-order completion separate from independent physical repair verification and downstream service restoration. Incidents with no completion after the deadline are known misses; an incident still within its deadline is pending; missing timestamps are indeterminate.

### 95% of bursts isolated within four hours of awareness — clause 16(2)

The denominator is every detected/reported pipe burst in the complete cohort. t0 is awareness time and the stop event is qualified isolation time. Calculate the conservative lower bound as confirmed on-time isolations / complete expected incident cohort and upper bound as (confirmed on-time + pending/indeterminate) / cohort. If the lower bound is at least 0.95, the numeric proportion is met even under conservative treatment of unknown incidents; otherwise if the upper bound is below 0.95, the threshold is missed; otherwise the result is indeterminate. An incomplete incident roster prevents any compliance pass.

### Pressure-management programme, 20–90 m — clauses 16(6)–(7)

The source wording requires a pressure-management programme in the specified range and control of domestic-connection pressure where it could exceed 90 m. Report pressure-head distributions, duration/count of excursions, locations, calibrated instrument coverage and controller states. This profile does not invent a universal percentage-of-readings pass threshold. Sparse pressure loggers do not automatically represent every connection.

### Monthly water balance and quarterly reporting — clause 17

Keep daily abstraction/treatment quantities and supplied volumes per WSA-defined supply zone, meter inventories, in-situ verification/calibration evidence, monthly water-balance components and quarterly submission receipts. Do not invent an allowable residual or silently reclassify consumption as system input. Use the applicable IWA water-balance method and document estimates/uncertainty.

## Evaluator behaviour

src/obligation_metrics.py implements two generic, denominator-explicit building blocks: per-subject minimum threshold, and elapsed-time cohort threshold. It refuses to pass an incomplete expected roster, duplicate expected identifiers, duplicate records or unexpected records. It preserves unknown/pending events and calculates lower/upper rates. It does not calculate service availability, outage reconstruction, SANS 241 quality, pressure programme compliance, complete IWA balances or quarterly regulatory submissions; those require owner-defined methods and exports.

## Source

Government Gazette 52814, Revised Compulsory National Water and Sanitation Services Standards, 6 June 2025:
https://www.gov.za/sites/default/files/gcis_document/202506/52814gon6292.pdf
