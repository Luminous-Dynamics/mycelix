# LISE S15 — South African water obligation metric denominators v0.2

**Source:** Government Gazette 52814, 6 June 2025.  
**Status:** Research crosswalk, not legal advice or compliance certification.

## Denominator protocol

Freeze the expected household-connection roster, incident roster, sample-point roster or sensor/test roster independently of observed results. Publish roster version, scope, period, inclusion/exclusion rules and custodian. Missing meters, timestamps, inaccessible tests, unclosed incidents and incomplete intervals remain visible; do not silently remove them. For each fraction, publish numerator, denominator, missing/unknown count, invalid count, coverage and conservative lower/upper bounds. Unexpected/duplicate records make the roster inconsistent. Preserve household, DMA/supply-zone and city-wide results separately. Do not create one composite service score.

## Obligation-level metric definitions

| Obligation | Primary denominator | Numerator / metric | Missing-data rule |
|---|---|---|---|
| 6 kL/household/month, cl.2(2)(a) | Independent active-connection roster × calendar month | Household-months with qualified delivered volume ≥6 kL | Missing/unqualified meter remains indeterminate, not a pass or an assumed zero |
| 10 L/min, cl.2(2)(b) | Predeclared connection/test roster, including missed/inaccessible tests | Qualified connection tests meeting ≥10 L/min | Missed test or absent calibration remains indeterminate |
| 358 service days/year, cl.2(2)(c) | Active connection roster × complete calendar year | Connection-days with service under an owner-approved availability definition | Unknown intervals are not counted as available |
| No interruption >48h, cl.2(2)(d) | Connection roster × complete outage-event coverage | Connections with no qualified interruption interval >48 consecutive hours | Missing start/end or incomplete state coverage is indeterminate |
| SANS 241, cl.2(2)(e) | Sample-point × parameter × sampling-window roster | Qualified lab results meeting parameter-specific criteria | Missing sample/parameter, chain-of-custody gap or unqualified method is indeterminate |
| Leak repair ≤48h from awareness, cl.16(1) | Complete detected/reported leak cohort; t0=awareness time | Incidents with reported completion ≤48h; report physical repair verification separately | Past-deadline unresolved = known miss; before-deadline = pending; missing timestamps = indeterminate |
| 95% bursts isolated ≤4h from awareness, cl.16(2) | Complete detected/reported burst cohort | Confirmed on-time isolations / expected cohort | Show conservative lower/upper bounds; incomplete incident roster prevents pass |
| Pressure programme 20–90 m, cl.16(6)-(7) | Predeclared pressure-zone/test-point × time coverage | Pressure distribution, excursion count/duration and controller state | No invented pass percentage; sparse sensors do not represent all connections automatically |
| Monthly water balance, cl.17(1)-(8) | Meter/source/day/supply-zone/reporting-month inventory | Required daily source/treatment and zone quantities traceable to instruments, methods and calibration | Unknown coverage and estimates stay explicit; do not invent a residual tolerance |
| Quarterly reporting, cl.17(9) | Expected quarter × data-package roster | Complete submission with digest, timestamp and receipt | Missing receipt is unknown until delivery is reconciled |

### Progressive water-efficiency KPI bands — clause 16(8)

The machine-readable profile also includes four separate aggregate KPI targets from cl.16(8): NRW 20–30%; water losses 10–20%; ILI 2–4; and per-capita usage 120–180 L/capita/day. These are maintained as separate indicators with distinct denominators and methods. The profile does not implement them as a household-level pass/fail evaluator: each depends on complete IWA components, system/period comparability, ILI input data or qualified population estimates. Missing components remain indeterminate. Preserve physical/real losses, apparent/commercial losses, unbilled authorised use and NRW as distinct quantities.

### Progressive efficiency KPI target bands — clause 16(8)

The profile includes four aggregate bands: NRW 20–30%; water losses 10–20%; ILI 2–4; and per-capita usage 120–180 L/capita/day. These are separate KPIs with different methods and denominators, not components of a single score. Use the applicable IWA water-balance method; preserve real/physical losses, apparent/commercial losses, unbilled authorised consumption and NRW distinctly. ILI requires its specific unavoidable-real-loss calculation and system inputs. Per-capita use requires a versioned population denominator and definition of authorized consumption. Missing components or incompatible periods remain indeterminate. The Gazette describes progressive measurement/reduction and maintenance to the target bands; do not infer household service from an aggregate KPI.

## Evaluator claim boundary

The reference implementation in the W3 harness implements only two generic building blocks: per-subject minimum thresholds (volume / flow) and elapsed-time cohort thresholds (leak repair / burst isolation). It retains missing, duplicate and unexpected records in the result and refuses a pass where the expected roster is incomplete or inconsistent.

The helper does not compute annual availability, reconstruct outages, evaluate SANS 241 parameter limits, determine pressure-programme compliance, certify a complete IWA balance or verify quarterly regulatory submission. Those require owner-approved methods, exact schemas, full source coverage and qualified artifacts.

Reported work-order closure is not equivalent to independently verified physical repair or restored service. Pressure is not flow, volume, continuity or drinking-water quality. Annual balance data do not prove household continuity. No single composite score is permitted.

## References

- Government Gazette 52814, Revised Compulsory National Water and Sanitation Services Standards, 6 June 2025: https://www.gov.za/sites/default/files/gcis_document/202506/52814gon6292.pdf
- Research implementation: https://github.com/Luminous-Dynamics/mycelix/tree/research/institutional-systems-engineering-v0/research/lise-w3-measurement-admission


## Missing and overdue incident evidence

A missing completion timestamp is indeterminate. A known overdue miss requires an explicit status OPEN observed at or before the evaluation cutoff and elapsed time strictly greater than the threshold. An OPEN status at the exact deadline is pending. A future completion cannot be used to rewrite the historical as-of state.
