# South African Water-Service Obligation Profiles v0.3

**Source:** Revised Compulsory National Water and Sanitation Services Standards, Government Gazette 52814, Government Notice 6292, 6 June 2025.  
**Status:** Research crosswalk and machine registry; not legal advice, regulator interpretation or compliance certification.  
**Profile ID:** `SA-WATER-SERVICE-OBLIGATIONS-2025-v0.3` (50 obligation records).

## Change summary

v0.3 closes the statutory coverage gaps identified in Mycelix issue #6998. It adds separate Regulation 3 interim-service requirements, Regulation 4 alternative-supply duties and Regulation 5 drinking-water safety/monitoring duties. It preserves the earlier Regulation 2, Regulation 16/17 and Regulation 27 duties, including the corrected basic-service clause references.

## Correct basic-service clause references

- cl.2(2)(a): transitional yard-boundary access point for existing settlements within two years.
- cl.2(2)(b): 6 kL per household per month.
- cl.2(2)(b)(i): minimum flow 10 L/min.
- cl.2(2)(b)(ii): availability at least 358 days/year.
- cl.2(2)(b)(iii): no interruption longer than 48 consecutive hours.
- cl.2(2)(b)(iv): no charge for the initial 6 kL basic allocation for qualifying indigent households, with additional use treated under adopted tariff policy.
- cl.2(2)(c): drinking-water quality under SANS 241.

The earlier v0.1 crosswalk had shifted several of these subclause labels. v0.2 corrected the mapping; v0.3 retains it and expands the catalogue.

## Added Regulation 3 — interim services

- New informal settlement awareness to interim service within 90 days.
- Communal standpipe within no more than 200 m walking distance from furthest household.
- Interim basic service floors: quantity, flow, availability, continuity and SANS 241 quality.
- Zonal metering of interim-supply areas.
- Tanker-based interim supply not exceeding 12 consecutive months.

## Added Regulation 4 — alternative supply

- After interruption longer than 48 hours, alternative supply of at least 15 L/person/day at convenient and safe points.
- Alternative distributed water must be fit for human consumption.
- When used longer than one week, IRIS monitoring programme with source origin and specified SANS 241 parameters until tankering stops.
- Tanker/vehicle/driver/trip-volume/schedule/delivery-point and monthly monitoring records.
- Prioritise alternative supply options to reduce long-term tanker dependency.

## Added Regulation 5 — water safety and quality monitoring

- Water Safety Plan for every water supply system, using WHO or equivalent methods.
- Annual/risk-triggered reviews and IRIS submission within 30 days of approval.
- Monitoring programme with sample points, frequencies, parameters, and ISO 2859 principles.
- ISO 17025-accredited methods or credible laboratory quality systems.
- IRIS result reporting within 30 days.
- Health-risk incidents: required notification within 12 hours and accessible community advisories where triggered.
- Annual public performance reporting and five-year retention of records.

## Registry summary (50 obligations)

| Area | Distinct records |
|---|---:|
| Regulation 2: jurisdiction, basic service, connection, indigent, meter lifecycle, education and settlement planning | 15 |
| Regulation 16: leaks, bursts, wastewater incidents, consumer care, emergency supply, pressure, four KPI bands, WCWDM strategy and development planning | 14 |
| Regulation 17: water and wastewater measurement, balances and quarterly reporting | 5 |
| Regulation 27: progressive compliance planning | 1 |
| Regulations 3–5: interim services, alternative supply and water-safety/quality programmes | 15 |
| **Total** | **50** |

The machine-readable registry is `research/lise-w3-measurement-admission/obligations/sa_water_obligations_v0.3.json`. Every record includes a stable ID, clause, requirement, metric/population, denominator, numerator or measurement semantics, missing-data rule, required evidence and claim ceiling.

## Exact binding and claim separation

A measurement package must bind the exact obligation ID, profile ID, SHA-256 of the exact registry bytes, metric, unit and spatial scope. Unknown/stale IDs, digest mutations, metric/unit mismatch and invalid scope are blocked.

A resolved obligation is not legal applicability, source-owner approval, calibrated measurement, verified source independence or a compliance pass. Current executable generic evaluator families cover only:
- household-month delivered volume;
- leak awareness-to-repair elapsed time;
- burst awareness-to-isolation elapsed time.

All other metrics are explicitly UNSUPPORTED, not passed. W3 admission remains false for every synthetic development case.

## Deadline and evidence rules

- The Reg.2(2)(a) existing-settlement yard-boundary transition and Reg.2(9) formal-settlement plan submission each have a two-year promulgation-relative window: 6 June 2027 from the 6 June 2025 Gazette. They are separate duties.
- Reg.16(9) requires the WSI WCWDM Strategy/Annual Plan within six months of publication: 6 December 2025. The profile records this as a historic deadline; actual submission/approval status requires evidence.
- Missing completion evidence is indeterminate unless an explicit contemporaneous OPEN status is evidenced at/before cutoff. Only an explicitly OPEN overdue incident can be classified as a known miss; at the exact deadline it remains pending.
- Future completion evidence cannot leak into earlier as-of scores.

## Sources

- Official Gazette: https://www.gov.za/sites/default/files/gcis_document/202506/52814gon6292.pdf
- DWS-hosted Gazette: https://www.dws.gov.za/Projects/wueew/documents/webinfo/20250606_GazettedNor.pdf
- Follow-up issue #6998: https://github.com/Luminous-Dynamics/mycelix/issues/6998
- Machine-readable v0.3 profile: https://github.com/Luminous-Dynamics/mycelix/blob/research/institutional-systems-engineering-v0/research/lise-w3-measurement-admission/obligations/sa_water_obligations_v0.3.json
