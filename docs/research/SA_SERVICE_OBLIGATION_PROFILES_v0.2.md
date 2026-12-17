# South African Water-Service Obligation Profiles v0.2

**Source:** Revised Compulsory National Water and Sanitation Services Standards, Government Gazette 52814, 6 June 2025.  
**Status:** Structured benchmark crosswalk; not legal advice, regulator interpretation or compliance certification.  
**Profile:** `SA-WATER-SERVICE-OBLIGATIONS-2025-v0.2` (33 obligation records).

## Scope and correction note

This revision corrects the basic-service subclause references in v0.1. The Gazette states:
- cl.2(2)(a): yard-boundary access/delivery point within two years of promulgation;
- cl.2(2)(b): 6 kL per household per month;
- cl.2(2)(b)(i): minimum 10 L/min flow;
- cl.2(2)(b)(ii): at least 358 days/year availability;
- cl.2(2)(b)(iii): no interruption longer than 48 consecutive hours;
- cl.2(2)(b)(iv): no charge for the basic allocation to indigent households, with additional use subject to applicable restrictions/tariffs;
- cl.2(2)(c): SANS 241 drinking-water quality.

The first profile version attached several of these requirements to the wrong subclause. v0.2 corrects that mapping and widens the profile to include wastewater response and measurement, consumer-care, emergency supply, meter lifecycle, planning, and progressive-compliance requirements.

## 33 obligation records

| # | Clause | Obligation / metric | Evidence denominator or scope |
|---:|---|---|---|
| 1 | 2(1) | WSA basic-service responsibility across all consumers/potential consumers, including private land | Jurisdictional consumer/settlement inventory |
| 2 | 2(2)(a) | Yard-boundary access point within two years | Existing-settlement household/connection upgrade cohort |
| 3 | 2(2)(b) | 6 kL/household/month | Independent active-household connection roster × calendar month |
| 4 | 2(2)(b)(i) | Minimum 10 L/min | Predeclared connection/test roster |
| 5 | 2(2)(b)(ii) | At least 358 service days/year | Active connection roster × full calendar year |
| 6 | 2(2)(b)(iii) | No interruption longer than 48 consecutive hours | Active connections × complete outage coverage |
| 7 | 2(2)(b)(iv) | Indigent basic allocation/tariff protection | Versioned eligible-indigent roster × billing month |
| 8 | 2(2)(c) | SANS 241 drinking-water quality | Sample point × parameter × sampling window |
| 9 | 2(3) | Maintenance responsibility boundary up to the user connection vs inside property | Asset segment × connection × responsible party |
| 10 | 2(4) | New user connection applications completed within 21 days where infrastructure allows/exists | Complete eligible application cohort |
| 11 | 2(5) | All user connections metered/measured, controlled and tariffed | Independent active connection roster |
| 12 | 2(6) | Stolen/damaged meter replacement/repair within 30 days | Complete meter fault/detection incident cohort |
| 13 | 2(7) | Meter management/replacement within asset lifespan | Complete meter asset register with approved life |
| 14 | 2(8) | Safe/effective/efficient water-use, hygiene and groundwater education | Defined target population and programme schedule |
| 15 | 2(9) | Formal-settlement yard-connection upgrade plans within two years | Formal-settlement household/consumer cohort and WSDP submission |
| 16 | 16(1) | Leak repair within 48 hours of awareness | Complete detected/reported leak cohort |
| 17 | 16(2) | 95% of pipe bursts isolated within four hours of awareness | Complete detected/reported burst cohort |
| 18 | 16(3) | Wastewater spillage/sewer blockage containment and repair within 24 hours; affected area cleaned/disinfected | Complete detected/reported wastewater incident cohort |
| 19 | 16(4) | 24-hour consumer-care facility with feedback | Required channel uptime and complete consumer report/ticket cohort |
| 20 | 16(5) | Emergency/alternative water-supply bulk withdrawal and tanker volume records | Complete emergency-supply event and bulk-source cohort |
| 21 | 16(6)-(7) | Pressure management 20–90 m; control domestic connection pressure above 90 m | Declared pressure zones/test points × time coverage |
| 22 | 16(8)(a) | NRW KPI band 20–30% | Applicable IWA water balance/system-input denominator |
| 23 | 16(8)(b) | Water-loss KPI band 10–20% | Applicable IWA water balance; retain real vs apparent losses |
| 24 | 16(8)(c) | ILI KPI band 2–4 | ILI method and unavoidable-real-loss/system input variables |
| 25 | 16(8)(d) | Per-capita usage band 120–180 L/capita/day | Versioned population denominator and matching use definition |
| 26 | 16(9) | Ten-year Council-approved WCWDM strategy and annual plan within six months; IRIS submission and specified contents | WSI × strategy cycle and required annual-plan package |
| 27 | 16(10) | Greenfield/major brownfield planning applications address WCWDM/WESS before approval | Complete eligible planning-application cohort |
| 28 | 17(1)-(2),(5)-(6),(8) | Abstraction/treatment/connection metering; meter maintenance/in-situ calibration; monthly water balance by daily abstraction/treatment and supply-zone quantity; IWA water-loss method | Meter/source/day/supply-zone/month inventory |
| 29 | 17(3) | Wastewater received at pump stations/WWTW inlets; applicable minimum-night, peak-wet-weather and average-dry-weather flows | Applicable wastewater sites × required measurement points × time |
| 30 | 17(4) | Wastewater discharged into water resources measured where applicable | Applicable discharge points × authorisation × time |
| 31 | 17(7) | Monthly wastewater balance with daily inflows/outflows | Declared wastewater system × daily interval × month |
| 32 | 17(9) | Quarterly reporting of water balance and measured quantities | Expected quarter × required data-package roster |
| 33 | 27 | Progressive compliance plan where immediate compliance cannot be achieved; IRIS submission and Department approval | WSA × provision declared not immediately achievable |

The machine-readable obligation objects define population, denominator, numerator or metric, missing-data rule, required evidence and claim ceiling. They do not all have executable evaluators. Only the current generic minimum-threshold and elapsed-time evaluators are implemented for selected requirements; other obligations are structured contracts awaiting owner-approved methods and source exports.

## Non-negotiable measurement rules

1. Expected household, incident, sample, asset and submission rosters must be independently defined and versioned.
2. Missing, unresolved, unknown, invalid or inaccessible items are retained; they are not silently removed from the denominator.
3. Publish coverage, numerator, denominator, missing/unknown counts and conservative bounds where applicable.
4. Separate reported/administrative action from verified physical repair, restored service and measured public-health outcome.
5. Preserve household/connection, DMA/supply-zone, WSA and aggregate national levels separately.
6. Never aggregate water volume, pressure, flow, continuity, quality, NRW, real losses, ILI or per-capita usage into one universal score.
7. The profile is not a compliance certificate. Legal interpretation, exemptions, technical applicability and progressive-compliance approvals remain regulator/owner responsibilities.

## References

- Government Gazette 52814, 6 June 2025, Revised Compulsory National Water and Sanitation Services Standards: https://www.dws.gov.za/Projects/wueew/documents/webinfo/20250606_GazettedNor.pdf
- Machine-readable profile v0.2: https://github.com/Luminous-Dynamics/mycelix/blob/research/institutional-systems-engineering-v0/research/lise-w3-measurement-admission/obligations/sa_water_obligations_v0.2.json
