> **SUPERSEDED by v0.2:** this was a selective initial crosswalk and contained incorrect basic-service subclause labels. Use [SA_SERVICE_OBLIGATION_PROFILES_v0.2.md](SA_SERVICE_OBLIGATION_PROFILES_v0.2.md) and the v0.2 machine-readable profile for current work.\n\n# South African Water-Service Obligation Profiles for LISE S15 v0.1

**Source:** Revised Compulsory National Water and Sanitation Services Standards, Government Gazette 52814, 6 June 2025. This is a benchmark crosswalk, not a legal opinion or a finding that a municipality complies.

## 1. Basic drinking-water service — clause 2(2)

| Requirement | Normative target | Evidence needed | Limitation |
|---|---:|---|---|
| Quantity | At least 6 kL per household per month | Metered or appropriately measured delivery, household/connection denominator and period | Zone average cannot show every household meets the minimum |
| Flow | At least 10 L/min | Flow at the user connection / delivery point under a declared test method | Pressure is not flow |
| Availability | At least 358 days per year | Connection-scoped service availability and outage intervals | Annual average may hide unequal or extended interruption |
| Interruption | No interruption longer than 48 consecutive hours | Event start/end, affected connections/zone, alternative supply and restoration record | Alternative/emergency supply must remain separately identified |
| Quality | Water complies with SANS 241 | Qualified sampling/laboratory result with point/time, analyte, method, detection limit and chain of custody | Flow/pressure sensors cannot prove drinking-water quality |

These requirements are separate propositions. Monthly quantity does not prove continuity, and a continuity statistic does not prove water quality.

## 2. Incident response and pressure management — clause 16

| Requirement | Normative target | Evidence needed | Limitation |
|---|---:|---|---|
| Leak repair — cl.16(1) | Record detected/reported leaks and repair within 48 hours of awareness | Awareness timestamp, incident record, work order, repair timestamp and independently measured restoration | Closing a ticket is not proof of hydraulic repair |
| Burst isolation — cl.16(2) | Isolate 95% of detected/reported pipe bursts within four hours of awareness | Complete incident cohort, awareness and isolation time, verified segment | Unknown/unclosed events remain in the denominator |
| Pressure management — cl.16(6) | Operate reticulation systems within a 20–90 m pressure programme | Time-aligned pressure-head series, zone/site, instrument calibration and operating state | Sparse sensor points do not represent all connections by default |
| High-pressure control — cl.16(7) | Where pressure could exceed 90 m, install control to prevent domestic-connection pressure above 90 m | Connection or validated network pressure observations and controller state | Installation is not proof of effective control |
| Consumer care — cl.16(4) | 24-hour consumer-care facility for leaks, spillages and enquiries with feedback | Service-channel uptime, receipt/acknowledgement and feedback timestamps | A published telephone number is not proof of a functioning response process |

## 2A. Water-conservation / water-demand-management KPI bands — clause 16(8)

The Gazette further requires water-services institutions to measure and progressively reduce losses and maintain water-use-efficiency KPIs to the referenced international accepted standards:

| KPI | Gazette band | Metric contract |
|---|---:|---|
| Non-revenue water | 20–30% | Preserve full IWA water balance and system-input denominator |
| Water losses | 10–20% | Preserve the Gazette/IWA loss definition and separate real/physical from apparent/commercial losses |
| Infrastructure Leakage Index | 2–4 | Calculate only from the applicable ILI method and the required system-specific inputs |
| Per-capita usage | 120–180 L/capita/day | Bind the population estimate, period and authorized-use definition |

These four indicators are separate target bands. They are not additive and should not be averaged into a single score. The target wording includes progressive reduction/maintenance; the benchmark must preserve each KPI's source definition, reporting period, data grade, denominator, uncertainty and trend. It must not claim that a single annual value proves compliance or that an NRW reduction necessarily means a physical-leakage reduction.

## 3. Measurement and accounting — clause 17

- Appropriate measuring/volume-control devices for abstraction, treatment and consumption as technically applicable (cl.17(1)).
- Measurement of consumption at user connections as technically applicable (cl.17(2)).
- Maintenance and in-situ verification and/or calibration programmes for meters (cl.17(5)).
- Monthly water balance, including daily abstracted/treated quantities and quantities supplied to each WSA supply zone (cl.17(6)).
- Determine losses and NRW using the referenced IWA water-balance guideline (cl.17(8)).
- Quarterly reporting of water-balance results and quantities measured to the Department's regulatory information system (cl.17(9)).

The Gazette defines a supply zone as an area determined by the WSA in which consumer connections receive service from the same pressure zone linked to a reservoir or direct bulk supply point. S15 should bind to the exact WSA zone definition/version, not just a friendly name.

## 4. S15 benchmark dimensions

1. Basic service: household/connection quantity, flow, availability days, maximum interruption and quality.
2. Incident response: leak repair time, burst isolation time, incident denominator completeness and feedback.
3. Pressure/hydraulics: 20–90 m operating envelope, exceedances and controller effectiveness.
4. Progressive water-efficiency KPIs under cl.16(8): NRW 20–30%, water losses 10–20%, ILI 2–4 and per-capita usage 120–180 L/capita/day, each with its own denominator and data-quality profile.
5. Measurement/accounting: daily source/treatment and zone supply measurements, in-situ meter verification/calibration, monthly balance and quarterly reporting trace.

Report distribution, worst decile and denominator/coverage, not only zone means. A high average must not hide household-level failure.

## 5. Claim boundaries

- EPANET/WNTR outputs are simulated hydraulic/network states, not observed household delivery.
- Pressure does not establish flow, volume, continuity or water quality.
- A work-order closeout does not independently establish repair effectiveness.
- Monthly water balance does not prove household continuity.
- Laboratory results support only the sampled point/time/method and cannot automatically be generalized to the entire zone.
- A measurement contract makes required evidence explicit; it does not itself prove regulatory compliance.

## Source

Government Gazette 52814, Revised Compulsory National Water and Sanitation Services Standards, 6 June 2025:
https://www.gov.za/sites/default/files/gcis_document/202506/52814gon6292.pdf
