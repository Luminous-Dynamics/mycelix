# CEAN Regional Aerodrome / Air-Ground Interchange Profile

**Status:** Research/design profile v0.1 — not deployed or operational  
**Date:** 17 December 2026  
**Tracking:** Mycelix issue #6990

## 1. Purpose

Define a narrow profile connecting an aerodrome, aircraft-specific service, surface transport, passenger accessibility, cargo custody, funded fallback services and municipal infrastructure evidence.

The product outcome is a completed door-to-door journey or accepted cargo handoff—not an aircraft leg, airport pin or notional fallback.

This profile is a composition contract. It does not create a new airport registry, canonical route graph, fleet database, transport optimizer, service-obligation ledger, airspace service, booking engine or dispatch authority.

## 2. Repository maturity boundary

The public Mycelix repository contains a Transit design, transport zomes and SDK client code. The repository's own dormant-transport audit classifies the Commons transport zomes as dormant, unpacked and never deployed, and says a WASM build has not been confirmed. It identifies material gaps in geo-discovery, match validation, capacity/state transitions, bilateral confirmation, route/ETA, settlement, live telemetry and emissions accounting.

That audit remains the implementation truth until exact-head WASM builds, DNA/hApp packing, production integrity-callback tests and two-agent conductor tests prove otherwise. Design documents, source files, client methods and unit-test counts are not deployment evidence.

Existing owners remain:
- Mycelix #6259 — revive Commons Transport and its build/deployment/qualification path.
- Mycelix #6267 — repair author binding, match lifecycle and concurrency-safe capacity semantics.
- Mycelix #6258 — Mobile Logistics / HomeOps design only.
- Mycelix #6929 — service-obligation continuity.
- Mycelix #6938 — credible service substitution and accepted-handoff composition.
- Mycelix #5044 — effects-disabled admission of independently verified transport proposals.

This profile adds no transport-zome implementation and cannot bypass those gates.

## 3. Distinguish aerodrome and aircraft classes

Keep separate profiles for:
1. Runway aerodromes serving applicable conventional fixed-wing, electric fixed-wing and eSTOL/eCTOL missions.
2. Heliports/vertiports serving applicable rotorcraft/eVTOL missions.
3. Conventional airline airports with existing airline, airport and air-navigation workflows.
4. Cargo, medical, emergency and community-service use.

Electric does not imply VTOL. A runway-based electric fixed-wing service may use existing aerodrome infrastructure and has different requirements from an eVTOL vertiport. A vertiport is not a substitute for a runway, declared distances, obstacle data or fixed-wing aircraft performance. The mission and aircraft configuration determine the facility profile.

## 4. Ownership map — compose, do not duplicate

| Concern | Existing owner / work | What this profile consumes |
|---|---|---|
| Site geometry, source rights/freshness, evidence conflicts and asset lifecycle | CAIA / Sol-Atlas #189 / #825 | Versioned site/evidence snapshot, admitted-use scope and unresolved claims |
| Aircraft configuration and engineering lineage | Mycelix AeroCommons #3638; Mobility Commons #3708/#3709 | Configuration and external approval references; never certification |
| Shared transport offers, booking and lifecycle | Mycelix Commons #6259/#6267 | Only after transport revival and qualification |
| Service obligations, disputes and accepted handoff | CivOS #6929; FSRE #6938 | Scoped obligation and substitutability states |
| Non-authoritative plan ingress | Mycelix #5044 | Verified proposal references, not bookings |
| Multimodal route and whole-life cost | Symtropy #1601 | Candidate alternatives, unserved demand and objective manifest |
| Physical resource identity and interval capacity | Symtropy #1639 | Resource-use report and time-window semantics |
| Aircraft mission/charging architecture | Symtropy #3885; Symthaea #7646 | Aircraft-specific, mission-bounded performance envelope |
| Whole-airline / airport energy and disruption integration | Symthaea #8930, composing #7646/#7809/#8603/#8862/#8902 | Cross-layer energy, fleet, airport and recovery trade-offs; no second solver |
| Recovery sites and common-cause resilience | Symtropy #5224 | Declared recovery/outage scenarios |
| Demand, queues and service quality | Symtropy #5248 | Qualified queue/service traces |
| Airspace planning and batch allocation | Symtropy #2279/#5186 | Advisory planning evidence only |
| Civil aviation awareness and data rights | Mycelix #5023/#5988/#5994 | Rights-qualified authority/source references only |

No parallel route graph, asset registry, capacity store, identity system, evidence graph, obligation aggregate or commitment authority is introduced.

## 5. Interchange envelope — minimum semantics

The first version binds existing owner records rather than creating duplicate canonical schemas. A candidate interchange instance references:

- Origin/destination community or service endpoints.
- Aerodrome/heliport/vertiport identity, geometry and source/version/validity snapshot.
- Applicable aircraft/service profile and configuration evidence.
- Inbound/outbound ground-service references and timetable/service-window snapshots.
- Flight operational event references using the provider-supported profile (AIDX where applicable).
- Ground-transit references (GTFS Schedule, Realtime or Flexible Services where applicable).
- Transfer path, minimum connection-time assumptions and mobility-access requirements.
- Owner, operator, access and authority references.
- Passenger/cargo manifest references and privacy classification.
- Disruption classes, time bounds and explicitly declared joint scenarios.
- Primary and fallback service references.
- Fallback physical-resource identity, capacity units, overlapping interval, accessible capacity and uncommitted headroom.
- Funding/appropriation and executed-contract evidence when service is claimed as funded.
- Evidence manifest digest, as-of time, source state, missingness and uncertainty.

All timestamps require an explicit time basis. Capacity needs typed units and interval semantics: seats, wheelchair positions, pad movements, charger plugs, kW and passengers/hour are not interchangeable. Preserve upstream identifiers, schema versions and source rights.

## 6. South African legal and access boundary

Civil Aviation Regulation 139.06.1 states that aerodrome registration does not itself confer third-party usage rights; permission for use must be obtained from the aerodrome operator. Check the applicable consolidated regulation, amendment and commencement against the original Gazette and competent authority before legal reliance.

Therefore:
- A SACAA directory row, licence-number field, AD2 sheet, map pin or municipal IDP entry is not proof of third-party access.
- Obtain the current underlying licence/registration instrument and conditions.
- Identify landowner, aerodrome operator, lease/management rights and written third-party-use permission.
- Separately verify aircraft type acceptance/airworthiness, operator/crew authority, ATNS/airspace coordination, emergency response, aircraft-specific performance, charger/OEM compatibility and utility limits.
- No Mycelix, Symtropy or CAIA result is SACAA approval, ATC clearance, flight release or legal advice.

Welkom/FAWM is a project-rights reconciliation case first. Matjhabeng's 2026/27 Final IDP contains separate OF 51 and O 5 airport-related entries. Their identity/relationship and any connection between project boundaries and FAWM remain unresolved. Preserve both records; do not merge their values or infer funding close, lease execution, licence grant or construction.

## 7. Data-admission and whole-network energy boundaries

Sol-Atlas #825 owns South African aviation source admission: AIP/AD, NOTAM summaries, rights, freshness, datum and operational-applicability limits. A public AIP/NOTAM page or downloadable AD2 document is not automatically licensed for bulk archival, parsing, redistribution or operational use. This profile consumes only the source-admitted snapshot and its use scope; it must not add a second AIP/NOTAM register or scrape authenticated services.

Symthaea #8930 owns the whole-airline/airport energy and disruption-recovery integration contract. It composes aircraft energy (#7646), electric propulsor mission co-design (#7809), rolling-horizon recovery (#8603), forecast/value-of-information work (#8862) and retiming/recovery bounds (#8902). Symtropy #3885 continues to own aircraft/ground energy architecture and Symtropy #5224 airport/recovery-network resilience. CEAN consumes their versioned results; it does not build another whole-airline energy or recovery solver.

## 8. Paradigm shifts

1. **Airport-first to door-to-door service:** compare air/ground chains with the strongest ground-only alternative on identical origin/destination, time window and passenger/cargo need.
2. **Nominal fallback to credible substitutability:** an alternative counts only when capacity is uncommitted in the required interval, accessible to the cohort, authorized, funded and accepted when responsibility transfers.
3. **Airport masterplan to evidence-to-capital thread:** connect claims to inspection, defect, work package, procurement, commissioning, maintenance and revalidation.
4. **Aircraft category to mission/configuration:** compare electric fixed-wing/eSTOL, eVTOL, hybrid and conventional aircraft separately; never conflate runway and vertiport infrastructure.
5. **Throughput to public service quality:** report affordability, accessibility, connection reliability, missed-connection recovery, cargo custody and community access separately.
6. **One score to constrained Pareto decisions:** legal access, airworthiness, operational permissions, evidence validity and minimum accessible service are non-compensatory.
7. **Single-site resilience to recovery-network resilience:** include correlated weather, power, road/bridge, staffing, operator, communications and data-source failure domains.

## 9. Benchmark protocol

Use matched baselines from existing work. Do not claim novelty for MILP, MNL/logit, queueing, A-CDM, AIXM, GTFS, digital twins, PV+BESS or generic route planning.

Compare:
- No-new-air-service / strongest current ground service.
- All-ground multimodal service.
- Existing conventional-airport service where applicable.
- Electric fixed-wing/eSTOL air-ground chain where runway and mission support it.
- eVTOL/vertiport chain only when the mission and aircraft class require it.
- Robust shared-fallback allocation versus independent per-contract reservation.
- Existing A-CDM/APOC workflow where present, with CAIA/CEAN as interoperability/public-service extensions.

Report:
- Door-to-door P50/P95/P99 time and missed-connection rate.
- Completed, missed, cancelled and unserved journeys/cargo by cohort.
- Accessible transfer-path coverage and accessible fallback capacity separately.
- Fare affordability and public subsidy.
- Primary/fallback dispatch time and recovery time.
- Physical-resource overbooking, alias collisions and uncommitted headroom.
- Site evidence completeness, freshness and conflict rate.
- Aircraft-specific mission feasibility and evidence ceiling.
- One-minute peak kW, charge completion, energy cost and battery throughput where real inputs exist.
- Public-finance NPV, economic resource-cost NPV and lifecycle GHG as separate ledgers.
- Solver optimality scope, exact-oracle agreement, runtime, MIP gap and input digest.

Proposed hard software gates:
- Zero third-party access inferred from directory registration alone.
- Zero operational approval inferred from synthetic, stale or disputed evidence.
- Zero double-booked physical fallback resources in declared compound scenarios.
- Zero UNKNOWN-to-available promotions.
- Zero flight/charger actions accepted from research code.
- Exact agreement with an independent oracle on frozen small instances.
- Preserve unserved demand and accessibility deficits; never silently drop them.

Proposed field targets, not achieved and only after a lawful, funded pilot:
- At least 95% contracted door-to-door completion, with accessible cohort reported separately.
- At least 99% charging completion by approved service window.
- At least 99.5% charger availability under agreed measurement rules.
- Zero critical site/authority decisions with missing or expired evidence.
- P95 connection and recovery targets agreed in each public-service contract.

Do not claim SOTA superiority from synthetic data. Confirmatory claims require matched data, independent sampling units, common seeds, held-out airports/days/disruptions, exact small-instance oracles, paired uncertainty intervals and complete source/model/solver manifests.

## 10. Qualification stages

0. Design/ownership review and claim ceiling.
1. Strict schema and positive/negative/unknown fixture conformance; no live providers or personal data.
2. Effects-disabled adapter consuming Symtropy proposals and CAIA snapshots; independently check conservation, time windows and provenance.
3. Transport foundation qualified through #6259/#6267: pinned toolchain, WASM build, DNA/hApp pack, production integrity validators, two-agent conductor tests, concurrency/negative controls and privacy/threat review.
4. Controlled field study only with owner/operator permission, current regulator/ANSP/utility/OEM evidence, executed/funded contracts and independent safety review.

## 11. Non-goals

- No new route, fleet, queue, charging, airspace or recovery optimizer.
- No duplicate vehicle, airport, evidence or identity registry.
- No booking, reservation, dispatch, settlement or physical effect in this profile.
- No ATC, UTM, DAA, flight-control, airworthiness or regulatory-compliance claim.
- No assumption that Mycelix Transit is deployed.
- No assumption that any aircraft, runway, vertiport, charger or provider is available.
- No universal readiness score or guaranteed journey outside an executed, funded, capacity-backed contract.

## 12. References and related work

Mycelix: #3708, #3709, #5023, #5988, #5994, #6259, #6267, #6258, #6929, #6938, #5044, #6990.

Sol-Atlas: #189, #825.

Symthaea: #6249, #7646, #7809, #8603, #8862, #8902, #8930.

Symtropy: #1601, #1639, #2279, #3885, #5224, #5248, #5186.

Standards: AIXM, AIDX, GTFS, GTFS-Realtime, GTFS-Flex, IFC 4.3.

### Public research references

- South African Civil Aviation Regulations, Regulation 139.06.1, including the 2026 substitution by the Thirty-Third Amendment (Notice 7844, Government Gazette 55226, 21 August 2026). The official Government notices index records Notice 7844: https://www.gov.za/documents/latest?p=1&page=20 . The consolidated text is reproduced here: https://www.acts.co.za/civil-aviation-act-2009/nr425_139_06_1_applicability . Verify the original Gazette and current consolidated regulations with SACAA/aviation counsel before legal reliance.
- SACAA, Technical Guidance Material for Registration of Unlicensed Aerodromes, effective 22 January 2025: https://caasanwebsitestorage.blob.core.windows.net/airport-tgm/TGM%20for%20Registration%20of%20Unlicensed%20Aerodromes.pdf .
- US GAO, GAO-26-107816, Electric Aircraft: FAA Is Evaluating Designs for Certification and Considering Long-Term Regulatory Approaches, 27 May 2026: https://files.gao.gov/reports/GAO-26-107816/index.html . This is a US regulatory/airport-infrastructure comparator, not South African law. GAO distinguishes runway-capable electric aircraft from vertical-lift designs; it also notes that the FAA had not issued a type certificate for a manned electric aircraft as of March 2026 and that the 47 US airports with charging identified in airport plans do not necessarily represent active operational charging stations.
- EUROCONTROL Airport Collaborative Decision-Making: https://www.eurocontrol.int/concept/airport-collaborative-decision-making . The current page describes A-CDM at 35 European airports and its focus on airport/aircraft operators, ground handlers, ATC and Network Manager collaboration, particularly turnaround and pre-departure. A-CDM is a mature baseline to interoperate with, not a feature CEAN should claim to invent.
- EUROCONTROL Specification for Airport Collaborative Decision Making, Edition 1.0, 30 January 2025: https://www.eurocontrol.int/publication/eurocontrol-specification-airport-collaborative-decision-making-cdm .
- EUROCONTROL PRC Airport Operations Centres Factsheets, 2026 edition, 19 March 2026: https://www.eurocontrol.int/publication/prc-airport-operations-centres-apoc-factsheets . Its 32-airport APOC inventory is a different measure from the A-CDM implementation count; do not conflate the two.
- IATA AIDX: https://www.iata.org/en/publications/info-data-exchange/ .
- GTFS specifications: https://gtfs.org/documentation/overview/ and https://gtfs.org/getting-started/features/flexible-services/ .
- AIXM: https://aixm.aero/ .
- buildingSMART IFC: https://www.buildingsmart.org/standards/bsi-standards/industry-foundation-classes/ .
