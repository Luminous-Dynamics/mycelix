# Civilization Capability Atlas (CCA)

**Status:** Research RFC v0.1 — proposed architecture and pilot plan  
**Date:** 2026-12-18  
**Repository:** Luminous-Dynamics/mycelix  
**Branch:** `research/civilization-capability-atlas-v0.1`

> **Claim ceiling:** This document specifies a proposed integration and evaluation programme. It does not establish that an Atlas application exists, that municipal or utility systems are integrated, that any Johannesburg service condition has been measured, or that Luminous outperforms an industry benchmark. The water-sampling fixture and the service-failure examples referenced below are synthetic unless explicitly stated otherwise.

## 1. Executive proposal

The Civilization Capability Atlas is a standards-interoperable, evidence-qualified model of what a community can provide, what it depends on, who can provide it, under which conditions, and what evidence supports each assertion.

It is not another encyclopedia, GIS, asset register, digital twin, ERP, or municipal control room. It is a **capability-and-evidence layer** that connects those systems without taking ownership of their source data or authority.

The central unit is not a document or an asset. It is a **service capability**:

- an outcome a defined population or user can actually receive;
- the processes, assets, people, resources and authorities needed to deliver it;
- dependencies, capacity limits, substitutes, geographic scope and time validity;
- the measurements and evidence needed to establish that it works;
- the maintenance, repair, replenishment and lifecycle arrangements needed to keep it working.

The first demonstration should be a narrow, water-service capability and restoration slice in Johannesburg. It can reuse existing Mycelix research instead of creating duplicate measurement, recovery or forecasting subsystems.

## 2. Why this is not a greenfield project

The public Mycelix repository already contains relevant foundations:

| Existing work | Reuse in CCA | Boundary to preserve |
|---|---|---|
| Mycelix Knowledge graph | Claims, typed relationships, cross-domain links | A graph edge or consensus score is not proof that a physical assertion is true |
| LISE W3 measurement admission | Service obligations, expected rosters, sampling coverage, missingness and denominator rules | Existing generic evaluators do not yet calculate every water-quality, pressure, availability or regulatory measure |
| FSRE time-expanded recovery | Time-indexed options, resource stocks/flows, workforce, access, authority, service floors and recovery trajectories | Its own v0.1 document expressly disclaims a production scheduler and field validation |
| Praxis NRES-009 | Joint service-failure distribution scoring | The public fixture is synthetic; it does not establish operational probabilities |
| Mycelix Fabrication / manufacturing / supply chain | Design, printer, materials, production, repair and procurement relationships | Documentation and unit tests do not establish qualified production capacity |
| Sol-Atlas | Spatial references, access and lifeline context | Geographic proximity does not prove connectivity, dependence or live capacity |
| Symtropy | Candidate scenario simulation and physical/resource models | A simulation is not a field observation or engineering certification |
| Symthaea | Research assistance, hypothesis generation, extraction and synthesis | It cannot self-authorize, qualify a safety-critical claim or replace independent review |

The Atlas should therefore be an **integration profile and benchmark programme over existing components**, not a new set of overlapping services.

Repository anchors:

- [Mycelix Knowledge Graph research](https://github.com/Luminous-Dynamics/mycelix/blob/main/mycelix-workspace/papers/latex/knowledge-graph/knowledge_graph.tex)
- [LISE denominator protocol](https://github.com/Luminous-Dynamics/mycelix/blob/main/research/lise-w3-measurement-admission/docs/OBLIGATION_METRIC_DENOMINATORS.md)
- [FSRE time-expanded recovery benchmark](https://github.com/Luminous-Dynamics/mycelix/blob/main/research/fsre/TIME_EXPANDED_RECOVERY_PORTFOLIO_BENCHMARK_V0_1.md)
- [Praxis NRES-009 joint-service forecast](https://github.com/Luminous-Dynamics/mycelix/blob/main/mycelix-workspace/mycelix-praxis/docs/curriculum/PRAXIS_NRES_009_JOINT_SERVICE_FORECAST.md)
- [Fabrication hApp architecture](https://github.com/Luminous-Dynamics/mycelix/blob/main/mycelix-workspace/happs/fabrication/docs/README.md)

## 3. Paradigm shifts

### 3.1 From asset inventories to service capabilities

Knowing that a pump exists is not the same as knowing that households receive safe water. A capability record must connect an asset to an operating process, input resources, staff, authority, service output, user population, observation method and maintenance path.

The primary outcome is therefore service delivered per defined cohort and time interval, not asset count or dashboard availability.

### 3.2 From one graph to two linked graphs

Maintain separate but linkable structures:

1. **Capability graph:** services, assets, processes, organisations, people/skills, resources, locations, designs and dependencies.
2. **Evidence graph:** claims, observations, measurements, documents, test results, provenance, reviewers, uncertainty, contradictions and supersession.

The capability graph says what is asserted to exist or depend on what. The evidence graph says why a particular assertion is admissible, where it came from, what it covers and what it does not establish.

Never infer that a dependency is true merely because it appears in a model or because several agents agree.

### 3.3 From static edges to temporal, conditional dependencies

A dependency is not just `A -> B`. It must be qualified by:

- relation semantics: required, optional, substitutable, conditional or common-cause;
- capacity and units;
- location and service population;
- activation lead time and duration;
- operating conditions and failure modes;
- valid-from / valid-until and observed-at times;
- source owner and supporting evidence.

For example, a treatment plant may depend on electricity, chemicals, qualified operators, laboratory sampling, telecommunications and road access. Each dependency has different capacity, substitutability, time-to-failure and recovery semantics.

Do not create a dependency from proximity alone. Require a source, an observed relation or an explicitly labelled model hypothesis.

### 3.4 From one confidence score to an evidence profile

Do not collapse evidence into one scalar confidence, reputation score or consciousness-tier weight. In particular, the existing Knowledge research describes weighting verification by a verifier's consciousness profile. That mechanism must not be imported into CCA's physical, scientific, service or safety claims.

Keep independent dimensions:

- source authenticity and custody;
- method validity and calibration;
- completeness and denominator coverage;
- uncertainty and detection limits;
- independence of evidence sources;
- replication and external validity;
- temporal freshness and scope;
- reviewer competence relevant to the specific method;
- contradictions, exclusions and unresolved limitations.

A competent laboratory result, an operator declaration, a model output and a citizen report are different evidence types. Preserve them as such. A reputation system may govern access or coordination, but must not determine scientific truth.

### 3.5 From aggregate coverage to cohort-specific service floors

Citywide averages can hide local service failures. Preserve the expected population or asset roster, time interval and service cohort independently of the observed outcome.

Unknown, inaccessible, missing or invalid observations remain visible. Do not silently remove them from denominators or turn missing telemetry into an assumption of healthy service.

Do not create a single "civilization score". Report separate service, equity, environmental, economic and uncertainty measures.

### 3.6 From static reconstruction to adaptive, auditable recovery

Represent service trajectories over time. Resource stocks must obey conservation; replenishment counts only after qualified receipt; workforce time cannot be double-booked; authority can expire or be revoked; a temporary service restoration is not stable recovery.

Replay decisions as-known-at-the-time. A plan must not use a later observation, delivery or repair outcome as if it had been available to the earlier decision-maker.

### 3.7 From planning to local productive capacity

When a capability gap is identified, the Atlas should show what can be repaired, sourced, substituted, trained, manufactured or developed locally.

This creates a bridge from infrastructure analysis to Mycelix Business Foundry: a verified need can become a procurement opportunity, repair opportunity, skills requirement or new enterprise hypothesis. It must not fabricate suppliers or present an unverified business as able to deliver.

## 4. Core information model

The first version should use a small, typed domain model that can be mapped to sector standards rather than attempting a universal ontology all at once.

### 4.1 Main entity types

| Entity | Meaning | Example |
|---|---|---|
| Service | Outcome delivered to a population or user | Safe drinking water |
| Obligation / service floor | Requirement and its scope | Required quality, quantity, continuity and response |
| Capability | A reproducible ability to deliver or restore a service | Treat and distribute water |
| Process | Ordered or conditional activity | Treat, pump, sample, repair |
| Asset | Physical or digital object | Pump, pipe, reservoir, laboratory instrument |
| Resource | Consumable or constrained input | Electricity, chemical, fuel, spare parts |
| Competency | Demonstrated skill or authorisation | Water-quality sampling, electrical maintenance |
| Organisation / provider | Entity responsible for a capability | Utility, contractor, cooperative, laboratory |
| Location / service area | Spatial and administrative scope | Facility, supply zone, ward, municipality |
| Evidence item | Immutable or versioned source artifact | Meter record, lab report, test, inspection |
| Observation | Measurement with method, time and coverage | Flow, pressure, sample result |
| Scenario | Explicitly labelled simulated or observed conditions | Electricity interruption |
| Recovery option | Proposed work or resource portfolio | Deploy a repair crew and replacement pump |
| Outcome | Result evaluated against the declared service floor | Service restored for a defined cohort |

### 4.2 Typed relationships

Initial relation vocabulary:

- `provides`, `requires`, `consumes`, `produces`;
- `operates`, `maintains`, `repairs`, `supplies`;
- `located_at`, `serves_population`, `connects_to`;
- `can_substitute_for`, `shares_failure_domain_with`;
- `measured_by`, `supported_by`, `contradicted_by`;
- `authorised_by`, `qualified_by`, `supersedes`.

Every dependency edge should carry its semantics, capacity, units, conditions, geography, temporal validity, source owner and evidence reference. Unknown edge properties stay unknown rather than receiving guessed defaults.

### 4.3 Capability record envelope

A v0.1 record should include:

```json
{
  "schema_version": "0.1.0",
  "record_id": "urn:cca:capability:example",
  "record_kind": "service_capability",
  "name": "Water treatment and distribution",
  "status": {
    "qualification": "documented",
    "operational_state": "unknown"
  },
  "owner": {
    "organisation_ref": "urn:org:provider-placeholder",
    "assertion_type": "owner_declared"
  },
  "service_scope": {
    "service_ref": "urn:cca:service:drinking-water",
    "population_ref": "urn:cca:population:cohort-placeholder",
    "geography_ref": "urn:geo:service-area-placeholder",
    "quantity_unit": "litre",
    "quality_profile_ref": "urn:standard:quality-profile-placeholder"
  },
  "dependencies": [],
  "inputs": [],
  "outputs": [],
  "competencies": [],
  "authority_refs": [],
  "maintenance_profile_ref": null,
  "evidence_refs": [],
  "temporal": {
    "asserted_at": "2026-12-18T00:00:00Z",
    "valid_from": null,
    "valid_until": null,
    "observed_at": null
  },
  "data_classification": "synthetic"
}
```

This is an illustrative envelope, not a final JSON Schema and not a real Johannesburg asset or provider record. The final schema must define units, controlled vocabularies, versioning, validation and extension rules.

### 4.4 Separate qualification from operating state

Qualification is an evidence state, not a live condition:

- `proposed`
- `documented`
- `modelled`
- `bench_tested`
- `field_observed`
- `independently_reproduced`
- `operationally_qualified`
- `suspended` / `retracted`

Operating state is separate:

- `available`
- `degraded`
- `unavailable`
- `unknown`

A field-validated capability can be unavailable today. A capability marked available by its owner can still be only documented. Every state transition needs a reason, actor, time, scope and evidence reference. Certification, legal compliance and regulated engineering approval remain with the responsible competent authority.

## 5. Interoperability strategy

CCA should adopt existing standards at the boundary and avoid inventing replacement formats.

| Concern | Existing standard / programme | CCA use |
|---|---|---|
| Dataset catalogues | W3C DCAT 3 | Discover datasets, distributions, versioning and dataset series |
| Provenance | W3C PROV-O | Represent entities, activities, agents and derivation |
| Geospatial city models | OGC CityGML 3.0 | Urban objects, semantics, geometry and spatial relationships |
| Sensor observations | OGC SensorThings API 2.0 | Time-series measurements and sensor metadata |
| Built assets | IFC 4.3 / ISO 16739-1:2024 | Import/export asset semantics rather than creating a competing BIM schema |
| Systems engineering | SysML v2 / KerML and API | System structure, behaviour, interfaces and model exchange |
| Industrial data exchange | OPC UA | Interface to equipment, control and manufacturing information models |
| City performance | ISO 37120, ISO 37122, ISO 37123; ISO 37124:2024 guidance | Crosswalk service, smart-city and resilience indicators |

The standards are complementary, not a single stack. CCA should publish adapters and conformance profiles, not claim compliance merely because a field name resembles a standard term.

Key references:

- [W3C DCAT 3](https://www.w3.org/TR/vocab-dcat/) — new implementations are expected to adopt DCAT 3.
- [W3C PROV-O](https://www.w3.org/TR/prov-o/) — interoperable provenance representation.
- [OGC CityGML](https://www.ogc.org/standards/citygml/) and [SensorThings](https://www.ogc.org/standards/sensorthings/).
- [buildingSMART IFC](https://www.buildingsmart.org/standards/bsi-standards/industry-foundation-classes/).
- [OMG SysML v2 adoption](https://www.omg.org/news/releases/pr2025/07-21-25.htm).
- [OPC UA overview](https://reference.opcfoundation.org/specs/OPC-10000-1/4).
- [ISO 37124:2024](https://www.iso.org/standard/80290.html).

## 6. System architecture and ownership

| Layer | Responsibility | Luminous owner |
|---|---|---|
| Source adapters | Read permitted municipal, utility, scientific, business and public datasets | Platform / Sol-Atlas adapters |
| Dataset and schema registry | Version, licence, owner, access, metadata, schema and freshness | Mycelix / Platform |
| Capability graph | Typed service, asset, provider, resource, skill and dependency relationships | Mycelix Knowledge |
| Evidence ledger | Observation, measurement, provenance, uncertainty, contradiction and qualification state | Mycelix + LISE |
| Spatial context | Geometry, location, routes, lifeline references and spatial scope | Sol-Atlas |
| Simulation and optimisation | Candidate scenarios, constraints, trajectories and recovery portfolios | Symtropy + FSRE |
| Research assistance | Extraction, search, hypothesis generation and decision support | Symthaea |
| Enterprise and work coordination | Verified providers, procurement, repair, skills, production and agreements | Mycelix Marketplace / Supply Chain / Manufacturing / Fabrication |
| Human workbench | Review, comparison, challenge, correction, planning and reporting | Leptos interfaces |
| Reproducible execution | Pinned builds, deterministic fixtures, artifact digests and execution receipts | Luminous Platform |

### Authority and truth boundaries

- Mycelix may establish who is authorised to submit, inspect, approve or act. Governance does not make a disputed physical claim true.
- Symthaea may propose a claim, relation or experiment. It cannot approve its own output.
- Symtropy may generate a simulation result. The result remains simulated until compared with independent observations.
- Sol-Atlas may provide spatial context. Proximity does not prove a live route, network connection or service dependency.
- The Platform may attest to a build, execution or artifact digest. That is not an attestation that the model or external source is correct.
- Only the responsible source owner or competent independent process can qualify measurements, operational states and regulated claims.

## 7. First vertical: Johannesburg water-service capability

### 7.1 Why water first

Water is a useful vertical because it connects essential service outcomes to energy, chemicals, pumps, storage, pipes, telemetry, communications, laboratory sampling, qualified staff, transport, repair parts, procurement, finance and public accountability.

It also gives the Atlas a real measurement discipline. The South African revised compulsory national water and sanitation services standards were gazetted in Government Gazette 52814 on 6 June 2025. The LISE protocol already treats those standards as a crosswalk rather than a compliance certificate.

### 7.2 Pilot scope

Start with a public-data and synthetic-conformance phase. Do not claim a live Johannesburg service assessment until the responsible data owners provide appropriate, permissioned records.

The first vertical should cover:

1. Service obligations and cohort definitions.
2. Expected connection / sampling / incident rosters.
3. Sampling plans, sample custody, laboratory method and quality-control evidence.
4. Service availability, interruption, flow, pressure and repair-response records where valid owner data exists.
5. Dependencies on power, chemicals, pumping, storage, communications, qualified staff, laboratory capacity, access and suppliers.
6. Time-expanded repair and restoration options with stock, replenishment, crew and authority constraints.
7. Local supplier and workshop capabilities, with owner-verified capacity and explicit validity dates.
8. A business opportunity queue for verified gaps: repair, calibration, sampling, components, maintenance, training and local manufacture.

### 7.3 Johannesburg data strategy

The City announced the Integrated Spatial Data Platform and Spatial Plan Management System on 29 August 2025. CCA should treat this as an existing city data capability and potential integration boundary, not a competitor to rebuild. Any access, reuse or API integration requires permission and an agreed data contract.

The City’s Opportunity Centre model lists business-development support, entrepreneurship training, finance and market referrals, procurement assistance and coaching. This may provide a practical route for an eventual SMME pilot, but no partnership or participation is assumed.

Statistics South Africa's Johannesburg municipality profile contains household and service-access indicators, but the profile displays indicators with different apparent reference vintages (including a clearly labelled 2011 key-statistics table). Every indicator must therefore retain its own reference year and method. Do not use a page's latest crawl or update date as the observation date.

### 7.4 First pilot outputs

- A source register with owner, licence, reference year, geography, methodology and access class.
- A water-service obligation crosswalk with exact denominator rules.
- A synthetic but adversarial conformance suite for missing samples, incomplete custody, stale readings, duplicate records and unknown status.
- A dependency map with each edge labelled observed, owner-declared, modelled or hypothesised.
- A time-expanded recovery portfolio over a frozen set of scenarios and resource constraints.
- A supplier/capability register that distinguishes claimed, verified and currently available capacity.
- A public report that separates observed facts, owner claims, model outputs, unknowns and recommendations.

### 7.5 Data protection and critical-infrastructure safety

Use three access classes:

- **Public:** public standards, published indicators, generalised geography and approved open datasets.
- **Partner:** utility or enterprise data shared under a documented agreement and purpose limitation.
- **Restricted:** personally identifiable connection data, exact critical-infrastructure vulnerabilities, security-sensitive network details, credentials and operational control data.

The public Atlas must not expose household-level service records, precise vulnerabilities, credentials, or exploitable infrastructure topology. Publish aggregate or generalised views where appropriate. Keep data minimisation, retention, redaction, access logs, revocation and community challenge mechanisms in the design from the outset.

No CCA component may dispatch crews, change valves, switch power, ration water, issue procurement orders or operate infrastructure. It is a decision-support and evidence system; live action remains under the authority and safety case of the responsible operator.

## 8. Benchmark programme

The benchmark programme is specified in [BENCHMARKS_V0_1.md](./BENCHMARKS_V0_1.md). The competitive boundaries and vendor comparisons are documented in [COMPETITIVE_LANDSCAPE.md](./COMPETITIVE_LANDSCAPE.md). The benchmark programme should evaluate:

1. Evidence integrity and denominator correctness.
2. Capability and dependency graph accuracy.
3. Temporal resource conservation and recovery feasibility.
4. Joint service-failure forecast quality.
5. Evidence-grounded knowledge assistance.
6. Local provider and manufacturing capability matching.
7. Measured field outcomes.

There is no single composite leaderboard score. A strong score in one dimension must not conceal failure in another.

## 9. Delivery sequence

### Phase 0 — contract and inventory

- Freeze this RFC and the benchmark charter on a research branch.
- Inventory the current LISE, FSRE, NRES, Knowledge, Fabrication, Manufacturing, Supply Chain and Sol-Atlas interfaces.
- Build a standards mapping table, source register and ownership map.
- Record which components are executable, synthetic, unit-tested, multi-agent tested, deployed, independently reviewed or physically validated.

### Phase 1 — static evidence slice

- Define the first capability record and evidence envelope.
- Build adapters for the existing LISE and FSRE formats before writing new domain models.
- Add explicit statuses, provenance, bitemporal semantics and data classification.
- Validate schema, digests, expected rosters and negative controls without a network runner.

### Phase 2 — synthetic end-to-end slice

- Connect a water service floor, sampling evidence, dependency graph and time-expanded recovery portfolio.
- Run independent golden fixtures and an evaluator that does not share the candidate's implementation.
- Compare the joint failure model with independent and empirical baselines.
- Publish every failed case and all claim ceilings.

### Phase 3 — partner-grounded pilot

- Seek permissioned data and domain review from the relevant operators, laboratories, businesses and community representatives.
- Validate one bounded service area with the data owners.
- Keep all operational decisions with the responsible authorities.
- Measure service outcomes and local supplier participation prospectively.

### Phase 4 — replication

- Repeat the protocol in a second service area or municipality.
- Publish adapters and conformance fixtures.
- Only then make claims about portability or generality.

## 10. Research risks and unresolved questions

1. **Ontology sprawl:** A universal ontology is expensive and can become unusable. Start with one water vertical and publish narrow extensions.
2. **False precision:** Do not infer asset capacity, dependency strength or current availability from incomplete records.
3. **Incentive contamination:** Do not use tokens, popularity, voting or reputation as substitutes for scientific or operational evidence.
4. **Model monoculture:** Support multiple simulators, solvers, source owners and evidence custodians.
5. **Data sovereignty:** No municipal, business or community record becomes public merely because it can be technically ingested.
6. **Unclear legal thresholds:** Preserve exact standard editions, clauses, units and competent interpretations; do not infer regulatory compliance from generic metrics.
7. **Evaluation leakage:** Public examples support development only; holdout scenarios and the evaluator must be independently controlled.
8. **Operational overreach:** The Atlas must remain non-actuating until separate safety cases, authority and operator integrations exist.

## 11. Success definition

The first success is not a beautiful 3D city map or a large knowledge graph. It is a small, independently reproducible chain:

**A defined service obligation → a complete expected denominator → qualified observations → an evidence-backed dependency graph → a feasible recovery portfolio → a human-reviewed local supplier or repair pathway → an independently measured outcome.**

If this chain works for one bounded water-service case, it creates a credible foundation for electricity, sanitation, food, housing, healthcare, transport, communications, manufacturing and wider economic development.

The Atlas should remain portable, openly documented and useful without Symthaea, Mycelix or any one vendor. Its value lies in making real capability visible, testable, contestable and improvable.
