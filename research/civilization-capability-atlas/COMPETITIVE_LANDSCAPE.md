# Civilization Capability Atlas — Competitive Landscape v0.1

**Status:** Research comparison; vendor descriptions are based on public documentation  
**Date:** 2026-12-18  
**Parent:** [CCA research RFC](./README.md)  
**Purpose:** Define the real competitive boundary and prevent novelty claims that are already covered by industry systems or standards.

## 1. Executive assessment

There is no single product that can fairly be called the state of the art for "rebuilding civilization." The problem spans urban GIS, infrastructure digital twins, asset and product lifecycle management, operational data platforms, knowledge graphs, restoration optimisation, public-service measurement and local economic development.

The strongest products and standards already solve important subsets. CCA should not attempt to replace them. It should integrate them through open data contracts and test whether the combined workflow produces better evidence and service outcomes.

The closest conceptual competitor is not a conventional encyclopedia. It is an operational ontology platform such as Palantir Foundry, combined with specialist infrastructure and GIS tools. This comparison must be taken seriously.

## 2. Industry comparison

### 2.1 City spatial planning — City of Johannesburg ISDP / SPMS and Esri ArcGIS Urban

Esri documents ArcGIS Urban as a web-based GIS urban-planning solution for plan creation, impact analysis, visualization of citywide projects, 3D scenario comparison, zoning, metrics and public engagement.

Johannesburg announced its Integrated Spatial Data Platform (ISDP) and Spatial Plan Management System (SPMS) on 29 August 2025. The City describes the ISDP as consolidating spatial information from City departments and municipal entities into an integrated repository, with spatial analysis and dynamic reporting.

**What CCA should do:**
- Treat the City system as an upstream data and institutional boundary.
- Use OGC-compatible spatial identifiers and exchange formats.
- Attach service, evidence and dependency semantics to permitted references.
- Avoid rebuilding a generic GIS or municipal spatial-plan manager.

**What to measure:** time to connect a permitted spatial feature to a qualified service capability; correct handling of spatial resolution, stale data and unknown network relationships; and whether a resulting service-gap analysis is more complete than the GIS-only baseline.

Sources:
- https://doc.esri.com/en/arcgis-urban/latest/get-started/get-started-what-is-urban.html
- https://www.esri.com/en-us/arcgis/products/arcgis-urban/overview
- https://www.joburg.org.za/newsroom/joburg-launches-sas-first-integrated-spatial-data-and-planning-system-2/

### 2.2 Infrastructure digital twins — Bentley iTwin

Bentley describes iTwin as an open, scalable platform with APIs and services for infrastructure digital-twin applications. It integrates engineering data from diverse tools with reality data and operational sources such as IoT sensors and drones, across infrastructure asset lifecycles.

**What CCA should do:**
- Reuse engineering and asset models rather than create another 3D geometry system.
- Link asset identities to service populations, operational constraints, evidence, maintenance capability and recovery portfolios.
- Preserve model/source version and validity; distinguish modelled state from observed state.

**What to measure:** completeness and correctness of service dependencies that cross the asset-model boundary; time to reconcile asset, observation and maintenance records; and recovery-plan quality under owner-qualified constraints.

Source: https://developer.bentley.com/itwinplatform/

### 2.3 Operational ontology and action layer — Palantir Foundry

Palantir describes Foundry's Ontology as an operational layer connecting datasets and models to real-world entities, with object types, properties, links, actions, functions and dynamic security. Its data integration documentation also describes lineage, versioning and granular security.

This is the closest analogy to the broad "civilization capability operating system" framing. CCA must assume that a capable commercial platform can already integrate organizational data, represent real-world objects and relationships, and support governed workflows.

**What CCA should do differently:**
- Make the public-service obligation and cohort denominator first-class domain objects, not just business KPIs.
- Keep capability relationships separate from evidence that qualifies each relationship.
- Preserve source-owner authority and uncertainty as machine-checkable data.
- Use interoperable standards and portable evidence packages, not a proprietary ontology as the only source of truth.
- Support federated participation among independent municipalities, operators, businesses, laboratories and community organizations.
- Make local productive capability and repair/recovery pathways part of the same traceable workflow.

**What to measure:** whether CCA reduces unsupported claims, false "available" states, denominator errors, invalid action proposals and end-to-end service restoration cost/time compared with an equivalent Foundry-style workflow or a human-led baseline. The comparison must use identical source data, permissions, tasks, hardware and review time.

Sources:
- https://www.palantir.com/docs/foundry/ontology
- https://www.palantir.com/docs/foundry/data-integration
- https://www.palantir.com/platforms/foundry/digital-twin

### 2.4 Engineering and manufacturing digital thread

The standards landscape is substantial:
- IFC 4.3 is an open, machine-interpretable description of built assets.
- SysML v2 and KerML provide a systems-modelling foundation and API.
- OPC UA supplies information, communication, transport, security and conformance models for industrial data exchange.
- CityGML 3.0 provides an interoperable conceptual model for 3D urban objects.
- SensorThings provides geospatial sensor-data interoperability.

**What CCA should do:** map these systems into service capability and evidence records. A qualified manufacturing capability requires more than a product listing: process, machine, materials, skill, capacity, quality method, safety scope, lead time and current availability must be known.

**What to measure:** correct translation of interfaces and units, preservation of source identity and revision, manufacturing feasibility under explicit constraints, and measured quality of an actual produced part.

### 2.5 Knowledge graphs and GraphRAG

Graph retrieval and LLM-assisted knowledge-graph construction are active research areas. GraphRAG-Bench (2025) evaluates multi-hop domain reasoning across graph construction, retrieval and answer generation. LLM-KG-Bench (2026) provides an extensible task framework and reports an evaluation across more than 40 contemporary models and 26 tasks.

These provide useful external reference points, but CCA needs an additional domain-specific evaluation:
- Does each cited source actually support the claim?
- Was it valid at the time being asked about?
- Does the evidence cover the relevant service cohort and geography?
- Is the answer distinguishing observed, owner-declared, simulated and hypothesised information?
- Does the system abstain when the expected denominator or evidence is incomplete?
- Does the recommendation preserve authority and human review?

Sources:
- https://arxiv.org/abs/2506.02404
- https://journals.sagepub.com/doi/10.1177/22104968261461351

## 3. What is genuinely differentiating for CCA?

The following is a research hypothesis, not a novelty or performance claim.

| Candidate differentiator | Existing market coverage | CCA hypothesis to test |
|---|---|---|
| City spatial information | Strong: municipal GIS, Esri, OGC | Reuse spatial data while adding service and evidence semantics |
| Infrastructure digital twin | Strong: Bentley, IFC, CityGML, sensor platforms | Connect assets to public service floors and recovery outcomes |
| Operational ontology | Strong: Palantir and enterprise platforms | Federated, cross-organization and source-owner-controlled capability/evidence model |
| Knowledge graph retrieval | Strong and rapidly evolving | Evidence-entailment, temporal validity, abstention and claim-ceiling controls for civic/engineering decisions |
| Restoration optimisation | Established operations research and specialist tools | Couple candidate schedules to owner-qualified evidence, time validity, cohort service floors and local repair capacity |
| Public-service indicators | Established: ISO 37120/37122/37123 and regulatory metrics | Trace each indicator to its raw denominator, evidence, uncertainty and source owner |
| Local productive capacity | Fragmented among supplier, procurement, skills and manufacturing systems | Connect a verified service gap to qualified local repair, production, training and procurement options |
| Community governance | Existing civic platforms and institutional workflows | Separate decision rights and consent from epistemic verification; preserve challenge and correction |

CCA's strongest possible advantage is **the end-to-end traceability of service capability**:

`service floor → denominator → evidence → dependency → recovery option → qualified provider → observed outcome`

Most importantly, this chain should be portable across institutions and should not require a single vendor, AI model or central authority to become the owner of all source data.

## 4. Where not to compete

Do not:
- build a replacement municipal GIS or 3D city modeller;
- build a replacement BIM authoring or infrastructure engineering suite;
- replace industrial control protocols or operational historians;
- claim a novel universal ontology;
- write a new general-purpose optimiser before benchmarking specialist solvers;
- build a new graph-retrieval system without testing against current GraphRAG/KG baselines;
- treat Holochain consensus, token reputation or model confidence as physical evidence;
- infer local supplier capability from a directory listing alone.

Integrate first. Replace a specialist subsystem only when a reproducible benchmark demonstrates a measurable advantage and migration costs are justified.

## 5. How to prove that CCA does better

The first head-to-head programme should use three bounded demonstrations.

### A. Evidence-grounded service assessment

Input: a frozen set of water-service obligations, expected household/sample/incident rosters and measurement records.

Compare: existing source reports, LISE evaluator, a human analyst and CCA.

Measure: denominator correctness, missingness treatment, sample/measurement provenance, unsupported assertions, time to complete an audit-ready report and independent reviewer agreement.

### B. Multi-period restoration

Input: an identical water-service scenario with power, chemical, pump, staffing, stock, delivery, laboratory and access constraints.

Compare: an exact oracle on small instances, transparent heuristic, specialist restoration solver, FSRE baseline and CCA workflow.

Measure: feasibility, optimality gap, resource conservation, service-floor exposure by cohort, stable recovery time, cost and sensitivity to unknown evidence.

### C. Local productive-capability matching

Input: a verified infrastructure need and an owner-validated roster of workshops, laboratories, suppliers and qualified workers.

Compare: ordinary category search, human-curated procurement list and CCA.

Measure: false supplier claims, top-k precision/recall, quote accuracy, lead time, qualification fit, actual procurement success and verified local participation.

All three need sealed holdout cases, pre-registered measures and independent adjudication.

## 6. Strategic position

CCA should be positioned as an **open service-capability and evidence interoperability layer**, not a universal replacement for existing software.

A realistic competitive strategy is:

1. Integrate with municipal spatial data and published service indicators.
2. Connect asset/engineering models and observations through open standards.
3. Qualify the evidence and denominator behind service claims.
4. Evaluate interdependent service trajectories and recovery options.
5. Connect viable gaps to real local suppliers, skills and manufacturing.
6. Measure whether the workflow improves outcomes.

The Book remains a strong knowledge-preservation and educational product. Esri, Bentley and Palantir are serious specialist/platform competitors. The Atlas will only deserve a claim of being better after it demonstrates an independently measured advantage on an agreed task.

## 7. Source register

- OGC CityGML: https://www.ogc.org/standards/citygml/
- OGC SensorThings: https://www.ogc.org/standards/sensorthings/
- W3C DCAT 3: https://www.w3.org/TR/vocab-dcat/
- W3C PROV-O: https://www.w3.org/TR/prov-o/
- buildingSMART IFC: https://www.buildingsmart.org/standards/bsi-standards/industry-foundation-classes/
- OMG SysML v2 final adoption: https://www.omg.org/news/releases/pr2025/07-21-25.htm
- OPC UA: https://reference.opcfoundation.org/specs/OPC-10000-1/4
- ISO 37124:2024: https://www.iso.org/standard/80290.html
- City of Johannesburg ISDP/SPMS announcement (29 August 2025): https://www.joburg.org.za/newsroom/joburg-launches-sas-first-integrated-spatial-data-and-planning-system-2/
- Johannesburg Opportunity Centres: https://joburg.org.za/joburg-for-business/opportunity-centers/
