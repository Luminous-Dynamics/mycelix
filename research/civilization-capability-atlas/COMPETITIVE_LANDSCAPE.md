# Civilization Capability Atlas — external landscape and interoperability

**Status:** Research crosswalk; not a claim of superiority  
**Date:** 2026-12-18  
**Parent:** [CCA research index](./README.md)

## 1. Existing SOTA owners

There is no single industry product for “rebuilding civilization”. The problem spans urban GIS, BIM, infrastructure twins, operational ontologies, water engineering, scientific modelling, industrial production, institutions and public-service assurance.

Luminous already has dedicated incumbent-comparison programmes:
- [CityMaker industry crosswalk #600](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/600) owns the AEC design-to-operations comparison.
- [CityMaker industry/assurance comparison #502](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/502) is a relevant infrastructure/BIM/twin/ontology comparison.
- [CIVDYN engine comparison #3787](https://github.com/Luminous-Dynamics/symtropy/issues/3787) owns fair agent-based modelling runtime/interoperability comparisons.
- [CIV-IMPACT #5046](https://github.com/Luminous-Dynamics/mycelix/issues/5046) owns the incremental value of composed decision systems.
- [LISE Global Water #7017](https://github.com/Luminous-Dynamics/mycelix/issues/7017) owns global water-service assurance crosswalks.

CCA should index these, not launch parallel vendor comparisons.

## 2. Relevant incumbents

### Spatial and urban planning
- City of Johannesburg ISDP/SPMS: the City announced its integrated spatial data and planning systems on 29 August 2025. CCA/CityMaker should use permitted spatial references and metadata rather than imply the municipal data landscape is empty.
- Esri ArcGIS Urban: urban planning, zoning, 3D planning, impact analysis and scenario comparison.
- OGC CityGML 3.0: semantic 3D city-model exchange; consume spatial references without creating a competing geometry system.

### Infrastructure and enterprise twins
- Bentley iTwin: infrastructure engineering, reality and IoT data integration and lifecycle twins.
- Palantir Foundry Ontology: objects, links, properties, actions/functions, security and operational workflows. This is a serious conceptual competitor. An ontology or graph is not itself a differentiator.
- IFC and buildingSMART IDS: built-asset semantic and information-requirement interoperability. IDS does not establish physical geometry or engineering correctness.
- OPC UA: industrial equipment and information-model interoperability.

### Water and public-service assurance
- EPANET and WNTR: reference hydraulic/network modelling and analysis.
- REWET and BattLeDIM: specialised restoration and leakage/detection research comparators where the task fits.
- WHO/UNICEF JMP: household service ladder, accessibility and lived experience.
- WHO GDWQ: risk management, water safety planning, sampling and surveillance.
- ISO 24510/24512: water-service user and utility management/assessment guidance; not universal numeric thresholds.
- IBNET/IWA water balance: operational and utility-level indicators. Network/system metrics must not substitute for household-level availability, quality, sufficiency or accessibility.

### Civilizational and agent-based modelling
CIVDYN #3787 already identifies Agents.jl, Mesa, NetLogo and other ABM ecosystems for matched workload tests. CCA should focus on domain-specific scientific adequacy, empirical calibration, outcome distribution and cross-owner integration—not assume a Rust runtime is inherently more correct or faster.

## 3. Competitive differentiation to test

The candidate differentiator is not a larger knowledge graph, new ontology, globe, digital twin, general simulator, or AI that writes plans. Those categories are already served by industry and open systems.

The hypothesis worth testing is an evidence-preserving, federated design-to-service-to-outcome loop across independent source owners:

Need/service floor → owner-native evidence → model/design → feasible plan → legitimate human authorization → accepted work → measured service → correction and learning.

The platform must preserve each owner's semantics, scope, data rights, time, units, uncertainty, authority and claim ceiling. If it merely moves data or increases dashboards, it has not created meaningful superiority.

A fair comparison requires the strongest specialist tools, human workflows, siloed-but-competent integration, partial-stack and leave-one-component-out baselines, and the full composition—under identical source data, rights, staffing, compute, budget, horizon and safety constraints. Include integration, training, review and recovery costs. Preserve failed, unknown, invalid and abstained runs.

## 4. Standards currency and interoperability

Use exact published editions and distinguish approved standards from drafts.

- W3C [PROV-O](https://www.w3.org/TR/prov-o/) for provenance relations.
- W3C [DCAT 3](https://www.w3.org/TR/vocab-dcat/) for dataset catalogues and distributions.
- OGC [CityGML 3.0](https://www.ogc.org/standards/citygml/) for semantic city models.
- OGC [SensorThings API 2.0](https://www.ogc.org/standards/sensorthings/) for sensor observations and Things; version 2.0 was published in November 2026. Check actual implementation support and conformance before assuming interoperability.
- buildingSMART [IFC](https://www.buildingsmart.org/standards/bsi-standards/industry-foundation-classes/) and [IDS](https://www.buildingsmart.org/standards/bsi-standards/information-delivery-specification-ids/).
- [OPC UA](https://reference.opcfoundation.org/specs/OPC-10000-1/4) for industrial interoperability.
- ISO 24510:2024 and ISO 24512:2024 for water-service frameworks.
- ISO 37120:2018 remains the published edition in this research snapshot; ISO/DIS 37120 Edition 3 remains draft/enquiry-stage and must not be represented as a published replacement.
- ISO 37123:2019 and ISO 37124:2024 for resilience/smart-city guidance.

## 5. Comparison policy

For any “Luminous beats SOTA” claim, publish the named task/scope, incumbent product/version, tested features, identical input/data rights/budget/operator skill/horizon, ground-truth and evaluator custody, raw results, uncertainty, failures, full operating cost and independent adjudication.

A competitor feature that was not tested or documented is Unknown, not absent. A standard is not conformance. A synthetic oracle is not a field benchmark.

## 6. Source register

- City of Johannesburg ISDP/SPMS announcement (29 August 2025): https://www.joburg.org.za/newsroom/joburg-launches-sas-first-integrated-spatial-data-and-planning-system-2/
- Esri ArcGIS Urban: https://www.esri.com/en-us/arcgis/products/arcgis-urban/overview
- Bentley iTwin: https://developer.bentley.com/itwinplatform/
- Palantir Foundry Ontology: https://www.palantir.com/docs/foundry/ontology
- EPA EPANET: https://www.epa.gov/water-research/epanet
- BattLeDIM: https://battledim.ucy.ac.cy/
- WHO/UNICEF JMP: https://washdata.org/
- WHO GDWQ 2026: https://www.who.int/publications/i/item/9789240121225
- OGC SensorThings: https://www.ogc.org/standards/sensorthings/
- ISO: https://www.iso.org/
