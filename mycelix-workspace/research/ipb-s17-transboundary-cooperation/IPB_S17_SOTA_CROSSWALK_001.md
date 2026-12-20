# IPB-S17 — state-of-the-art and standards crosswalk

**Snapshot:** 20 December 2026  
**Purpose:** identify valid comparators and non-comparable tool classes. This is a research crosswalk, not an exhaustive systematic review or independent vendor test.

## 1. Recent transboundary allocation research

### Multi-stage Rubinstein bargaining (2026)

Yuan et al., “Allocating water resources in transboundary river basins: A sequential Rubinstein bargaining approach with risk discounting,” *Journal of Hydrology: Regional Studies* 63 (February 2026), 102989. DOI: https://doi.org/10.1016/j.ejrh.2025.102989

The paper applies multi-stage Rubinstein bargaining to Mekong Basin allocation. It uses a coalition assumption for downstream states and incorporates actor risk levels/preferences into discount factors. It compares allocation stability with proportional, adjusted proportional, constrained equal loss/award and Shapley-style bankruptcy approaches.

What IPB-S17 should reuse:
- a source-aligned bargaining baseline;
- explicit bargaining order and discount-factor assumptions;
- comparisons with classical allocation rules;
- stability and sensitivity reporting.

What IPB-S17 should add:
- heterogeneous multi-actor participation without silently collapsing actors into a coalition;
- dynamic rather than fixed bargaining conditions;
- negotiation costs and changing outside options;
- household and ecological minimum floors as non-compensable constraints;
- uncertain physical supply and model disagreement;
- strategic information production and source dependencies;
- local mandates, consent, appeal, remedy and safe exit;
- repeated institutional feedback and lock-in.

The paper itself identifies dynamic discount factors, negotiation costs, ecological demands and climate-change scenarios as future research directions. IPB-S17 treats these as explicit benchmark axes, not solved capabilities.

### Stochastic/dynamic bargaining with inflow forecast error (2026)\n\nFu et al., “A Stochastic Dynamic Rubinstein Bargaining Framework for Transregional Water Resources Allocation Considering Inflow Forecasting Errors,” *Water Resources Management* 40(8) (June 2026), DOI: https://doi.org/10.1007/s11269-026-04712-1.\n\nThis study makes the Rubinstein bargaining discount factor dynamic with bargaining rounds, demand deviation and adjustment coefficients; it also models negotiation time and water loss costs and studies allocation uncertainty under inflow-forecast errors in the Ganjiang Basin. IPB-S17 should add this as a separate B3a comparator when its assumptions and data are reproducible. It should not be conflated with the Mekong multi-stage/risk-discount model above.\n\nWhat IPB-S17 should compare beyond the published setup: heterogeneous actor coalitions, local mandate changes, environmental and household floors as hard constraints, strategic information production, evidence dependence, remedies and institutional exit. Those are proposed extensions, not results of the cited paper.\n\n## 2. Agreement practice and typologies

“Transboundary water allocation in practice: global trends in international freshwater agreements,” *Water Policy* 28(3), 355–374 (2026). DOI: https://doi.org/10.2166/wp.2026.290

This work focuses on how water is physically allocated between states through international agreements, rather than treating cooperation only as a negotiation question. It develops a typology separating the practical allocation mechanism from its context. Its global review reports that about 39% of agreements in its analysed corpus include allocation mechanisms; it also finds increasing attention to groundwater-specific mechanisms and environmental allocation. Treat the percentage as the study's corpus result, not a universal estimate of all agreements.

IPB-S17 should use real agreement typologies as a later source of scenario classes only after legal-source permissions and jurisdictional status are reviewed. Do not assume that one basin's rule can be transferred to another basin without the context that made it legitimate and workable.

## 3. Governance indicator baselines

### OECD Water Governance Indicator Framework

The OECD framework uses 36 input/process indicators, a broader conditions checklist and an action plan. It is a voluntary multi-stakeholder self-assessment tool intended to support transparent dialogue at city, basin, regional or national scales. It was pilot-tested by 11 institutions across different scales and contexts.

Reference: https://www.oecd.org/en/data/insights/data-explainers/2024/06/oecd-water-governance-indicator-framework.html

Use it as:
- a governance-process reference;
- an input to human-led institutional review;
- a source of process dimensions and discussion prompts.

Do not present it as a physical outcome oracle, causal impact estimator, dynamic bargaining benchmark or automatic legal-compliance test. IPB-S17 should complement this framework with reproducible scenario-level evidence and explicit physical/authority/epistemic boundaries, not replace its deliberative role.

### SADC Revised Protocol on Shared Watercourses

The SADC Revised Protocol was signed on 7 September 2000 and provides a regional cooperation framework for shared watercourses, including information exchange and coordinated protection/development. Official source: https://sadc.int/document/revised-protocol-shared-watercourses-2000-english

The SADC water programme describes 15 shared river basins across 12 mainland Member States and 12 basin organisations or management authorities at different stages of development. Official context: https://www.sadc.int/pillars/water-0

Use the Protocol as a legal-source reference in a later reviewed source/applicability fixture. This IPB-S17 synthetic scenario does not determine treaty party status, domestic implementation, provision applicability or the content of any real water right.

### ORASECOM Water Information System

ORASECOM describes its information-sharing commitments under the SADC Protocol and ORASECOM Agreement, including exchange of available hydrological, hydrogeological, water-quality, meteorological and environmental data. It also describes work toward standardised collection, processing and dissemination.

Reference: https://wis.orasecom.org/wis-about/

This is an existing institutional information-sharing capability, not evidence that every dataset is complete, independent, current, comparable or legally sufficient. IPB-S17 must test data quality, common dependencies, time semantics and source-specific permissions rather than treating a shared portal as a truth oracle.

## 4. Physical-model software and industry positioning

Hydrological and water-resource tools such as WEAP, RiverWare, MIKE HYDRO Basin, MODSIM and specialist rainfall-runoff, groundwater and hydraulic models solve different physical/planning tasks. They are not direct comparators for institutional legitimacy, local authority, due process or remedy.\n\n- **WEAP** already combines demand, supply, allocation, water quality, catchment hydrology, surface/groundwater interaction and scenario/policy analysis; its embedded linear programme solves water-allocation equations. It supports single watersheds and complex transboundary basins. IPB-S17 must not claim to replace WEAP's physical/planning scope. References: https://www.weap21.org/index.asp?action=202 and https://www.sei.org/tools/weap/.\n- **MIKE HYDRO Basin** provides catchment yield, allocation/shortage, climate resilience, drought, flood, contaminant transport, surface/groundwater and integrated water-resource modelling. It is a physical/model-planning comparator, not an institutional-governance evaluator. Reference: https://www.dhigroup.com/technologies/mikepoweredbydhi/mike-hydro-basin.\n- **Lexis+ with Protégé (South Africa)** offers AI-assisted legal research/drafting grounded in LexisNexis materials including LAWSA, cases, legislation and Practical Guidance, and citation status/treatment verification. **Thomson Reuters CoCounsel Legal** integrates Westlaw primary law, Practical Law guidance and cross-border legal research across more than 100 countries/territories. These products are strong legal content/workflow baselines. IPB-S17 does not compete on licensed corpus breadth, professional legal drafting or lawyer productivity; its potential differentiator is the federated operational chain from locally authorized obligation to contestable physical/outcome evidence and remedy. References: https://www.lexisnexis.com/en-za/lexis-plus-protege and https://www.thomsonreuters.com/en/press-releases/2026/october/legal-work-crosses-borders-now-so-does-cocounsel-legal.

Symtropy #8278 already owns a task-specific physical-model qualification protocol for AquaFabric Africa. IPB-S17 must consume qualified physical receipts and remain outside solver competition.

For physical work, compare like-for-like task contracts, model suitability, boundary conditions, calibration, spatial/temporal holdouts, conservation, uncertainty and operational envelope. A governance benchmark result cannot prove hydrological forecast skill.

## 5. What is and is not a fair SOTA claim

A meaningful contribution would be a reproducible benchmark that composes, in one matched experiment:

1. physical basin state and service constraints;
2. multi-party allocation/bargaining mechanisms;
3. strategic evidence production and source-dependency limits;
4. legally and locally scoped authority;
5. participation, dissent, appeal, remedy and exit;
6. repeated adaptation and long-run institutional feedback.

This is a research hypothesis about a useful integration gap, not proof that no other system or paper does it. Before a novelty claim, conduct a systematic literature and product review with search strings, inclusion/exclusion criteria and a dated evidence table.

Do not claim that IPB-S17 is better than commercial hydrological platforms. Its proposed comparison is with assumption-compatible allocation and governance mechanisms on the dimensions above. Commercial physical tools remain specialist baselines for the physical layer.

## 6. Primary references

- Yuan et al. (2026), DOI 10.1016/j.ejrh.2025.102989.
- “Transboundary water allocation in practice” (2026), DOI 10.2166/wp.2026.290.
- OECD Water Governance Indicator Framework: https://www.oecd.org/en/data/insights/data-explainers/2024/06/oecd-water-governance-indicator-framework.html
- SADC Revised Protocol on Shared Watercourses: https://sadc.int/document/revised-protocol-shared-watercourses-2000-english
- SADC Water programme: https://www.sadc.int/pillars/water-0
- ORASECOM WIS: https://wis.orasecom.org/wis-about/
