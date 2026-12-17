# Industrial SOTA comparison and PCN positioning

Status: research comparison based on current public vendor documentation, 17 December 2026. Vendor pages describe product capabilities; they do not provide independently matched performance results. This document is a product-positioning and benchmark plan, not a claim of superiority.

## 1. What incumbents already do well

| Product/system | Publicly described strength | What PCN should do |
|---|---|---|
| SAP Digital Manufacturing | MOM, shop-floor execution, live KPIs, resource orchestration across inventory, quality, labour and maintenance; staff by skills; closed-loop planning and dispatch | Integrate with SAP where used. Avoid recreating MES, execution worklists, labour tracking, inventory staging or standard KPIs. Add cross-enterprise capability qualification and evidence receipts. |
| Siemens Opcenter | MOM portfolio; Opcenter Execution manages work orders, BOM, routing, traceability and work centre resources; Quality handles inspections/nonconformance/CAPA; APS finite-capacity scheduling across resources, materials and time | Treat Opcenter as an execution/scheduling provider. PCN can consume schedules and expose externally evidenced supplier/lab/test capabilities and booking authority across independent organisations. |
| Palantir Foundry Ontology | Integrates fragmented ERP/MES/CRM/edge data into shared operational objects, relations and actions, with workflows and simulations | Do not compete on generic enterprise ontology. PCN's distinctive schema should encode evidence scope, issuer authority, expiry/revocation, qualification lifecycle, temporal resource claims and capability closure. |
| Tulip | Frontline applications, connected machines/sensors/enterprise systems, governed local workflows, quality, traceability and electronic records | Integrate frontline execution and operator evidence. Do not make a competing no-code operator-app platform. |
| Hitachi Energy TXpert | Open ecosystem for transformer monitoring, third-party sensors, asset performance, services, life assessment and condition-based maintenance | Integrate condition-monitoring and asset data. PCN/TLA should connect it to manufacturing, acceptance, repair, qualification, calibration, warranty and cross-owner lifecycle provenance. |
| GE Vernova MS 3000 | Modular transformer online condition monitoring; connects sensors, DGA, bushings, cooling, tap changer, transient overvoltage and partial-discharge information, with diagnostic recommendations | Integrate diagnostics. Do not rebuild sensor hubs or claim superior failure prediction without a controlled field comparison. |
| NIST TIDAL programme | Measurement science and reference architecture for teamed, integrated, digital-twin-assured, layered industrial intelligence; proposed open integration test bench and benchmarks | Adopt its discipline and compatible testbed patterns. Extend evaluation toward cross-enterprise qualification, resource-owner authority, capability reproduction and dependency resilience. |

Sources (public product descriptions):
- SAP Digital Manufacturing: https://www.sap.com/products/scm/digital-manufacturing.html
- SAP feature description: https://www.sap.com/products/scm/digital-manufacturing/features.html
- Siemens Opcenter portfolio: https://www.siemens.com/en-us/products/opcenter/
- Siemens OT-to-MES integration and APS description: https://www.siemens.com/en-us/content/architecture-hub/op-center/
- Palantir Foundry Ontology: https://www.palantir.com/explore/platforms/foundry/ontology/
- Palantir architecture centre: https://www.palantir.com/docs/foundry/architecture-center/overview
- Tulip platform: https://www.tulip.co/platform/
- Hitachi Energy TXpert: https://www.hitachienergy.com/products-and-solutions/transformers/the-txpert-ecosystem
- GE Vernova MS 3000: https://www.gevernova.com/electrification/automation/transformer-monitoring/ms-3000
- NIST TIDAL: https://www.nist.gov/programs-projects/super-intelligence-si-manufacturing

## 2. Do not claim an empty market

There is no defensible claim that PCN is the first to use manufacturing knowledge graphs, asset ontologies, multi-agent AI, digital twins, supplier portals, traceability, finite capacity scheduling, or condition monitoring. These are established product/research areas.

The gap hypothesis is the **combination and verification boundary**:

1. A buyer's requirement is decomposed into product/process/test/qualification constraints.
2. A supplier proves a specific capability at a specific site and revision.
3. The evidence issuer is authorised for that claim type.
4. The exact method, range, unit, uncertainty and relevant standard edition are matched.
5. Available capacity is time-bound and not confused with rated/nameplate capacity.
6. The resource owner accepts a booking; a snapshot calculation is not a reservation.
7. Execution and acceptance evidence close the loop.
8. Capability can be repaired, replaced, reproduced and independently requalified.
9. Sensitive supplier data can remain private while claims are selectively disclosed.
10. Missing/contradictory evidence causes a useful HOLD or information request, not a fabricated answer.

This is a product hypothesis to test—not a proven moat.

## 3. Architecture boundary

PCN/IQX should be a **federated assurance and capability-formation layer**, not the system of record for every participant.

- ERP/MRP: orders, inventory, purchasing, costs, planning.
- MES/MOM: execution, work instructions, work tracking, production events.
- PLM/PDM: controlled product configuration, design revisions, engineering change.
- QMS/LIMS: inspections, samples, nonconformance, test execution and lab workflows.
- CMMS/APM: assets, maintenance and condition monitoring.
- AAS/OPC UA/UNS/standard connectors: exchange representations and telemetry.
- Mycelix: participant identity/credentials, evidence provenance, authority and selective disclosure.
- IQX: exact scope, service authority, standards lifecycle and calibration qualification.
- PCN: cross-organisation capability graph, product-to-process compilation, closure analysis and evidence-backed pathway selection.
- Symtropy: deterministic scenario/schedule/recovery simulation.
- Symthaea: advisory discovery, information acquisition, candidate reasoning and abstention; never self-authorizes.
- Human/resource-owner: legal/technical approval and actual booking/physical execution authority.

Integration contracts should be explicit. Do not create bidirectional write paths into ERP/MES by default. Begin with read-only evidence ingestion and signed proposal/receipt patterns.

## 4. Highest-value differentiators to test

### A. Qualification correctness
Can PCN avoid false promotion of a facility or supplier because a brochure, expired certificate, wrong site, wrong authority role or stale scope looks plausible?

### B. Capacity correctness
Can PCN distinguish throughput rates from concurrency, rated capacity from available capacity, and availability snapshots from resource-owner bookings?

### C. Capability closure
Can it identify that nominally diverse suppliers share one upstream cut set, or that a factory cannot maintain its own critical production equipment?

### D. Cross-company privacy
Can buyers verify critical claims without seeing a full production schedule, confidential BOM, unit costs, customer list or competitor workload?

### E. Human work reduction
Does it reduce the combined buyer + supplier + auditor effort, or merely move paperwork from one party to another?

### F. Industrialisation value
Does it help select the most economical resilience pathway among restoration, second-source development, technology transfer, test-lab expansion, workforce training, inventory buffers and import substitution?

## 5. Matched benchmark design

Use the same requirement, evidence, product scope, site, holdout data, risk class and compute budget for:
1. current manual spreadsheet/document workflow;
2. configured ERP/MES/PLM/QMS/LIMS already deployed by a participant;
3. specialist qualification/accreditation workflow;
4. generic RAG/agent over the same documents;
5. graph-search/MIP/simulation baseline;
6. PCN/IQX.

Measure by task, not one pooled score:
- requirement recall, precision and source-anchor completeness;
- exact scope and authority false-accept / false-reject;
- stale/superseded/withdrawn evidence handling;
- false schedule-feasibility and over-capacity bookings;
- context ablation and grounding;
- decision calibration and selective-abstention utility;
- p50/p95/p99 latency, memory, token/compute and operating cost;
- supplier privacy leakage and inference risk;
- human review time and total person-hours across organisations;
- time-to-qualify, time-to-book, time-to-delivery, first-pass yield, rework and on-time delivery;
- resilience outcomes: cut-set recall, repair closure, grace period, replacement localisation and capability reproduction.

Targets:
- zero seeded false qualifications;
- zero over-capacity accepted bookings;
- 100% provenance for every claim used to pass a critical gate;
- calibrated uncertainty with holdout coverage reported;
- zero unauthorised disclosure in the frozen privacy corpus;
- at least 30% reduction in total evidence-assembly person-hours is a proposed pilot objective, to be confirmed or rejected against a measured baseline.

No performance/superiority claim until the benchmark has independent adjudication, reproducible corpus hash, configured incumbent baselines and confidence intervals. No synthetic result is a field result.

## 6. Product strategy

1. Start as an integration product for manufacturers and buyers already running ERP/MES/QMS.
2. Sell one narrow workflow: evidence-backed product/process qualification and test capacity planning.
3. Make the first paid deployment a bounded dossier for a product/site, not a national platform rollout.
4. Use Mycelix identity/provenance where the existing API and maturity support it; do not duplicate VC/DID primitives without a proven gap.
5. Develop optional supplier development/capability-formation analytics only after evidence and demand integrations work.
6. Expand into asset lifecycle/repair/reproduction and industrial resilience only with real operating data.

The first commercial proof is not a national capability map. It is a faster, safer and cheaper qualification-to-delivery workflow for one product family and consenting participants.
