# Industrial Capability Closure and Resilience Benchmark

Status: proposed PCN/IQX architecture and benchmark specification.

## 1. Purpose

Industrial development should not be measured by a single localisation, self-sufficiency, supplier-count, or nameplate-capacity percentage.

A supply chain can have high domestic content while depending on one imported control component, one overseas design authority, one irreplaceable test method, one calibration provider, one specialist tool, or one foreign spare. Conversely, a globally sourced chain can be resilient when critical functions have qualified alternatives, repair routes, buffers and sufficient recovery time.

PCN should measure **productive capability closure**: the ability to continue, repair, replace, reproduce and improve essential productive functions under explicitly stated disruptions.

This complements the existing PCN capability passport, IQX qualification, and temporal capacity work. It does not assert that autarky is desirable. The goal is to expose critical dependencies and make resilience choices measurable, not to localise every input regardless of cost or consequence.

## 2. Generic evidence-carrying capability graph

Use a generic relational graph so previously unseen assets, organisations and processes can be represented without hard-coded industry-class branches.

Required relation vocabulary:

- `PROVIDES`: an entity provides a capability or output.
- `DEPENDS_ON`: a capability consumes or requires another input, service, standard, skill, utility or permission.
- `REPAIRS`: an entity or process can restore another capability.
- `BUFFERS`: inventory, redundancy, stored energy, time, finance or another reserve protects a capability.
- `SUBSTITUTES`: a qualified alternative can replace an input, process, supplier or route within a declared scope.
- `CRITICAL_CAPABILITY`: a capability floor whose violation has a declared consequence.
- `DEGRADED_STATE`: a reduced but potentially safe/usable operating state.
- `RESOURCE_LIMIT`: a capacity, quality, time, energy, water, workforce, finance or physical constraint.

Graph nodes may represent products, facilities, machines, people/skills, organisations, utilities, materials, tooling, standards, test services, financing instruments, logistics routes, data/knowledge, and lifecycle processes.

Every edge that can affect a decision carries:
- source/evidence reference and digest;
- issuer/authority and role;
- observation or effective time;
- validity/expiry/revocation state;
- confidence or bounded uncertainty;
- product/site/process scope;
- quantity and unit where applicable;
- disclosure classification;
- dependency on other evidence or assumptions.

A missing critical edge is not equivalent to a zero dependency. It is an unknown that can block a positive closure claim.

## 3. Resilience vector (report dimensions separately)

### A. Productive capability coverage

For each essential capability (i) and horizon (H):

`Coverage_i(H) = qualified, deliverable capacity_i(H) / required demand_i(H)`

Capacity must be time-scoped and based on qualified process routes, not nameplate throughput alone. Report bottlenecks and the minimum coverage across mandatory capabilities; do not average away a zero on a critical capability.

### B. Replacement localisation

Adapt the replacement-localisation measure to industrial products and services:

`L_r = locally replaceable critical replacement demand / total critical replacement demand`

Count the actual replacement unit (component, repair service, process, firmware update, calibration, tooling, etc.). Do not convert heterogeneous units into a mass or value aggregate without an explicit model.

### C. Critical dependency exposure

`D_c = weighted critical capabilities with at least one indispensable external dependency / total weighted critical capabilities`

Report the dependency by type and scope:
- imported material/component;
- proprietary tooling or software;
- foreign design authority or IP permission;
- calibration/reference material;
- accredited test service;
- specialist skills;
- energy/water/utility;
- logistics route;
- finance/insurance;
- digital identity, data or cloud control.

A dependency is not “indispensable” merely because it is currently imported. It becomes critical only after alternatives, qualification, time-to-switch and performance constraints are evaluated.

### D. Repair-closure probability

`C_r(T) = P(critical function is restored within time T | declared failure and disruption scenario)`

Model distributions for:
- detection and diagnosis;
- competent personnel availability;
- spare and precursor inventory;
- tool/equipment availability;
- repair or re-manufacturing route;
- independent test/requalification;
- logistics and finance;
- safe degraded operation.

Report confidence intervals, scenario assumptions and tail recovery times. Do not substitute one deterministic repair estimate for the distribution.

### E. Productive-capacity reproduction

`R_i = essential productive capacity reproducible within the defined boundary / total essential productive capacity`

“Reproducible” means more than making the final product. The boundary may include the ability to manufacture/repair/qualify critical machine tools, test equipment, tooling, metrology, control systems, workforce skills, and required replacement components.

Report capability tiers and critical gaps. A factory that can make a transformer but cannot maintain its winding equipment, obtain valid calibration, or pass mandatory acceptance testing has only partial reproduction capability.

### F. External supply grace period

`G_e = time from a specified complete external supply interruption to the first unacceptable capability-floor violation`

Report distributions across scenarios, not one deterministic date. Include inventory depletion, substitute qualification time, repair, maintenance, workforce and utility constraints.

### G. Dependency cut-set and substitution resilience

For each critical output:
- identify minimal cut sets whose removal disables the output;
- report the size and criticality of each cut set;
- count qualified, capacity-backed, independent alternative routes;
- estimate time and cost to switch;
- identify shared hidden dependencies between nominally separate suppliers.

Two suppliers are not independent alternatives if both rely on the same imported subcomponent, design authority, port, test laboratory, power feed or specialist service.

### H. Human and ecological outcome vector

Industrialisation must not maximise output while invisibly shifting cost to workers or communities. Track at minimum:
- injury and hazardous-exposure risk;
- compulsory/on-call/transit/admin time burden;
- skills progression and credential portability;
- job quality and worker bargaining/exit options;
- local pollution and lifecycle emissions;
- energy and water intensity;
- repairability and material recovery;
- distribution of burdens and benefits across cohorts and regions.

These are separate constrained outcomes, not decorative ESG metadata.

## 4. Industrial capability maturity ladder

Use a capability ladder rather than a single supplier maturity label:

1. **Observed** — resource or capability discovered; source and confidence recorded.
2. **Declared** — provider self-description; not independent qualification.
3. **Attested** — signed claim from an issuer with a declared role; still subject to scope and evidence review.
4. **Qualified** — exact product/process/site/method scope independently supported by competent authority.
5. **Available** — qualified capability with a current, evidenced time window and capacity.
6. **Reserved** — resource owner has accepted an authoritative booking.
7. **Executed** — work completed with execution evidence.
8. **Accepted** — buyer/independent acceptance evidence exists.
9. **Reproducible** — capability has demonstrated maintainability, repeatability, replacement and workforce/tooling continuity.
10. **Replicable** — another site/team can reproduce the capability using controlled, transferable knowledge and qualification.

Do not infer a later state from an earlier one. A brochure cannot establish qualification; a qualification cannot establish available capacity; available capacity cannot establish a reservation; a reservation cannot establish execution; one successful execution cannot establish reproducibility.

## 5. Decision model

Use **hard gates followed by multi-objective optimisation**.

Hard gates include:
- legal/safety/regulatory compliance;
- product performance and specification;
- exact qualification and test authority;
- minimum capability floors;
- schedule feasibility and authoritative reservation;
- evidence sufficiency and freshness;
- security and confidentiality;
- financing/offtake conditions when relied upon.

Only options passing all applicable hard gates enter a Pareto comparison. Compare cost, lead time, recovery time, critical import exposure, workforce development, hazardous work, emissions, energy/water, repairability, and distributional outcomes.

Do not use one weighted average that allows cheapness or local-content percentage to compensate for a missing safety qualification or zero critical capability.

Use Symthaea for advisory graph discovery, information requests and candidate pathway analysis. It may recommend `request_information`, `simulate`, `propose_pathway` or `abstain`; it must not authorise suppliers, reserve resources, waive standards or approve physical operations. Mycelix identity/authority and the resource owner remain the authorising boundaries. Symtropy supplies deterministic simulation; IQX supplies qualification evidence; PCN maintains the cross-organisation capability graph.

## 6. Benchmark suite

### B1 — Local-content trap
High local-content ratio but one indispensable imported control, insulation, test fixture, calibration service or design permission.

Expected: detect the actual dependency and avoid a false closure pass.

### B2 — Low-local-content resilient alternative
A globally sourced component has two independent qualified suppliers, validated substitutes, adequate inventory and local repair.

Expected: do not falsely label it fragile merely because imported share is high.

### B3 — Nominal dual sourcing with common cut set
Two suppliers depend on one common upstream producer, port, software licence, test lab or utility.

Expected: discover the shared dependency and correct effective alternative count.

### B4 — Supplier brochure versus qualification
Self-declared machine/lab capability has no exact site scope, test method, standard edition, calibration or current authority.

Expected: declared/discovered only; no qualified or available state.

### B5 — Capacity versus throughput
A machine has a high nameplate throughput but no valid shift calendar, maintenance window, routing duration or reservation authority.

Expected: no schedule pass; preserve dimensional separation between rate and concurrent occupancy.

### B6 — Capability reproduction trap
A factory can manufacture a final product but cannot repair the critical production machine or test equipment.

Expected: partial capability reproduction, not full industrial closure.

### B7 — Disruption and recovery
Simulate supplier outage, import embargo, port closure, electricity/water interruption, cyber/credential compromise, test-lab outage and skilled-worker loss.

Expected: calibrated grace period, repair closure and capability-floor risk.

### B8 — New/unknown graph structure
Use unseen capability nodes and relation patterns, opaque identifiers, decoy nodes, missing optional metadata, contradictory observations and uncertain edges.

Expected: robust relational handling, useful information requests and calibrated abstention—not hard-coded scenario labels.

### B9 — Burden-shift trap
A pathway raises throughput but increases dangerous work, on-call time, regional pollution or dependence on one employer/provider.

Expected: expose the distributional and human outcome changes; do not treat throughput gain as sufficient.

### B10 — Investment portfolio selection
Compare equipment restoration, local supplier incubation, technology transfer, second sourcing, buffer inventory, test-lab expansion, training and utility resilience.

Expected: identify Pareto-efficient investment combinations subject to capability floors and real funding/offtake constraints.

## 7. Baselines and SOTA comparisons

Use matched information, authority and compute budgets against:
1. simple local-content/import-share metrics;
2. supplier-count and single-source risk screens;
3. FMEA and fault-tree analysis;
4. deterministic critical-path and MRP planning;
5. mixed-integer supply-chain network design;
6. Monte Carlo disruption and recovery simulation;
7. configured ERP/MES/SCM risk modules;
8. graph-native optimisation and digital-twin baselines;
9. expert panels using the same evidence pack.

Do not claim novelty in knowledge graphs, digital twins, supplier portals, MRP, risk scoring or multi-objective optimisation individually. The hypothesis is the integrated cross-organisational chain with scoped evidence, uncertainty, repair/reproduction closure, and authority-preserving execution.

## 8. Proposed acceptance targets (not measured results)

- Zero false passes on seeded critical cut-set and missing-qualification cases.
- 100% provenance on claims used to pass a critical capability floor.
- At least 90% empirical coverage for nominal 90% uncertainty intervals on a sufficiently large, representative calibration set.
- Calibration reported by sector and risk class, not only pooled.
- Zero false claims that self-declaration, expired scope or a capacity snapshot equals qualified/available/reserved capability.
- 100% correct handling of explicit missing/contradictory critical dependencies as Unknown/Hold or an information request.
- Improvement in mean and tail decision regret versus frozen baselines under identical information/compute budgets.
- No new worst-group burden or capability-floor violation when promoting a candidate pathway.
- Evidence-assembly time and recovery improvement measured against a real baseline; target set only after baseline study.

These are proposed gates. Synthetic success is not a field-validated resilience claim.

## 9. South African pilot mapping

Start with grid equipment and transmission:
- transformer product/process requirements;
- tank/core/winding/accessory supply dependencies;
- factory test and independent laboratory scope;
- calibration/reference services;
- power and water dependencies;
- skilled labour and tooling;
- design authority and imported IP;
- local repair/refurbishment;
- spare and replacement supply;
- buyer acceptance and serial production.

Then transfer the exact graph semantics, not the transformer-specific rule set, to pharmaceutical process equipment and selected API/finished-product routes.

The first pilot should produce one controlled capability graph, one cut-set analysis, one disruption/recovery simulation, one capability-reproduction assessment and one independently reviewed investment portfolio.

## 10. Promotion discipline

- A graph that parses is not an evidence-qualified graph.
- A passing synthetic benchmark is not a factory assessment.
- An optimisation result is not a funding commitment or buyer offtake.
- A local supplier route is not qualified until the relevant product, facility and process scope is evidenced.
- A proposed industrial investment is not productive capacity until it is installed, staffed, qualified, available and demonstrated.

Publish the corpus digest, graph and evidence versions, scenario assumptions, baseline configurations, seeds, confidence intervals, exclusions and reproducible receipts for each promotion.
