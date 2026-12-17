# Industrial Capability Closure and Resilience Benchmark

Status: proposed PCN/IQX architecture and benchmark specification.

## 1. Purpose

Industrial development should not be measured by one localisation, self-sufficiency, supplier-count, or nameplate-capacity percentage.

A supply chain can have high domestic content while depending on one irreplaceable imported control, one overseas design authority, one calibration provider, one specialist tool, one test laboratory, or one logistics route. Conversely, globally sourced inputs may be resilient when multiple independent qualified alternatives, repair routes, buffers and validated switching paths exist.

PCN should measure **productive capability closure**: the ability to continue, repair, replace, reproduce and improve essential productive functions under explicit disruptions. This is not autarky. It is a way to expose dependencies and make resilience investment decisions evidence-based.

## 2. Generic evidence-carrying capability graph

Use generic relations so previously unseen assets, organisations and processes can be represented without hard-coded industry-specific branches.

- `PROVIDES`: entity provides a capability or output.
- `DEPENDS_ON`: capability requires an input, service, standard, skill, utility or permission.
- `REPAIRS`: entity/process can restore another capability.
- `BUFFERS`: inventory, redundancy, stored energy, time or finance protects a capability.
- `SUBSTITUTES`: a qualified alternative replaces an input, process, supplier or route within a declared scope.
- `CRITICAL_CAPABILITY`: a capability floor whose violation has a declared consequence.
- `DEGRADED_STATE`: reduced but potentially safe/usable operating state.
- `RESOURCE_LIMIT`: capacity, quality, time, energy, water, workforce, finance or physical constraint.

Nodes may represent products, facilities, machines, people/skills, organisations, utilities, materials, tooling, standards, test services, finance, logistics, data/knowledge and lifecycle processes.

Decision-relevant edges carry source/digest, issuer/authority, observation/effective time, expiry/revocation state, confidence or bounded uncertainty, product/site/process scope, unit/quantity where applicable, disclosure class, and dependencies on other evidence.

A missing critical edge is not equivalent to zero dependency. It is an unknown and can block a positive closure claim.

## 3. Resilience vector — report dimensions separately

### A. Productive capability coverage

For capability (i) and horizon (H):

`Coverage_i(H) = qualified, deliverable capacity_i(H) / required demand_i(H)`

Capacity must be time-scoped and depend on qualified routes, not nameplate throughput alone. Report the weakest mandatory capability; do not average away a zero on a critical process.

### B. Replacement localisation

`L_r = locally replaceable critical replacement demand / total critical replacement demand`

Count the actual replacement unit: component, repair service, process, firmware update, calibration, tooling, etc. Do not aggregate heterogeneous units into mass/value without a disclosed model.

### C. Critical dependency exposure

`D_c = weighted critical capabilities with at least one indispensable external dependency / total weighted critical capabilities`

Classify dependencies: materials/components, proprietary tooling/software, foreign design authority/IP permission, calibration/reference materials, accredited tests, specialist skills, utilities, logistics, finance/insurance, and digital identity/data/cloud control.

An imported input is not automatically indispensable. Test alternatives, qualification, switch time, capacity, cost and performance first.

### D. Repair-closure probability

`C_r(T) = P(critical function restored within T | declared failure and disruption scenario)`

Model distributions for detection/diagnosis, competent personnel, spare/precursor inventory, tools/equipment, repair/re-manufacturing, independent test/requalification, logistics/finance and safe degraded operation. Report confidence intervals and tail recovery times, not only a point estimate.

### E. Productive-capacity reproduction

`R_i = essential productive capacity reproducible within the defined boundary / total essential productive capacity`

“Reproducible” means more than making the final product. Include ability to maintain/replace the machine tools, test equipment, tooling, metrology, control systems, workforce skills and critical replacements needed to keep making the product.

A factory that can make transformers but cannot maintain its winding equipment, obtain valid calibration or pass acceptance testing has only partial reproduction capability.

### F. External supply grace period

`G_e = time from a specified external supply interruption to the first unacceptable capability-floor violation`

Report distributions across scenarios. Include inventory depletion, substitute qualification time, repair, maintenance, workforce and utility constraints.

### G. Dependency cut-set and substitution resilience

For each critical output:
- identify minimal cut sets whose removal disables the output;
- report cut-set size and criticality;
- count qualified, capacity-backed, independent alternative routes;
- estimate switching time/cost;
- identify shared upstream dependencies between nominally separate suppliers.

Two suppliers are not independent if both rely on the same upstream producer, port, design authority, test laboratory, power feed or specialist service.

### H. Human and ecological outcomes

Track injury/hazard exposure, compulsory/on-call/transit/admin burden, skills progression and credential portability, job quality and practical exit, local pollution/lifecycle emissions, energy/water intensity, repairability/material recovery, and distribution of burdens/benefits.

These remain separate constrained outcomes, not decorative metadata.

## 4. Capability maturity ladder

1. **Observed** — discovered; source/confidence recorded.
2. **Declared** — provider self-description; not independent qualification.
3. **Attested** — signed claim from an issuer with declared role; scope still requires review.
4. **Qualified** — exact product/process/site/method scope independently supported by competent authority.
5. **Available** — qualified capability with current evidenced time window/capacity.
6. **Reserved** — resource owner accepted an authoritative booking.
7. **Executed** — work completed with execution evidence.
8. **Accepted** — buyer/independent acceptance evidence exists.
9. **Reproducible** — demonstrated maintainability, repeatability, replacement and workforce/tooling continuity.
10. **Replicable** — another site/team can reproduce the capability using controlled transferable knowledge and qualification.

Never infer a later state from an earlier one. A brochure is not qualification; qualification is not availability; availability is not a reservation; reservation is not execution; one successful execution is not reproducibility.

## 5. Decision model

Use **hard gates followed by multi-objective optimisation**.

Hard gates include legal/safety/regulatory compliance, product performance, exact qualification and test authority, minimum capability floors, schedule feasibility and authoritative reservation, evidence freshness, security/confidentiality, and financing/offtake conditions when relied upon.

Only options passing the applicable gates enter Pareto comparison. Compare cost, lead time, recovery time, critical import exposure, workforce development, hazardous work, emissions, energy/water, repairability and distributional outcomes.

Do not use one weighted average that lets low price or local content compensate for a missing safety qualification or zero critical capability.

Symthaea may advise on graph discovery, information requests, simulation and candidate pathways. Its allowed outputs should include `request_information` and `abstain`; it must not authorise suppliers, reserve resources, waive standards or approve physical operations. Mycelix identity/authority and resource-owner controls remain the authorising boundary. Symtropy supplies deterministic simulation; IQX supplies qualification evidence; PCN maintains the cross-organisation capability graph.

## 6. Benchmark scenarios

- **Local-content trap:** high local content but one indispensable imported control, test fixture, calibration service or design permission. Detect dependency; no false closure pass.
- **Low-local-content resilient alternative:** imported input with independent qualified suppliers, validated substitutes, inventory and local repair. Do not falsely label it fragile merely because imported share is high.
- **Nominal dual sourcing/common cut set:** two suppliers share one upstream producer, port, licence, test lab or utility. Detect common dependency.
- **Brochure versus qualification:** self-declared machine/lab capability lacks exact site scope, method, standard edition, calibration or authority. Do not promote to qualified/available.
- **Throughput versus occupancy:** high nameplate rate but no valid shift calendar, routing duration, maintenance plan or reservation authority. Preserve dimensional separation.
- **Reproduction trap:** final-product factory cannot repair its critical production machine or test equipment. Report partial reproduction.
- **Disruption/recovery:** supplier outage, import interruption, port closure, power/water disruption, cyber/credential compromise, lab outage and skilled-worker loss. Estimate grace period, repair closure and capability-floor risk.
- **Unknown graph structure:** opaque IDs, unseen relation patterns, decoys, missing optional data, contradictory observations and uncertain edges. Require useful information requests/calibrated abstention rather than scenario-specific labels.
- **Burden-shift trap:** throughput rises but dangerous work, on-call time, pollution or single-employer dependence rises. Expose distributional changes.
- **Investment portfolio:** compare restoration, local supplier incubation, technology transfer, second sourcing, buffers, lab expansion, training and utility resilience.

## 7. Baselines and SOTA comparison

Use matched information, authority and compute budgets against:
1. local-content/import-share metrics;
2. supplier-count/single-source screens;
3. FMEA and fault-tree analysis;
4. deterministic critical-path/MRP;
5. mixed-integer supply-chain network design;
6. Monte Carlo disruption/recovery simulation;
7. configured ERP/MES/SCM risk modules;
8. graph optimisation/digital-twin baselines;
9. expert panels using the same evidence pack.

Do not claim novelty in knowledge graphs, digital twins, supplier portals, MRP, risk scores or multi-objective optimisation individually. The hypothesis is their integrated cross-organisational use with scoped evidence, uncertainty, repair/reproduction closure and authority-preserving execution.

## 8. Proposed acceptance targets (not measured results)

- Zero false passes on seeded critical cut sets or missing qualifications.
- 100% source provenance for claims used to pass critical capability floors.
- At least 90% empirical coverage for nominal 90% uncertainty intervals on sufficiently large representative calibration sets.
- Calibration reported by sector and risk class, not only pooled.
- Zero false claims that self-declaration, expired scope or a capacity snapshot equals qualified/available/reserved capability.
- Critical missing/contradictory dependencies remain Unknown/Hold or trigger an information request.
- Improvement in mean and tail decision regret versus frozen baselines under equal information/compute budgets.
- No new worst-group burden or capability-floor violation when promoting a pathway.
- Evidence-assembly time and recovery improvements measured against a real baseline; targets set after baseline study.

These are proposed gates. Synthetic success is not a field-validated resilience claim.

## 9. South African pilot mapping

Start with grid equipment and transmission:
- transformer product/process requirements;
- tank/core/winding/accessory supply dependencies;
- factory test and independent laboratory scope;
- calibration/reference services;
- electricity and water dependencies;
- skills and tooling;
- design authority and imported IP;
- local repair/refurbishment;
- spares and replacement supply;
- buyer acceptance and serial production.

Then transfer the same graph semantics—not transformer-specific rules—to pharmaceutical process equipment and selected API/finished-product routes.

The first pilot should produce one controlled capability graph, one cut-set analysis, one disruption/recovery simulation, one capability-reproduction assessment and one independently reviewed investment portfolio.

## 10. Promotion discipline

A graph that parses is not an evidence-qualified graph. A synthetic benchmark is not a factory assessment. An optimisation result is not a funding commitment or buyer offtake. A local supplier route is not qualified until product, facility and process scope are evidenced. A proposed investment is not productive capacity until installed, staffed, qualified, available and demonstrated.

Publish corpus digest, graph/evidence versions, scenario assumptions, baseline configurations, seeds, confidence intervals, exclusions and reproducible receipts for every promotion.
