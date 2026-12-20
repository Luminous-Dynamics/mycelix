# Paired comparison and regional portfolio evaluation protocol v0.1

**Tracking:** #7098; parent #7095; implementation PR #7096  
**Evidence tier:** E0 synthetic design; E2/E3 admission not granted  
**Status:** pre-registration template, not an evaluation result

## 1. Separate the two additionality questions

### A. Luminous workflow additionality

Does the use of the Luminous workflow reduce the total effort required to create a complete, correct, reviewable project package compared with the incumbent process on the same task?

Primary estimand:

`ΔH = mean(preparation person-hours_baseline − preparation person-hours_assisted)`

The primary time comparison is calculated only across paired cases where both baseline and assisted packages were independently adjudicated as complete. The acceptance rate in each arm, discordant pairs and total effort spent on all attempted packages are always reported. If acceptance differs between arms, the time reduction is conditional and must not be represented as an unqualified speed advantage. If no both-accepted pairs exist, the primary time contrast is NOT_ESTIMABLE. Include caseworker, engineer, procurement, finance, SME, field-data and review labour. Report elapsed waiting time separately. Include training, integration, hosting, support, data acquisition, correction and exit/migration costs in lifecycle cost.

This estimates workflow performance only. It does not establish better water service, enterprise growth, environmental outcomes or market transformation.

### B. Project / market additionality

Did a funded intervention improve water service, enterprise outcomes, affordability, ecological condition or market capability compared with a credible no-intervention / alternative-intervention counterfactual?

This requires a separately identified causal or contribution design. It is not implied by workflow efficiency, project completion, before/after KPI movement or a platform-generated report.

IFC AIMM explicitly separates expected development impact from IFC additionality, while OECD DAC guidance calls for additionality to be assessed ex ante, monitored during the intervention and evaluated ex post. This protocol preserves that separation rather than collapsing both into a Luminous score.

## 2. E0 matched frozen-case experiment

For each case:
1. Freeze one source packet, case definition, boundary, denominator, authority state and information-availability cutoff.
2. Create a baseline workflow arm and a Luminous-assisted arm using exactly the same admissible information.
3. Match human expertise, tools, compute budget, deadline and task instructions.
4. Randomize arm order. Use separate evaluators or a pre-registered crossover/washout design to prevent learning and carry-over.
5. Record role-based preparation time by task and elapsed waiting time separately.
6. Seal outputs before adjudication. Independent reviewers are blinded to arm where feasible.
7. Score package completeness, evidence validity, claim ceilings, source independence, authority, consent, correction, privacy and cost separately.
8. Keep failures, abstentions, unknowns and incomplete packages in the denominator. Report independently accepted package rates separately by arm; record all-attempt effort even when packages fail.
9. Compare preparation time only for matched pairs where both arms are independently accepted. If acceptance is discordant, suppress an unqualified headline speed-reduction percentage and report only the conditional time comparison plus acceptance mismatch. If no both-accepted pairs exist, preparation-time reduction is NOT_ESTIMABLE.

The supplied CSV smoke fixture is synthetic and intentionally small. It only tests pairing, acceptance gating and summary code; it is not powered, randomized evidence and does not establish a 15% effect.

## 3. E2 retrospective evaluation

Do not begin until Mycelix #6143 admission is complete:
- written owner permission / verified licence and purpose limitation;
- immutable historical snapshots and schema versions;
- identity, service-boundary, denominator and clock reconciliation;
- incumbent operator runbook and configured GIS/EAM/SCADA/APM workflow;
- independently measurable water-service outcomes;
- temporal and geographic holdout with no-hindsight controls;
- independent adjudicator and sealed challenge cases;
- privacy, retention, withdrawal, incident and operator decision-rights terms.

Use actual historical decision-time frontiers. Never use later evidence to score what the operator could have known earlier. Where treatment selection, missingness, trends, common causes, spillovers or unobserved counterfactuals cannot be identified, the correct result is contribution-only or NOT_ESTIMABLE.

## 4. E3 prospective workflow evaluation

A cluster-randomized or phased rollout may be considered only for the workflow assistance itself, where operationally and ethically acceptable. Candidate assignment units include teams, programme offices or team-weeks; randomizing individual work orders may cause contamination.

**Never randomize access to urgent water repair, water-quality response, essential supply, safety response or rights remedy.** All arms receive ordinary and required service. A workflow evaluation must not create a service deprivation.

Pre-register:
- assignment unit and concealment;
- eligibility, recruitment and consent;
- primary estimand and guardrails;
- baseline period, follow-up, cluster structure and expected intracluster correlation;
- minimum important effect and sample-size/power calculation;
- missingness, attrition, crossover and contamination;
- subgroup / distributional analyses;
- early stop rules for safety, privacy, rights or service-floor deterioration;
- independent analysis, adjudication and publication rules.

Set sample size only after baseline variance and cluster structure are estimated. Do not invent a universal n or treat transaction rows as independent observations when assignment occurs at team/area level.

## 5. Primary and secondary metrics

**Primary:** preparation person-hours per package that passes independent completeness and correctness adjudication.

**Secondary workflow metrics:** reviewer minutes, elapsed wait, missing mandatory evidence, unsupported claim promotions, wrong authority/consent state, duplicate resource/action allocation, correction/rework, staff interruptions, tool/compute use, total lifecycle cost, export/migration quality and appeal/correction time.

**Non-compensatory guardrails:** safety, water-quality release, legal rights, environmental flows, consent, privacy, due process, household service floors and non-discrimination. No weighted average can compensate for a breach.

**Project outcomes:** restoration time, continuity, quantity, quality, repeat failure, paid SME receipts, job-years, wage quality, business survival, affordability, lifecycle cost, downstream impact and environmental-flow compliance. These are reported separately and require their own follow-up and identification.

**Market outcomes:** follow-on finance without recurring concessionality, supplier entry/exit, competition, capability diffusion and replication. These require longitudinal evidence and cannot be inferred from one project.

## 6. Portfolio stress campaign

The companion `portfolio-stress-v0.1.json` freezes 12 interacting synthetic scenario families:
- drought, power interruption and demand surge;
- common-source / derived-source duplication;
- repair acceptance with unresolved water quality;
- NRW KPI improvement while household service falls below floor;
- public-support misallocation and investor-return windfall;
- SME consent withdrawal, resource conflict and delayed settlement;
- environmental-flow breach;
- recurrence and deferred maintenance;
- job and local-value double counting;
- subsidy exit and systemic additionality;
- cross-catchment burden displacement;
- no-report, censored evidence and hindsight leakage.

Each episode declares expected disposition, hard guardrails, a separate outcome vector, and evidence required to change the disposition. No portfolio scalar score is defined.

## 7. Industry comparison

| Reference | Correct comparison |
|---|---|
| DWS Blue Drop / No Drop / Green Drop | Regulatory and sector-performance baseline; retain each system, period and denominator |
| IWA/AWWA water audit and AWWA Free Water Audit Software | Exact water-balance / water-loss task parity, identical data and method version |
| EPANET / WNTR | Hydraulic modelling on the same topology, boundary conditions and calibration |
| WHO drinking-water-quality guidelines and independent surveillance | Water-safety planning and quality-risk claim ceiling; not replaced by a repair workflow |
| AWWA Cybersecurity Tool / NIST Cybersecurity Framework | Water-sector-specific IT/OT cyber-risk and resilience control mapping, evidence freshness, dependency and incident/recovery exercise; no OT-security or compliance claim from Luminous |
| Utility GIS/EAM/SCADA/runbooks, including configured IBM Maximo, SAP Field Service and ServiceNow FSM deployments | Incumbent operating workflow, scheduling/dispatch, mobile/offline execution, asset/inventory integration and total human effort on the exact configured release |
| OCEL 2.0 / 2.1 pre-release | Lossless object-centric event interchange and process-mining compatibility; compare round-trip identity, relationships, temporal changes and explicit lossy exports, not trust or authority semantics |
| AWWA Utility Benchmarking Program (2026 report) | Matched utility-performance indicator and peer-quartile comparison by utility type, size, region and fiscal year; cohort and metric definitions must match |
| ISO 55000:2024 / ISO 55001:2024 | Asset-management principles and management-system requirement baseline for lifecycle decisions, risk, data, competence and continual improvement; not certification of Luminous |
| ISO 55012:2024 / ISO 55013:2024 | People involvement/competence and management of data assets; compare participation, skill development, data stewardship and fitness-for-purpose, not certification or data truth |
| NIST SP 800-82 Rev. 4 initial public draft (21 Sep 2026; comments closed 30 Nov 2026) | Emerging OT security guidance structured around CSF 2.0, including water/wastewater systems, asset management, monitoring/detection and zero-trust architecture; use as a draft forward-compatibility review, not as final guidance |
| AWWA Water Sector Cybersecurity Risk Management Guidance / Assessment Tool | Water-sector CSF-based control prioritization and U.S. AWIA §2013 mapping; legal applicability is U.S.-specific, not South African compliance |
| OECD DAC / IFC AIMM | Additionality and development-impact logic; Luminous must interoperate and make source/time provenance auditable |
| Xero, Sage, Zoho Books, Yoco and ERPNext | Accounting/POS/settlement hand-offs and all-in lifecycle cost; not a claim that Luminous replaces these systems |

The latest official progress reporting found in this review is the 2025 No Drop progress reporting issued at the end of March 2026. DWS's 15 May 2026 Budget and Policy Statement reports national NRW at 47% across WSAs against a 25% DWS benchmark, citing the 2023 full No Drop and 2025 No Drop progress reports. Separately, the 2023 full No Drop release reported 47% and compared it with a 30% international average. Do not conflate the DWS 25% benchmark with the 2023 report's 30% international-average comparator. These national aggregates are not Johannesburg-specific or real-time system readings. Use current utility-specific data, preserve the exact WSA/WSS and period, and tag DWS-extrapolated values separately from measured observations.

AWWA's Free Water Audit Software is currently published as v6.1 (2025), retaining v6.0 functionality and adding the Leakage Emissions Initiative carbon calculations and a carbon balance. The benchmark should pin v6.1 when testing the current AWWA software path, separately report whether the LEI carbon fields are in scope, and retain exact IWA/AWWA water-balance parity. It must not claim to replace the water-audit method.

IBM Maximo documents work-order management, automated scheduling/approvals, mobile EAM with offline operation, inventory linkage and AI-assisted missing-data / duplicate-work-order analysis. SAP documents demand/capacity planning, AI scheduling using skills, availability, location and priority, and mobile guided workflows. ServiceNow's Australia-release documentation describes skill/territory/inventory-based task matching, scheduling/dispatch, appointments, contractor workflows and mobile/offline execution. These are capability baselines, not measured competitor results. A fair study must pin the exact configured edition, release, licensed modules, integrations, staffing and offline setup; a missing capability in one configuration is `NOT_EVALUATED`, not zero.

OCEL 2.1.0pre5 (dated 1 October 2026) is a pre-release specification. Keep OCEL 2.0 as the stable compatibility baseline and treat 2.1.0pre5 as a forward-compatibility experiment. Measure round-trip object/event relationships, identity, temporal changes, deterministic export and explicit lossy-field disclosure. Neither version establishes source authenticity, consent, authority or evidence independence.

AWWA's Utility Benchmarking Program publishes performance indicators and annual comparisons by utility type, size and geography; participant-specific data remains confidential and published comparisons use aggregate quartile ranges. A fair benchmark must therefore use the same utility cohort, fiscal-year basis, metric definitions and normalizers, and must not infer individual-utility results from aggregate quartiles. Treat the 2026 report edition as the current available reference for the comparison design.

ISO 55000:2024 defines asset-management vocabulary, overview and principles; ISO 55001:2024 defines asset-management system requirements. Luminous should demonstrate traceable decision evidence and interoperable data that can support an organization's management system, not claim ISO certification or substitute a complete asset-management system. Include life-cycle value, risk/opportunity, data/knowledge, competence and continual-improvement evidence in the same matched case.

ISO 55012:2024 and ISO 55013:2024 add two important dimensions to asset-management comparators: people involvement/competence and management of data assets. They help benchmark whether asset decisions are executable by competent personnel and whether data remains fit for its intended asset-management use. They do not establish that a particular source record is true or that a credential authorizes a task.

NIST SP 800-82 Rev. 4 is an initial public draft published 21 September 2026; its public-comment period closed on 30 November 2026. As of this protocol update it should be treated as an emerging draft, while SP 800-82 Rev. 3 remains the final published baseline. The draft broadens water/wastewater and IT/OT convergence coverage, aligns the structure to CSF 2.0, and expands asset management, network monitoring/detection and zero-trust system-management protection. Compare the architecture and control mapping at a pinned draft version; do not claim NIST conformity from a workflow or evidence ledger.

AWWA's Water Sector Cybersecurity Risk Management Guidance and Assessment Tool is a voluntary water-sector resource aligned to the NIST Cybersecurity Framework and U.S. AWIA §2013. Use it as a control-prioritization and resilience reference, not as South African legal compliance or a replacement for operational-technology security engineering.
## 8. Proposed gates and claim boundaries

- E0: 100% oracle agreement on the frozen supported corpus; zero false-safe critical outcomes.
- E0: zero invalid promotions across source, authority, rights, quality, service, finance and causal claims.
- E0: exact replay and deterministic summaries for identical inputs/seeds.
- E2/E3: independently adjudicated outcomes, confidence intervals, clustered analysis and explicit missingness.
- Performance hypothesis: ≥15% reduction in total preparation/evidence-reconciliation effort, subject to partner-agreed practical significance and no guardrail deterioration.
- No SOTA superiority claim without matched comparator task, exact versions, same evidence/budget and independent replication.
- No field/market additionality claim from synthetic, retrospective descriptive or workflow-only results.

## 9. Exit criteria

1. The paired runner rejects incomplete, duplicated or mismatched pairs.
2. Bootstrap summaries are deterministic under a frozen seed and disclose small sample size.
3. Guardrail violations remain visible; they are never netted against time savings.
4. Portfolio validation passes all 12 known-answer dispositions and rejects unknown/weighted aggregate scoring.
5. The dedicated GitHub Actions workflow passes on the exact final head.
6. E2 admission remains blocked until #6143's owner permission and independent measurement gate is satisfied.

- AWWA Utility Benchmarking Program (2026 report and aggregated peer quartiles): https://www.awwa.org/programs/benchmarking/
- ISO 55000:2024: https://www.iso.org/standard/83053.html
- ISO 55001:2024: https://www.iso.org/standard/55001
- AWWA Cybersecurity Tool (water-sector NIST CSF-based resource): https://www.awwa.org/toolbox/
- ISO 55012:2024: https://www.iso.org/standard/82454.html
- ISO 55013:2024: https://www.iso.org/standard/82455.html
- NIST SP 800-82 Rev. 4 IPD: https://csrc.nist.gov/pubs/sp/800/82/r4/ipd
- AWWA Water Sector Cybersecurity Guidance and Assessment Tool: https://www.awwa.org/resource/cybersecurity-guidance/
## References

- DWS 2026 Budget and Policy Statement (15 May 2026): https://www.dws.gov.za/Communications/MinisterSpeeches/2026/speech%20-%20Budget%20speech%20May%202026.pdf
- SAnews announcement of 2025 No Drop progress release (30 March 2026): https://www.sanews.gov.za/node/80518
- DWS 2024/25 Annual Report: https://www.dws.gov.za/Documents/AnnualReports/DWS_2024-25AnnualReport_30Sep2025_v27.pdf
- DWS 2023 No Drop: https://www.gov.za/news/media-statements/water-and-sanitation-releases-2023-full-blue-drop-report-05-dec-2023
- AWWA water loss control: https://www.awwa.org/resource/water-loss-control/
- WHO GDWQ 2026: https://www.who.int/publications/i/item/9789240121225
- OECD DAC Blended Finance Guidance 2025: https://www.oecd.org/en/publications/oecd-dac-blended-finance-guidance-2025_e4a13d2c-en.html
- IFC AIMM Guidance Note, March 2026: https://www.ifc.org/content/dam/ifc/doc/latest/aimm-general-guidance-note.pdf
