# Benchmark comparator matrix v0.1

**Parent:** #7095 / PR #7096  
**Evaluation protocol:** #7098  
**Status:** comparison plan only; no competitor has been run in this authoring session.

## Current South African regulatory reference (checked 20 December 2026)

The latest official progress reporting identified in this review is the **2025 Blue / No Drop progress reporting**, announced for release at the end of March 2026. DWS's 15 May 2026 budget statement says the latest reports were issued at the end of March 2026 and reports national NRW at **47% on average across all Water Services Authorities**, against a **25% DWS benchmark**, citing the 2023 full No Drop and 2025 No Drop progress reports.

Keep these references distinct:
- DWS 2026 statement: 47% national average vs 25% DWS benchmark.
- DWS 2023 full No Drop release: 47% national average vs 30% international average.
- Neither figure is a Johannesburg Water system-specific baseline, a real-time 2026 value or a causal result.

For a real evaluation, freeze the exact 2025 No Drop Progress Assessment report and the WSA / water-supply-system record, period, denominator, extrapolation method and audit coverage. DWS documentation states that missing municipal water balances may be extrapolated from the last available data; such values must be tagged as extrapolated, not treated as current meter observations.

## Governing rule

Compare each system or method only on the task it actually claims to perform. Match inputs, boundaries, versions, operator expertise, human time, tool/compute budgets and evaluation criteria. Do not declare one universal winner across water auditing, hydraulics, drinking-water safety, business administration and development-impact assessment.

A comparator that cannot be accessed or version-pinned is `NOT_EVALUATED`, never assigned a zero score.

## Comparator matrix

| Comparator | Category | Fair matched task | Inputs to freeze | Primary outputs / metrics | Luminous must not claim |
|---|---|---|---|---|---|
| DWS Blue Drop / No Drop / Green Drop | South African regulatory benchmarking | System-level regulatory and utility performance context; use the same water-services authority / water supply system and reporting year | Report edition, WSA/WSS identifiers, reporting period, denominator, missing systems and audit coverage | Drinking-water risk / compliance, water-loss and NRW indicators, wastewater performance and regulatory status | Replacing DWS assessment, current city performance from an old national average, or causal improvement from a score change |
| IWA/AWWA water audit and AWWA Free Water Audit Software v6.1 (2025) | Water audit / loss-control method and software | Same annual or interval water audit, component decomposition, indicators and applicable carbon calculation | Exact method/software version, SIV, authorized consumption, meters, billing, imports/exports, estimation methods, uncertainty, data grades and audit QA | Exact SIV/authorized-consumption/NRW/apparent-loss/real-loss/residual calculations; audit validity and data-quality indicators; where relevant, v6.1 Leakage Emissions Initiative carbon calculations and carbon balance | Better water-loss calculations without exact parity; treating NRW as physical leakage; omitting the current carbon-balance extension from a matched comparison |
| EPANET / WNTR | Hydraulic simulation | Same network topology, demands, patterns, pumps, valves, controls, boundary conditions and calibration task | Exact solver/version, network model/config digest, hydraulic time steps, demand and boundary scenarios, calibration data | Pressure/flow/service outputs, convergence, residuals, runtime and held-out validation error | Better hydraulics from an EPANET preflight, model-to-meter promotion or operational safety approval |
| AWWA Utility Benchmarking Program (2026 report edition) | Utility performance benchmarking | Compare only matched utility type, size, geography, reporting year and performance-indicator definitions | Survey/report edition, cohort filters, fiscal-year definitions, indicator formulas, normalizers, exclusions and confidentiality constraints | Peer quartiles/ranges, operational/organizational/customer-service indicators, trend and completeness; retain suppressed or unavailable metrics as missing | Claiming peer superiority from unmatched cohorts, mixing fiscal years, or reverse-engineering confidential utility-level submissions |
| WHO Guidelines for Drinking-water Quality 2026 | Public-health / safety framework | Claim-boundary audit of whether the project has health-based targets, risk management / water-safety plan and independent surveillance evidence | Guideline edition, jurisdiction, intended use, hazard profile, sampling plan, methods, laboratories and surveillance responsibility | Safety-plan completeness, hazard controls, sampling / surveillance coverage and evidence supporting named quality claims | Replacing regulators, accredited laboratory methods, water-safety plans or independent surveillance |
| AWWA Cybersecurity Tool / NIST Cybersecurity Framework | Water-sector cyber-risk and resilience reference | Review the same utility/partner IT-OT boundary, critical services, dependencies, control evidence, incident and recovery scenarios | Tool/version, CSF profile, IT/OT scope, system inventory, threat model, third parties, segmentation, recovery objectives and evidence age | Govern/identify/protect/detect/respond/recover coverage, control evidence freshness, dependency mapping, incident rehearsal, recovery time and unresolved risks | Claiming AWWA/NIST conformity or treating the U.S. AWIA §2013 mapping as South African legal compliance or replacing OT safety controls, utility incident response, security operations, or independent penetration testing |
| Incumbent municipal operator workflow (GIS/EAM/SCADA/APM/runbooks) | Operational benchmark | Same historical episode or synthetic case from need intake through restoration and closure | Configured products/modules, versions, staff roles, service boundaries, runbooks, source availability, work orders and actual effort | Time to valid decision, field response, rework, service restoration, evidence gaps, lifecycle cost and operator burden | Displacing operator authority or claiming software benefit without matched operator configuration and service outcomes |
| ISO 55000:2024 / ISO 55001:2024 | Asset-management principles and management-system requirements | Compare asset-management decision traceability, lifecycle planning, risk/opportunity, data/knowledge management, competence and continual improvement | Exact standard editions, asset scope, management-system scope, asset policy/objectives, audit evidence, risk methodology and life-cycle boundaries | Traceability of decisions to value/risk/objectives, asset information quality, lifecycle trade-offs, risk controls, review findings and corrective actions | Claiming standards certification, conformity or replacement of an asset-management system from an evidence ledger or workflow prototype |
| ISO 55012:2024 | People involvement and competence guidance for asset management | Same asset-management planning/review workflow, including employee and outsourced-workforce roles | Exact edition, asset-system scope, competence framework, roles, training, mentoring and worker participation evidence | Role/skill traceability, involvement in plan development/execution, knowledge gaps, competence development and continual improvement | Claiming certification or treating credential presence as proof that an individual is currently authorized/capable for a particular task |
| ISO 55013:2024 | Data-asset management guidance for asset management | Same asset information/data lifecycle and decision-support use cases | Exact edition, data-asset scope, quality/governance rules, ownership, lineage, permitted use and lifecycle metadata | Fitness-for-purpose, data quality, provenance, stewardship, value/usefulness to asset objectives and retention/obsolescence controls | Treating data asset management as an independently defined financial valuation method or as evidence that source records are true |
| NIST SP 800-82 Rev. 4 initial public draft (21 Sep 2026; comments closed 30 Nov 2026) | Draft OT security guidance | Matched OT threat/control review for water/wastewater/industrial control and IT/OT-converged architecture | Exact draft edition, CSF 2.0 mappings, system boundary, IT/OT inventory, threat model, architecture, safety/reliability objectives and control evidence | Asset management, network monitoring/detection, governance, system-management protection, zero-trust architecture and OT-specific safety/reliability controls | Calling the IPD a final standard or claiming OT security/compliance from a provenance/booking workflow |
| IBM Maximo Application Suite | Enterprise asset management / maintenance execution | Same asset, work-order, inspection, spares and corrective-maintenance tasks under the same roles and source packet | MAS edition/version, selected modules, workflow configuration, AI features, mobile mode, integrations, inventory model and user roles | Work-order completeness, duplicate detection, scheduling/approval time, inventory linkage, offline reconciliation, correction/rework and end-to-end effort | Claiming Maximo lacks AI, mobile, inventory, work-order or workflow capability; compare only configured features and exact version |
| SAP Field Service and Asset Management | Field service planning and execution | Same demand/capacity, skills, availability, dispatch, guided work and operations-feedback tasks | Product edition/version, planning and scheduling configuration, skill/crew data, mobile apps, offline mode, AI features and integrations | Constraint satisfaction, schedule quality, assignment time, capacity use, offline conflict/reconciliation, work-step completion and effort | Claiming Luminous is a superior scheduler or dispatch optimizer without identical constraints and matched runtime experiments |
| ServiceNow Field Service Management | Field-service workflow, workforce scheduling and mobile execution | Same work-order qualification, territory/skills/inventory assignment, appointment, contractor/crew and closeout tasks | Release family/date, plugins, dispatcher configuration, workforce/inventory data, mobile/offline setup, integrations and user roles | Assignment quality, time-to-dispatch, SLA handling, offline completion/reconciliation, rework, evidence continuity and total effort | Treating basic scheduling, mobile execution, offline work, contractor support or AI assistance as absent from incumbent systems |
| OCEL 2.1.0pre5 (1 Oct 2026; pre-release) | Object-centric event interoperability / process mining | Same service episode exported and re-imported with events, assets, crews, work orders, permits, samples, relationships and temporal changes | Exact pre-release specification, export profile, source event set, object IDs, timestamps, relationship qualifiers and extension policy | Object/event identity preservation, valid-time and recorded-time fidelity, relationship round-trip, deterministic export, lossy-field count and replay consistency | Treating event-log interoperability as source authenticity, consent, legal authority, evidence independence or permission to execute work |
| Business Foundry incumbents: CIPC BizPortal, Yoco, Xero, Sage, Zoho Books, ERPNext, Odoo | Legal registration, POS, accounting and ERP | Capability-level SME journey: profile, quote/order, invoice export, payment reconciliation handoff, supplier offer, project evidence and exit/migration | Product tier/version/date, country/plan, price/tax, limits, users, integrations, setup and support time | Task success, manual work, handoff quality, correction history, local tax fit, total cost and portability | Replacing accounting, POS, acquiring, registration or ERP systems without matched evidence |
| OECD DAC Blended Finance Guidance 2025 | Development finance / additionality reference | Evaluate quality of ex-ante, in-flight and ex-post financial/systemic additionality assumptions and disclosed results | Guidance edition, instrument, project/market context, counterfactual evidence, public/private flows and reporting periods | Additionality rationale, evidence quality, monitoring, financial flows, development outcomes and learning | Treating leverage ratios or gross private co-finance as proof of additionality |
| IFC AIMM Guidance Note, March 2026 | Development impact methodology | Test whether project outcomes and market-level outcomes are distinct, attributable, non-duplicated and monitored | Guidance edition, project development thesis, market definition, indicators, risk and ex-ante/ex-post horizon | Project outcome logic, market outcomes, non-double-counted impact channels and monitoring | Replacing IFC AIMM or equating project outputs with market transformation |

## Required comparison protocol

Every completed run must publish:
1. Comparator identity, version/edition, retrieval date and configuration.
2. Exact task definition, case/input digest, boundary, denominator, units and time horizon.
3. Human roles/experience, training, time, tool access, compute, integrations and operating environment.
4. All-in cost: setup, licences, deployment, data acquisition, field work, integration, maintenance, support, rework and exit.
5. Output accuracy against an independent oracle or accepted reference, coverage, uncertainty, abstentions, failures and unsupported claims.
6. Outcome and rights guardrails, including worst-served cohorts, privacy, safety, environmental flows and due process.
7. Missing evidence, inaccessible features and non-comparable tasks.

## Qualification ladder

- **T0:** schema / known-answer parity on finite synthetic tasks.
- **T1:** exact method parity and independent model validation on supported domains.
- **T2:** retrospective read-only comparison after #6143 admission.
- **T3:** prospective workflow evaluation with authorized cluster design, independent outcomes and no withholding of essential service.

## No public leaderboard leakage

Public fixture labels are for development and deterministic conformance only. Confirmatory evaluation requires evaluator-controlled held-out episodes, hidden truth, randomized challenge order and independent oracle custody. Do not train or tune against sealed cases. Publish aggregate failure categories after the challenge; retain sensitive source records under the approved data agreement.

- AWWA Utility Benchmarking Program, including 2026 report edition, matched cohorts and confidential aggregated quartiles: https://www.awwa.org/programs/benchmarking/
- ISO 55000:2024 asset-management vocabulary, overview and principles: https://www.iso.org/standard/83053.html
- ISO 55001:2024 asset-management system requirements: https://www.iso.org/standard/55001
- AWWA Cybersecurity Tool (water-sector NIST Cybersecurity Framework-based resource): https://www.awwa.org/toolbox/
- ISO 55012:2024 people involvement and competence: https://www.iso.org/standard/82454.html
- ISO 55013:2024 data-asset management: https://www.iso.org/standard/82455.html
- NIST SP 800-82 Rev. 4 initial public draft (21 September 2026; comment period closed 30 November 2026): https://csrc.nist.gov/pubs/sp/800/82/r4/ipd
- AWWA Water Sector Cybersecurity Risk Management Guidance and Assessment Tool (NIST CSF / U.S. AWIA §2013 mapping): https://www.awwa.org/resource/cybersecurity-guidance/
## Reference links

- DWS Deputy Minister 2026 Budget and Policy Statement (15 May 2026; 47% national average vs 25% DWS benchmark; latest Drop reports issued end March 2026): https://www.dws.gov.za/Communications/MinisterSpeeches/2026/speech%20-%20Budget%20speech%20May%202026.pdf
- SAnews announcement of 2025 Blue / No Drop progress-report release (30 March 2026): https://www.sanews.gov.za/node/80518
- DWS 2024/25 Annual Report (No Drop Progress Assessment Tool and reporting context): https://www.dws.gov.za/Documents/AnnualReports/DWS_2024-25AnnualReport_30Sep2025_v27.pdf
- DWS 2023 full Blue Drop / No Drop release (5 December 2023): https://www.gov.za/news/media-statements/water-and-sanitation-releases-2023-full-blue-drop-report-05-dec-2023
- DWS 2023 No Drop report PDF: https://ws.dws.gov.za/IRIS/releases/BDN_2023_Report.pdf
- AWWA Water Loss Control: https://www.awwa.org/resource/water-loss-control/
- AWWA Free Water Audit Software v6.1 (2025), including Leakage Emissions Initiative / carbon-balance update: https://awwa.org/toolbox/free-water-audit-software/
- IBM Maximo Application Suite: https://www.ibm.com/products/maximo/asset-management
- SAP Field Service and Asset Management features: https://www.sap.com/products/scm/field-service-management/features.html
- ServiceNow Field Service Management (Australia release documentation, updated 12 March 2026): https://www.servicenow.com/docs/r/field-service-management/use-fsm.html
- OCEL 2.1.0pre5 specification (1 October 2026; pre-release): https://www.ocel-standard.org/2.1/ocel20_specification.pdf
- AWWA metering and accountability policy: https://www.awwa.org/policy-statement/metering-and-accountability/
- WHO drinking-water quality guidelines, fourth edition with first–third addenda (17 June 2026): https://www.who.int/publications/i/item/9789240121225
- OECD DAC Blended Finance Guidance 2025: https://www.oecd.org/en/publications/oecd-dac-blended-finance-guidance-2025_e4a13d2c-en.html
- IFC AIMM Guidance Note (March 2026): https://www.ifc.org/content/dam/ifc/doc/latest/aimm-general-guidance-note.pdf

## Claim ceiling

This matrix specifies a fair comparison plan. It does not establish that any comparator has been tested, that Luminous is superior, or that an operational partner has granted access.