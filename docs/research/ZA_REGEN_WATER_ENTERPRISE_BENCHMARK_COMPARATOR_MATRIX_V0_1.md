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
| IWA/AWWA water audit and AWWA Free Water Audit Software | Water audit / loss-control method and software | Same annual or interval water audit, component decomposition and indicators | Exact method/software version, system input, authorized consumption, meters, billing, imports/exports, estimation methods, uncertainty and audit QA | Exact SIV/authorized-consumption/NRW/apparent-loss/real-loss/residual calculations; audit validity and data-quality indicators | Better water-loss calculations without exact parity; treating NRW as physical leakage |
| EPANET / WNTR | Hydraulic simulation | Same network topology, demands, patterns, pumps, valves, controls, boundary conditions and calibration task | Exact solver/version, network model/config digest, hydraulic time steps, demand and boundary scenarios, calibration data | Pressure/flow/service outputs, convergence, residuals, runtime and held-out validation error | Better hydraulics from an EPANET preflight, model-to-meter promotion or operational safety approval |
| WHO Guidelines for Drinking-water Quality 2026 | Public-health / safety framework | Claim-boundary audit of whether the project has health-based targets, risk management / water-safety plan and independent surveillance evidence | Guideline edition, jurisdiction, intended use, hazard profile, sampling plan, methods, laboratories and surveillance responsibility | Safety-plan completeness, hazard controls, sampling / surveillance coverage and evidence supporting named quality claims | Replacing regulators, accredited laboratory methods, water-safety plans or independent surveillance |
| Incumbent municipal operator workflow (GIS/EAM/SCADA/APM/runbooks) | Operational benchmark | Same historical episode or synthetic case from need intake through restoration and closure | Configured products/modules, versions, staff roles, service boundaries, runbooks, source availability, work orders and actual effort | Time to valid decision, field response, rework, service restoration, evidence gaps, lifecycle cost and operator burden | Displacing operator authority or claiming software benefit without matched operator configuration and service outcomes |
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

## Reference links

- DWS Deputy Minister 2026 Budget and Policy Statement (15 May 2026; 47% national average vs 25% DWS benchmark; latest Drop reports issued end March 2026): https://www.dws.gov.za/Communications/MinisterSpeeches/2026/speech%20-%20Budget%20speech%20May%202026.pdf
- SAnews announcement of 2025 Blue / No Drop progress-report release (30 March 2026): https://www.sanews.gov.za/node/80518
- DWS 2024/25 Annual Report (No Drop Progress Assessment Tool and reporting context): https://www.dws.gov.za/Documents/AnnualReports/DWS_2024-25AnnualReport_30Sep2025_v27.pdf
- DWS 2023 full Blue Drop / No Drop release (5 December 2023): https://www.gov.za/news/media-statements/water-and-sanitation-releases-2023-full-blue-drop-report-05-dec-2023
- DWS 2023 No Drop report PDF: https://ws.dws.gov.za/IRIS/releases/BDN_2023_Report.pdf
- AWWA Water Loss Control and Free Water Audit Software: https://www.awwa.org/resource/water-loss-control/
- AWWA metering and accountability policy: https://www.awwa.org/policy-statement/metering-and-accountability/
- WHO drinking-water quality guidelines, fourth edition with first–third addenda (17 June 2026): https://www.who.int/publications/i/item/9789240121225
- OECD DAC Blended Finance Guidance 2025: https://www.oecd.org/en/publications/oecd-dac-blended-finance-guidance-2025_e4a13d2c-en.html
- IFC AIMM Guidance Note (March 2026): https://www.ifc.org/content/dam/ifc/doc/latest/aimm-general-guidance-note.pdf

## Claim ceiling

This matrix specifies a fair comparison plan. It does not establish that any comparator has been tested, that Luminous is superior, or that an operational partner has granted access.