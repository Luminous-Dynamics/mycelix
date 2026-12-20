# ZA-REGEN-WATER-ENTERPRISE-001 — Metric registry v0.1

**Status:** proposed definitions / not field-populated  
**Parent:** issue #7095 / PR #7096  
**Purpose:** prevent denominator drift, outcome double counting and promotion of programme activity into causal or regenerative impact.

## Rule zero: every metric is a versioned estimand

Every reported metric binds: metric ID/version, numerator, denominator, unit, population, geography/boundary, time interval, source(s), source-independence group, method, calibration/QA, valid time, known-at time, uncertainty, missingness, subgroup strata, claim class and claim ceiling.

Never compare values with different definitions, boundaries or periods without an explicit bridge and uncertainty. Do not average non-comparable observations.

## A. Water-service and physical-water metrics

| ID | Metric | Definition / unit | Minimum evidence | Forbidden promotion |
|---|---|---|---|---|
| WTR-001 | System input volume (SIV) | m³ entering the declared distribution boundary over the interval, adjusted for imports/exports under the selected method | Bulk meter identities, readings, interval, coverage, calibration and boundary | Reservoir status or production capacity is not SIV |
| WTR-002 | Billed authorized consumption | m³ billed to authorized users within the same boundary/period | Billing extract + meter coverage/estimation method | Customer account count is not billed volume |
| WTR-003 | Non-revenue water | SIV − billed authorized consumption; m³ and % of SIV | WTR-001/002 with compatible boundary, interval and estimation basis | NRW is not synonymous with leakage or real losses |
| WTR-004 | Unbilled authorized consumption | m³ of authorized but unbilled use | Explicit use categories and estimation/meter method | Do not reclassify unknown residual as authorized use |
| WTR-005 | Apparent losses | m³ from unauthorized consumption, metering inaccuracies and data-handling errors, under a declared method | Meter/billing/unauthorized-use investigations and uncertainty | Do not call these physical leaks |
| WTR-006 | Real losses | Estimated/qualified m³ from leakage in mains, service connections and storage; method-specific | IWA water balance, minimum-night-flow, component analysis or other qualified method; pressure, service hours, legitimate night use and uncertainty as relevant | Do not set equal to NRW |
| WTR-007 | Water-balance residual | SIV less all accounted authorized consumption and loss components, on same boundary/period | Full component ledger, method and tolerance | Residual is not leakage, not zero, and not safely allocable |
| WTR-008 | Household service continuity | Hours/day or days/period meeting a predeclared supply criterion at household/point-of-service boundary | Household/point-level observation or valid sampling with timestamps | Network reservoir/supply status is not household tap continuity |
| WTR-009 | Water quantity sufficiency | Observed/estimated quantity available per defined household/person/service population per period | Measurement/survey method, sampling frame, household/population denominator | Pressure alone is not volume sufficiency |
| WTR-010 | Water-quality compliance | Sample-level result against named health-based parameter/standard and point/time | Accredited or otherwise qualified sampling, chain of custody, method, lab QA, point and date | Repair completion, treatment model or network status is not potable-water proof |
| WTR-011 | Restoration time | Time between qualified outage/need onset and independent confirmation that the specified service floor is restored | Exact event timestamps and endpoint definition | Work-order closure timestamp is not service restoration |
| WTR-012 | Recurrence/rework | Repeat failure or repeat intervention within predeclared 30/90/180-day windows | Asset identity, failure code, intervention lineage and exposure period | Do not exclude recurrence after a job is marked complete |
| WTR-013 | Environmental-flow compliance | Observed/modelled flow against the authoritative, site- and period-specific environmental-flow requirement | Applicable determination, gauge/measurement method, period, uncertainty and reviewer | Legal entitlement or project NPV cannot override a floor |

### Water-balance invariants

For the declared distribution-system method:

- NRW volume = SIV − billed authorized consumption.
- NRW percentage = NRW volume / SIV × 100, only where SIV is positive and measurement coverage is fit for the calculation.
- The water balance distinguishes billed authorized consumption, unbilled authorized consumption, apparent losses, real losses and an explicit reconciliation residual.
- NRW = unbilled authorized consumption + apparent losses + real losses only when the component decomposition reconciles. If it does not, the difference remains an unallocated reconciliation gap; it is not an additional IWA loss category and must not be relabelled as leakage.
- The selected IWA/AWWA method version must be pinned. A residual outside the predeclared tolerance remains NOT_CLOSED / INDETERMINATE and may not be assigned to real losses by convenience.
- Minimum-night-flow estimates require legitimate night consumption, operating hours/pressure context and measurement uncertainty; a raw night-flow value is not itself real-loss volume.
- Catchment/basin budgets and district-metered distribution balances are different control volumes.

## B. Delivery and enterprise metrics

| ID | Metric | Definition / unit | Minimum evidence | Forbidden promotion |
|---|---|---|---|---|
| ENT-001 | Authorized work package | Owner-approved scope and revision, not just a proposal | Procurement/operator authority, contract, exact parties and consent | Team proposal is not award |
| ENT-002 | Accepted work quantity | Quantity accepted against named quality/specification checks | Work evidence + independent inspection + authorized acceptance | Contractor self-report or photo alone is not accepted work |
| ENT-003 | Settled SME receipts | Actual cash settlement received by the named business, ZAR minor units + settlement date | Finance owner reconciliation and beneficiary reference | Invoice, payment instruction, callback or unknown outcome is not settled cash |
| ENT-004 | Contract-to-cash time | Days from accepted milestone to reconciled settlement; report p50/p90/p95 | Accepted milestone timestamp and settlement timestamp | Invoice date cannot substitute for acceptance or cash receipt |
| ENT-005 | SME realized revenue | Reconciled revenue recognized under a stated accounting basis | Business consent, ledger/invoice/payment evidence and period | Procurement award or gross contract ceiling is not revenue |
| ENT-006 | SME gross margin / contribution | Revenue less named direct costs; list omitted overhead, finance, tax and pass-through items | Cost evidence and consistent accounting treatment | Partial-cost coverage is not net profit or viability |
| ENT-007 | Repeat commercial work | Number/value of distinct paid and accepted repeat contracts after first engagement | Contract, acceptance and settlement receipts; deduplicate buyer/project | Repeat work order revisions are not separate contracts |
| ENT-008 | Business survival | Trading/operational status at 6/12/24 months under declared definition | Consented follow-up and multiple activity indicators | Registry status alone does not prove trading |
| ENT-009 | Paid job-years | Total eligible paid employment hours divided by the stated standard annual paid hours; also report headcount and hours separately | Person/time/contract deduplication, payroll or equivalent evidence, hours, wages and status | Training attendance, placement referral, subcontractor count or temporary headcount is not job-years |
| ENT-010 | Wage and work quality | Wages, hours, duration, contract status, safety and progression, reported by subgroup | Worker-level privacy-preserving evidence and relevant legal/sector benchmarks | A job count cannot stand in for job quality |
| ENT-011 | Local value added | Value added generated in the defined locality/region using declared enterprise and supply-chain accounting boundary | Revenue/output less intermediate inputs; local wages, operating surplus and taxes as available; imported inputs and pass-throughs explicit | Supplier postal address or gross local procurement spend is not local value added |
| ENT-012 | Enterprise capability progression | Change in independently assessed requirement-level capabilities over time | Assessor identity/independence, criteria, artifacts and currentness | Training attendance or self-declaration is not competence |

### Local value and double-counting rules

- Report gross procurement spend, paid SME revenue, local wages, operating surplus and local value added as separate measures.
- Do not add supplier invoices and downstream wages into a total if the same value appears in both.
- One person's hours must not be counted by both lead contractor and subcontractor.
- Subcontracted imports and pass-through payments must be disclosed when estimating local value.
- Informal status is not proof of incompetence or ineligibility. Formal legal/registration requirements remain task- and law-specific; do not invent a universal registration gate.

## C. Finance and additionality metrics

| ID | Metric | Definition / unit | Minimum evidence | Forbidden promotion |
|---|---|---|---|---|
| FIN-001 | Public support by instrument | Grant cash, guarantee notional/coverage, concessional debt, first-loss, tax and availability support separated | Authorized instrument, beneficiary, duration, restrictions and economic terms | Guarantee notional is not cash contribution |
| FIN-002 | Private capital mobilized | Private capital committed/disbursed under a stated OECD/MDB attribution convention and instrument boundary | Financing agreements, disbursement, investor type, counterfactual and attribution method | Private co-finance total is not automatically caused by support |
| FIN-003 | Financial additionality | Difference between actual financing terms/availability and credible no-support counterfactual, with uncertainty | Ex ante market comparison, term sheets, rejected/alternative offers, market conditions and independent review | Leverage ratio alone does not prove additionality |
| FIN-004 | Development/value additionality | Non-financial capabilities, standards, market linkage or risk reduction attributable to the intervention | Preregistered theory of change, evidence and alternative explanations | Training, advisory hours or technical assistance spend alone is not outcome |
| FIN-005 | Systemic additionality | Market-level changes such as follow-on finance without concessionality, new supplier entry, replication or institutional capacity | Longitudinal market data, follow-on investment and comparison markets where feasible | One project success is not market transformation |
| FIN-006 | Public-value routing | Authorized allocation of support benefits to lower tariffs, expanded service, reserves, community benefit or reduced public exposure | Frozen covenant/profile, amendment authority and observed downstream evidence | Unspecified project surplus is not automatically public benefit |
| FIN-007 | Affordability | Bill/service cost distribution against a declared household/business income or ability-to-pay measure | Consent-protected survey/administrative data and subgroup definition | Average bill or tariff alone is not affordability |
| FIN-008 | Lifecycle cost | Capital + operations + maintenance + replacement + financing + data/integration + exit costs, on common discount and time basis | Versioned cost model, rates, horizon and source evidence | Lowest capex is not lowest lifecycle cost |

### Two additionality questions — never conflate

1. **Project/programme additionality:** did the public/DFI support and intervention create financing, service, enterprise or ecological outcomes that plausibly would not otherwise occur?
2. **Luminous contribution additionality:** did use of Luminous, compared with the same project and institutional context without Luminous, measurably improve preparation effort, information quality, allocation, service or enterprise outcomes?

The first cannot be credited to the platform merely because the platform records it. The second needs a matched baseline or other credible identification strategy.

## D. Distribution, equity and ecological guardrails

Report by service area and prespecified subgroup where lawful and safe:
- worst-served household / service cohort;
- affordability and collection burden;
- water quality and continuity;
- local SME size/formality/ownership cohort where voluntary and relevant;
- job hours, wages and safety;
- downstream pollution, abstraction, return flows and environmental flows;
- displaced burdens, neighboring zones and cumulative effects.

Do not aggregate away a hard rights, safety or environmental-flow breach. Where scalarization lacks an authorized social loss function, publish a Pareto vector and the non-compensatory blockers.

## E. Evaluation targets and statistical design

### E0 synthetic
- 100% exact oracle agreement on supported arithmetic and state transitions.
- Zero false-safe/false-closed critical cases in the frozen negative set.
- Zero invalid state promotions or duplicate action/resource allocations.
- 100% historical replay from the frozen decision frontier.
- Mutations must preserve expected rejection/abstention.
- Keep candidate inputs separate from evaluator labels.

### E1 model-conditional
- Compare against independently validated hydraulic/process/economic methods on the exact same boundary and inputs.
- Publish calibration, residuals, model-form uncertainty, domain and failed validation cases.
- Model output is not observation; no physical claim beyond qualification domain.

### E2 retrospective
- Admit only through #6143.
- Temporal and geographic holdout; source/denominator/clock reconciliation; no-hindsight replay; independent adjudication.
- Use clustered inference at the unit that received the intervention (zone, contract, enterprise or catchment), not individual rows as independent samples.
- No causal claim if selection, trends, confounding or spillovers are not identified.

### E3 prospective
- Pre-register primary estimands, comparison, sample-size/power analysis, minimum important effect, subgroup tests, missingness and early-stop rules.
- Never delay urgent or essential water repair for randomization. Phased comparisons are only permissible among legitimately equivalent non-urgent work under owner/community authorization.
- Report effect size and confidence interval, not only p-values.
- Proposed operational hypothesis: ≥15% reduction in total project-preparation and evidence-reconciliation effort in a paired design, with no deterioration in safety, rights, privacy, service floors, environmental constraints or payment correctness.
- Set confirmatory sample size after baseline variance, intracluster correlation and feasible sampling frame are measured.

## F. Workflow-efficiency metrics

| ID | Metric | Definition / unit | Minimum evidence | Forbidden promotion |
|---|---|---|---|---|
| WF-001 | Independently accepted package rate | Packages passing a pre-registered completeness/correctness adjudication divided by all assigned package attempts, reported separately by arm | Frozen task, same input evidence, blinded independent adjudication, attempt denominator including failures and abstentions | A faster incomplete package is not a productivity improvement |
| WF-002 | Total preparation effort | Sum of all role-based preparation/review person-hours across every attempt, also report per assigned case and per accepted package | Role/time logs; include failed attempts, rework, integration, training and review | Do not drop incomplete or failed packages |
| WF-003 | Accepted-pair preparation time | Paired time difference only for cases where both baseline and assisted packages are independently accepted | Pair IDs, exact case match, distinct evaluator IDs, randomized order and acceptance receipts | Conditional time savings are not an unqualified speed advantage when acceptance differs |
| WF-004 | Acceptance discordance | Count of pairs where only one arm is independently accepted | All pair outcomes and adjudication | Never hide one-arm failures by analyzing only accepted packages |
| WF-005 | Review and rework burden | Reviewer minutes and correction/rework events, separately by arm and all-attempt denominator | Independent review logs and correction lineage | Lower review time does not compensate for worse correctness or guardrail breaches |

The paired runner reports both-arm accepted pairs as the denominator for the time contrast, while preserving all assigned attempts in acceptance counts and all-attempt effort totals. If any pair has discordant acceptance, the headline `reduction_percent_of_baseline_mean` is suppressed; only a clearly labelled conditional paired time statistic is retained. If there are no pairs accepted in both arms, the time estimand is `NOT_ESTIMABLE`. A real confirmatory design must pre-register these rules.

## G. Comparison matrix

| Comparator | What it is good at | What Luminous must demonstrate beyond it |
|---|---|---|
| Utility operator runbook + EAM/GIS/SCADA | Actual operational dispatch, asset history and field response | Better cross-source decision basis and auditability without displacing the operator |
| IWA / AWWA water audit, WB EasyCalc, Medidor Pro methods | Water balance, NRW decomposition and selected loss estimation | Exact parity on calculations plus better provenance, uncertainty and service/economic linkage |
| EPANET / WNTR | Hydraulic network simulation | Better evidence orchestration and decision context; never claim better hydraulics without same-model validation |
| WHO Water Safety Plan + independent surveillance | Drinking-water risk governance and public-health safeguards | Better linking to repair, SME and finance evidence; never replace qualified surveillance |
| Foundry plus current accounting / POS tools | Business administration, invoices, payments and records | Better consented work-package / enterprise-support / project outcome composition, while integrating with incumbents |
| OECD DAC / IFC AIMM | Additionality, development-impact logic and project/market outcome assessment | Better reproducible evidence, exact source/time binding and in-flight outcome correction; not replacement of independent evaluation |
| Human operator / engineer / finance / enterprise panel | Context, judgment and institutional knowledge | Demonstrably lower total review burden with equal or better correctness; retain human review for rights and high-consequence judgment |

No single score ranks these heterogeneous comparators. Publish per-task results and Pareto trade-offs.

## Claim ceiling

This registry defines research metrics and qualification targets only. It does not establish field performance, a municipal partnership, causal impact, creditworthiness, legal water rights, procurement compliance, or regenerative certification.