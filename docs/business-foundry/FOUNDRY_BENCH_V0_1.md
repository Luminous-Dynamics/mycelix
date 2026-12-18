# FOUNDRY-Bench v0.1 — business creation and enterprise capability benchmark

**Status:** proposed benchmark contract; no benchmark results claimed.  
**Purpose:** compare Mycelix Business Launchpad / Foundry with real alternatives and establish where it is better, equal, weaker or untested.

## 1. Competitive landscape

| Existing option | Established strength / current public offer | Foundry should reuse / test | What Foundry must not claim |
|---|---|---|---|
| CIPC BizPortal | Official paperless registration and related-service pathway; it remains the legal registration authority. | Guided readiness, source-linked steps, document preparation and official-result verification. | Faster or more authoritative registration than CIPC without a measured, permitted integration. |
| Yoco | Merchant POS and payment stack. Current public pricing: Core R0/month/location; Pro R499/month/location. Published in-person local-debit rates start at 2.30% on Core (up to R50k monthly card sales) and 1.95% on Pro, with lower tiers at higher volume; fees differ by card/channel and are generally shown excluding VAT. POS also covers products/orders, stock/staff reporting, appointments, devices and payout options. | POS/payment adapter; ingest sale/refund/settlement evidence and reconcile without copying Yoco's acquiring or till functions. | Replacing card acquiring, device fleet, fraud/risk controls, customer support or payout rails in v0.1. |
| Xero ZA | Established accounting stack. Current list prices after the 1 Nov 2026 change: Starter R485/mo, Standard R857/mo, Premium R1,195/mo (ZAR subscriptions; pricing page also advertises temporary introductory discounts). Starter provides bank reconciliation, reports and a 30-day cash-flow forecast; Standard advertises 60 days; Premium 180 days, multi-currency and industry benchmarking. Local integrations include Yoco, PayFast and SimplePay. | Treat as a serious accounting partner. Compare import/export, reconciliation handoff, correction history and a full month-end workflow. | Claiming superior bookkeeping, cash forecasting or generic industry benchmarking without matched, accountant-reviewed tests. |
| Sage Accounting | South African accounting product. Current public examples: Start from R270/mo incl. VAT; Standard from R490/mo incl. VAT, with 2–5 users on Standard. VAT returns, bank reconciliation and bookkeeping are included by plan; payroll and other features can be separately priced. | Integrate and hand off rather than duplicate bookkeeping, tax filing and payroll. Measure total plan + add-on cost for the pilot scenario. | Rebuilding a complete general ledger, payroll or tax filing engine prematurely. |
| Zoho Books | Current ZA page advertises Free at R0 (up to R1m annual revenue, up to 1,000 invoices/year), Standard R99/mo (R82.50/mo billed annually), Professional R199, Premium R299, Elite R1,290 and Ultimate R2,490. Prices are exclusive of local taxes; limits and tiers vary. Paid plans include VAT, bank feeds, inventory/purchasing and workflow capabilities by tier. | Include as a low-cost accounting benchmark and adapter candidate. Test plan limits, export, API access, localization and migration cost. | Claiming a lower-cost accounting system without including tax, plan limits, add-ons, data migration and support. |
| ERPNext | Open-source ERP; self-hosting is free under GPL-3.0, but deployment, hosting, updates and implementation still cost time/money. Frappe Cloud provides managed hosting at published tiers. | Disposable sandbox integration for catalog, order, stock, expense and invoice handoff. Compare self-hosted total cost and operator effort. | Equating free licence with free, low-maintenance or fully supported operation; claiming equivalent ERP breadth from a prototype. |
| Odoo | Broad integrated business suite across sales, accounting, inventory, HR, POS, manufacturing and other applications. Public pricing includes a One App Free plan for one app/unlimited users; paid all-app plans are priced per user and vary by region/currency/promotion. | Compare the specific app stack required by each pilot, including paid-user count, hosting, custom code and implementation. | Dismissing incumbent breadth or comparing an Odoo free-app tier with a full Foundry deployment. |
| SEDFA / TREP | Existing financial and non-financial development institution. The TREP page currently advertises up to R3m/business, 5% fixed debt pricing up to R1m and 8% above R1m up to R3m, up to 60-month terms, up to 6-month moratorium based on cash flow, and a blended structure of 60% loan plus grant up to 40% subject to SEDFA's grant scorecard. This page is a dynamic programme statement, not an award. | Route with consent; assemble source-attributed application evidence; track referral, application, decision, contract, disbursement and post-investment outcomes separately. | Replacing eligibility/underwriting or promising that advertised programme terms mean a user qualifies or funds are available. |
| JDA / AIDC | Existing Johannesburg economic-development and automotive-sector delivery roles. | Provide evidence integration and independent outcome measurement where invited and contractually agreed. | Becoming a parallel project-development agency, facility operator or procurement authority. |

These are public-price/programme snapshots checked on 2026-12-18, not total-cost-of-ownership comparisons. Promotional prices, card rates, tax treatment, plan limits, user counts, add-ons, exchange rates and programme windows can change; each benchmark run must re-check and archive the exact page/configuration used.

## 2. Fair SOTA comparison protocol

A benchmark run must freeze product version, provider plan, market/location, configuration, data set and test date. Use the same business scenario/task definitions across systems. Include setup/onboarding burden, required third-party services, human intervention, accountant/consultant time, export quality and exit/migration capability. Record failures, exceptions, unsupported tasks and manual workarounds. Compare per-capability claims, not one overall "best business platform" score.

Foundry should establish parity on basic tasks incumbents already solve well (quote, order/job, invoice export, transaction import, stock where applicable, bank-reconciliation handoff). **Cash-flow forecasting and industry benchmarking are not differentiators by themselves:** Xero already advertises 30/60/180-day forecasts and industry benchmarking by tier. Craft also already has a separate need-first project-formation and evidence-grounded opportunity-matching programme. Business Foundry's role is to compose those owners with programme intake, buyer requirements, typed resource offers, reservations, agreements and outcome evaluation—not to create another team matcher. The harder differentiation hypothesis is cross-organizational continuity, business-controlled evidence portability, consented support-programme follow-through, and federated supplier capacity. Measure these against real programme and multi-party workflows, not against a generic accounting feature checklist.

## 3. Benchmark suites

### FND-01 — business setup friction
Tasks: idea/activity intake; choose business operating state; create minimal profile; identify questions needing official/qualified advice; create source-linked prerequisites; export profile.

Metrics: completion rate; median/p90 time; user-reported difficulty; missing/incorrect data; false assurance; duplicate fields/documents; low-bandwidth/accessibility completion.

Gate: no legal-form autopick, false registration/compliance claim, or sensitive data shared without explicit purpose and consent.

### FND-02 — economics and cash scenarios
Tasks: single-offer service, retail margin, automotive job cost, contractor quote, manufacturing unit contribution and multi-month cash timing.

Metrics: exact arithmetic parity with frozen vectors; integer minor-unit/rounding correctness; omitted-cost visibility; sensitivity traceability; cash-flow/reconciliation integrity.

Hard gates:
- 100% known-answer arithmetic agreement;
- 100% overflow, invalid currency/profile and excess-precision negative controls rejected;
- zero hidden assumption defaulted to zero without an omission marker;
- actuals, forecasts and estimates remain distinct.

Compare with an independently authored reference implementation/spreadsheet and professional review, not only a second run of the same calculation code.

### FND-03 — two-person, 30-day service-business golden path
Tasks: create profile; quote; accept job; record work; expense/parts; invoice/export; payment observation; reconciliation; daily/weekly review; export records.

Metrics: completion; time to first quote/invoice; owner admin minutes; source-event coverage; duplicate/omitted transaction rate; export round-trip; failure recovery; cognitive burden.

Hard gates: 100% source-event identity uniqueness within test scope; 100% declared export fields survive round-trip; zero "paid" claims from unresolved provider observations; corrections retain predecessors.

### FND-04 — automotive workshop operations and federated repair teams
Tasks: customer/vehicle intake; diagnose; define a repair need and measurable acceptance outcome; decompose into work packages; derive requirement-level skill/qualification dispositions; expose unknown evidence and development paths; assemble a consenting team; inspect process/capability/resource offers; obtain owner-issued capacity reservations; assign exact member sub-obligations; record parts/labour; inspect/rework; deliver; invoice-handoff/payment evidence.

Compare the composed workflow with:
- existing job-board skill-overlap matching;
- manual workshop coordinator / foreperson selection;
- greedy requirement-cover team assembly;
- exact MILP/CP-SAT where the same constraints are expressible;
- capability/evidence-aware need-first project formation from Craft's #6715/#6733 and benchmark protocol #6693.

Do not compare only a scalar match score. Report requirement-level coverage, unknown/conflicting evidence, false exclusions, development routes, consent, role/availability constraints, resource-owner evidence, and explanation faithfulness.

Metrics: time from need to authorized project; team-formation time; requirement coverage and false exclusion; availability/consent conflicts; stale-evidence rejection; equipment utilization; booking conflicts; double-allocation count; first-time completion; cycle time; rework; parts lead time; owner approval latency; record completeness.

Hard gates: no duplicate capacity booking; a provider-declared resource offer is never treated as a reservation; no use of revoked/expired/out-of-scope credential as current; unknown capability evidence remains Unknown rather than automatic rejection; no person/team is committed without consent and relevant authority; no completion without required work/inspection evidence; no universal person/team score.

### FND-05 — enterprise development programme
Tasks: intake; baseline; diagnostic; agreed plan; referrals; milestone evidence; follow-up; outcomes at 6/12/24 months.

Metrics: cost/time per case; referral-to-service completion; support duplication; milestone coverage; enterprise survival, repeat contracts and sustained net FTE jobs.

Hard gates: applications, attendance, procurement spend and grants are outputs—not automatically successful outcomes. No sensitive data shared beyond consented purpose.

### FND-06 — supplier and procurement readiness / multi-SME delivery
Tasks: business profile; CSD readiness; category/commodity mapping; typed capability evidence; buyer requirement; opportunity discovery; multi-SME work-package proposal; member consent; provider/resource/site offer review; owner-approved capacity reservation; sub-obligation and agreement references; bid bundle; delivery and payment evidence.

Metrics: time to submission readiness; missing-document rate; relevant opportunity coverage; supplier search time; requirement coverage; SME participation; offer-to-qualified/reserved conversion with separate states; resource double allocation; payment days; buyer/supplier dispute rate.

Hard gates: CSD registration is not proof of tender eligibility; match is not an award; offer is not a qualified or available resource; availability is not a reservation; no opaque ranking; no unreviewed qualification; no tender/contract award or settlement authority in Foundry.

### FND-07 — finance-readiness and provider handoff
Tasks: assemble transactions, contract/order book, cost model, cash plan, business evidence and permitted disclosures; export application bundle.

Metrics: completion time; re-keying/document duplication; evidence completeness; provider follow-up burden; application-state clarity.

Hard gates: no internal credit score, underwriting decision, guaranteed funding or automatic lending.

### FND-08 — identity, privacy and permissions
Adversarial cases: tenant cross-read; role escalation; stale/revoked credential; purpose mismatch; support-provider over-disclosure; consent withdrawal; lost device; export leak; DHT/public metadata linkability.

Hard targets: zero unauthorized reads/writes in the frozen corpus; zero public leakage of protected documents/secrets; exact access/disclosure receipts; revocation stops future authorized access within declared semantics; unknown evidence fails closed for consequential disclosure.

### FND-09 — offline and low-bandwidth resilience
Tasks: create quote/job offline; reconnect; simultaneous edits; duplicate replay; out-of-order webhook; device restart; partial sync; provider timeout after dispatch.

Metrics: data-loss rate; duplicate effects; conflict visibility; sync recovery; low-end device task completion; data usage.

Hard gate: no duplicate payment/order/procurement side effect; unknown external outcome becomes Indeterminate and is reconciled before retry.

### FND-10 — portability and interoperability
Tasks: import/export business profile, customers, catalog, work, invoice/expense evidence and audit records; connect at least one POS/payment and one accounting provider in sandbox.

Metrics: field/record preservation; mapping loss; adapter effort; provider-change effort; ability to operate without vendor-specific hosting.

Hard gate: documented open export, source lineage retained, no accidental dual-writable ledger.

### FND-11 — workforce and capability progression
Tasks: match role requirements to training/credentials; record apprenticeship, supervised work and completion; verify credentials with issuer/currentness; connect to employer opportunities.

Metrics: qualification verification latency; apprenticeship retention/completion; placements; role-readiness time; employer rework.

Hard gate: attendance != qualification; qualification != competence for every task; credentials do not become general creditworthiness or social rank.

### FND-12 — business outcomes and programme impact
Track 6/12/24-month survival, revenue/profit bands where voluntarily available, repeat buyers, market diversification, supplier participation, payment days, sustained net FTE employment, earnings and productivity.

Design: predefine cohort, comparison strategy, eligibility and exposure; track attrition, selection, displacement, deadweight, leakage and external shocks; report uncertainty and negative outcomes.

Hard gate: no causal claim from simple before/after change or a programme output count.

## 4. Provisional targets versus claimed results

The following are proposed qualification targets, not results:
- zero false acceptance for critical authority, privacy, payment-state and duplicate-effect negative controls;
- 100% exact known-answer match for money arithmetic and frozen state-transition fixtures;
- 100% of consequential actions bound to explicit authority and evidence cut;
- zero unmarked missing data, silent exclusions or stale compliance rules used as current guidance;
- 100% export/import preservation for fields declared in interchange contract;
- 30-day two-person-business pilot with no untracked core transaction or required spreadsheet workaround;
- measurable reduction in setup/admin burden against a same-cohort baseline, with target set only after baseline time/cost is observed;
- measurable improvement in enterprise-support progression/outcomes against pre-registered comparison, not merely more applications or training attendance.

Performance targets (p95 latency, offline sync time, mobile data use, availability and support response) are set after workload, device and connectivity profiles are measured. Do not set arbitrary SLOs without a deployment model.

## 5. References — product capability and pricing snapshots

- CIPC / BizPortal: https://www.bizportal.gov.za/about_bizportal.aspx
- Yoco South Africa pricing and feature matrix: https://www.yoco.com/za/pricing/
- Xero South Africa plans: https://www.xero.com/za/pricing-plans/
- Xero South Africa price update effective 1 November 2026: https://www.xero.com/za/pricing-plans/update/
- Sage South Africa Accounting: https://www.sage.com/en-za/sage-business-cloud/accounting/pricing/
- Zoho Books South Africa plans: https://www.zoho.com/za/books/pricing/
- Frappe / ERPNext pricing and self-hosting: https://frappe.io/erpnext/pricing
- Odoo public pricing: https://www.odoo.com/pricing
- SEDFA TREP current programme page: https://www.sedfa.org.za/trep/

## 6. Differentiation hypothesis

Do not aim to beat Xero at accounting, Yoco at card acceptance, CIPC at registry authority or ERPNext at configurable ERP breadth. Aim to outperform on an end-to-end cross-organization journey:
- one portable business evidence record controlled by the business;
- useful tools before or after formal registration without misclassifying legal status;
- support programmes that target the next actual constraint and measure later outcomes;
- buyers discover capability without hidden reputation ranks;
- SMEs combine capacity through explicit contracts without merging ownership;
- external operations reconcile across providers without duplicating ledgers;
- every claim distinguishes verified, owner-attested, reported, forecast, unknown and expired.

That is a differentiated hypothesis to test. The target is not to beat Yoco at acquiring or Xero/Sage/Zoho at bookkeeping; it is to make the SME + programme + buyer + supplier journey demonstrably more continuous, portable and accountable. Until the full benchmark runs against matched alternatives and real pilot users, it is not a claim of superiority.
