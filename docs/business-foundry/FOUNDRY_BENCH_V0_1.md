# FOUNDRY-Bench v0.1 — business creation and enterprise capability benchmark

**Status:** proposed benchmark contract; no benchmark results claimed.  
**Purpose:** compare Mycelix Business Launchpad / Foundry with real alternatives and establish where it is better, equal, weaker or untested.

## 1. Competitive landscape

| Existing option | Established strength to respect | Foundry should reuse / test | What Foundry must not claim |
|---|---|---|---|
| CIPC BizPortal | Official paperless company-registration and related-service route, including tax, UIF, Compensation Fund, B-BBEE, domain and bank-account pathways described by CIPC | Guided readiness, source-linked steps, document preparation and handoff; verify status from CIPC evidence | Faster or more authoritative registration than CIPC without a measured, permitted integration |
| Yoco | South African POS/payments with product/order management, appointments, sales/stock/staff reporting; current Core plan R0/month per location and Pro shown at R499/month per location; fees vary by payment method and volume | Adapter-first POS/payment integration, operations and reconciled transaction evidence | Replacing card acquiring, hardware, fraud controls or payout rails in v0.1 |
| Xero ZA | Accounting, invoices/quotes, bills, bank reconciliation, cash-flow forecasts, reports and a local integration ecosystem including Yoco, PayFast and SimplePay | Import/export and accounting interoperability; compare actual month-end workflow and total admin time | Claiming better bookkeeping/tax/accounting than Xero without accountant-reviewed matched tasks |
| Sage Accounting | South African bookkeeping, invoicing, bank, VAT and payroll products; current listed Start/Standard examples are R270/R490 monthly incl. VAT, with add-ons separately priced | Evaluate bookkeeping/payroll/records integration, handoff and data portability | Rebuilding the complete general ledger, payroll or tax filing engine prematurely |
| Zoho Books | Free and paid accounting options, transaction/bookkeeping features and higher tiers with inventory/purchasing | Integration candidate for firms who already use it; evaluate API, export, localization and total cost | Claiming an easier/cheaper full accounting bundle without matched tests and current price verification |
| ERPNext / Odoo | Broad ERP application suites spanning accounting, inventory, purchasing, orders, POS/manufacturing and related workflows | Run a disposable adapter spike before building replacement POS, inventory or ERP functions | Dismissing mature ERP features or claiming equivalent breadth from a thin prototype |
| SEDFA | Financial and non-financial enterprise development: training, coaching, incubation, market access, supplier development, export readiness and targeted programmes | Route entrepreneurs to current support; track referral and outcome evidence with consent | Replacing programme eligibility, funding decisions, training accreditation or agency delivery |
| JDA / AIDC | Existing Johannesburg economic-node, SMME/enterprise and automotive-hub delivery roles | Provide evidence integration and independent outcome measurement where invited | Becoming a parallel project-development agency, facility operator or procurement authority |

Source pages and live prices are snapshots as of 2026-12-18, often promotional and subject to change; they are not total-cost-of-ownership comparisons.

## 2. Fair SOTA comparison protocol

A benchmark run must freeze product version, provider plan, market/location, configuration, data set and test date. Use the same business scenario/task definitions across systems. Include setup/onboarding burden, required third-party services, human intervention, accountant/consultant time, export quality and exit/migration capability. Record failures, exceptions, unsupported tasks and manual workarounds. Compare per-capability claims, not one overall "best business platform" score.

Foundry should establish parity on basic tasks incumbents already solve well (quote, order/job, invoice export, transaction import, stock where applicable, bank-reconciliation handoff). Differentiation should be measured in cross-organizational continuity, evidence portability, support-programme follow-through and federated supplier capacity.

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

### FND-04 — automotive workshop operations
Tasks: customer/vehicle intake; diagnostics; approval; job card; equipment booking; parts reservation/consumption; inspection; rework; delivery; invoice/payment evidence.

Metrics: cycle time, first-time completion, equipment utilization, booking conflicts, downtime, stockouts, parts lead time, rework and record completeness.

Hard gates: no duplicate capacity booking, no use of revoked/expired credential as current, no completion without required work/inspection evidence.

### FND-05 — enterprise development programme
Tasks: intake; baseline; diagnostic; agreed plan; referrals; milestone evidence; follow-up; outcomes at 6/12/24 months.

Metrics: cost/time per case; referral-to-service completion; support duplication; milestone coverage; enterprise survival, repeat contracts and sustained net FTE jobs.

Hard gates: applications, attendance, procurement spend and grants are outputs—not automatically successful outcomes. No sensitive data shared beyond consented purpose.

### FND-06 — supplier and procurement readiness
Tasks: business profile; CSD readiness; category/commodity mapping; capability evidence; buyer requirement; opportunity discovery; bid bundle; delivery and payment evidence.

Metrics: time to submission readiness; missing-document rate; relevant opportunity coverage; supplier search time; payment days; buyer/supplier dispute rate.

Hard gates: CSD registration is not proof of tender eligibility; matching is not an award; no opaque ranking or unreviewed qualification.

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
- Yoco South Africa pricing: https://www.yoco.com/za/pricing/
- Xero South Africa pricing: https://www.xero.com/za/pricing-plans/
- Sage South Africa accounting pricing: https://www.sage.com/en-za/sage-business-cloud/accounting/pricing/
- Zoho Books South Africa pricing: https://www.zoho.com/za/books/pricing/
- ERPNext Point of Sale: https://docs.frappe.io/erpnext/point-of-sale
- ERPNext inventory accounting: https://docs.frappe.io/erpnext/accounting-of-inventory-stock
- SEDFA Business Development: https://www.sedfa.org.za/business-development/

## 6. Differentiation hypothesis

Do not aim to beat Xero at accounting, Yoco at card acceptance, CIPC at registry authority or ERPNext at configurable ERP breadth. Aim to outperform on an end-to-end cross-organization journey:
- one portable business evidence record controlled by the business;
- useful tools before or after formal registration without misclassifying legal status;
- support programmes that target the next actual constraint and measure later outcomes;
- buyers discover capability without hidden reputation ranks;
- SMEs combine capacity through explicit contracts without merging ownership;
- external operations reconcile across providers without duplicating ledgers;
- every claim distinguishes verified, owner-attested, reported, forecast, unknown and expired.

That is a differentiated hypothesis to test. Until the full benchmark runs against matched alternatives and real pilot users, it is not a claim of superiority.
