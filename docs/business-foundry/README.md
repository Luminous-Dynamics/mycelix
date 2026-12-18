# Mycelix Business Foundry — product and programme boundary v0.1

**Status:** research / product specification; not a production implementation, jurisdictional legal opinion, or partner agreement.  
**Date:** 2026-12-18  
**Primary market profile:** South Africa, beginning with Johannesburg / Gauteng.

## 1. Naming and architectural boundaries

Use three distinct names for three different things:

- **Mycelix Business Fabric** — the non-authoritative coordination and evidence substrate. It composes independently authoritative Mycelix domains. It is not a new ERP, accounting ledger, legal registry, payment system, identity authority or policy engine.
- **Business Launchpad** — the owner-facing journey: discover an opportunity, validate assumptions, prepare a business, configure operations, find markets and grow.
- **Enterprise Development Workspace** — the programme-facing experience for JDA, SEDFA, AIDC, incubators, buyers and other support partners. It coordinates support plans and measures outcomes; it does not become a procurement authority or replace a development agency.

A shared Business Kernel is not proposed here. Existing Business architecture work establishes the core rule: Business orchestration coordinates domain authority; it does not manufacture domain authority. See open PRs #152, #566, #567 and #569.

## 2. Product thesis

A person or group should be able to move from an economic idea to a functioning business activity with less duplicated administration and better access to capabilities, customers, suppliers, skills, equipment, suitable support and markets.

Support both:
1. a business that is not yet formally registered; and
2. an existing registered enterprise with operations, staff, suppliers and contracts.

Formalisation is a guided pathway where appropriate—not a universal gate to basic operating tools, learning, referrals or every market. Legal status is recorded precisely and never inferred from a profile, credential or reputation.

## 3. Five paradigm shifts

### 3.1 From company records to a capability graph

Represent relationships among people, skills, equipment, stock, premises, suppliers, customers, agreements, work and delivery capacity. A small firm may have little capital but valuable capability; a group of firms may have enough combined capacity to fulfil a larger contract. Matching must be explainable and permissioned, not an opaque universal rank.

### 3.2 From one-time onboarding to progressive business readiness

Do not require every document and integration before a person receives useful help. Start with the minimum data required for the current task, identify what remains unknown, and add verified claims only when an institution or counterparty needs them. A sole trader, informal repairer, cooperative and registered manufacturer should not be forced through the same legal-entity wizard.

### 3.3 From generic advice to constraint resolution

Diagnose the next binding constraint—customer demand, costing, equipment, qualification, premises, permits, cash timing, supplier reliability, procurement access or working capital—and connect the business to a concrete provider, programme or buyer. A generated business plan is not evidence of demand or bankability.

### 3.4 From isolated SMEs to federated productive capacity

Allow independently owned firms to form a bounded delivery group: each party supplies a defined sub-obligation, quantity, skill, capacity reservation, quality condition and delivery proof. The firms do not have to merge. Finance and Supply Chain remain authorities for monetary and physical allocation; Business coordinates exact references and closure evidence.

### 3.5 From opaque trust scores to portable, purpose-bound evidence

Build a business-controlled evidence passport containing scoped claims: registration status from an authoritative source, a current qualification from its issuer, delivery evidence from a buyer, or a reconciliation from the relevant authority. Each disclosure states issuer, subject, scope, date, freshness, revocation and limitations. No universal reputation score may determine eligibility, credit, procurement or access to essential services.

## 4. Shared lifecycle

1. **Discover** — customer problem, target market, skills, locality and alternatives.
2. **Validate** — test demand, pricing, capacity, fixed/variable costs, cash timing, break-even and downside scenarios. Distinguish owner assumptions from quoted or observed evidence.
3. **Establish** — explain possible operating/legal forms; link to authoritative CIPC/BizPortal, SARS and municipal/sector processes; never select a legal form or file a statutory return without an explicit, reviewed workflow.
4. **Operate** — quotes, jobs/orders, customers, suppliers, stock where needed, work evidence, expenses, invoices and reconciliation using owning domains or external systems of record.
5. **Access markets** — buyers, suppliers, public/private opportunities, local procurement, export pathways and shared resources.
6. **Build capability** — credentials, training, apprenticeships, mentoring, equipment, premises and quality systems.
7. **Prepare for finance** — assemble consented evidence for a provider's application process; do not lend, underwrite or decide credit eligibility.
8. **Grow and federate** — improve productivity, add staff, reach new buyers, join a cooperative or bounded delivery group, and evaluate actual outcomes.

## 5. Composable business profiles

Initial profiles:
- solo / professional service;
- automotive workshop and repair;
- retail / food service;
- construction contractor / artisan;
- manufacturer / fabricator;
- agriculture / food producer;
- cooperative / shared enterprise;
- federated SME delivery group / consortium (coordination profile, not a new legal entity);
- digital / creative business.

Profiles turn on task templates, relevant fields, connector options and jurisdiction checklists. They do not own identity, payment, accounting, inventory, procurement award, tax or qualification truth. A profile must state which capabilities are implemented, mocked, external, unavailable or under qualification.

See fixtures/business-profiles-v0.1.json and schemas/business-profiles-v0.1.schema.json. The South African source pack is fixtures/za-business-jurisdiction-v0.1.json with schema schemas/za-business-jurisdiction-v0.1.schema.json. The federated SME / repair work-package composition profile is documented in FEDERATED_SME_WORK_PACKAGE_V0_1.md, with a synthetic-only case and schema at fixtures/federated-repair-work-package-v0.1.json and schemas/federated-repair-work-package-v0.1.schema.json. These are reference/contract artifacts, not runtime validators or live offers.

## 6. Initial programme participants

- **Entrepreneurs / operating businesses:** Launchpad and their own workspace.
- **JDA / municipal programmes:** case intake, diagnosis, support plan, referral, procurement-readiness progress and outcome measurement.
- **Alexandra Automotive Hub / AIDC:** workshop operations, equipment booking, business support and skills/market linkage, subject to partner agreement.
- **Buyers and suppliers:** capability discovery, requirements, offers, agreements and delivery evidence.
- **SEDFA, incubators and finance providers:** referrals and evidence packages with user consent.
- **Training providers / SETAs / employers:** skill and apprenticeship pathways, with qualification claims remaining issuer-controlled.

## 7. Non-goals and safety boundaries

- No replacement for CIPC, SARS, CSD, SEDFA, SETAs, municipal authorities, banks, payment providers, accountants, attorneys or auditors.
- No new Business-owned financial ledger, payment rail, tax engine, payroll engine, inventory authority or legal-entity registry.
- No automatic credit decisions, hiring decisions, tender awards, legal/tax filings or purchases in v0.1.
- No public exposure of private business records, member lists, bank statements, identity attributes or residential location.
- No use of MYCEL reputation, TEND or SAP as if it were a ZAR bank balance, legal tender, creditworthiness score or fiat settlement.
- No claim that Marketplace, Craft, Finance or the full Business workflow is production-ready merely because contracts, branches, prototypes or unit tests exist.

## 8. Current repository reality

Research against Mycelix main at commit a4a3b3c3a5fe207898e8299ae3810c28550fda33 found:

- Business institutional semantics and safety constitution exist on open PR branches (#152, #566); dependency-light Business core and coordination work is also on open PRs (#567, #569). They define boundaries; they do not establish an integrated Business product.
- A Business Launchpad prototype/RFC exists on branches feature/business-launchpad-prototype and rfc/business-launchpad-architecture. The RFC describes a deterministic economics calculator, 12-month owner-supplied cash scenario, CLI, static browser worksheet, fixtures and an actuals-versus-plan verifier. Its own status states there is no persistent business record system, payment/accounting adapter, integrated Mycelix/Symthaea workflow, or verified jurisdiction pack. The branch is substantially diverged from current main; do not merge it blindly.
- Marketplace is documented as research-grade/pre-alpha. Craft has a built UI but is not documented as deployed. Finance is not production-ready. Check each component's exact source and qualification receipts before integration claims.
- The current ZAR MoneyAmount profile is an open issue (#5808), not a capability to assume as implemented. Calculator ZAR labels/minor-unit arithmetic must remain separate from authoritative Mycelix Finance wire money until the ZAR profile is qualified.
- Directory Fabric (#6428) and proof-carrying reconciliation hypotheses (#5880) are related active work. Business Foundry should consume their qualified outcomes, not create duplicate directory, trust or reconciliation layers.

This is an additive product specification, not a new core or a claim of completed runtime work.

## 9. Delivery sequence

- **P0 — exact-head audit:** reconcile the old Launchpad branch against current main; review its calculator, schema, tests, licenses and current APIs; re-run exact-head checks before porting.
- **P1 — usable owner journey:** port the proven calculator and local worksheet into the current client architecture (prefer Rust/WASM core with Leptos UI after dependency review), add source-labelled assumptions, export, corrections and one service-business golden path.
- **P2 — South African handoffs:** versioned CIPC/BizPortal, SARS, CSD, SEDFA, employment, municipal and sector profiles; start as guided, source-linked handoffs, not automated filing.
- **P3 — field pilots:** Alexandra automotive business workflow and one JDA enterprise-development cohort; shadow/read-only data integrations first.
- **P4 — market network:** supplier discovery, shared capacity and bounded multi-firm fulfilment with independent authority/settlement owners.
- **P5 — expansion:** add profiles and other provinces/countries through separately reviewed jurisdiction packs.

## 10. Required exit criterion

A two-person service business must be able to use the current product for 30 days to create quotes, record accepted jobs, capture expenses, record payment evidence, see cash-flow scenarios, export its complete records, and reconstruct each material event—without a spreadsheet being required for the core workflow. This is a product and evidence-completeness test, not proof of profitability, legal compliance or production safety.
