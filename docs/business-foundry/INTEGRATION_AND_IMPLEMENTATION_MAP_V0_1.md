# Business Foundry — integration and implementation map v0.1

## 1. Existing work to reuse

| Existing work | Evidence from current repository / open work | Foundry use | Boundary / next verification |
|---|---|---|---|
| Business institutional semantics | PR #152 adds Business constitution, authority matrix, golden paths, state machines and composition rules | Normative coordination semantics for service sale, procurement, compensation, refunds/disputes and month-end | PR remains open; continue its lineage. Do not create another kernel or workflow language. |
| Business safety constitution | PR #566 defines invariants, Decision Capsules, Action Contracts, Prepared Actions and observation/policy/authority frontiers | Controls for owner, support-agency and AI workflows | Architecture only; not runtime qualification. |
| Business core / coordination | PR #567 and #569 introduce dependency-light contracts and exact authorization/evidence composition | Cross-domain coordination and fail-closed effects | Do not duplicate; require exact-head tests and current domain adapters. |
| Business Launchpad prototype / RFC | Branches feature/business-launchpad-prototype and rfc/business-launchpad-architecture; docs include Phase 0 audit, acceptance, economics calculator, 12-month cash scenario, CLI, static browser worksheet, fixtures and actuals-versus-plan verifier | Starting UI/calculator material for owner onboarding | Branch is old and diverged from current main; inspect and port selectively. RFC states there is no persistent business record system, payment/accounting adapter, integrated Mycelix/Symthaea workflow or verified jurisdiction pack. |
| Marketplace / Commerce | mycelix-marketplace README identifies research-grade/pre-alpha listing, purchase, fulfilment, cancellation, dispute and settlement-projection architecture | Reuse exact lifecycle where a business profile needs it | Not a production POS or bank-settlement system; preserve explicit settlement/live-runtime gates. |
| Craft Capability Commons / project formation | #6715 defines the productive-community operating model; PR #6733 adds a need-first project-formation reference core with project/work packages, requirement-level capability dispositions and consent; #6693 owns matched Craft benchmarks | Turn JDA/SME support needs into typed project/work packages and explainable team-coverage views; missing evidence becomes a development/review path rather than an invisible rejection | Craft owns project formation, requirement semantics and any future team-formation algorithm. PR #6733 is open; its latest digest-bound increment still requires exact-head qualification. Do not copy its types/algorithm into Foundry. |
| Craft opportunity matching / Work Evidence | #6694 records current matcher defects and required redesign; #6910 audits missingness/explainability/user control; #6674 owns work-history, guild-authority and apprenticeship integration; #7033 proposes WIL offer/commitment/agreement semantics | Present consented skill/evidence references to buyers and development programmes; support qualification gaps, work-sample and apprenticeship pathways | Do not use the current opaque score as competence or employability probability. Unknown evidence must not be silently treated as NotMet. Do not create parallel credential, assessor, work-evidence or apprenticeship agreement authorities. |
| Manufacturing process and resource offers | #6531 / draft PR #6532 defines migration-safe typed process/capability references; #6533 / draft PR #6541 defines provider/resource/site offers, declared capacity, calendar pointers and evidence classes | Allow automotive/workshop/manufacturing profiles to discover exact service/resource offers and present their evidence state to project formation | A published offer is not an authenticated provider, resolved owner reference, qualified capability, current calendar, bookable capacity, reservation, execution or accepted output. Reservation and physical state remain with owners. |
| Craft / Praxis learning | Praxis owns curriculum/learning material; Craft work evidence and credentials are separate issuer/assessor-owned claims | Refer SMEs and workers to training, supervised practice, assessment and apprenticeship | Learning completion is not qualification; qualification is not proof of competence for every job. UI and source maturity must be checked before live claims. |
| Finance | Finance includes payment/treasury/community economic mechanisms; issue #5808 is open for distinct, source-pinned ZAR minor-unit profile | Reconcile accepted financial evidence and later connect appropriate ZAR transactions | Finance is not documented production-ready. Do not equate SAP/TEND/MYCEL to ZAR. |
| Reconciliation | Issue #5880 defines proof-carrying reconciliation hypotheses with alternatives, exact source snapshots, conservation and ambiguity | Payment/statement/provider reconciliation without false certainty | Compose if qualified; do not implement a second matcher or accept probabilistic scores as final ledger state. |
| Directory / authority | Issue #6428 defines Directory Fabric by composing Identity, Governance, Pulse and workload identity | Organization, member, role and access contexts | Business must not create a second DID registry, credential system or policy authority. |
| Supplier procurement | Business PRs #240, #249 and #255 and the six golden paths in #152 contain procurement and closure semantics | Supplier opportunities and programme milestones | Reuse exact domain contracts; no tender-award authority in Business Foundry. |
| Luminous Platform / PLM | Existing PLM/digital-thread direction from candidate through engineering/manufacturing/as-built records described in prior work | Manufacturer/fabricator profiles; Alexandra equipment lifecycle | Confirm current repo paths and integration surfaces before implementation; do not move product lifecycle truth into Business. |
| Symthaea | Experimental cognitive architecture may observe, estimate, forecast, explain and recommend | Optional decision support for market research, scenario comparison and bottleneck identification | Inference is not observation, authority or financial/legal advice. Compare forecasts against deterministic baselines and abstain if evidence is insufficient. |
| Sol-Atlas | Spatial intelligence / Earth Observability research | Premises, service areas, suppliers, buyers, transport/industrial nodes and accessibility | Need authoritative licensed datasets, current boundaries and positional uncertainty; no unverified ward-level business claims. |
| Symtropy | Physical/engineering modelling and qualification research | Workshop capacity, manufacturing, energy, water, equipment and process feasibility | Simulation is not field measurement; validate physical inputs and retain professional engineering review where required. |

## 2. External institutions and non-duplication

- **CIPC/BizPortal:** official registration and related services. Foundry guides and imports evidence; CIPC remains the authority.
- **SARS:** tax registration, classification, filing and determinations. Foundry shows source-linked workflows and records; SARS remains the authority.
- **CSD:** public-sector supplier database. Foundry helps prepare and track readiness; CSD owns registration.
- **SEDFA:** financial/non-financial support. Foundry routes, records consented referrals and evaluates follow-through; SEDFA owns programme decisions and disbursement.
- **JDA / City:** economic-node and enterprise-development functions. Foundry provides evidence integration and impact measurement where invited; JDA/City retains public authority and procurement decisions.
- **AIDC / Alexandra Hub operator:** automotive facility operations and skills support. Foundry may provide workflow and measurement if invited; operator owns facility procedures, safety and service decisions.
- **Banks / PSPs / POS providers:** hold accounts, accept payments, issue provider records and settle funds. Foundry receives scoped evidence and reconciles through Finance/approved integrations.
- **Accountants / attorneys / auditors / SETAs / professional bodies:** retain professional and issuing authority; Foundry does not replace them.

## 3. Work packages and dependencies

### WP0 — exact-head audit

- compare Launchpad RFC/prototype against current main;
- review Business PRs #152/#566/#567/#569 and dependency lineage;
- map Commerce, Marketplace, Finance, Supply Chain, Craft/Praxis and Directory APIs;
- inspect every profile, calculator rule and test for assumptions and legal claims;
- review AGPL/licensing for each directory and submodule;
- publish exact source tree, maturity and integration map.

Exit: all current state claims point to exact commits/files/tests; no stale prototype claim is promoted.

### WP1 — owner journey

- port deterministic calculator without changing semantics before differential tests;
- prefer a pure Rust calculation core with Rust/WASM and Leptos UI after dependency review; if JS core is retained temporarily, freeze language-neutral golden vectors and make JS a replaceable adapter;
- add source-labelled assumptions and omissions;
- implement local import/export and corrections;
- implement one simple service-business journey and evaluate a 30-day two-person operation.

Exit: FND-02/FND-03 tests pass at exact head. No payment/tax/registration authority claimed.

### WP2 — South Africa source pack

- publish the ZA profile with effective date, source digest and review status;
- build guided CIPC/BizPortal and SARS/CSD links and evidence intake;
- add municipal/sector prerequisites only after authoritative review;
- verify source-update and expiry tests before displaying current-status badges.

Exit: FND-01 jurisdiction negative controls pass; South African professional reviewers sign off before regulated/filing automation is considered.

### WP3 — field pilots

- **First operational vertical:** service/repair (simple quote/job/expense/invoice/export).
- **First sector partnership candidate:** Alexandra Automotive Hub.
- **First institutional partner candidate:** JDA enterprise development.
- Keep pilot data/authority separate; connect only shared, qualified semantics.

Exit: partner data agreements, operational safety and privacy approval, baseline and evaluation protocol; no impact claim from synthetic fixtures.

### WP4 — interoperability and network

- disposable sandbox adapter assessment for ERPNext/Odoo or an established local accounting/POS provider;
- evaluate Yoco, Xero, Sage and Zoho on documented APIs and partner permission;
- compose Marketplace and Supply Chain only after exact transaction/state contract checks;
- test export, migration and provider substitution before lock-in or central hosted mode.

Exit: exact source/evidence map, golden-vector/idempotency tests, full export round-trip for supported schemas.

### WP5 — capability and supplier network

The Foundry-side composition profile is specified in [FEDERATED_SME_WORK_PACKAGE_V0_1.md](FEDERATED_SME_WORK_PACKAGE_V0_1.md), with a synthetic-only Alexandra-style case in `fixtures/federated-repair-work-package-v0.1.json` and a strict schema under `schemas/`. Implementation tracking is [#7069 — BUS-FND-COMPOSE-001](https://github.com/Luminous-Dynamics/mycelix/issues/7069).

- compose #6715 / #6733 need-first project formation; use Craft requirement-level dispositions rather than importing or rebuilding its project/team algorithm;
- consume #6694 / #6910 evidence-grounded matching and missingness/explanation work; suppress any unqualified universal match percentage and preserve a non-ranked discovery route;
- consume typed Manufacturing process/capability/resource-offer refs from #6531 / #6533; never infer bookable capacity from a provider-declared offer or a static calendar pointer;
- for a multi-SME work package, record each participant's exact sub-obligation, required capability evidence, site/resource references, acceptance evidence, consent and agreement references; use existing owner-native reservation, authorization, Finance allocation and settlement interfaces;
- keep Symthaea recommendations advisory; human/organization approval and exact owner receipts gate consequential commitments;
- benchmark as a composition workflow against job-board skill overlap, manual coordinator selection, greedy team cover and exact MILP/CP-SAT where equivalent constraints can be expressed; consume Craft's #6693 benchmark corpus rather than creating another matcher benchmark;
- build programme outcomes using a pre-registered evaluation design and consent.

Exit: at least one synthetic Alexandra-style repair work package is composed from need -> requirement coverage -> evidence/development path -> declared resource offers -> owner-approved reservations -> assigned sub-obligations -> acceptance evidence, with every unknown and unverified state preserved. Exact-head tests reject stale/unknown capability, offer-as-reservation, resource double allocation, no-consent membership and award/settlement promotion. No hidden reputation/credit score.

## 4. Paradigm-shift hypotheses to test

1. **Economic protocol, not software silo:** different POS, accounting and bank systems can share portable evidence.
2. **Capability graph, not company record:** connect actual equipment, skills, stock, capacity and buyer demand.
3. **Federated capacity, not forced consolidation:** SMEs jointly fulfil larger contracts with exact obligations and settlement ownership.
4. **Staged readiness, not formalization as gate:** support informal operators without pretending they are registered.
5. **Longitudinal outcomes, not grant counts:** evaluate additional capability, repeat business, productivity and sustained jobs.
6. **Accountable evidence, not AI authority:** Symthaea proposes; source owners and authorized humans decide; effects are reconciled.
7. **Portability, not lock-in:** business can export and migrate records and identity/credential references.

## 5. Hard architecture invariants

- Business is non-authoritative; owning domain provides source truth.
- Identity reference != legal registration.
- Credential != competence for every task.
- Listing != buyer acceptance; quote != order/contract; order acceptance != fulfilment.
- Invoice != payment; provider payment observation != reconciled settlement.
- Supplier match != procurement award.
- Business plan != demand validation; forecast != actual.
- Support referral != support delivered; support delivered != additional business outcome.
- Finance readiness != lending decision.
- Model confidence != authority; reputation != eligibility.
- Co-operative membership != universal shared control.
- Stale or unknown permission fails closed when freshness is required.
- Missing, conflicting or stale evidence remains unknown; it is not silently treated as zero, success or completion.
