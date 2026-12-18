# Enterprise support and field pilot design v0.1

## 1. Product surfaces

A single Business Fabric composes three role-specific experiences:

- **Business Launchpad / owner workspace:** profile, ideas, unit economics, launch prerequisites, daily work, quotes, orders, suppliers, expenses, evidence, exports and growth opportunities.
- **Enterprise-development workspace:** intake, consent, diagnostic assessment, development plan, referrals, milestone tracking, procurement readiness and outcome evaluation for JDA, SEDFA, AIDC, incubators or other approved partners.
- **Buyer / supplier workspace:** capability discovery, buyer requirements, offers, procurement documents, agreements, fulfilment and evidence exchange.

The same enterprise may be referenced across experiences, but each actor sees only the minimum fields authorized for its purpose. A programme case record is not the business's operating ledger; a buyer's procurement file is not a public reputation profile.

## 2. Business lifecycle and profiles

All profiles share a lightweight core: business/activity descriptor, responsible people, operating geography, offers, customers, suppliers, agreements, work/orders, operating evidence, expenses/obligations, credentials and export.

Composable profiles:
- solo / professional service;
- automotive repair / workshop;
- retail / food service;
- construction contractor / artisan;
- manufacturer / fabricator;
- agriculture / food producer;
- cooperative / shared enterprise;
- digital / creative business.

A profile turns on task templates, fields, connector options and jurisdiction checklists. It does not create identity, payment, accounting, inventory, procurement award, tax or qualification truth.

## 3. Entrepreneur and business journeys

### A. Start from an idea or existing informal activity

Collect customer/problem hypothesis, target market, skills/resources, location/service area, operating unit, price/cost assumptions, customer acquisition hypothesis and regulatory/safety uncertainties.

Produce:
- transparent contribution/break-even worksheet;
- cash timing scenario and reserve warnings;
- competitor/customer discovery tasks;
- assumptions and evidence gaps;
- next actions linked to a source or provider.

Never declare the idea viable from owner-entered assumptions alone. Label it a scenario and encourage a low-cost market test before significant debt or fixed commitments.

### B. Prepare and start

Create a private business/activity profile; explain when it may be appropriate to remain an individual activity, explore a cooperative or seek advice on formal legal structures; issue a staged checklist of authoritative steps; hand off to CIPC/BizPortal, SARS, CSD or municipality as applicable; record official acknowledgements and current status only after evidence is received; prepare a starter operating workflow and exportable records.

### C. Operate day-to-day

Manage quotes, accepted jobs/orders, customer/supplier references, work and stock evidence, expenses, invoices and payment evidence. Generate a daily close/cash view tied to actual imported source records. Export all data and correction history.

Use a local, low-bandwidth experience with clear offline state. Offline drafts may be created, but payments, procurement and other consequential actions must be revalidated against current authority and provider state before dispatch. An unknown network outcome must be reconciled before retry.

### D. Find customers, suppliers and support

Support direct referrals with consent, supplier discovery, CSD readiness and current SEDFA/JDA/AIDC/SETAs/incubator routes. Track each process distinctly: prepared, submitted, acknowledged, decision pending, approved/declined, contracted, disbursed/completed. Show when programme windows or rules may have changed.

### E. Build capabilities and workforce

Identify role/skill requirements; suggest training and apprenticeship routes; reference issuer-controlled credentials and expiry/revocation; record work history with participant consent. Separate course attendance, qualification, competence assessment and job placement. Credentials must not become general creditworthiness or social rank.

### F. Prepare for finance

Assemble a consented evidence bundle: operating history, revenue/expense records, order book, contracts, cash-flow plan vs actuals, equipment quotes/use case, registration/tax/CSD evidence where relevant, completed work and owner declarations. The lender/funder owns eligibility, underwriting and approval. Mycelix must not imply that an evidence passport is a credit score or guarantee.

## 4. JDA enterprise-development workflow

JDA already has its own economic-node, infrastructure and economic-empowerment roles. Business Foundry complements programme administration and evaluation; it must not become a parallel agency or procurement authority.

Caseworker journey:
1. referral/intake with consent and clear purpose;
2. baseline snapshot: business stage, sector, locality, employment, capability, constraints and current programmes;
3. diagnostic: identify binding constraints and evidence gaps;
4. agreed development plan: action, owner, provider, target date, evidence and review point;
5. referrals to training, certification, equipment, incubation, SEDFA, buyers or relevant institutions;
6. progress tracking and exception/escalation;
7. procurement readiness and buyer introductions where authorized;
8. contract/delivery evidence if the business wins work;
9. follow-up at 6, 12 and 24 months.

Businesses can decline referrals or restrict disclosure. Caseworkers may not silently share financial statements or personal attributes with buyers. Eligibility and grant/contract decisions remain with authorized institutions.

## 5. Alexandra Automotive Hub pilot

### Public baseline

The City/JDA reported that Alexandra Automotive Hub was launched on 22 October 2026 and described on the City's website on 23 November 2026. The facility includes 17 workshop units with mezzanine storage and shared specialist facilities: spray booth, preparation deck and wash bay. An operator agreement was signed with the Automotive Industry Development Centre (AIDC), which is expected to support operations and skills development. The City reported more than R10 million in seed equipment investment.

These facts describe facility configuration and announced arrangements—not proof of actual utilization, enterprise growth, employment or causal impact.

Sources:
- https://www.joburg.org.za/newsroom/joburg-boosts-township-economy-with-launch-of-alex-automotive-hub/
- https://www.jda.org.za/alexandra-automotive-hub-officially-launched-to-unlock-township-economic-opportunities/

### Proposed product slice

- mechanic/automotive entrepreneur onboarding;
- workshop and shared-equipment availability;
- booking, maintenance and safety checks for shared equipment;
- customer/vehicle intake and consent;
- diagnostic result and quotation;
- explicit customer authorization for material work;
- job card, assigned technician, time and parts consumed;
- inspection/rework record and delivery confirmation;
- invoice/payment evidence and reconciliation;
- skill/qualification and apprentice pathway references;
- supplier discovery and parts procurement;
- hub/operator dashboard for capacity, maintenance, service quality and support needs.

Reuse Marketplace/Commerce transaction semantics where lifecycle fits. Do not create a second generic payment or order engine. Introduce a service-job state machine only for documented differences not modelled by existing domains.

### Pilot governance

Obtain written agreement from the authorized facility operator and relevant City/JDA/AIDC stakeholders. Agree purpose, data roles, privacy and retention before collection. Establish whether the hub uses the system as an operations tool, evaluation instrument or both. Preserve non-digital and assisted access. Do not make facility access depend on an opaque score. Establish evaluator independence and pre-register outcome measures.

### Baseline and outcomes

Measure:
- active workshop businesses and participating workers;
- usable capacity, bookings, utilization and equipment downtime;
- jobs quoted, accepted, completed and cancelled;
- cycle time, first-time completion, rework and complaints;
- parts availability, stockouts and supplier lead times;
- revenue bands, repeat buyers and customer concentration where consented;
- skills training, recognized accreditation and apprenticeships completed;
- sustained net FTE jobs, distinguishing new jobs, retained jobs, apprenticeships and temporary opportunities;
- local supplier purchases and payment times;
- business survival and activity at 6/12/24 months.

Do not call every workshop booking a job created. Do not attribute all growth to the facility. Use baseline cohort data and, where feasible, eligible comparison businesses or phased access; document selection effects, wider market conditions and other support.

## 6. Broader JDA / SEDFA enterprise programme

A cross-program case model should allow multiple support providers per enterprise, multiple simultaneous constraints, referral/service history, development-plan milestones, approved/declined funding decisions from the funder, supplier and buyer relationships, support cost/intensity, outcomes over time, and an explicit evaluation design.

Metrics:
- time from intake to first useful support;
- action completion;
- time to qualification/equipment/buyer access;
- enterprise survival at 6/12/24 months;
- repeat purchase orders/contracts;
- revenue/turnover bands and gross margin where lawfully available;
- payment days and receivable age;
- sustained net FTE employment, earnings and retention;
- participation across target groups only where lawful, consented and adequately protected;
- public cost per additional sustained job or additional surviving enterprise, with uncertainty and attribution caveats.

Applications, training attendance, grant amounts and procurement spend are programme outputs, not proof of better business outcomes.

## 7. Product acceptance for first field slice

A participating automotive microbusiness must be able to create a private profile without forcing formal registration first; record one customer/vehicle/job, quote and customer acceptance; book shared equipment; record parts/labour; record work and inspection; issue/export an invoice or hand it to an external accounting tool; record payment evidence without falsely marking unsettled payments reconciled; export records and see access history.

The operator sees aggregated capacity/equipment status without unrelated business financials. A JDA/AIDC caseworker sees only records shared for the support purpose.

The first pilot succeeds if workflows are usable, source records reconcile, privacy/authority gates hold, and evaluation yields trustworthy baseline data. Revenue/job improvement is a later outcome claim, not a v0.1 software acceptance criterion.
