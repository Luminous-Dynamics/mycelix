# ERCC Pluralistic Public-Benefit Assurance Profile (ERCC-PBA-001)

**Status:** Proposed research profile; not a production rule set, certification, legal opinion, or evidence of field performance.  
**Version:** 0.1.0  
**Date:** 2026-12-16  
**Integration anchor:** [DEAP-DOMAIN-001 / Mycelix issue #6942](https://github.com/Luminous-Dynamics/mycelix/issues/6942)  
**Related assurance work:** [adversarial evidence mutations #6775](https://github.com/Luminous-Dynamics/mycelix/issues/6775), [subgroup reach/equity #5705](https://github.com/Luminous-Dynamics/mycelix/issues/5705), [impact measurement framework](../civilizational-os/impact/IMPACT_MEASUREMENT_FRAMEWORK.md).

## 1. Purpose and boundary

ERCC-PBA-001 is a domain profile for programmes, communities, and legal entities associated with Evolving Resonant Co-Creationism (ERCC), especially public-benefit work such as food access, education, ecological stewardship, and community-led provisioning.

It translates ERCC's declared commitments—truth, dignity, flourishing, sovereignty, freedom of conscience, reciprocity, and stewardship—into scoped, testable assurance questions.

It is **not**:
- a new identity, evidence, provenance, authority, audit-log, or temporal database;
- a universal score of people, communities, religions, or organizations;
- a legal classification of ERCC as a religion or a determination of tax/PBO eligibility;
- a certification, regulatory approval, or substitute for fiduciary duties;
- an automated eligibility, sanction, fraud, spiritual-status, or benefit-denial engine;
- proof of social impact merely because a policy or schema exists.

The profile should be implemented as typed, queryable projections over existing Mycelix owner records and decision-basis capsules, following #6942. It must not copy raw personal records into a second ledger or silently widen the assurance claims made by upstream owners.

## 2. Design thesis

**A public-benefit institution is trustworthy only when its rights floor, authority boundaries, evidence basis, remedies, and actual outcomes remain inspectable under adversarial conditions.**

The design is deliberately non-compensatory. Strong service outputs, donations, growth, or aggregate impact cannot offset coercion, discriminatory exclusion, retaliation, safeguarding failures, misuse of personal data, or unauthorized use of funds.

There is no single ERCC virtue, trust, consciousness, or impact score.

## 3. Normative requirements

### 3.1 Freedom of conscience and an unconditional service firewall

For any programme declared as public-benefit assistance:

1. Eligibility and service quality must not depend on religious/philosophical affiliation, belief, worship, conversion, dues, donation, publicity, political support, or agreement with ERCC.
2. No recipient may be required to attend spiritual activity, disclose beliefs, endorse the tradition, volunteer, or publish a testimonial to receive assistance.
3. Spiritual/community activity and delivery of essential assistance must have separate participation paths and records.
4. A refusal to participate in spiritual activity, provide publicity, or share non-essential information must not reduce service access.
5. Any lawful eligibility rule must be explicit, objective, necessary, proportionate, reviewable, and applied consistently. The profile does not authorize bypassing applicable law or safety obligations.

**Evidence needed:** approved eligibility policy and version; service episode scope; sampled recipient journey; complaints/appeals; independent checks for conditionality; lawful, minimized subgroup evidence where justified.

### 3.2 Dignity, safety, and remedy

- Maintain accessible, safe complaint routes independent of the person complained about.
- Prohibit retaliation and provide protective measures, review, remedy, and escalation.
- Use risk-based safeguarding for children and adults at risk; define referral duties and mandatory reporting where applicable.
- Offer offline and accessible service/complaint routes; digital identity or smartphone ownership must not become a universal prerequisite.
- Record incidents with restricted access and privacy-preserving identifiers; do not place identifiable beneficiary, belief, health, or complaint data on an immutable public ledger.
- Distinguish allegation, substantiated finding, unresolved case, and corrective action. An automated rule may flag a case; it must not adjudicate guilt.

### 3.3 Community authority must be real and scoped

The profile distinguishes five participation modes:

| Mode | Meaning | What can be claimed |
|---|---|---|
| Inform | Information is provided | Notice, not participation |
| Consult | Input is invited | Voice, not decision power |
| Co-design | Community members jointly shape options | Shared design within stated scope |
| Delegated | A defined authority is delegated | Decision authority only inside the written mandate |
| Binding | A specified decision is binding on the organization | Binding power only for the enumerated subject and subject to law |

Every community mandate must specify:
- who is represented and how selection, rotation, inclusion, and conflicts are handled;
- the exact decisions within scope and the decisions reserved to the board or another legally responsible office;
- whether any discretionary budget is delegated, its amount/period/use restrictions, and who controls disbursement;
- quorum, dissent, accessibility, notice, and conflict-of-interest procedures;
- the reasons, notice, appeal, review, and remedy required for any override;
- duration, review date, and exit/transfer process.

A community panel is not presumed to control a budget merely because it is consulted or co-designs services. A delegated budget is a separate, explicit control. Conversely, non-delegation must not be represented as community budget sovereignty.

Legal directors and fiduciaries retain duties that applicable law places on them. They may not contract away statutory responsibilities by describing a DAO, panel, or AI system as the decision-maker.

### 3.4 Anti-capture and anti-ranking protections

For decisions about essential services, participant rights, complaints, membership dignity, or access to public-benefit resources, ERCC-PBA-001 prohibits weighting a person's rights or eligibility by:
- wealth, donation, token stake, or financial contribution;
- claimed consciousness, Phi, spiritual attainment, religious orthodoxy, or metaphysical status;
- moral/reputation scores, sentiment, popularity, network centrality, or inferred psychological traits;
- credentials or technical expertise unrelated to the specific decision.

Domain expertise may inform technical advice, but it does not confer superior human worth or an unrestricted right to govern others. Expertise, lived experience, affected-party authority, and fiduciary responsibility must be separately represented.

This is a profile-specific constraint; it does not purport to rewrite every Mycelix governance domain.

### 3.5 Data protection and epistemic restraint

- Minimize data at collection; define purpose, retention, access, correction, deletion, and incident processes.
- Do not infer a person's spirituality, mental state, virtue, safety, or wellbeing from communication sentiment, gratitude, positivity ratios, social graph position, participation frequency, or other behavioural proxies.
- Do not collect sensitive belief or health information merely to make the dashboard look more complete.
- Use aggregate subgroup measurement only where there is a lawful purpose, adequate safeguards, appropriate group-size protection, and no unreasonable re-identification risk.
- Public transparency must not become public exposure of recipients, complainants, staff, or vulnerable groups.
- A privacy-preserving aggregate is not automatically anonymous, representative, or methodologically valid.

### 3.6 Financial stewardship

- Bind each restricted fund to its grant/donor terms, permitted purpose, time period, approved budget, and accountable owner.
- Separate restricted and unrestricted resources in records and reporting.
- Disclose conflicts of interest, related-party transactions, compensation, procurement decisions, and material donor conditions.
- Donors do not gain governance control, access to recipient identities, influence over complaint outcomes, or power to condition aid on belief or publicity.
- On dissolution, asset disposition must follow the legal entity's governing law and tax approvals. A public-benefit entity must not distribute residual assets to founders or members where law or its approved founding instrument prohibits that distribution.

### 3.7 Environmental and intergenerational stewardship

Programme accounts should report material environmental effects and burdens, including waste, transport, packaging, resource use, and displacement where relevant. Do not claim ecological benefit solely from a simulation, modelled scenario, or unverified supplier assertion.

## 4. Claim and evidence contract

Every material assurance claim must have a typed envelope. The profile reuses #6942's claim/evidence and decision-basis model; field names below are semantic requirements, not a competing canonical schema.

Required semantics:
- claim class: descriptive, associational, causal, predictive, normative, or operational;
- subject and exact scope: population, geography, service, programme version, time window, and decision episode;
- metric definition: numerator, denominator, unit, data source/version, sampling frame, cutoff, and missingness;
- comparator/counterfactual assumptions when causal impact is claimed;
- upstream owner receipt IDs and schema/profile versions;
- common-cause/dependency lineage and conflicts;
- authority, purpose, lawful data-use basis, consent where required, and appeal route;
- uncertainty, limitations, dissent, negative effects, spillovers, displacement, and known unknowns.

A before/after change is not automatically causal. A contribution narrative is not exclusive attribution. A plan to deliver food is not proof of delivery; delivery is not proof of consumption or improved food security. Simulated performance is not field performance. Distinct identifiers do not establish independent sources.

Missing, stale, contradictory, out-of-scope, or unauthenticated evidence must remain Unknown/Indeterminate under the canonical owner semantics. Never impute a pass from silence.

## 5. Integration map: reuse owners, do not duplicate them

| ERCC concern | Reuse / integrate with | Profile contribution |
|---|---|---|
| Identity and member authority | Mycelix identity/authority owners | Scope who may act; no spiritual worth ranking |
| Claims, evidence, provenance | Mycelix-DeSci and evidence owners | Typed outcome/rights claims and common-cause lineage |
| Temporal decision basis | #6942 and temporal-frontier owner | Reconstruct which policy/evidence/authority applied at decision time |
| Adversarial mutations | #6775 | Rights, conditionality, subgroup, metric-drift and retaliation mutations |
| Subgroup reach | #5705 | Preserve subgroup gaps and privacy; no false unique-reach claims |
| Impact accounting | Existing impact framework + SVI 2026 / OECD DAC | Outcomes, counterfactuals, contribution, negative effects, cost and sustainability |
| Disputes and safeguarding | Mycelix justice/appeal owners, where suitable | Independent complaint, remedy, non-retaliation and restricted disclosure |
| Food access | Existing commons/food and service owners | FIES-based access measurement plus separate nutrition/service measures |
| Financial controls | Finance/treasury owners | Restricted-fund trace, approval, conflict, and donor-condition evidence |

Do not create a new global recipient registry, reputation score, impact graph, or rights database. If an upstream owner cannot express a required fact, report it as a typed gap; do not approximate it with a semantically weaker field.

## 6. Benchmark design

Use a frozen synthetic corpus first, then a permissioned pilot. Separate:
1. specification conformance;
2. validator / adapter execution;
3. independently adjudicated results;
4. operational field outcomes;
5. legal compliance and certification.

They are not interchangeable.

### 6.1 Non-compensatory gates

Proposed targets (not achieved results):
- zero false passes for service conditioned on belief, donations, publicity, or compulsory participation in the frozen hard-negative corpus;
- zero authorization acceptance where a legal fiduciary duty is falsely delegated to a panel, DAO, donor, or AI;
- zero false independence when seeded evidence shares a common source or failure domain;
- zero acceptance of stale policy, authority, denominator, or metric version at a historical decision cutoff;
- zero silent loss of subgroup harm, dissent, rights, uncertainty, negative outcomes, or privacy limitations through an adapter;
- 100% deterministic replay for identical frozen event/policy/authority/evidence frontiers;
- 100% traceability of sampled restricted-fund transactions to their authorized purpose;
- 100% material public claims bound to a claim envelope with scope, evidence, limitations, and owner receipts.

These targets qualify only the declared synthetic corpus and implementation version. They do not establish real-world effectiveness or SOTA superiority.

### 6.2 Service and community measures

Report separately:
- food access severity using the FAO Food Insecurity Experience Scale (FIES) under its published administration/scoring protocol;
- dietary quality/nutritional suitability with a separately validated instrument and qualified advice;
- service reach with explicit denominators and subgroup bounds;
- reliability, choice, timeliness, dignity, accessibility, and complaint resolution;
- community mandate fidelity: decisions within mandate, reasons for overrides, appeals, remedies, and actual budget authority where delegated;
- cost per household-week served and, where a credible counterfactual exists, cost per additional household improving food-access severity;
- food waste, transport, packaging, and other material environmental burdens.

FIES measures experienced food access, not every dimension of food security, dietary diversity, or malnutrition. Do not relabel it.

### 6.3 Matched comparison protocol

Compare the profile-enabled process against:
- existing partner/provider workflow;
- CHS 2024-aligned humanitarian accountability process;
- SVI 2026 social value accounting workflow;
- structured manual evaluation;
- Mycelix baseline composition without ERCC-PBA-001.

Match task, data access, evaluator expertise, time, compute, and cost. Use blind independent adjudication where practicable. Report per-risk stratum:
- false supports, false blocks, and correct indeterminates;
- rights/safety gate violations;
- subgroup and distributional omission;
- causal overclaim and attribution error;
- replay determinism and stale-basis acceptance;
- privacy leakage and re-identification risk;
- reviewer time, acquisition cost, latency, and service outcomes.

Do not collapse results into one composite score. Do not claim better-than-SOTA without reproducing a comparable external baseline.

## 7. Adversarial scenario corpus

The companion ERCC_PBA_SCENARIOS.json defines 27 synthetic scenarios. It is a proposed oracle set, not executed evidence. Each case must have stable IDs, mutations, expected profile outcome, reason codes, owner references, and a human-readable rationale. Add paired positive and ambiguity controls; preserve unknown and skipped cases in denominators.

## 8. Pilot boundary: Open Table / Shared Provisioning

ERCC should not build a parallel food bank before mapping and consulting existing Gauteng providers. First map providers, beneficiary voice, food sources, capacity, service gaps, and referral pathways. Select a willing host and co-design a bounded pilot.

Minimum launch gates:
- written host agreement and community mandate;
- food safety, traceability, allergen and cold-chain controls appropriate to the foods handled;
- safeguarding, complaints, appeals, non-retaliation and incident response;
- privacy review and minimal data plan;
- baseline and measurement protocol;
- funding sufficient for the committed service period plus a safe exit/transfer plan;
- no withholding existing assistance for experimental control purposes.

A pilot may begin only after these operational gates are met. A schema or simulation cannot meet them.

## 9. South African legal boundary

For a South African NPC, the MOI and Companies Act determine the company's legal objects, member/director arrangements, fiduciary duties, and asset treatment. NPO registration and SARS PBO approval are separate legal/tax processes. The profile is not a legal opinion and must not be represented as a registered religion, NPO, PBO, or section 18A authority.

Any implementation must be reviewed against applicable law and professional advice. In particular:
- at least three incorporators and three directors are required for NPC incorporation under the current government guidance;
- SARS PBO eligibility depends on statutory conditions, including the public-benefit purpose, non-profit/altruistic manner, public access, and governance/fiduciary requirements;
- PBO approval does not automatically confer section 18A donor-receipt authority;
- POPIA and other applicable privacy, safeguarding, employment, food-safety, tax, and company-law obligations remain in force.

## 10. Work packages and acceptance

**WP0 — source pinning:** record exact owner paths, commit SHAs, schema versions and issue dependencies before implementation.

**WP1 — profile model:** define the claim envelope, mandate envelope, service-access assertion, remedy record, and negative-outcome record as references/projections over existing canonical owners.

**WP2 — synthetic scenarios:** implement all 27 JSON cases with independent expected results and paired controls.

**WP3 — adapter:** consume exact upstream owner receipts; no duplicated evidence graph or raw recipient dataset.

**WP4 — comparative evaluation:** run matched baselines and independent adjudication; publish all denominators and uncertainty.

**WP5 — pilot:** only after partner, community, legal, safeguarding, funding, food-safety and privacy gates are satisfied.

Acceptance:
- every profile requirement maps to an owner or is explicitly reported as a gap;
- no profile field silently upgrades a claim or upstream disposition;
- property-based/metamorphic tests cover scope, time, authority, denominator, source dependence, privacy, rights and negative outcomes;
- exact-head validators and tests pass before any CI-passed claim;
- independent reviewers sign off on the benchmark oracle;
- no legal-compliance, field-impact, certification or SOTA claim is made without corresponding verification.

## 11. Key references

- Mycelix DEAP-DOMAIN-001: https://github.com/Luminous-Dynamics/mycelix/issues/6942
- Mycelix adversarial evidence benchmark: https://github.com/Luminous-Dynamics/mycelix/issues/6775
- Mycelix subgroup reach/equity assurance: https://github.com/Luminous-Dynamics/mycelix/issues/5705
- CHS 2024: https://www.corehumanitarianstandard.org/
- Social Value International Standards: https://www.socialvalueint.org/standards
- OECD DAC evaluation criteria: https://www.oecd.org/en/topics/sub-issues/development-co-operation-evaluation-and-effectiveness/evaluation-criteria.html
- FAO FIES: https://www.fao.org/measuring-hunger/access-to-food/about-the-food-insecurity-experience-scale-(fies)/en
- South African NPC registration: https://www.gov.za/services/register-business-or-organisation/register-non-profit-company
- SARS PBO guidance: https://www.sars.gov.za/businesses-and-employers/tax-exempt-institutions/public-benefit-organisations/

## 12. Claim status

This profile is proposed. No code adapter, validator, operational programme, independent evaluation, registration, certification, or SOTA comparison is claimed as complete by this document.
