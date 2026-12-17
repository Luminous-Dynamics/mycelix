# CRAFT-WIL-OFFER-001 — Employer WIL offers, capacity commitments and placement agreements v1

**Status:** proposed reference contract; documentation and synthetic fixtures only.  
**Owner:** Mycelix Craft.  
**Parent:** [CRAFT-INTEGRATION-001 #6674](https://github.com/Luminous-Dynamics/mycelix/issues/6674).  
**Consumer:** [Sol Atlas SA-WIL-INTEROP-001 #1034](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/1034).

## 1. Why this contract exists

Craft already contains job postings, apprenticeship stakes, an employer dashboard, applications and work-history surfaces. This work should correct and qualify that existing domain instead of adding another workforce hApp.

A source read on 17 December 2026 found:

- `JobPosting` is a general opportunity description with an Open/Closed status. It does not represent a supervised, funded, time-bounded WIL placement.
- `ApprenticeshipStake` mixes a many-slot capacity (`max_apprentices`) with one `apprentice` identity.
- `create_apprenticeship_stake` currently writes the caller as both apprentice and employer.
- Its integrity callback checks only a non-empty job title and positive stake amount.
- The employer UI stores the shown stakes in local browser persistence; a local card is not a canonical, employer-authorized commitment.

These observations are limited to the inspected main-branch paths. They do not establish the state of every PR, deployment or integration.

## 2. Paradigm shift: offer → commitment → agreement → outcome

Do not treat an advert, a funded learning pathway, an employer promise and an individual placement as the same object.

```text
employer expression
  → employer-authored offer revision
  → authority + scope + safety + support qualification
  → explicit capacity commitment
  → one learner / one mentor / one placement agreement
  → accepted → started → interrupted / completed
  → assessed → qualification decision
  → paid-work start → 6/12-month retention observation
```

Every arrow is a separately evidenced transition. A signature establishes authorship and integrity, not the truth of every factual claim in the signed object.

## 3. Canonical records

### 3.1 EmployerWILOfferV1 (multi-slot, no learner identity)

Minimum fields:

- stable offer ID, revision, predecessor/supersession reference and source-lineage ID;
- organization ID, site ID and issuer DID;
- an issuer-authority reference scoped to the organization, action, programme, occupation and validity window;
- task scope, occupational / qualification-route references, taxonomy system/version/code and mapping-loss state;
- declared start window, end window, placement duration, weekly learner hours and offer expiry;
- advertised learner slots;
- available supervisor hours, required supervisor hours per learner, mentor qualifications and maximum mentor caseload;
- equipment/workshop capacity and references to shared supervisor, equipment or facility pools;
- support requirements and funding state; stipend, wage or allowance model; payment schedule/owner reference where applicable;
- risk assessment, induction, PPE, insurance/compensation and accessibility/transport evidence references;
- disclosure policy and allowed aggregate projection fields.

**It must not contain an apprentice/learner ID.** One offer can support multiple placements. It may declare a slot ceiling; it may not declare that those slots have all been reserved or started.

### 3.2 WILCapacityCommitmentV1

An explicit, employer-authorized quantity against one exact offer revision and period. It includes:
- commitment ID, offer ID and offer revision;
- issuer and authority proof reference;
- committed slot quantity, scope and period;
- effective time, expiry, conditions precedent and source revision;
- status and append-only event lineage.

An expression of interest or a qualified-but-uncommitted offer contributes zero committed slots. A commitment is not an individual placement and does not prove a learner has started.

### 3.3 WILPlacementAgreementV1 (one learner)

A separate, purpose-limited agreement binding:
- exact offer and commitment revision;
- employer organization and authorized signatory;
- learner's authorized/pseudonymous record reference;
- appointed mentor and the mentor's scoped authority/availability;
- task scope, qualification route, site, schedule and start/end window;
- learning/practice balance, supervision plan, safety and accessibility arrangements;
- stipend/wage/allowance terms and Finance reference, when applicable;
- learner consent, employer acceptance, versioned terms, withdrawal and dispute route.

No agreement is created just because a learner appears in a shortlist or a slot is reserved. The learner and employer must consent to the exact terms.

### 3.4 WILPlacementEventV1

Append-only events include: offer submitted, qualified, committed, amended, suspended, resumed, withdrawn, expired, revoked; slot reserved/released; agreement proposed/accepted/declined/withdrawn; placement started/interrupted/completed; assessment submitted; qualification decision recorded by the competent authority; payment observed by Finance; and later employment/retention observation.

Corrections, disputes and revocations reference the affected prior revision; they do not erase history.

## 4. State and evidence semantics

Offer status:
- `draft`, `submitted`, `qualified`, `suspended`, `withdrawn`, `expired`, `revoked`, `superseded`.

Capacity commitment status is a separate record, bound to one exact offer revision:
- `active`, `suspended`, `withdrawn`, `expired`, `revoked`.

An offer cannot become committed merely by changing its own status. The committed quantity, issuer authority, period and source revision live in `WILCapacityCommitmentV1`.

Agreement status:
- `proposed`, `accepted`, `declined`, `started`, `interrupted`, `completed`, `terminated`, `disputed`.

Outcome states are separate records, not status shortcuts:
- `assessed`, `qualified`, `paid_work_started`, `retained_6m`, `retained_12m`.

Evidence classes must distinguish self-reported, employer-authored, issuer-authorized, source-verified, independently assessed and externally authoritative. Unknown, stale, conflicting or revoked inputs remain explicit. No link-exists boolean, reputation score, guild rank or token balance may silently make an offer authoritative or a worker qualified.

## 5. Authority and owner boundaries

| Concern | Owner |
|---|---|
| Organization/person identity and scoped issuer authority | Mycelix Identity + relevant organization governance |
| Employer WIL offer and commitment lifecycle | Mycelix Craft |
| Learner-controlled progress and learning records | Praxis / authorized education providers |
| Portable achievement credentials and credential status | Identity and the competent issuer; interoperate with W3C VC / 1EdTech |
| Qualification and trade-test decision | Competent external authority (e.g. QCTO / NAMB / SAQA as applicable) |
| Payment/journal finality | Mycelix Finance |
| Individual opportunity discovery and advisory matching | Craft #6694 |
| Aggregate demand, capacity comparison and planning | Sol Atlas #1027 / #1030 / #1032 |
| Shared resource and portfolio allocation | Sol Atlas #214 only |
| Real service/work execution and physical completion evidence | Relevant employer/service operator and their authorized evidence owners |

Mycelix Craft does not become DHET's One Learner, One Record. It does not mint a qualification on behalf of QCTO/NAMB/SAQA, and it does not settle payments.

## 6. Interoperability

- Use stable external identifiers and versioned qualification/task mappings. Preserve unmapped and lossy mappings; do not force a false exact match.
- W3C Verifiable Credentials Data Model 2.0 remains the Recommendation baseline for issuer/holder/verifier claims. Version 2.1 is a Working Draft published 13 December 2026; track it for interoperability changes, but do not treat draft text as normative. Open Badges 3.0 and Comprehensive Learner Record 2.0 can represent learner achievement and longitudinal education/work records. These standards do not themselves authorize an employer or validate workplace safety.
- Keep employer offer authority separate from learner achievement credentials. Offers are organizational commitments; achievements are claims about a learner.
- Publish a minimized aggregate projection to Sol Atlas: grouping by task/qualification route, geography, period and hours basis, plus separate counts for qualified/committed/reserved/started/completed/qualified/paid-work. No names, identity numbers, learner lists, candidate scores or personal histories.
- Sol Atlas consumes this projection read-only. It may compare demand and supply and export shared-resource needs to #214; it may not create, edit, reserve or revoke Craft offers/agreements.
- A generic open job posting, application count, expression of interest, local UI state, Marketplace listing or SAP stake is never an eligible source for committed WIL capacity.

## 7. Security, privacy and worker protection

Threat cases include forged employer authority, malicious insider, stale issuer keys, compromised organization account, collusive mentors, duplicate intermediaries, replayed reservation, stale offer revision, double-booked supervisor/equipment, suppressed revocation, false completion, payment delay, retaliation, unwanted disclosure and discriminatory exclusion.

Required controls:
- authority checks bind signer, organization, role, action, programme/scope, time and revocation state;
- exact offer revision binding and append-only event references;
- idempotency/replay protection for commitments and reservations;
- conflict state rather than last-write-wins for incompatible events;
- learner-controlled disclosure, purpose limitation, retention limits and correction/appeal;
- explicit safety, support and payment gates before a placement can be represented as ready;
- no unpaid placement presented as a default or acceptable substitute for funded work; exceptional unpaid learning requires programme/legal review and transparent learner consent;
- no person-level ranking or adverse decision from missing evidence, reputation or a single aggregate score.

## 8. Benchmarks and targets

Freeze a synthetic golden corpus and compare matched tasks against:
1. generic job posting + application flow;
2. spreadsheet / first-come manual placement coordination;
3. employer-managed apprenticeship LMS features (e.g. Aptem onboarding, ePortfolio, compliance, funding and reporting);
4. standards-based credential portability (W3C VC 2.0 / Open Badges 3.0 / CLR 2.0);
5. Craft's proposed evidence-bound offer/commitment/agreement lifecycle.

The comparative claim is deliberately narrow: cross-organizational offer/commitment truth, capacity de-duplication, currentness/revocation, privacy-preserving planning projections and verified lifecycle distinctions. Do not claim to replace LMS, national learner records or qualification bodies.

Frozen correctness targets:
- 0 unauthorized offer/commitment transitions;
- 0 offers counted as committed from expressions of interest, generic listings, UI-only state or reputation/stake;
- 0 learner identities embedded in multi-slot offers;
- 0 duplicate capacity from source lineage, revisions or shared resources;
- 0 stale/expired/suspended/revoked capacity treated as current;
- 0 accepted→started, started→completed, completed→qualified or qualified→paid-work false promotions;
- 100% exact revision and authority traceability for consequential transitions;
- 100% event replay determinism for canonical causal order;
- 0 learner identifiers in public aggregate projections;
- every unknown, conflict, correction and appeal preserved and visible.

Outcome measures (field only, with participant and data-owner permission): time-to-commitment, time-to-start, completion, qualification, first paid work, 6/12-month retention, mentor compensation, supervision utilization, safety incidents, support-payment latency, dispute/correction rate, administrative burden and distributional outcomes. Report separate denominators and confidence intervals; no weighted universal placement-success score.

Report p50/p95 validation, projection and query latency only after a named-hardware benchmark. A synthetic pass is not evidence of employment impact or SOTA superiority.

## 9. Synthetic contract fixture

`contracts/craft_wil_offer_contract_v1.json` contains 20 synthetic cases for qualified offer plus a separate commitment, invalid authority, generic job posting, supervisor bottleneck, safety hold, funding unknown, duplicate lineage, shared-resource conflict, expired commitment, revoked issuer, separate agreement/outcome states, expression-only offer without commitment, unknown evidence/currentness, a qualified-but-uncommitted offer, a suspended offer, a withdrawn offer, pending required support payment, stale commitment revision, idempotent duplicate commitment replay and conflicting commitment-ID reuse. Synthetic identities and values are not South African employer data.

## 10. Identity authority dependency

The current Identity VC and revocation primitives can verify issuer signatures, expiry and credential status, but do not yet establish the complete employer-organization / member / role / action / scope relationship required for WIL commitments. Mycelix DeSci has a signed receipt-time authority pattern that is a useful reference, not a generic employer authorization service.

The required organization-scoped authority work is tracked in [IDENTITY-ORG-AUTH-001 #7042](https://github.com/Luminous-Dynamics/mycelix/issues/7042); the versioned Holochain adapter and private agreement migration are tracked in [CRAFT-WIL-ZOME-V1-001 #7043](https://github.com/Luminous-Dynamics/mycelix/issues/7043). Craft must not treat an `issuer_type: Organization` label, a personal DID, guild rank, reputation or an unverified caller-supplied status as employer authority. Live zome integration remains blocked on an independently verifiable, source-owned organization grant.

## 11. References

- [CRAFT-INTEGRATION-001 #6674](https://github.com/Luminous-Dynamics/mycelix/issues/6674)
- [CRAFT-MATCH-001 #6694](https://github.com/Luminous-Dynamics/mycelix/issues/6694)
- [CRAFT-BENCH-001 #6693](https://github.com/Luminous-Dynamics/mycelix/issues/6693)
- [CRAFT-CAPABILITY-COMMONS-001 #6715](https://github.com/Luminous-Dynamics/mycelix/issues/6715)
- [W3C Verifiable Credentials Data Model 2.0 Recommendation](https://www.w3.org/TR/vc-data-model/)
- [W3C Verifiable Credentials Data Model 2.1 Working Draft (13 Dec 2026)](https://www.w3.org/standards/history/vc-data-model-2.1/)
- [W3C Recognized Entities 1.0 Working Draft (9 Dec 2026)](https://www.w3.org/TR/2026/WD-vc-recognized-entities-1.0-20261209/) — candidate interoperability vocabulary for recognized persons/organizations and actions; it is a draft, not a complete organization-membership or employer-authority solution.
- [W3C Verifiable Credential Data Integrity 1.1 Editor's Draft (16 Dec 2026)](https://w3c.github.io/vc-data-integrity/) — monitor for current cryptographic proof interoperability; do not treat the Editor's Draft as normative.
- [ILO Recommendation No. 208 on Quality Apprenticeships](https://normlex.ilo.org/dyn/nrmlx_en/f?p=NORMLEXPUB:12100:0::NO::P12100_ILO_CODE:R208)
- [1EdTech Open Badges 3.0](https://www.imsglobal.org/spec/ob/v3p0/)
- [1EdTech Comprehensive Learner Record](https://www.1edtech.org/standards/clr)

## 12. Claim ceiling

This is a proposed contract and synthetic fixture. It does not establish legal compliance, real employer authority, available WIL placements, workplace safety, qualification, paid-work outcomes, worker welfare, production readiness or SOTA superiority. Source code changes, runtime tests, exact-head CI and field validation remain separate gates.
