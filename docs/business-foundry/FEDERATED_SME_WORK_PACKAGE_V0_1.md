# Federated SME work-package composition profile v0.1

**Profile ID:** `za.federated-sme-work-package.v0.1`  
**Status:** reference integration contract and synthetic scenario; not a live procurement, buyer award, resource booking, legal consortium or production runtime.  
**Primary use case:** Alexandra-style automotive repair and workshop collaboration; reusable for construction, fabrication, maintenance and other multi-provider work.

## 1. Purpose and authority boundary

This profile defines how Business Foundry may compose independently governed businesses around one bounded need without creating a new legal entity, authority model, capability matcher, work-evidence system, manufacturing resource registry, scheduler, procurement service, accounting ledger or payment rail.

The product thesis is:

> Independent businesses should be able to demonstrate and coordinate the exact capabilities needed for a shared commitment without surrendering ownership, identity, evidence, local authority or source records.

Foundry owns the cross-domain experience and non-authoritative references only. Canonical owners remain:

| Concern | Canonical owner | Foundry's permitted role |
|---|---|---|
| Need/project/work-package and requirement-level coverage | Craft Capability Commons / Project Formation (#6715, PR #6733) | Capture the business/programme context and reference exact Craft project/work-package results |
| Opportunity matching and candidate evidence explanations | Craft matching (#6694, #6910) | Present the owner-produced explanation and user-controlled disclosure; no new score or ranking engine |
| Work history, assessors, apprenticeship and evidence | Craft integration (#6674) and relevant Identity/Praxis issuers | Reference issuer-bound evidence and display currentness/disputes/unknowns |
| Process definition and capability profile | Manufacturing typed refs (#6531 / PR #6532), Symthaea process owner (#5686) | Carry exact refs and owner-resolution disposition |
| Provider/resource/site offer and declared capacity | Manufacturing Resource Offer (#6533 / PR #6541) | Display the offer's own classification and limitations |
| Calendar, capacity reservation, asset custody and physical status | Relevant resource/site owner and its qualified reservation interface | Request or display owner-issued receipt; never mint the reservation |
| Buyer need, qualification criteria, award and contract | Buyer / authorized procurement body and its systems | Prepare and exchange a consented proposal; display an authoritative result |
| Member role, consent, delegation and authority | Identity / Governance / organization owner | Request/check current exact authority; never infer it from being a lead member |
| Monetary obligation, allocation, payment and settlement | Finance / lawful payment provider / accounting system of record | Link exact obligation, allocation and reconciliation refs |
| Physical work, inspection and acceptance | Work order / quality / buyer / professional authority as applicable | Coordinate references and expose incomplete/contested states |

The referenced Craft and Manufacturing PRs are open work and their current exact heads must be qualified before an integration is promoted. An issue/PR reference is not an authenticated runtime capability.

## 2. Composition lifecycle

The lifecycle is not one universal state machine. Each owner domain controls its own transition; Foundry coordinates and projects them without promoting one owner's status into another domain's status.

| Stage | Question | Required reference/evidence | Foundry display ceiling |
|---|---|---|---|
| 0. Need intake | What problem or deliverable is required? | Buyer/community need, scope, site, requested outcome and source | Reported need / source-attributed requirement |
| 1. Project formation | Can the need be decomposed into measurable work packages? | Craft Project Formation profile, exact project and package revisions | Project proposed / requirements enumerated |
| 2. Requirement coverage | Which requirements are met, not met, unknown, conflicting or human-review? | Craft disposition and exact evidence refs, issuer/scope/time/policy | Requirement-level dispositions; never an aggregate employability score |
| 3. Development pathway | Can a gap be addressed by training, supervised practice, mentorship or assessment? | Craft/Praxis path and relevant assessor authority | Development option; not a qualification or permission |
| 4. Resource discovery | Which provider/resource offers might fit? | Exact Manufacturing process, capability, provider, resource, site, configuration and offer refs | Published/provider-declared/evidence-referenced/unresolved as source says |
| 5. Capacity validation | Is the offer actually current and bookable? | Owner-side source resolution, calendar and capacity evidence | Unresolved until exact owner evidence is available |
| 6. Member agreement | Who consents to participate and accepts which exact sub-obligation? | Member identity, organization authority, consent and agreement/offer refs | Proposed/accepted by named parties only; a lead member does not bind others by default |
| 7. Buyer decision | Has an authorized buyer accepted/awarded the proposal? | Exact buyer-issued award/contract/authorization reference | Submitted / decision pending / accepted only when buyer source supports it |
| 8. Reservation and work authorization | Are required resources and people actually reserved/authorized? | Resource-owner reservation and current authority decision bound to exact operation | Reserved / authorized only from owner receipts |
| 9. Execution | What work was performed and by whom? | Work order, member work evidence, materials/parts evidence and time | In progress / reported / attested according to evidence type |
| 10. Acceptance | Did the buyer/authorized inspector accept the stated deliverables? | Exact inspection, acceptance, correction, rejection or dispute refs | Accepted only when the correct authority says so |
| 11. Invoice and settlement | What financial obligation and settlement state resulted? | Invoice, Finance obligation/allocation and reconciled provider/bank evidence | Invoiced is not paid; provider observation is not reconciled settlement |
| 12. Programme evaluation | What changed for participating businesses/workers? | Baseline, exposure, longitudinal measures and independent evaluation | Observed outcomes with uncertainty; causal impact only with an appropriate design |

## 3. Work-package contract requirements

Foundry's view of a work package should reference, not replace, the Craft-owned project/package contract. The composition should be able to display at least:

- exact project and work-package revision;
- buyer/community need and acceptance outcome;
- required capability IDs, scope, jurisdiction and safety criticality;
- evidence disposition per requirement: Met, NotMet, Unknown, Conflicting or HumanReview;
- evidence provenance: self-declared, peer-attested, employer-confirmed, artifact-backed, assessor-verified or independently replayed;
- development path and expected assessor where a requirement is not yet met;
- consenting business/member references;
- each member's exact sub-obligation, deliverable, quantity/unit, deadline/window, quality/inspection requirement and correction/dispute path;
- referenced process definition, capability profile, provider/resource/site and configuration;
- offer, calendar and capacity evidence with source-specific state;
- reservation and execution references where returned by the owner;
- commercial agreement, invoice and settlement references from the proper owners;
- profile/version, source cut, observation time and explicit nonclaims.

Do not copy machine dimensions, engineering limits, material properties, process recipes, currency scales or authoritative quantities into the Foundry object if the owning domain already supplies them.

## 4. Multi-business participation and anti-capture

A federated delivery group is a coordination relationship, not an automatic partnership, company, co-operative, joint employer or legal consortium.

Required safeguards:
1. Every member separately consents to the exact project/package terms and intended disclosures.
2. A lead/coordinator's scope is explicit and attenuated. Lead status does not grant authority to bind members, reassign their work or disclose their records.
3. Every sub-obligation has one accountable owner (or an explicit jointly accountable arrangement) and an acceptance test.
4. Exclusive resources and quantities are not allocated to incompatible work packages twice.
5. A participant may withdraw from future work under the applicable agreement; historical accepted work and accrued obligations are not erased.
6. A member can contest, correct or withhold private evidence without losing access to unrelated discovery by default.
7. No public member roster, personal identity, pricing, customer, vehicle, bank or HR data is published by default.
8. A new legal entity or statutory consortium status is never inferred from a profile or group workflow.

## 5. Exact non-promotion rules

The following implications are forbidden:

- business profile exists -> legal entity registered;
- skill listed -> competence verified;
- credential exists -> issuer authority and currentness verified;
- project formed -> buyer approved;
- team recommendation -> participant consent;
- provider offer published -> provider signer authorized;
- resource offer -> physical existence/site ownership verified;
- typed process ref -> external process object resolved;
- declared capacity -> calendar availability;
- calendar availability -> bookable capacity;
- bookable capacity -> reservation receipt;
- reservation -> work authorization;
- work order -> work performed;
- performed work -> quality acceptance;
- invoice -> payment;
- payment-provider callback -> reconciled settlement;
- programme referral/training/spend -> additional enterprise or employment outcome.

Unknown, stale, disputed, revoked, conflicting or unresolved evidence remains explicit. If a positive claim requires an unavailable owner response, the projection must abstain.

## 6. Synthetic Alexandra-style repair scenario

The companion fixture `fixtures/federated-repair-work-package-v0.1.json` is intentionally synthetic. It describes a repair need split across a diagnostic provider, a mechanical repair SME, a body/paint SME and a shared workshop resource.

The fixture does not claim that these businesses, staff, machines, credentials, offers, reservations, buyer decisions or payments exist. It tests how Foundry must preserve uncertainty:

- one participant's safety-critical assessment is Unknown and routes to HumanReview;
- a second capability is self-declared rather than verified;
- a resource offer is provider-declared, owner-object-unresolved and has no current calendar or reservation;
- all member consent and buyer award states remain fixture-only;
- no work is authorized, no output is accepted and no payment is settled.

Expected result: Foundry can present a useful project proposal and evidence gaps, but cannot tell the user that the team is qualified, equipment is available, the work has been awarded or payment is due.

## 7. Adversarial composition cases

Minimum cases for #7069:
- missing capability evidence silently treated as NotMet or silently treated as Met;
- expired/revoked/wrong-subject/wrong-jurisdiction assessor credential;
- self-declared capability shown as independently verified;
- one member added without consent or consent withdrawn during preparation;
- coordinator attempts to change a member's amount, recipient, scope or acceptance criteria after approval;
- lead member attempts to bind another SME;
- same machine/resource appears under two identifiers and is double-booked;
- provider-declared capacity or a stale calendar is promoted to reservation;
- resource offer superseded/withdrawn during work-package preparation;
- buyer requirement changes after the team has accepted terms;
- project award absent but work authorization displayed;
- completed-work claim has no member evidence or buyer acceptance;
- invoice exists but Finance has no reconciled settlement;
- cross-business data disclosure exceeds the support/procurement purpose;
- programme output (training attendance, grant, referral, procurement spend) is reported as causal outcome.

## 8. Benchmark protocol

Compose Craft's #6693 benchmark and #6733 project-formation fixtures. Do not publish another universal team-matching leaderboard.

Matched comparisons:
- manual workshop foreperson / programme coordinator;
- keyword/job-board overlap;
- current Craft heuristic with its #6694/#6910 defects represented, not hidden;
- greedy requirement coverage;
- exact MILP/CP-SAT where identical constraints can be modeled;
- Craft need-first requirement evaluator.

Report separately: requirement coverage, false exclusion, unknown-resolution rate, explanation faithfulness, consent correctness, time-to-authorized project, resource evidence freshness, reservation conflicts, double-allocation count, work acceptance/rework, SME participation and administrative cost.

No scalar score should combine fairness, coverage, cost, safety, worker outcomes and power concentration. Synthetic fixtures establish only the deterministic composition contract, not market fit or causal impact.

## 9. Exit gates

- A synthetic Alexandra-style repair project can be represented without duplicating any owner schema/authority.
- Every displayed capability/resource/work/payment state points to an exact owner ref or remains explicitly unresolved.
- All adversarial non-promotion controls reject invalid promotions.
- A resource offer cannot become reserved without an owner-issued reservation.
- A member cannot be included in a consequential group commitment without scoped consent and authority.
- No shared asset or exclusive quantity can be double-allocated in the frozen scenarios.
- Every completed/accepted/settled label requires the corresponding owner's exact evidence.
- The product retains a non-ranked, participant-controlled discovery route.

This profile is a target contract. It does not assert any current runtime integration or field-pilot agreement.
