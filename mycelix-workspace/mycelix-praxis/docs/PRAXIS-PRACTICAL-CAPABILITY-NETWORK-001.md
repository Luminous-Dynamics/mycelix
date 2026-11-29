# PRAXIS-PRACTICAL-CAPABILITY-NETWORK-001
## From learning content to accessible, supervised real-world practice

**Status:** Proposal / research specification  
**Date:** 2026-11-29  
**Branch:** `praxis/practical-capability-network-v0-1`  
**Parent:** [PR #5446 — Living Capability Curriculum and evidence-driven benchmarks](https://github.com/Luminous-Dynamics/mycelix/pull/5446)  
**Related:** [essential-capabilities seed #5273](https://github.com/Luminous-Dynamics/mycelix/issues/5273), [learner-controlled evidence journey #5284](https://github.com/Luminous-Dynamics/mycelix/issues/5284), [planner/effectiveness benchmark #5286](https://github.com/Luminous-Dynamics/mycelix/issues/5286), [evidence-authority PR #2467](https://github.com/Luminous-Dynamics/mycelix/pull/2467), [capability-plan compiler PR #5285](https://github.com/Luminous-Dynamics/mycelix/pull/5285).

**Implementation status:** Architecture and candidate curriculum only. No provider registry, booking, instructor verification integration, practical assessment, new credential authority, or real-world outcome is claimed to be implemented.

---

## 1. Decision

Extend the Living Capability Curriculum with a **Practical Capability Network**: a learner-controlled way to discover, access, practise, and obtain appropriately scoped evidence for real-world skills.

The primary product object is not a provider listing or course. It is a **goal-to-demonstration journey**:

`life goal → required capabilities → inspectable learning plan → accessible practice opportunity → consented supervised session → independent assessment → evidence disposition → learner-controlled record`

Praxis should make the *next useful real-world action* easier to find and safer to undertake. It should not become a universal licensing body, training regulator, employer-ranking system, payment rail, or source of legal authority.

This proposal complements PR #5446. It does not introduce another curriculum taxonomy, learner score, evidence ledger, or capability identity system.

## 2. Why this is the missing layer

Praxis already has or is developing curriculum and learning surfaces for financial literacy, health and first aid, emotional intelligence, communication, digital and civic/legal literacy, learning science, and vocational trades. Those are valuable foundations. They do not, by themselves, establish that a learner can access a vehicle, workshop, kitchen, garden, tools, a qualified instructor, an assessor, or a safe place to practise.

A topic being present in a curriculum is not equivalent to a complete real-world learning pathway.

The next capability gaps to audit and prioritise are:

| Candidate family | Important practical outcomes | Existing coverage to preserve |
|---|---|---|
| Mobility and driving | Understand licence routes; find a qualified instructor; access supervised practice; prepare for the official test; understand vehicle ownership and breakdown response | Digital literacy, legal awareness, financial literacy |
| Food and household operations | Plan affordable meals; shop; cook; store food safely; clean; maintain clothing and equipment | Nutrition and health literacy, hospitality |
| Housing and utilities | Understand a lease; inspect a property; manage utilities; recognise unsafe electrical/plumbing conditions; arrange qualified repairs | Legal awareness, finance, plumbing/electrical trades |
| Employment transitions | Apply for work; interview; understand contracts and payslips; navigate workplace rights; enter apprenticeships | Career development, communication, finance, Craft work pathways |
| Care and family support | Recognise care needs; communicate; provide safe age-appropriate support; know when qualified help is required | Health literacy, first aid, emotional intelligence |
| Household and community resilience | Prepare for outages, fire, severe weather, water interruption and other local disruptions; coordinate support | First aid, sustainability, water and energy subjects |
| Public and consumer navigation | Access official services; challenge an incorrect bill; identify scams; understand complaint and appeal routes | Civic, legal, financial and digital literacy |

This is a gap-audit hypothesis, not a claim that all these topics are absent. Before adding curriculum nodes, reconcile identifiers and content against the active graph, generated lesson manifest, #5273, and the current curriculum validator.

## 3. Paradigm shift: access to practice is part of education

A conventional course platform primarily coordinates content, exercises, cohorts, and completion. A practical capability system must also coordinate scarce, situated resources:

- qualified human instruction and assessment;
- supervised practice and mentorship;
- physical spaces, equipment, tools, vehicles, and materials;
- schedules, travel, language, accessibility, and total cost;
- legal, safety, insurance, safeguarding, and age constraints;
- evidence that records what was actually observed.

The new unit of progress should therefore be **the next safe, accessible, independently assessable action**, not merely the next page or badge.

The system should reason about barriers as first-class planning constraints. A learner who cannot afford a vehicle, travel to a workshop, obtain childcare, or access an instructor should receive a feasible alternative route, a resource-sharing opportunity, a subsidy referral where available, or an honest statement that no suitable option is currently known. They should not be represented as unmotivated or low-capability.

## 4. Conceptual architecture

The following are domain concepts for review, not approved Rust DTOs or Holochain entry definitions. Reconcile them with the exact heads of #2467, #5284, #5285 and the existing Praxis schemas before implementation.

### 4.1 Practice opportunity

A `PracticeOpportunity` describes an offer of instruction, supervised practice, mentoring, or assessment. It should include, where applicable:

- stable opportunity and provider references;
- the capability IDs and rubric/task versions it supports;
- activity type: instruction, supervised practice, assessment, mentoring, resource access, or work-based learning;
- provider, instructor, mentor, and assessor roles separately;
- jurisdiction, location/service area, remote/in-person/hybrid modality;
- schedule, capacity, booking and cancellation terms;
- total price, currency, included materials, equipment charges, travel considerations, and funding availability;
- vehicle/equipment/material profile and accessibility accommodations;
- prerequisites, age limits, supervision requirements, safeguarding and safety controls;
- insurance and operational requirements where applicable;
- source, provenance, last-checked time, expiry/review date, and unresolved limitations.

An opportunity may be useful while some fields remain unknown. It must not be described as verified, available, affordable, safe, or suitable when the evidence for that claim is absent.

### 4.2 Provider and authority are separate

A provider profile is not proof of authority. A review, star rating, payment record, community membership, or successful booking must never establish a professional qualification.

Represent authority as a scoped, time-bound claim:

- named subject and issuing authority;
- credential or registration type and identifier (store the minimum necessary);
- domain, vehicle/equipment class, grade, jurisdiction, and permitted activity;
- valid-from, expiry, suspension/revocation status where published;
- primary source locator and exact check time;
- verification method, verifier, and source limitations;
- dispute/correction state and next review trigger.

Use explicit non-scalar states, for example:

`Claimed → Evidence supplied → Source checked → Authority confirmed`

with separate `Unknown`, `Expired`, `Suspended`, `Disputed`, `Not in scope`, and `Unable to verify` dispositions. Transitions require evidence; an older successful check must not silently remain current forever. Do not collapse these states into a provider reputation score.

Verification is claim-specific. A verified instructor does not automatically verify the school, vehicle, insurance, assessment authority, or every course they advertise.

### 4.3 Practice session and evidence

A `PracticeSession` should record only what is necessary to support the learning journey:

- learner-controlled session reference and consent;
- task/capability/rubric versions;
- opportunity, instructor/supervisor, and authority references;
- time window and broad environment/context where relevant;
- materials/equipment profile and safety briefing;
- attendance or participation state, observations and feedback;
- incidents, near misses, accommodations, interruptions and missing evidence;
- learner correction/dispute, assessor response, and provenance.

Do not collect fine-grained GPS routes, continuous audio/video, biometrics, or unrelated identity documents by default. Make any exceptional collection explicit, purpose-limited, optional where possible, and subject to retention/deletion controls. Raw learner evidence remains private by default.

The evidence lifecycle must preserve the existing boundary:

`observation ≠ admitted evidence ≠ capability estimate ≠ credential decision ≠ authorization`

An instructor's session log is an observation/attestation, not automatic mastery. A capability estimate is advisory and context-bound. A formal qualification or legal permission remains with its actual authorised issuer. Reuse #2467's authority boundary and #5284's learner-controlled evidence journey; do not create an alternative evidence store or duplicate identity type.

### 4.4 Matching is constraint satisfaction, not opaque ranking

The learner chooses a goal and constraints. Praxis should first filter for hard requirements (jurisdiction, scope, prerequisites, safety, age, accessibility, schedule, cost ceiling), then present explainable trade-offs across feasible opportunities.

Show why an option appears and which constraints remain uncertain. Preserve multiple choices and let the learner compare distance, price, schedule, language, vehicle/equipment, and accommodations. Do not use a single provider score, hidden paid placement, popularity, or reputation to override legal/safety constraints.

A missing capability should generate a transparent development route—learning material, mentor, supervised practice, borrowed equipment, or assessor referral—not a hidden rejection.

### 4.5 Compose with existing Mycelix domains

- **Praxis** owns learning goals, curriculum references, learner-controlled learning records, practice-plan proposals, and its evidence-admission boundary.
- **Craft** owns work history, guild authority, apprenticeships, and opportunity/employer workflows. Compose through explicit references after the relevant Craft and Praxis contracts are qualified; do not create a second apprenticeship ledger.
- **Commons / local organisations** may expose facilities, tools, shared resources, transport or mutual-aid opportunities. Their owners remain authoritative for availability and physical condition.
- **Identity** provides identity and issuer references; disclose only what a given transaction requires.
- **Finance** remains the authority for payment, settlement, refunds and journal effects. A booking proposal must not mutate financial state.
- **Government / statutory bodies** remain authoritative for licences, registrations, official tests and qualifications.
- **Symthaea** may provide bounded, explainable guidance and abstention. It cannot verify a credential, admit its own evidence, or authorise a safety-critical activity.

## 5. First demonstrator: South African Driving & Mobility

Driving schools are a strong first demonstrator because the path crosses theory, regulated instructor authority, real-world practice, safety, local providers, official testing, and a clear learner outcome.

### 5.1 Learner pathway

1. **Understand the route:** licence categories, eligibility, application process, test-centre booking and required documentation.
2. **Learn road rules:** road signs, controls, rules, right-of-way, legal obligations and hazard awareness.
3. **Choose instruction:** compare manual/automatic and relevant vehicle categories, location, languages, accessibility, schedule, fees, cancellation terms and instructor scope.
4. **Check the instructor:** inspect current registration, grade, vehicle class and validity through an authoritative source or mark the claim unverified.
5. **Practise safely:** perform structured, supervised lessons and keep a learner-controlled practice log. A learner's licence is not permission to drive unsupervised.
6. **Demonstrate readiness:** use mock scenarios and instructor feedback; do not represent a Praxis score as an official driving test or licence.
7. **Complete the official process:** direct learners to the relevant licensing authority / DLTC / NaTIS process. Do not claim to book or issue a licence unless a real authorised integration exists.
8. **Continue after licensing:** vehicle checks, tyres, safe breakdown response, maintenance, fuel use, insurance, ownership cost and responsible road behaviour.

The included candidate data artifact is `docs/fixtures/driving-mobility-curriculum-candidate-v0.1.json`. It is deliberately not wired into the active curriculum loader. The curriculum pack contains learning objectives, not official test questions or a driving entitlement.

### 5.2 South African source and regulatory handling

As checked on 2026-11-29:

- The South African Government's learner's-licence guidance says a learner may drive only under supervision by a licensed driver, states a 24-month validity period, and describes Codes 1, 2 and 3 and the application route. Gauteng residents are directed to NaTIS online: https://www.gov.za/services/driving-licence/apply-learners-licence
- The Government's driving-instructor guidance says instructors must be registered with the provincial Department of Transport, hold a certificate stating the grades/classes for which they may instruct, and that the instructor certificate is valid for one year: https://www.gov.za/services/services-organisations/driving-and-transport/register-driving-instructor
- National Road Traffic Amendment Act 8 of 2024 contains provisions for registration and grading of driving schools and instructors, but the official Act page currently says **commencement: to be proclaimed**: https://www.gov.za/documents/acts/national-road-traffic-amendment-act-8-2024-english-afrikaans-10-dec-2024
- A Gauteng Government notice dated 21 October 2026 describes an engagement about the Act, draft policies for driving-school/instructor registration and grading, and proposed related measures. This is evidence of active policy work, not evidence that every proposed requirement is already in force: https://www.gov.za/news/media-advisories/government-activities/mec-kedibone-diale-tlabela-engages-driving-schools

**Product rule:** separate the already-published instructor-registration guidance from future/commencement-dependent driving-school registration obligations. Do not show a school as legally registered under Act 8 of 2024 unless commencement, regulations, authoritative records, and the specific school's status have been checked. Keep a dated source snapshot and re-check before launch and periodically thereafter. If a current official verification source is unavailable, say `not independently verified` rather than guessing.

Praxis is not a legal authority and this document is not legal advice. Regulatory facts must be revalidated by a South African transport-law reviewer before production use.

### 5.3 Provider-discovery minimum fields

For the first directory slice:

- provider identity and contact route;
- instructor identity/registration evidence and scope;
- grade and vehicle classes taught;
- manual/automatic availability;
- service area and languages;
- accessible instruction options;
- published lesson/package prices and extra charges;
- schedule and cancellation terms;
- source and last-verified date;
- user reports separated from official authority evidence;
- correction, appeal and takedown route.

Do not publish learner identity or session history in the provider directory. Do not sell priority placement that can be confused with qualification or safety verification.

## 6. Delivery order

| Priority | Work package | Exit evidence |
|---|---|---|
| P0 | Reconcile current capability IDs, evidence contracts, curriculum nodes and existing Life Capability RFCs | Exact-head inventory; no duplicate capability/evidence schema |
| P1 | Define provider/opportunity/authority/session semantics as a reviewable contract | Typed state model, ownership map, threat model and frozen positive/negative examples |
| P2 | Build a read-only Johannesburg/Gauteng driving-provider research register | Permissioned/source-backed sample; no bookings or official status claims without proof |
| P3 | Validate the driving/mobility candidate curriculum with instructors and road-safety reviewers | Source review, safety review, lesson/rubric review, local language/access review |
| P4 | Implement local-only discovery and learner-owned practice records | Offline tests, consent/privacy tests, provider correction flow, no payment or credential authority |
| P5 | Run a small prospective pilot and compare with directory + manual-contact baseline | Preregistered protocol, independent assessment, cost/access/safety report |
| P6 | Extend to other practical skills | Evidence of demand and safe assessability, not catalogue-size targets |

Do not start live booking, payments, credential issuance, public DHT publication of learner records, or automated legal status judgments in this tranche.

## 7. Non-compensable invariants

1. Unknown provider authority is never treated as verified.
2. Expired, suspended, revoked, wrong-scope or jurisdiction-mismatched authority never passes the applicable gate.
3. Instructor authority, school registration, assessor authority and official licensing authority remain separate.
4. Learner consent and evidence ownership remain explicit; private practice records are not public by default.
5. No self-attestation, review score, course completion, attendance, model output or instructor log alone silently becomes a verified qualification or authorization.
6. Dangerous tasks require the correct supervision and safety envelope; online instruction never substitutes for a required practical qualification.
7. Corrections, disputes, revocations and supersession preserve history and invalidate only the affected current projection.
8. No ranking, payment, popularity or reputation metric can override a hard safety/legal constraint.
9. The app must work when connectivity is absent; offline source data must display its age and verification limitations.
10. A user can leave, export their own records, and continue with another provider without losing their history.

## 8. Open questions to resolve before schema freeze

- Which exact identity and capability references from #2467/#5285 are accepted and current?
- Is provider discovery a Praxis-owned read model or a federated projection from an independently governed provider directory?
- Which authorities permit automated checks, which require manual verification, and how are source outages represented?
- What minimum information is needed to verify an instructor without collecting excessive personal data?
- Which evidence should remain private, be shared with a chosen assessor, or be exportable?
- Which practical skills need licensed assessment versus community attestation versus self-demonstration?
- What are the safeguarding, insurance and incident-response requirements for minors and vulnerable learners?
- What is the fair model for provider fees, sponsored lessons and need-based access without pay-to-rank?

## 9. Acceptance criteria for implementation

- One learner can select a practical capability goal and inspect a plan without receiving a universal score.
- At least two feasible routes or an honest no-availability state are represented.
- Provider claims show source, scope, verification state and last-check date separately.
- All stale, revoked, expired, mismatched and unknown-authority negative controls fail closed.
- A provider can correct or challenge a record without erasing its history.
- A practice session can be recorded privately, corrected by the learner, and exported.
- An independent assessor can record a scoped observation without automatically granting a credential or licence.
- The complete local-first journey can be replayed deterministically on an exact source revision.
- No production booking, payment, credential or statutory-authority behavior is implied by a documentation/fixture pass.
- A pilot report measures access, cost, safety, delayed transfer and learner outcomes against a fair incumbent baseline.

## 10. Research anchors

- South African Government, [Learner's licence](https://www.gov.za/services/driving-licence/apply-learners-licence), [Driving instructor registration](https://www.gov.za/services/services-organisations/driving-and-transport/register-driving-instructor), and [National Road Traffic Amendment Act 8 of 2024](https://www.gov.za/documents/acts/national-road-traffic-amendment-act-8-2024-english-afrikaans-10-dec-2024).
- South African Government, [Gauteng driving-school regulatory engagement, 21 October 2026](https://www.gov.za/news/media-advisories/government-activities/mec-kedibone-diale-tlabela-engages-driving-schools).
- QCTO, [assessment-centre policy overview](https://www.qcto.org.za/phone/for-assessment-centres.html) and [occupational qualifications policy](https://www.dhet.gov.za/NQF%20Directorate%20Documents/OQSF%20Policy%202021.pdf): formal occupational qualifications, practical learning and assessment/RPL boundaries.
- ILO, [Quality Apprenticeships Recommendation, 2023 (No. 208)](https://www.ilo.org/resource/other/r208-quality-apprenticeships-recommendation-2023), including structured on- and off-the-job learning, qualified assessment, learner protection and recognition of prior learning.
- ILO, [Designing Apprenticeships guidance for Africa, 27 May 2026](https://www.ilo.org/resource/training-material/designing-apprenticeships-guidance-note-practitioners-and-policy-makers-in-africa).
- OECD, [Survey of Adult Skills 2023](https://www.oecd.org/en/publications/do-adults-have-the-skills-they-need-to-thrive-in-a-changing-world_b263dc5d-en.html): literacy, numeracy and adaptive problem solving as foundations for daily and working life.
- W3C, [Verifiable Credentials Data Model 2.0](https://www.w3.org/TR/vc-data-model/), and 1EdTech, [Open Badges 3.0](https://standards.1edtech.org/open-badges/specifications/standards/v3p0): interoperability and credential format targets, not proof of the truth or quality of an achievement claim.

---

**Claim ceiling:** This RFC proposes an architecture and evaluation programme. It is not evidence that Praxis currently lists verified driving schools, validates instructors, provides booking, improves driving-test outcomes, or outperforms an existing platform.
