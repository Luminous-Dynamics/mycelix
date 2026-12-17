# Person-Led Support & Accessibility Continuity (PLSAC)

**Status:** Research RFC; proposed protocol for existing Commons care capabilities  
**Date:** 2026-12-15  
**Placement:** `mycelix-commons` care domain plus existing shared authority, identity, provenance and continuity protocols  
**This RFC does not propose a new care hApp.**

## 1. Purpose

PLSAC coordinates support without turning the person receiving support into a passive object of institutional workflow.

It must preserve:
- the person's choice of goals, providers, supporters and communication method;
- supported decision-making without assuming that a family member, caregiver, guardian or institution automatically has authority;
- the provider's right to define boundaries and decline an assignment;
- explicit, scoped, revocable and time-bounded consent;
- continuity when a provider, organization, network or device becomes unavailable;
- accessible recourse and evidence correction;
- privacy by default.

PLSAC is not a clinical decision-support system, diagnosis registry, universal disability profile, insurance product or reputation system.

## 2. Constitutional invariants

1. **Agency first:** support plans are authored, reviewed or explicitly accepted by the person concerned, using supported/assisted decision-making where requested or required.
2. **No inferred consent:** kinship, care-circle membership, household membership, past participation or an identity relationship alone does not grant authority.
3. **Purpose limitation:** every disclosure and operation is bound to a purpose, subject, data class, recipient, operation, time window and revocation state.
4. **No coercive scoring:** diagnosis, disability, wellbeing, care burden, service usage, productivity or refusal must not become an eligibility or reputation score.
5. **Provider agency:** no provider is silently assigned; the provider must explicitly accept the service scope and time window.
6. **No false fulfillment:** a plan, offer, match, payment, provider log or elapsed time is not proof that support was delivered or achieved its intended outcome.
7. **Append-only event history:** delivered sessions, consent receipts, referrals, complaints and corrections are never overwritten; later records supersede or contest earlier records by explicit linkage.
8. **Accessible recourse:** a person can request correction, appeal, advocate assistance or human review through accessible digital and non-digital channels.
9. **Emergency exception is narrow:** emergency access requires a valid mandate, defined scope, expiration, reason, notification and post-event review. It cannot create an enduring consent grant.
10. **Institutional continuity:** pending requests, commitments and appeals survive provider exit or institutional failure without copying the person's entire history to a successor.

## 3. Core protocol objects

These are semantic objects, not a mandated one-zome-per-object layout.

### 3.1 SupportPlanVersion

- stable plan identifier and version;
- person/recipient reference;
- person-authored goals and preferences;
- selected communication and accessibility methods;
- support needs and tasks, minimized to what a provider needs;
- allowed/declined providers or service boundaries where the person chooses to record them;
- selected supporters and their exact mandate scope;
- review/expiry time;
- supersedes link to prior version;
- recipient acceptance receipt or qualified representative authority;
- disclosure policy and data classification.

Avoid free-text diagnosis or sensitive narrative in shared DHT records. Store sensitive fields in private/encrypted channels with explicit recipient controls. Public commitments must not expose identity, diagnosis, location, schedule or care narrative.

### 3.2 ConsentGrant and ConsentReceipt

A grant binds:
- grantor and subject;
- recipient/custodian;
- purpose;
- data classes and operations;
- scope/field-level limitation;
- start and expiry;
- delegation policy;
- revocation status and effective time;
- policy/version under which it was granted;
- receipt hash and actor signature.

A receipt is not a blanket permission. Revocation blocks future access/dispatch; it cannot recall data already lawfully disclosed, so onward-use obligations and audit records must be explicit.

### 3.3 ProviderOffer and ProviderAcceptance

An offer includes:
- provider's identity and relevant credential claims;
- scope the provider is willing to provide;
- availability window and capacity;
- exclusions and boundaries;
- accessibility accommodation the provider can support;
- rate/payment terms if applicable;
- validity and expiry.

A match is a suggestion, never an assignment. Acceptance by the provider and recipient are separate events. Material changes create a new offer or new plan version and require the relevant parties to accept again.

### 3.4 ServiceEvent

Use explicit event types:
- proposed;
- accepted;
- started;
- partially delivered;
- delivered (provider attestation);
- received/confirmed (recipient attestation);
- cancelled;
- provider unavailable;
- recipient unavailable;
- no-show;
- contested;
- corrected;
- independently reviewed.

Do not automatically infer fraud, fault or breach from a no-show, missed deadline, or missing digital confirmation. Network or accessibility failure may explain missing receipts.

### 3.5 OutcomeEvidence

Keep evidence dimensions separate:
- provider's delivery attestation;
- recipient's experience/confirmation, which may be unavailable or withheld without penalty;
- independent verifier's scoped attestation, only when appropriate;
- instrument/sensor observations and their known limitations;
- contested evidence and response;
- provenance and custody;
- verification status and uncertainty.

No single party's record should silently qualify its own claim. Recipient non-response is not automatically acceptance, rejection or proof of non-delivery.

### 3.6 ContinuityTransfer

A transfer includes:
- source and receiving provider/organization;
- person-controlled transfer authorization;
- exact minimal data set;
- active support plan version and relevant current consents;
- pending requests, accepted commitments and deadlines;
- open disputes/appeals and receipt hashes;
- proof of recipient notice and receiver custody;
- revocation/expiry of transfer access.

Consent is rechecked at dispatch and at recipient receipt. If consent expires before dispatch, the transfer defers. No global “export all care data” operation.

### 3.7 SupportDispute and Remedy

A complaint or allegation is not an adjudicated finding. Keep:
- reporter's allegation;
- evidence submitted and custody;
- notice to the other party;
- response opportunity;
- reviewer mandate and conflict-of-interest check;
- independent determination, if reached;
- uncertainty or unresolved status;
- appeal;
- remedy and fulfillment evidence.

A report must never automatically slash reputation, change a party's governance tier or enrol either party in restorative processes. Restorative participation is voluntary.

## 4. State transitions

A minimal service journey:

`Draft -> Proposed -> RecipientAccepted -> ProviderAccepted -> Scheduled -> Started -> ProviderAttested -> RecipientConfirmed`

Alternative states:
- `Withdrawn`
- `Expired`
- `ProviderUnavailable`
- `RecipientUnavailable`
- `PartiallyDelivered`
- `Contested`
- `Corrected`
- `Reviewed`

This is not a single linear enum in implementation. Separate sub-state machines should be used for plan version, consent, provider offer, service event, dispute and continuity transfer. A plan may remain active while a particular offer expires; a dispute must not erase the service event.

## 5. Placement in the existing repository

- Commons `care-plans`: plan versioning, recipient acceptance and provider acceptance; do not duplicate the existing zome.
- Commons `care-matching`: optional transparent discovery suggestions. Remove ranking as an eligibility gate; preserve direct/manual paths.
- Commons `care-timebank`: resource/offer exchange and time credits; time credit is not a measure of human worth or service quality.
- Commons `care-circles`: voluntary support coordination, no automatic authority inheritance.
- Commons `care-credentials`: credential claims with issuer, scope, expiry and revocation; possession of a credential does not prove suitability for every task.
- Commons `boundary-contracts`: explicit mutual scope and exclusions; bilateral version acceptance; allegations separated from findings.
- Commons `wellbeing`: private self-report and opt-in aggregates only; never feed wellbeing metrics into eligibility, reputation or governance tiers.
- Hearth `hearth-care`: household schedules, swaps and meal planning. Integrate through limited invitations; it does not become the source of formal care consent.
- Shared protocols: Rights & Recourse, Institutional Continuity, Evidence-Bearing Obligations and Mutual Resilience & Risk Commons.
- Health/FHIR adapters: interoperability with clinical systems where required; clinical judgments remain with appropriate professionals and governance.

## 6. Privacy architecture

- Private-by-default sensitive support content.
- Public DHT contains only non-identifying, non-sensitive commitments or references after linkability review.
- Do not hash a diagnosis, identity, schedule or location and assume the hash is anonymous.
- Avoid content-bearing public anchors and enumerable indexes.
- Use pairwise identifiers where compatible with identity requirements.
- Separate public credential status from protected personal history.
- Enforce purpose/recipient/operation checks at the read boundary, not just in UI.
- Test correlation across care, health, Hearth, mutual-aid and identity datasets.
- Record access disclosures without making audit logs a new personal-data leak.
- Plan migration for historically public records; changing a new entry definition does not erase old DHT data.

## 7. Accessibility and supported decision-making

- Target WCAG 2.2 AA for user interfaces and test assistive-technology flows.
- Provide keyboard, screen-reader, plain-language and low-bandwidth experiences.
- Support phone, paper, in-person or advocate-assisted initiation and contest where appropriate.
- Never require a smartphone or high-assurance digital identity to ask for help.
- Keep communication preference person-controlled and revocable.
- Do not infer incapacity from diagnosis, disability, speech style, low digital literacy or lack of response.
- A representative's mandate must be explicit, limited, current and contestable. The person's own will/preferences remain central.

## 8. SOTA and standards alignment

PLSAC should interoperate with rather than replace:
- CRPD Article 19 and General Comment No. 5 for independent living and community inclusion;
- South Africa's White Paper on the Rights of Persons with Disabilities and its person-centred/self-directed support direction;
- WHO ICOPE pathways for older-person integrated care;
- HL7 FHIR CarePlan, Consent, Task, Provenance and related resources where clinical exchange is required;
- W3C credentials for issuer-verifiable claims;
- WCAG 2.2 for accessibility;
- NIST privacy engineering and privacy risk management.

References:
- CRPD Article 19: https://www.un.org/development/desa/disabilities/convention-on-the-rights-of-persons-with-disabilities/article-19-living-independently-and-being-included-in-the-community.html
- South African White Paper: https://www.gov.za/documents/white-paper-rights-persons-disabilities-official-publication-and-gazetting-white-paper
- WHO ICOPE: https://www.who.int/publications/i/item/9789240103726
- HL7 FHIR: https://hl7.org/fhir/
- WCAG 2.2: https://www.w3.org/TR/WCAG22/
- ILO Care Economy: https://www.ilo.org/topics-and-sectors/care-economy

## 9. Benchmark gates

Promotion is blocked by any of:
- unauthorized support-plan/session disclosure;
- plan-term/authority change without a new accepted version;
- historical service-event overwrite;
- implied consent from family, circle or provider status;
- one-party acceptance represented as bilateral agreement;
- allegation triggering sanction or adverse finding;
- unconsented restorative enrollment;
- support denial solely because identity or network is unavailable;
- use of wellbeing/disability/service history to determine reputation or governance standing.

Measure:
- time to first appropriate, accepted offer;
- false exclusion and false match rates by subgroup;
- service coverage and continuity after provider exit;
- consent revocation propagation and stale access;
- P50/P95/P99 event/appeal latency;
- accessibility task completion with keyboard, screen reader and assisted channels;
- metadata linkability and re-identification risk;
- provider and recipient control/withdrawal rates;
- no-show, cancellation, partial-delivery and dispute rates;
- burden imposed on recipients and unpaid carers.

Use matched baselines: current Mycelix care workflow; human/manual caseworker coordination; FHIR-native workflow for clinical cases; GovStack/OpenG2P-style service-delivery workflow for public benefits; direct directory/phone assistance for offline cases. Publish per-scenario and subgroup outcomes with confidence intervals. Never collapse dignity, access and privacy into one compensating score.

## 10. Qualification boundary

This RFC is a design proposal, not proof of CRPD compliance, clinical safety, WCAG conformance, data protection compliance, or production readiness. These require legal review, lived-experience co-design, security/privacy review, independent accessibility testing, multi-conductor integration tests and field validation.
