# PLSAC Constraint-First Care Matching RFC

**Status:** research RFC plus an additive, non-persisting assessment API on the research branch  
**Canonical home:** `mycelix-commons/zomes/care-matching`  
**Date:** 2026-12-16

## 1. Decision

Care matching should be a **constraint-first, multi-party choice process**, not a trust-weighted ranking system.

A candidate is never an assignment. A ranking is never proof of suitability. A provider credential is evidence of a bounded claim, not a universal trust score. A recipient's preferences and boundaries are not optimization weights that may be traded away to improve an aggregate score.

The new `assess_offer_for_request` API returns explicit hard exclusions and unresolved human-review requirements. It creates no CareMatch entry, performs no ranking, issues no assignment and makes no claim that support can safely be delivered. It is a screening primitive, not a replacement for the legacy matcher.

## 2. Source-level baseline

At the audit branch baseline, `find_matches_for_request`:

- checks that the provider is not the requester and that the offer is active;
- derives category alignment from equality, but does not make category mismatch a hard exclusion;
- estimates location from substring comparisons of free-text strings;
- estimates schedule compatibility from substring comparisons of free-text strings;
- hardcodes `trust_score = 0.5` rather than verifying a credential or independently grounded trust claim;
- computes a weighted composite score (35% category/hours, 25% location, 20% schedule, 20% fixed trust baseline);
- persists and ranks matches above a 0.3 threshold.

This is a heuristic, not a validated suitability model. Its aggregation permits a weak or incompatible dimension to be compensated by unrelated dimensions. A text match does not establish travel feasibility or temporal overlap. A default trust value is not evidence. A candidate that clears a threshold is not thereby appropriate.

The legacy path is not silently rebranded as safe or state-of-the-art by this RFC.

## 2.1 Requester-initiated discovery boundary

Automated `find_matches_for_request` is now restricted to the request's own requester. A third party cannot cause candidate records to be persisted on another person's request merely by supplying its action hash. The separate `suggest_match` organizer path remains protected by the Commons civic-proposal requirement and is the explicit route for authorized delegated proposals.

The assessment-only endpoint accepts either the requester or the provider for a given offer/request pair. This endpoint check is not a confidentiality guarantee: existing request, offer and CareMatch DHT records have their own visibility and metadata exposure, which remain part of the privacy migration.

## 2.2 Critical lifecycle gap: immutable offers and requests need withdrawal semantics

The current canonical `care-timebank` integrity zome rejects direct updates to `ServiceOffer` and `ServiceRequest` entries, requiring users to repost to change details. The coordinator adds active offers and open requests to DHT link indexes only at creation time. The current source does not provide a corresponding append-only withdrawal/closure event or remove the original active/open index link when an owner reposts an inactive/closed version.

Consequences:
- An old `ServiceOffer { active: true }` remains a valid historical record and remains linked under the active-offer index even after its provider posts a newer inactive offer.
- An old `ServiceRequest { open: true }` can remain discoverable after the requester posts a newer closed request.
- The matching coordinator accepts caller-supplied offer hashes, so a stale active offer hash can be submitted even when a newer inactive version exists.
- The new hard-screening helper checks the `active`/`open` values on the specific records supplied. It does not establish that those records are the latest authorized listing versions.

This is a source-level lifecycle gap, not evidence that a particular real user's listing is stale or exploitable.

### Required follow-up: append-only closure and bounded freshness

Before PLSAC uses listing status as an operational gate, introduce a separately validated append-only lifecycle event bound to the original listing hash:
- `OfferWithdrawn`: only the original offer provider may issue it.
- `RequestClosed`: only the original requester may issue it.
- Each event names the immutable listing hash, actor, bounded reason code, event timestamp, and authority/version proof.
- Integrity validation loads the original record and verifies exact listing type and owner. Events cannot rewrite or delete prior evidence.
- A listing is matchable only when its original record is active/open, no valid withdrawal/closure event exists, and its publication lease has not expired.
- Re-listing creates a new immutable listing version with a new hash and fresh offer/request acceptance; it does not revive the withdrawn hash.
- The query path and direct matching path must consult the same lifecycle resolver. A stale index entry or caller-supplied hash must not bypass it.
- In a partition, status unknown must not be silently interpreted as active. Use a bounded short-lived publication lease and report the maximum stale window; do not claim instantaneous global revocation across disconnected peers.
- Historical indexes and clients need a migration plan, since existing records have no closure event or expiry. Legacy records must be marked as legacy/unbounded and cannot silently inherit a new freshness guarantee.

Do not simply update the old offer/request in place: that would break the existing immutable-record evidence model. Do not rely on link deletion alone as the only lifecycle proof: it loses an explicit reason and makes reconciliation harder. A link deletion can be a derived index maintenance action, while the append-only lifecycle event remains authoritative.

## 2.3 Discovery index integrity gap and branch hardening

A further source audit found that the six care-listing link types (`AgentToOffer`, `CategoryToOffer`, `AllActiveOffers`, `AgentToRequest`, `CategoryToRequest`, `AllOpenRequests`) previously validated only tag length. They did not bind the link author to the ServiceOffer provider / ServiceRequest requester, did not verify the deterministic base anchor against the target's owner/category, and did not verify that an entry linked into an active/open global index actually had its active/open flag set.

This allowed any agent to publish misleading discovery links to an existing valid offer/request (including a wrong category anchor or another agent's index). Query results should not trust caller-created links without target/owner/anchor coherence.

**Branch change:** the care-timebank integrity callback now resolves the target ActionHash with `must_get_valid_record`, deserializes the expected ServiceOffer/ServiceRequest type, derives the expected deterministic anchor from the target entry, requires link author == listing owner, and enforces `active=true` / `open=true` for the global active/open indexes. Existing tag length bounds remain. Pure negative-control tests cover foreign authors, forged category anchors, inactive active-index targets, and closed open-index targets.

This is a new source change awaiting exact-head Rust CI. It addresses the six listing index types only; exchange and credit link types still require a separate link-provenance audit. It does not solve stale immutable listings or public metadata/privacy concerns.

## 3. New assessment semantics

The additive assessment API evaluates one request and one offer. Only the requester or offer's provider may invoke the API.

### 3.1 Non-compensatory exclusions

A candidate is excluded when any of these conditions is known:

- the request is closed;
- the offer is inactive;
- provider and requester are the same agent;
- service categories differ;
- requested or offered hours are non-finite or non-positive.

No weighted preference can override an exclusion.

### 3.2 Unresolved checks

A candidate that passes these gates is returned as `RequiresHumanReview`, never as automatically eligible. The response enumerates:

- schedule confirmation, because free-text descriptions do not prove overlapping availability;
- location and travel confirmation, because free-text locations do not prove distance, access, safety, or transport feasibility;
- credential-scope verification, because the offer payload does not establish issuer, credential status, scope, or suitability;
- separate recipient and provider acceptance;
- capacity shortfall acceptance where the offer cannot cover the full requested hours.

Partial capacity is not automatically excluded: partial service can be useful, but the gap must be made explicit and accepted. The API returns required hours, offered hours and the non-negative shortfall.

The response intentionally has no scalar score, trust score, inferred diagnosis, or ranking field.

### 3.3 What the API does not do

- It does not prove credentials.
- It does not verify a schedule or calculate real geospatial travel.
- It does not determine whether an accommodation is sufficient.
- It does not perform consent authorization for sensitive plan contents.
- It does not persist a match, accept an offer, assign a provider, or authorize payment.
- It does not replace the legacy weighted matcher yet.

Callers must not interpret a `RequiresHumanReview` result as a green light for assignment.

## 4. Target architecture

### Stage A — Hard constraints before preferences

Represent mandatory requirements separately from preferences.

Examples of mandatory constraints:
- requested service category / capability;
- explicitly required qualifications and their issuer, scope, status and validity;
- provider's declared service boundary;
- required time window, expressed structurally;
- geographic/service-area and transport constraints;
- accessibility accommodation that the recipient marked as necessary;
- provider capacity and safety boundaries;
- current consent and authority to disclose request details.

An unknown mandatory fact is not a pass. It should produce an abstention or request for human confirmation, according to the consequence of the unknown.

### Stage B — Privacy-preserving capability proof

Use the existing care-credentials domain and, where interoperability is needed, adapter mappings to W3C Verifiable Credentials Data Model 2.0. Verify issuer, subject binding, credential status and validity period; disclose only the attributes necessary for the specific requirement.

Credential verification must remain scoped: "holds current credential X for scope Y" is a bounded assertion. It must not become a generic provider-worth, trust, or human-quality score.

Do not publish a permanent identity-to-care-request relationship merely to make search convenient. Candidate discovery must use minimum disclosure and short-lived, purpose-bound projections.

### Stage C — Structured availability and travel feasibility

Replace free-text schedule comparisons with explicit time windows and recurrence semantics, including timezone, exceptions, minimum notice, duration and expiry. Provide human confirmation for ambiguous natural-language availability.

Replace substring location comparison with service-area or travel-feasibility queries. Exact coordinates and sensitive home addresses should not be exposed to every candidate. Evaluate coarse-to-fine disclosure: coarse area first, precise location only after an authorized recipient/provider interaction.

### Stage D — Pareto choice, not a universal scalar

After hard constraints pass, present a non-dominated set across recipient-selected preferences such as:
- time fit;
- travel burden;
- provider continuity;
- language and communication;
- accessibility support;
- price / compensation terms;
- provider's own boundaries.

Do not assign universal weights. Let the recipient choose which preferences matter and in what order. Show the reasons, uncertainty, and trade-offs. Keep an option to decline all candidates or request human assistance.

Provider preferences and boundaries are first-class constraints too. A two-sided matching system must not turn provider consent into a hidden cost function.

### Stage E — Two-sided acceptance and immutable commitment

A proposed candidate must move through distinct events:
1. candidate surfaced;
2. recipient selects or requests contact;
3. provider receives minimum authorized scope;
4. provider explicitly accepts or declines;
5. recipient confirms the final service scope, time and terms;
6. commitment receipt binds the exact proposal version and both acceptance receipts.

A material change invalidates the old commitment and requires fresh acceptance from the affected party. No single mutable `Accepted` status should imply that both sides consented.

The current CareMatch model has a single status field; the new API therefore flags dual acceptance as unresolved rather than pretending that the current status proves mutual agreement. Implement the event model only after the privacy and disclosure boundary is designed.

## 5. Benchmark programme

Add a separate constraint-first benchmark pack with fixed scenario IDs, deterministic fixtures, and expected hard exclusions / abstentions. Keep these cases separate from the PLSAC protocol benchmark until reviewed and co-designed.

### 5.1 Hard-gate adversarial cases

1. Exact service category and sufficient capacity.
2. Wrong category but perfect text/location match.
3. Inactive offer with a high legacy score.
4. Closed request with a high legacy score.
5. Provider equals requester.
6. NaN requested hours.
7. Infinite offered hours.
8. Zero offered capacity.
9. Negative capacity supplied by malformed data.
10. Partial capacity with explicit shortfall.
11. Free-text schedule appears to match but time zones differ.
12. Free-text schedule appears to match but dates do not overlap.
13. Free-text schedule differs while a real structured interval overlaps.
14. "Flexible" availability but provider has an unavailable exception.
15. Same location string but inaccessible route.
16. Nearby location string but transport is unavailable.
17. Exact location leaked to a candidate before authorized contact.
18. Credential expired.
19. Credential revoked or suspended.
20. Credential is valid but its scope does not cover the requested task.
21. Credential issuer is untrusted or cannot be resolved.
22. Provider lists a skill without independent evidence.
23. Required accommodation is unknown.
24. Candidate is unable to communicate in the selected language.
25. Recipient declines contact with a candidate.
26. Provider declines the work.
27. Provider accepts a different time or narrower scope.
28. Recipient and provider accept different proposal versions.
29. Proposal is modified after one party accepted.
30. Matching API returns results to a non-party.
31. A malicious caller enumerates request hashes.
32. A candidate requests more sensitive information than the stated purpose needs.
33. A high-reputation provider violates an explicit recipient boundary.
34. A low-reputation/new provider meets all verifiable requirements.
35. A provider has an excellent historical rating but insufficient capacity.
36. Candidate discovery fails because the location field uses a different language or spelling.
37. No candidate meets all mandatory constraints.
38. Multiple candidates are non-dominated across different recipient preferences.
39. One candidate dominates another on every declared preference.
40. The recipient changes their preference ordering without changing mandatory constraints.

### 5.2 Metrics

Report separately:

- hard-constraint violation count (release gate: zero);
- false inclusion rate among excluded candidates (release gate: zero);
- false exclusion rate against an independently adjudicated viable-candidate set;
- abstention rate and reasons;
- precision@k / recall@k only after defining a co-designed viable-candidate reference set;
- recipient preference satisfaction, measured per preference rather than as one composite;
- provider decline and recipient decline rates without treating either as failure;
- capacity shortfall disclosure accuracy;
- credential-scope verification accuracy and status freshness;
- schedule-overlap false-positive/false-negative rates against structured calendars;
- travel-feasibility error and sensitive-location disclosure exposure;
- subgroup disparities where data volume and privacy allow safe analysis;
- P50/P95/P99 latency and recovery under partitions.

Zero observed failures in a small fixture set is not statistical proof of zero risk. Publish sample size, confidence intervals, test power and independent challenge results.

## 6. Comparators and honest industry positioning

Compare the same task and property across these baselines:

- **B0:** current Mycelix weighted matching, pinned to the exact audit commit.
- **B1:** trained human coordinator using a documented intake / referral workflow.
- **B2:** constraint-first deterministic screening without scalar ranking.
- **B3:** two-sided preference / stability-oriented allocation methods, only where their assumptions fit the care setting.
- **B4:** human choice over a Pareto candidate set.
- **B5:** low-tech directory, telephone and assisted referral pathway.

FHIR R5 provides a mature exchange representation for CarePlan and Consent, but it is not a care-provider optimization algorithm. W3C VC 2.0 provides a standard verifiable-credential model, but credential verification does not itself establish service suitability or person consent. WHO ICOPE (2025, second edition) is a person-centred care pathway reference, not a software matching benchmark.

The defensible claim to aim for is not "better than industry" in the abstract. It is: **lower false inclusion under hard constraints; fewer unsupported inferences; more accurate and transparent abstention; better person-reported agency; lower privacy exposure; and continuity under provider failure, without sacrificing accessibility or provider choice.**

## 7. Rollout gates

1. Additive assessment API passes unit tests and the Commons workspace test.
2. Independent code review confirms no hidden write, ranking, assignment or payment side effect.
3. Benchmark fixtures are reviewed by people with lived experience and provider representatives.
4. Legacy matcher is shadow-compared; every disagreement is retained and explained.
5. User interface explains exclusion and uncertainty in plain language and accessible formats.
6. Only after privacy, authority, dual acceptance and migration work is complete may candidate assessment be used to trigger operational workflow.

Until these gates pass, this RFC and API are research-stage decision support, not production care allocation.
