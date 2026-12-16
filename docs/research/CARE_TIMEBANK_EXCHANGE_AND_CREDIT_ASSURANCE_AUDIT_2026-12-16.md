# Care-Timebank Exchange and Credit Integrity Audit

**Date:** 2026-12-16  
**Status:** source-level audit and follow-up design; not a penetration test  
**Canonical implementation:** `mycelix-commons/zomes/care-timebank`  
**Relationship to PLSAC:** exchange legitimacy, evidence qualification and credit accounting for support journeys

## Executive finding

The previous hardening addressed how offers and requests enter their discovery indexes. A separate assurance gap remains after a candidate becomes an exchange.

The current coordinator's `complete_exchange` accepts a `CompleteExchangeInput` carrying offer hash, request hash, provider, recipient, hours, category and notes; it constructs a `TimeExchange`, writes it, creates agent/offer/request index links and updates the two agents' time-credit records. The integrity validator checks that the entry author is one of the two named parties, the hours are finite/positive/bounded, the parties differ, new ratings are absent, notes are bounded and category syntax is valid.

However, the current `validate_create_exchange` path does not load the referenced `ServiceOffer` and `ServiceRequest` and compare:
- offer provider with exchange provider;
- request requester with exchange recipient;
- offer/request/exchange categories;
- listing state and the validity of those listing references;
- exchange hours against the offer's available hours and request's requested hours.

Thus the integrity layer validates a plausible exchange-shaped record, but not that it corresponds to the stated listings. This is a source-level consistency gap. It is not evidence that a real exchange was falsified or that a live-network exploit occurred.

## Findings

### P0 — Exchange references are not cross-validated

**Coordinator:** `complete_exchange` uses the supplied hashes and parties to construct a `TimeExchange`.  
**Integrity:** `validate_create_exchange` validates the shape and author/party relationship but does not retrieve the two referenced listings.

Required rule: exchange creation must load both records with `must_get_valid_record`, require ServiceOffer and ServiceRequest types, and validate provider/requester identity, category agreement, allowed listing state and capacity bounds. Unknown dependencies must defer via the Holochain validation dependency mechanism; missing or wrong-type references must not be treated as success.

Historical event time needs explicit semantics. A listing's current status should not be retroactively changed, but a new exchange should only be accepted against a valid listing state at the event's authorized time. Until append-only close/withdrawal events exist, active/open booleans alone cannot prove freshness.

### P0 — One party can author the initial exchange record

The current integrity condition accepts an exchange create when the action author is either provider or recipient. There is no second-party acceptance receipt in the exchange record or a required paired attestation in the create validator.

The system may require a community proposal through the coordinator's civic gate, but that does not itself prove the other party acknowledged the specific exchange terms, the service window, the amount or the delivery claim.

Required protocol: separate immutable provider and recipient attestations bind the same exchange proposal digest. A single party's claim is an allegation/attestation, not independently confirmed delivery. Missing recipient response is an explicit unknown, not automatic confirmation or denial.

### P0 — Exchange history links are not semantically bound

The current create-link callback for `AgentToExchange`, `OfferToExchange` and `RequestToExchange` checks tag length only. It does not confirm that:
- the target is a TimeExchange action;
- the agent anchor belongs to the provider or recipient named by that exchange;
- the offer anchor matches `exchange.offer_id`;
- the request anchor matches `exchange.request_id`;
- the link author is one of the exchange's two parties.

This is analogous to the listing-index provenance gap that has already been hardened for six offer/request discovery link types. It is not yet fixed for exchange links.

### P1 — Credit state is a mutable aggregate, not a proof-carrying ledger

`TimeCredit` stores aggregate balance, earned/spent totals and an updated timestamp. The integrity update transition enforces monotonic totals and arithmetic consistency, but it does not link each delta to a unique accepted exchange event or an idempotency key. The coordinator currently relies on the private `update_agent_credit` path being called from `complete_exchange`.

A stronger design should make immutable `CreditMovement` events authoritative and treat `TimeCredit` as a recomputable projection/cache:
- one unique movement ID per exchange and account/side;
- exact references to the exchange digest and its dual acceptance receipts;
- one earned movement for the provider and one spent movement for the recipient;
- deterministic idempotency and replay rejection;
- conservation and no-double-posting invariants;
- dispute/rollback represented by compensating events, never history rewrite.

This changes the assurance model from trusting an aggregate mutation path to independently verifying the event ledger.

### P1 — Credit index targets need identity binding

The `AgentToCredit` link callback also checks tag length only. The coordinator's `get_or_create_credit` reads the latest link from an agent-credit anchor, deserializes the target as TimeCredit, and returns the record without an explicit check that `credit.agent` equals the requested agent.

The private coordinator path is currently the normal writer, so this is not presented as a demonstrated public exploit. It is nevertheless a missing integrity/query invariant: the target credit identity and deterministic base anchor must agree, and consumers should verify the target's agent before trusting the projection.

### P1 — Notes may carry sensitive support data

TimeExchange notes are free text, length-bounded but not purpose-classified. If entries are public, ordinary exchange metadata and notes may expose support details. Treat detailed narrative as sensitive; keep it off public entries or encrypt it under a person-controlled disclosure policy. A public immutable evidence record should carry only opaque references, bounded reason codes and minimum event metadata.

## Partial follow-up committed on the research branch

A narrow defensive source change now covers the four existing exchange/credit index link types:
- `AgentToExchange`: target must be a TimeExchange; base must be either named participant's history anchor; link author must be one of the two parties.
- `OfferToExchange`: target must be a TimeExchange; base must match its referenced offer hash anchor; link author must be a party.
- `RequestToExchange`: target must be a TimeExchange; base must match its referenced request hash anchor; link author must be a party.
- `AgentToCredit`: target must be a TimeCredit; base must match the deterministic anchor derived from that credit's agent. The action author is not forced to be the account owner because the current complete_exchange path may initialize/update both parties' credits from one party's invocation.

Pure negative-control tests cover provider/recipient history anchors, foreign authors, mismatched offer/request anchors and credit-account anchor mismatch. This does not prove that the associated Offer/Request records are the right ones, that the exchange itself is legitimate, or that both participants accepted it. Those P0 findings remain open. The source change is awaiting exact-head Rust CI and multi-conductor link-op tests.

## Additional cross-record validation committed on the research branch

The exchange create-validation path now has an additive dependency-aware wrapper. It loads the referenced offer and request via `must_get_valid_record`, requires the entries to deserialize as `ServiceOffer` and `ServiceRequest`, then checks a pure cross-record predicate:

- exchange provider equals the immutable offer provider;
- exchange recipient equals the immutable request requester;
- exchange category equals both referenced listing categories;
- offer is active and request is open;
- exchange hours do not exceed either the offer's per-week capacity or the request's stated hours;
- completion timestamp does not predate either listing's creation.

The field-shape validation remains a separate pure function. Seven focused Rust tests cover the cross-record predicate. An additional action-time predicate rejects a completion timestamp later than the Holochain action that records it; a dedicated Rust test covers the future-time rejection and equality boundary. Missing dependency records defer through Holochain's dependency mechanism; resolved records of the wrong entry type are rejected.

**Qualification:** source is committed but current-head CI is pending. The predicate checks each exchange against listing fields; it does not aggregate prior exchanges, prove unused remaining capacity, establish latest listing state, or prove the parties accepted/delivered the service. The old listing lifecycle gap remains P0, and dual acceptance remains a separate protocol requirement.

## Proposed assurance architecture

1. **Listing resolution:** owner-issued append-only withdrawal/closure events, publication freshness and listing migration. Do not accept stale listing hashes as currently actionable.
2. **Exchange proposal:** exact provider, recipient, offer/request version, category, hours, scope, time window, terms and evidence policy; stable digest.
3. **Two-party acceptance:** separate provider and recipient signatures/receipts bound to the same digest; any material amendment produces a new digest and invalidates earlier acceptance.
4. **Delivery evidence:** provider attestation, recipient confirmation/contest, optional scoped independent verifier, and explicit unavailable/unknown states.
5. **Credit movement:** derive earned/spent effects only from a qualified exchange with the required acceptance/evidence policy. Immutable movements are idempotent and auditable.
6. **Index integrity:** validate Agent/Offer/Request-to-Exchange links and Agent-to-Credit links against the target record and expected base anchor.
7. **Privacy:** sensitive notes and direct identifiers are selectively disclosed; public links reveal no unnecessary relationship metadata.

## Non-compensatory release gates

- Zero exchange records referencing missing or wrong-type listing entries.
- Zero mismatch between provider and ServiceOffer owner.
- Zero mismatch between recipient and ServiceRequest owner.
- Zero category mismatch or capacity overstatement.
- Zero unilateral exchange claims represented as mutually confirmed delivery.
- Zero duplicate/replayed credit movements.
- Zero credit projection accepted with an agent/base identity mismatch.
- Zero historical exchange or credit event overwrite.
- Every credit change is traceable to a qualified, uniquely identified exchange movement.
- No support narrative or direct identifier in public DHT fields unless independently justified and explicitly authorized.

These are proposed release gates, not achieved measurements. They require fixture-based unit tests, multi-conductor validation, independent challenge and human review.

## Decision

Treat this as the next care-timebank P0/P1 workstream after the current listing-index integrity change is qualified. Do not implement only an isolated patch to the weighted matcher: exchange identity, dual acceptance, evidence and credit accounting are one integrity boundary. Keep TimeCredit as a projection until an immutable, replay-resistant movement ledger is designed and migrated.
