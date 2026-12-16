# Civic Inventory Authority and Request Allocation RFC v0.1

**Status:** research proposal; not production implementation  
**Date:** 2026-12-16  
**Related:** #6929, #6935, draft PR #6936

## 1. Problem

Civic Emergency Resources needs to distinguish three facts that are currently too easy to collapse:

1. a provider claims it can meet a request;
2. the provider has reserved and physically moved a resource;
3. the request's underlying need has been resolved.

A provider-authored fulfillment assertion should not rewrite a requester-authored request. Nor should an append-only DHT event be treated as proof that inventory was atomically reserved.

The existing PR #6936 investigates the candidate coordinator/integrity author mismatch. That finding remains a static-source hypothesis until its exact-head two-conductor Sweettest passes a same-author positive control and independently observes the cross-agent result after DHT consistency.

## 2. Architectural decision: two serialization authorities

There are two independent conserved quantities:

**Provider lot inventory.** The provider, or an expressly delegated inventory authority, serializes holds and physical movements for each lot. It owns the truth of on-hand, reserved, in-transit, received, returned and lost quantities.

**Request allocation.** The request authority serializes the aggregate amount assigned across all providers. It prevents two providers from each accepting the full outstanding request.

A system that solves only one invariant remains unsafe: provider-local stock locks do not prevent aggregate request over-allocation, while a request-side allocation cap does not prevent one provider from promising the same stock twice.

Mycelix coordinates signed authority, receipts, evidence references, disputes and independent verification between these boundaries. It is not a global warehouse database or a global serializable stock lock.

## 3. Holochain boundary

Holochain validation should verify authored immutable actions, author binding, deterministic dependencies, policy version and verifiable authority proofs. It must not decide remaining stock by querying changing global link collections.

Holochain's documentation describes the risk of validators observing different mutable collections and states that multi-action writes are not validated as one combined atomic transaction. Countersigning coordinates a shared write across participating source chains, but the documentation explicitly says it is not a double-spend prevention mechanism.

Therefore:
- provider stock commitment must be serialized by the provider's durable transactional system or a separately qualified single-writer inventory sequencer;
- aggregate request allocation must be serialized by the request authority's durable transaction or single-writer request ledger;
- Mycelix DHT records should distribute immutable, independently checkable receipts and provenance;
- DHT propagation and local inventory commit are separate observations;
- if the provider's authoritative sequencer is unavailable, cached availability may be displayed as stale information or a non-binding offer, never as a hard reservation.

Sources:
- https://developer.holochain.org/concepts/7_validation/
- https://developer.holochain.org/build/validation/
- https://developer.holochain.org/build/dht-operations/
- https://developer.holochain.org/concepts/10_countersigning/

## 4. Records

### Provider inventory event stream
For each lot, append:
- LotRegistered
- ReservationCreated
- ReservationReleased
- Dispatched
- Received
- ReturnedToInventory
- LossRecorded
- CountAdjustment (future; requires dual control and evidence)

Each event binds lot, unit, action author, scoped authority, revision, prior event digest, idempotency key, quantity, evidence reference and policy/schema version. An actor ID or owner string supplied by a client is not proof of authority.

### Request allocation event stream
Append:
- AllocationPendingProviderCommit
- AllocationCommitted
- AllocationReconciliationRequired
- AllocationReleased

Pending and reconciliation-required allocations continue to count against the request. A provider hold receipt is uniquely bound to one allocation grant. A production verifier must validate the receipt's issuer, provider organization, lot, reservation, request, quantity, unit, revision, policy and expiry. A non-empty receipt string is not sufficient.

### Fulfillment and human outcome
Keep the following as distinct facts: provider offer, inventory hold, request allocation, provider commit, dispatch, beneficiary receipt, provider fulfillment assertion, independent determination and underlying need resolution. A delivery assertion is not independent verification; even verified delivery does not automatically mean the human need is resolved.

## 5. Cross-authority protocol

The protocol is a saga with explicit uncertainty, not a distributed ACID transaction:

1. Provider advertises a time-bounded offer. Offer is not inventory reservation.
2. Provider inventory authority performs revision-checked hold and returns a signed receipt bound to request, provider, lot, reservation and quantity.
3. Request authority verifies the hold receipt and performs a revision-checked aggregate allocation. The allocation binds that exact receipt.
4. Provider verifies the request grant and finalizes its hold, returning a signed commit receipt.
5. Request authority records the provider commit receipt. Until it is observed, the allocation remains pending or reconciliation-required.
6. Dispatch, receipt, loss and return are recorded as separate physical events.
7. Allocation capacity is released only after a verifiable provider-side release event proves the hold was released before dispatch or that physical stock was actually returned.

Timeout rules:
- a timeout is unknown, not failure or success;
- if the provider hold may have succeeded, provider stock remains held until the request authority's idempotent operation status is reconciled;
- if the request allocation may have succeeded, its quantity remains allocated until provider commit or a verified terminal release is established;
- retries use the same idempotency key; changed intent under that key is rejected;
- no unilateral timer may release one side while the other side could still accept a stale grant. Leases require expiry/fencing semantics enforced by both authorities; otherwise retain the uncertain state.

This deliberately trades some availability and temporary stock lock-up for safety. Measure that cost rather than hiding it.

## 6. Transaction contract

Within one provider database transaction, atomically:
1. authenticate actor and delegated scope;
2. check expected lot revision;
3. verify status, unit and available quantity;
4. append event;
5. update lot/reservation projections;
6. insert idempotency-key binding;
7. increment revision;
8. commit or roll back all steps.

The request authority performs the analogous CAS against requested quantity minus all active/pending allocations. These are two independent transactions; saga recovery must handle every crash boundary.

A relational baseline can use a conditional update plus unique idempotency constraint and event insert in one transaction. A stale revision/serialization conflict must return a retryable conflict; a blind read-then-write is not sufficient.

## 7. Privacy and authority

Keep health, benefits, case notes and precise beneficiary locations in protected source systems unless a specific lawful and necessary sharing basis exists. Replicate minimal references, commitments, policy/authority provenance and event digests. Enforce row/column/field-level access inside the source system as well as at the application boundary.

A delegated capability must bind actor, issuer authority, organization, object, operation, quantity/unit, purpose, geography, time window, policy version and revocation epoch. A structurally valid credential is not automatically authority to commit a particular lot.

## 8. Qualification boundary

The in-memory reference models in the CivOS 0.9.0 companion package exercise provider stock conservation, request-side aggregate allocation, idempotency, hold-reference uniqueness, reconciliation states and hash-linked event histories. They are not durable SQL transactions, signed receipt verification, cross-database atomicity, distributed consensus, Holochain execution or physical custody evidence.

No production zome behavior, inventory safety, cryptographic authority or service outcome is claimed. The exact-head two-conductor test in PR #6936 remains a separate required gate.

## 9. Falsification

Reject or narrow this design if local authority boundaries cannot meet provider availability requirements, provisional holds create unacceptable lock-up, reconciliation cost outweighs cross-institution assurance, receipt verification cannot be operationalized, or beneficiaries cannot meaningfully contest false delivery assertions.
