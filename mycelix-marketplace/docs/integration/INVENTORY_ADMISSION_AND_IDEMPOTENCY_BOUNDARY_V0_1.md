# Inventory admission and purchase idempotency boundary v0.1

**Date:** 17 December 2026  
**Status:** Source-backed gap analysis and proposed protocol; no distributed reservation integration is claimed  
**Related work:** PR #7030 deterministic reservation reducer; PR #7028 stale/conflicted listing purchase guard; PR #5309 local listing revision reads

## 1. What the current source establishes

### PR #7030 — pure inventory reducer

The new `ReservationLedger` is a deterministic local state machine over an ordered event sequence:

- `Reserve` binds an intent ID, listing revision and quantity.
- `Release` returns an active reservation to available capacity.
- `Consume` transitions an active reservation to consumed and decrements remaining capacity.
- `SetCapacity` rejects a capacity lower than active reservations.
- Repeated identical reservation and terminal events are idempotent.
- A conflicting event with the same intent ID is rejected.
- Tests explicitly demonstrate that two differently ordered concurrent reservation proposals can produce different accepted reservations.

The source comments are correct: the reducer does **not** provide distributed admission. It assumes an admissible ordered evidence stream has already been chosen by a higher-level authority/frontier protocol.

### PR #7028 — listing revision guard

The transaction coordinator now:
- resolves the submitted Listing action through `get_listing_revision_state_v1`;
- requires the submitted hash to equal the unique locally observed single head;
- rejects malformed snapshots, stale hashes and concurrent heads;
- validates Active status, positive quantity, seller identity and total-price arithmetic.

It explicitly does **not** establish global DHT convergence or authoritative stock reservation.

### Remaining purchase gap

The current `create_transaction` path compares requested quantity with the listing's `quantity_available` field. That value is seller-authored Listing data; it is not a committed decrement/reservation. The input also has no durable client idempotency key or reservation receipt reference.

Therefore the source currently supports:
- stale/local-conflict listing rejection;
- quantity and arithmetic validation at transaction creation;
- a deterministic reducer that can model reservation transitions when given an ordered event stream.

It does not yet prove:
- concurrent buyer admission cannot oversell;
- retries cannot create duplicate transactions;
- the seller has accepted a reservation;
- a reservation belongs to an exact Offer revision, fulfilment location and terms digest;
- an expired or revoked reservation cannot be consumed;
- "available" is globally current or reserved.

## 2. Paradigm: seller-authoritative admission, not a global availability counter

A decentralized marketplace does not need one global inventory database. It needs one clearly declared authority for each commercial Offer and a verifiable admission protocol for that Offer's capacity.

### Authority scope

Use a composite scope at minimum:

`(seller_agent, offer_ref, offer_revision, inventory_epoch, fulfilment_scope)`

Do not key inventory solely by a product title, product family, Listing root or SKU without the seller offer and scope. Different sellers offering the same variant have independent capacity and reservation authority.

### Reservation intent

A reservation request should bind:

- globally unique or buyer-scoped `client_intent_id`;
- buyer agent identity;
- seller/Offer reference and exact Offer revision;
- product variant and quantity;
- currency, price/quote and exact terms digest;
- fulfilment/location scope;
- expiry/lease policy;
- policy version and idempotency protocol version.

A retry with the same intent and identical immutable fields returns the prior outcome/receipt. Reusing an intent ID with changed offer, revision, quantity, price or terms is a conflict, never an update.

### Admission flow (proposed)

1. **Discover:** read public listing and revision snapshot. Display that these are local observations only.
2. **Request quote/reservation:** submit an explicit intent to the named seller's Offer authority.
3. **Serialize:** the seller authority applies the reducer to its admissible ordered ledger, with a monotonic authority epoch/frontier. Concurrent requests cannot each assume the same remaining capacity.
4. **Issue receipt:** seller authority returns a reservation receipt bound to intent ID, exact Offer revision, quantity, location scope, terms digest, policy version, authority sequence and expiry.
5. **Create transaction:** transaction creation references the exact reservation receipt. A plain listing quantity check is not a substitute.
6. **Reconcile:** after an indeterminate write or timeout, query by idempotency key/intent ID before retrying. Never generate a new intent merely because the response was lost.
7. **Terminal outcome:** commit/consume or release with the same reservation identity. Repeated identical terminal operations are idempotent; cross-terminal transitions conflict.
8. **Expiry/revocation:** seller authority records expiry or revocation as a first-class state, with an explicit rule for whether a reservation can be extended or reissued.

If the seller authority is offline, the UI may say "request pending" or "authority unavailable"; it must not say "reserved" or "purchase confirmed".

## 3. Authority topology choices

| Design | Strength | Limitation | Recommended use |
|---|---|---|---|
| Seller source-chain authority | Natural single writer per seller Offer; auditable sequence; no platform-wide stock owner | Seller must be reachable; per-seller authority is a trust/availability dependency | First production admission path |
| Seller-operated replicated authority group | Can improve seller resilience | Requires explicit quorum/leader/epoch protocol; forks must fail closed | Later, for high-availability sellers |
| Shared central inventory service | Simple serialization and low latency | Introduces a central service/administrator and weakens sovereignty | Optional merchant integration, not default architecture |
| DHT uniqueness link / public counter | Easy to publish | Concurrent writes are not global compare-and-swap; duplicate claims can coexist | Discovery projection only, never admission |

A deterministic reducer is useful in every design, but it is not itself the admission protocol.

## 4. Failure semantics

- **Request timeout before a receipt:** state is indeterminate; query the same intent ID.
- **Receipt exists, transaction not yet created:** the reservation remains held until its declared expiry/terminal policy.
- **Transaction create timed out:** reconcile transaction by intent/reservation reference before retrying.
- **Offer revision changes after reservation:** apply the explicit policy bound to the receipt; never silently migrate the reservation to the new revision.
- **Two buyers race:** the seller authority orders/serializes the requests; total admitted reserved quantity must not exceed the authority's capacity for that epoch/scope.
- **Seller authority partition:** no new authoritative reservation receipt; never accept a second independent authority as a fallback without an epoch/fencing protocol.
- **Cancellation:** release only the exact active reservation, not all reservations sharing a listing root.
- **Consumption replay:** an identical replay is idempotent and cannot decrement capacity a second time.
- **Conflicting intent reuse:** reject and preserve the original request/receipt.

## 5. Required benchmark and adversarial tests

| Test | Fixture | Release target |
|---|---|---|
| Same-intent replay | submit identical reserve 100 times | one reservation identity; remaining capacity changes once |
| Intent collision | same intent ID, changed quantity/offer/terms | deterministic conflict |
| Capacity race | 100 simultaneous requests against capacity 5 | total admitted quantity never exceeds 5 |
| Duplicate terminal replay | release/consume repeated after lost response | no double release/decrement |
| Cross-terminal race | release and consume both proposed | one admissible terminal outcome; other conflicts |
| Stale Offer revision | receipt for revision n, current Offer revision n+1 | explicit policy outcome; never silently bind |
| Wrong fulfilment scope | reservation for region A, buyer requests region B | reject/missing authority |
| Expired receipt | consume after expiry | reject unless an explicit extension receipt exists |
| Seller unavailable | reservation authority unreachable | no reservation/confirmation success |
| Lost response | durable commit succeeded but client timed out | query same intent finds committed result |
| Replay after reopen | browser reloads after indeterminate result | stable reconciliation; no new intent auto-generated |
| Reducer permutation | same event set, different order | record order-dependence; admission layer supplies authoritative order |

Proposed hard gates:
- zero over-admission in the bounded race corpus;
- zero duplicate capacity transitions on idempotent replay;
- zero cross-Offer or cross-location reservation binding;
- zero false "reserved" or "purchase confirmed" UI states;
- 100% indeterminate-operation reconciliation in the deterministic failure-injection corpus.

These are release targets, not measured results.

## 6. Industry comparison

Amazon and other centralized marketplaces can serialize inventory through platform-controlled services and warehouses. Mycelix should not claim equivalent global inventory consistency merely because its reducer is deterministic.

The differentiating model is **merchant-owned, verifiable capacity authority**:
- each seller controls the Offer and capacity scope;
- a buyer can inspect the authority, receipt and expiry;
- the platform does not become universal inventory custodian;
- optional replicated seller authorities can be added without turning public DHT links into stock truth.

The trade-off is explicit: seller availability and authority reachability become visible operational factors. This must be measured rather than hidden.

## 7. Integration gates

- Preserve the existing reducer as a pure deterministic module.
- Add versioned reservation and receipt domain types only after choosing the authority topology.
- Add integrity entry types and coordinator functions with exact seller/Offer binding.
- Reconcile the source-chain sequencing / fencing mechanism under concurrent calls.
- Add an idempotency query endpoint before enabling automatic retry.
- Link transaction creation to the reservation receipt and exact terms digest.
- Add two-agent conductor tests and failure injection. Pure unit tests are insufficient.
- Keep public listing quantity as an observation until an authoritative reservation receipt exists.
