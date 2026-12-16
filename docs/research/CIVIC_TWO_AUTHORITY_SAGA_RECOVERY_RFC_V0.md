# Civic Two-Authority Saga and Recovery RFC v0.2

**Status:** protocol proposal with local reference implementation; not production implementation  
**Date:** 2026-12-16  
**Related:** #6929, #6935, draft PR #6936

## 1. Authorities and invariants

Provider inventory and request allocation are separate serialization domains.

- The **request authority** owns the requested quantity and the aggregate amount assigned across all providers.
- Each **provider authority** owns the physical inventory for its lots and serializes holds, commits, cancellation and returns.

The hard invariants are:

1. Active request grants must not exceed the request quantity.
2. Provider held plus committed quantity must not exceed on-hand stock.
3. A request allocation must not be released until the provider has authoritatively cancelled the corresponding hold.
4. A provider must not commit without the exact request grant and bind.
5. A timeout is an unknown outcome, never evidence of commit, rejection, return or release.

Mycelix carries immutable evidence and authority provenance between those boundaries. It is not a globally serializable inventory database.

## 2. Canonical ordering: request intent first

The current canonical sequence is:

1. **Issue intent.** The request authority atomically records a bounded INTENT grant and a durable outbox message.
2. **Provider hold.** The provider consumes the intent, validates local lot authority and stock, then atomically records HELD inventory plus a hold receipt in its own outbox.
3. **Bind exact hold.** The request authority verifies the exact hold identity, lot, quantity, unit, provider and intent digest; it records HOLD_BOUND and emits BIND.
4. **Provider terminal decision.** The provider serializes BIND against CANCEL in its own local transaction. Exactly one terminal outcome wins: COMMITTED or CANCELLED.
5. **Request finalization.** The request authority consumes the authenticated terminal receipt. A commit receipt produces COMMITTED. A cancellation receipt with the exact grant and fencing generation produces RELEASED.

The provider must not create a new hold without a prior request intent. This avoids reserving scarce stock for a request that has never been admitted by its request authority.

## 3. Cancellation and fencing

Cancellation is a protocol, not a timeout side effect.

- Before a hold arrives, the provider persists a tombstone for the grant. A delayed intent for that grant is rejected.
- After hold but before bind, cancellation releases held stock locally and returns a cancellation receipt.
- After bind, the provider database serializes cancellation against commit.
- If commit wins, the request allocation remains committed.
- If cancellation wins, the provider releases the hold and persists a fenced terminal tombstone. The request authority releases its allocation only after receiving and recording that exact cancellation receipt.
- If the provider is unreachable, the request remains ABORTING and its amount stays allocated.

No timer, DHT non-observation, lost acknowledgement, expired browser session or coordinator restart independently releases either side.

## 4. Transactional outbox/inbox semantics

Each authority performs its own local transaction:

- authenticate and validate command against its durable state;
- compare the expected revision / fencing epoch;
- update the local projection;
- append an immutable event;
- enqueue any outgoing message;
- commit all of those effects together.

The receiver records its inbox identity and local effect in one local transaction. The sender marks the outbox message published only after the receiver acknowledges its commit. Delivery is at least once; exact replay must be a no-op. Reuse of the same message ID with changed intent must be rejected.

There is no cross-database ACID transaction. Recovery depends on durable local commits, idempotent inbox processing, outbox replay, explicit terminal receipts and reconciliation.

## 5. Receipt security

A message digest can detect accidental mutation and support deterministic identity; an unkeyed SHA-256 digest is not a signature and does not authenticate the claimed sender. Production requires canonical serialization, authenticated issuer keys, signature verification, delegated authority scopes, key rotation/revocation and independent verification. The local SQLite reference does not implement these cryptographic controls.

## 6. Holochain boundary

Holochain should anchor authored actions, author binding, addressable dependencies, provenance and validation of deterministic claims. It should not be used as a global inventory lock based on changing DHT link collections. The request and provider authorities retain their own serializable local transaction boundaries; DHT propagation and local commit are measured independently.

The original public Emergency Resources author-binding mismatch is still a static-source hypothesis. The two-conductor Sweettest in PR #6936 has not been executed. No runtime exploit or Holochain behavior is claimed.

## 7. Qualification boundary

This RFC is paired with the 0.12 local reference: two independent SQLite files on one host, in-process message relay, transactional local inbox/outbox, and process termination/reopen at five local commit boundaries. That is local process-restart evidence only. It is not a real broker, a network partition test, multi-host failover, physical custody evidence or production authentication.

The companion explicit-state Python exploration checks a finite two-provider abstraction (48 reachable states / 68 transitions). The TLA+ model and TLC config are published for review, but **TLC has not been run**. Bounded model exploration is not an unbounded proof or implementation verification.

## 8. Falsification

Reject or redesign this protocol if reconciliation causes unacceptable service delay, pending allocations strand scarce resources for too long, providers cannot verify delegation independently, or operational burden makes the system less reliable than a single-owner transactional service. Safety gates cannot compensate for failure to deliver service in practice.
