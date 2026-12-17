# LISE Effect Consistency Reference v0.1

This directory contains an independent, dependency-free Python history checker and a frozen corpus of 48 synthetic traces for the Luminous Interposition and Safety Envelope (LISE) effect-owner work.

## What is checked

The reference contract separates authority admission and one-shot durable reservation; leader term and fencing epoch; effect dispatch and provider delivery; provider outcome (applied, not applied, or unknown); and independent reconciliation after an ambiguous outcome.

The checker also searches for a legal sequentialization of concurrent reservation calls. It respects real-time precedence: if one call completes before another is invoked, the checker may not reorder them to manufacture a valid history. Exact retries may resolve to an existing reservation; changed operation identity or fingerprint must conflict.

The 48 traces include clean controls and adversarial cases for duplicate grants, crash boundaries, lost acknowledgements, provider uncertainty, retry/reconciliation, operation substitution, revocation, epoch drift, expiry, partitions, failover, stale leaders, snapshot rollback, outbox replay, provider deduplication, and approved parallel-work loss.

## Run

```sh
gzip -dc checker.py.gz > checker.py
python3 checker.py
python3 -m unittest discover -s tests -v
```

The frozen corpus is stored at `fixtures/histories.v1.json.gz`. Expected violation sets are authored in the fixture separately from checker output. Tests include metamorphic negative controls that mutate safe traces into unsafe traces. CI verifies fixture SHA-256 before running the checker.

## Claim ceiling

This is a reference model and conformance corpus, not a production distributed implementation. It does not implement consensus, a replicated durable store, real crash recovery, provider-side idempotency, or external effects. It cannot establish exactly-once effects in the general case. Its concurrency checker validates the abstract reservation histories in the bounded corpus; it does not prove an implementation linearizable.

Next required evidence belongs in the real owner adapter and fault-injected integration harness: durable fencing under partition/failover, backup/restore safety, provider idempotency semantics, and independent post-effect reconciliation. TLC/Apalache results are not claimed by this increment.

## Provider-enforced generation fencing (H49-H56)

A new independent reference model and eight frozen histories extend the #6193 consistency corpus. The model encodes the ordering requirement that a resource/provider durably activate a monotonic generation before a capability at that generation becomes spendable, and that every mutation path enforces the active generation.

H49-H56 cover split-brain leaders, a stale leader resuming after activation, cloned VM snapshots, local backup rollback, unavailable provider idempotency history, a gateway-only direct-route bypass negative control, provider-fencing unavailability, and authority unavailability. Read-only reconciliation remains available in the fail-closed availability cases.

Run the focused extension with:

```sh
python3 -m unittest discover -s tests -p 'test_provider_fencing.py' -v
```

H054 must detect `E_UNFENCED_DIRECT_ROUTE_EFFECT`. This is a deliberate counterexample showing that a gateway check is insufficient when a direct resource mutation path bypasses the generation gate.

The provider-fencing model is synthetic. It assumes the resource-owned monotonic generation register and provider idempotency history are durable and outside the local snapshot/restore failure domain. It does not implement consensus, authenticate provider receipts, prove route completeness, or establish real provider enforcement.


The H49-H58 provider-fencing corpus includes H57-H58 negative controls: rollback of the resource-owned generation register, and rollback of provider idempotency history after an effect. Both demonstrate that provider-side monotonicity and deduplication must survive the relevant backup/restore failure domain.

H059 separates provider/resource generation activation from receipt of the activation acknowledgement. An activated generation fences old capabilities immediately, but the authority must not issue new-generation capabilities until a read-only reconciliation verifies provider state and records the acknowledgement.
