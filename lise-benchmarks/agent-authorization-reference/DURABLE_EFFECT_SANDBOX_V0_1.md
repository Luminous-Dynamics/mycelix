# LISE durable effect sandbox v0.1

## Purpose

This is a test-only fault harness around the actual ResourceOwnerV1 admission path in effect_boundary.rs. It tests the boundary the in-memory reference does not cover: durable owner reservation, process restart, local writer exclusion, provider-side deduplication and uncertain outcomes.

No production capability minting path is introduced. The harness uses only the existing cfg(test) owner-grant constructor.

## Mechanism

- The owner journal is append-only JSONL. Each reservation record binds the owner, exact request, owner sequence and capability nonce.
- A successful Reserved result is returned only after the record has been appended and File::sync_all has completed. A persistence error poisons the current harness instance and returns Indeterminate; callers must not dispatch on that result.
- A same-host POSIX flock(LOCK_EX | LOCK_NB) prevents a second process from opening the same journal as another writer. A torn or malformed journal tail fails closed rather than silently dropping a possibly-consumed nonce.
- The fake provider maintains a separate durable idempotency journal. The key is owner + operation ID; the stored fingerprint covers the full immutable request. Exact retry returns AlreadyApplied; changed request under the same key returns Conflict.
- Tests kill a child process after durable owner reservation but before provider dispatch, and after provider application but before the caller can record/receive the acknowledgement.

## Exact-head test expectations

The tests check that:

1. Abrupt process death after reservation preserves the operation; restart can complete the pending approved operation once.
2. Abrupt process death after provider application but before acknowledgement is recovered through the same provider idempotency key, without a second simulated effect.
3. A second local process cannot acquire the same owner journal while its writer is alive.
4. A torn owner WAL tail cannot be interpreted as an empty or valid journal.
5. A provider idempotency key cannot be reused with a changed operation fingerprint.
6. Two replicas with separate local journals can both reserve the same nonce. This is a deliberate KNOWN COUNTEREXAMPLE, not a passing distributed-safety result.

## Semantics and claim ceiling

The durable reservation is the one-shot admission linearization point in this harness. Once reservation has succeeded, that exact approved operation is a pending obligation; a later retry may finish dispatch using the same idempotency key. This is necessary to avoid dropping approved work after a crash. Revocation/cancellation of already-reserved work requires a separately specified cancellation protocol; this harness does not invent one.

This demonstrates local process-crash recovery on one host and the behavior of a simulated provider with durable idempotency. It does NOT test power-loss durability, network filesystems, cross-host partitions, consensus, leader election, a real provider, or independent physical observation. flock semantics are local-host assumptions. Two isolated replica journals intentionally demonstrate that local durability and local writer exclusion do not provide global one-shot uniqueness.

Provider idempotency is a prerequisite for safe ambiguous-outcome retries in this fake path. Without a real provider's documented idempotency contract, an unknown result must remain blocked for reconciliation; do not infer exactly-once effects from this test.

The harness is compiled only under cfg(test). It is not a production storage adapter, provider client, credential issuer, or certification.
