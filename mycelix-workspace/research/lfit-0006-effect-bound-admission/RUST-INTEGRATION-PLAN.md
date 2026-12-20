# Rust integration plan

## Reuse before adding code

Build on the existing Mycelix-DeSci workspace modules:
- authority_fencing.rs — signed write lease, trust and scope checks;
- authority_epoch.rs — signed epoch and recovery lineage;
- authority_signing.rs — existing AuthoritySigner trait and remote signer;
- postgres_authority.rs — fenced SQL transaction, event/receipt/outbox.

Preserve existing Supply Chain V17-V19 attempt, authority, eligibility, permit, lease and prepared-actuation semantics. Do not add a second signer or parallel grant-authority database.

## Proposed modules

- agent_instance.rs — WIMSE-compatible issuer-signed instance / lineage claims;
- effect_admission.rs — exact action digest, call-proof envelope and replay attempt;
- effect_ledger.rs — atomic quantitative allocation, reservation, unknown and settlement;
- provider_effect.rs — versioned per-operation provider contract;
- effect_reconciliation.rs — operation status, terminal evidence and postcondition.

## SQL migration sketch

Add an agent-instance registry, grant/account ledger, immutable effect table, append-only effect event journal, call-proof attempt/replay table and settlement receipt table. Unique constraints must cover deployment + effect ID, authority + proof ID, and the exact documented provider idempotency tuple.

One serializable transaction must enforce active instance, grant ownership, remaining amount, effect uniqueness, proof intent and reservation. Application-level read-then-write is not sufficient.

## Commit ordering

1. Start SERIALIZABLE transaction under the epoch barrier.
2. Verify current external write lease and exact database identity/timeline/epoch.
3. Verify issuer-signed instance and current policy.
4. Lock grant state; compute current free amount.
5. Commit effect + cost reservation + proof intent + event.
6. Sign canonical admission envelope using existing AuthoritySigner.
7. Persist proof hash and make the proof releasable. On failure recover the same intent, never mint another effect.
8. Tool server consumes proof and appends admission event atomically.
9. Adapter persists dispatch intent before network I/O.
10. Persist provider operation state and reconcile.
11. Commit terminal provider evidence, postcondition and budget movement together with signed receipt/outbox.

No local transaction can make an arbitrary remote provider request atomic. A crash after dispatch intent and before response is ambiguous unless the exact provider contract or a readback settles it.

## Clone safety

Do not assume the current database generation row is a globally unique replay cache when the entire DB snapshot is copied. Production must prove external primary isolation, a single linearizable authority store, or a non-forkable rollback-resistant offline holder with disjoint rights. Otherwise deny offline spending.

## Lease-expiry experiment

Current code inspection shows signed lease validation inside the SQL transaction before later caller work. It does not yet establish a commit-time expiry guarantee. Test an intentionally short remaining lease, hold/pause the transaction across expiry, then attempt commit under supported PostgreSQL versions and timeout settings. This is an open hypothesis, not a confirmed vulnerability. If unsafe, add a database-enforced duration/commit guard; do not rely on application timers.

## Test gates

- Rust unit/property tests and cross-language canonical vectors;
- real PostgreSQL serializable conflict, failover and crash tests;
- full snapshot/rollback and stale-primary isolation;
- crash injection at every transaction/provider boundary;
- TLA+ or Apalache invariants;
- provider sandbox conformance for each operation profile;
- TPM/HSM non-exportability, peer identity, freshness and anti-rollback tests.

This is a research design tranche, not yet a production Rust change.
