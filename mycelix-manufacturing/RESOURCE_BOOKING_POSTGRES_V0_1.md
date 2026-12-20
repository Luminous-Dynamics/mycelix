# Durable PostgreSQL resource booking adapter v0.1

**Tracking:** #7123, parent #7111.  
**Implementation crate:** crates/resource_booking_postgres_v1.  
**Reference state machine:** #7119 / resource_booking_v1.  
**Capacity arithmetic:** #6993 / manufacturing_common::capacity.  
**Evidence tier:** prototype with PostgreSQL service-container tests; no production owner deployment.

## 1. Role separation

The durable adapter is an owner-side write authority for one resource, not a marketplace-wide booking engine.

- #6541 remains the provider-offer contract.
- #6993 remains the deterministic capacity interval checker.
- #7119 remains the behavioral state-machine reference.
- #7123 specifies the durable owner transaction and fencing contract.
- This crate adds a PostgreSQL persistence path; it does not replace the resource owner's existing ERP/MES/LIMS system when one is already authoritative.

The implementation uses SQLx 0.8 with PostgreSQL-only features. It does not enable sqlx-sqlite; the Manufacturing/Holochain workspace therefore does not acquire a second SQLite driver through this adapter.

## 2. Persistent state

The prototype creates the following tables:

- resource_booking_capacity_versions: immutable JSON capacity snapshot and SHA-256 digest per owner/resource/version.
- resource_booking_resources: owner/site/authority references, monotonic schedule revision and active capacity version.
- resource_booking_intents: immutable request JSON/fingerprint and current lifecycle disposition.
- resource_booking_holds: provisional, expiring occupancy.
- resource_booking_bookings: accepted booking and signed receipt payload.
- resource_booking_events: revision-linked owner transitions, unique by event index and successor revision.
- resource_booking_idempotency: operation-scoped key, request fingerprint and persisted response.
- resource_booking_write_fences: monotonic external lease generation and digest bound to a database deployment / owner / resource.
- resource_booking_outbox: event payload committed atomically with the schedule transition; delivery is not yet implemented.

The current tranche implements provisioning, intent submission, hold placement and hold acceptance. Cancellation, expiry-worker processing, execution reporting, capacity replacement and outbox delivery remain follow-on operations.

## 3. Transaction boundary

Every mutating operation begins a SERIALIZABLE transaction and takes a transaction-scoped PostgreSQL advisory lock on an unambiguous owner/resource key. It then reads the current schedule frontier and performs all writes in the same transaction.

For hold placement:

1. Look up the operation-scoped idempotency record. An exact retry returns its persisted response; changed request fingerprint conflicts.
2. Verify a fresh externally signed lease for the owner/resource/operation scope.
3. Read the actual PostgreSQL system identifier, WAL timeline and recovery state; refuse recovery/read-only primaries or identity mismatch.
4. Check/update the persisted write-fence generation under row lock.
5. Lock/read the resource schedule row and exact immutable capacity version.
6. Check the expected schedule revision.
7. Load active unexpired holds plus accepted/executed bookings.
8. Run #6993 interval-capacity arithmetic against the immutable capacity version.
9. If capacity fits, insert the hold, update intent state, advance the schedule revision with a compare-and-set predicate, append the event, append the outbox envelope and persist the idempotency response.
10. Commit before returning the hold receipt.

Hold acceptance follows the same transaction/lease/fence/idempotency pattern. It converts an active hold to an accepted booking without freeing and re-consuming capacity; the resource schedule revision advances once. The booking receipt is signed before storage, then the signed receipt, booking row, hold/intent transition, revision event, outbox envelope and idempotency response commit atomically.

Serialization failures (40001) and deadlocks (40P01) are classified as retryable transaction aborts; the whole transaction is restarted with the same key/payload and all state/capacity reads refreshed. A non-retryable or ambiguous COMMIT failure is reported as IndeterminateCommit; callers must query the exact operation key before attempting a new operation.

## 4. Two distinct cryptographic authorities

### Write lease

A write lease is signed by an external authority, and contains:
- deployment, owner and resource identity;
- primary identity;
- PostgreSQL system identifier and timeline;
- monotonic generation;
- validity interval;
- permitted operation scopes;
- issuer key identifier.

The adapter verifies the signature against a separately configured issuer trust set. Inside the transaction it checks actual PostgreSQL identity and refuses recovery/read-only state. The database persists the highest generation and exact lease digest for each deployment/owner/resource. Lower generations or a same-generation/different-lease replay are rejected.

The lease provider is an interface, not a local key-generation policy. Production providers should read short-lived signed leases from an independently operated issuer and must not keep issuer private keys on the booking API/database host.

### Booking receipt

Accepted booking receipts are Ed25519-signed with a distinct receipt-signing key. The adapter requires the configured signer public key to match a separate receipt trust set and verifies the signature before persistence and on idempotent replay/readback.

A software signer exists for development/integration tests. Production should implement the signer trait with an HSM/KMS or remote signing service. The configured public key is not itself proof of who legally controls the physical resource; that trust binding is a separate owner onboarding and key-custody decision.

## 5. Transactional outbox

The event and outbox rows are inserted in the same transaction as the schedule revision. A downstream delivery worker is not yet included.

The intended delivery semantics are at-least-once:
- lease/claim pending outbox rows with database row locking (e.g. FOR UPDATE SKIP LOCKED);
- publish stable event IDs;
- mark delivery only after destination acknowledgement;
- expect redelivery after acknowledgement loss;
- require subscribers to deduplicate on event ID and resource revision.

The outbox is evidence of committed intent to publish, not proof that Foundry, Mycelix peers or any external system received or acted on it.

## 6. PostgreSQL and DeSci reuse boundary

The transaction/fencing approach follows patterns already present in mycelix-desci:
- SERIALIZABLE transaction;
- per-stream transaction advisory lock;
- durable head/revision check inside the transaction;
- signed receipts;
- operation idempotency;
- transactional outbox;
- database identity/timeline and monotonic write-fencing concepts.

Relevant precedent paths:
- mycelix-desci/src/core/src/postgres_authority.rs
- mycelix-desci/docs/POSTGRES_AUTHORITY_BACKEND.md
- mycelix-desci/docs/AUTHORITY_DATABASE_EPOCHS.md
- mycelix-desci/docs/AUTHORITY_WRITE_FENCING.md
- mycelix-desci/docs/POSTGRES_RECOVERY_RUNBOOK.md

These are architectural patterns, not imported DeSci semantics. Scientific claim, credential governance and authority event semantics are not reused for physical resource booking. The DeSci backend's own docs still require SQL integration, multi-primary adversarial and real failover exercises; reuse does not waive those gates.

## 7. Current tests and what they do not prove

The PostgreSQL service-container test suite is designed to verify:
- registration and schema creation;
- intent → hold → booking;
- signed receipt verification;
- exact operation replay after a simulated lost client acknowledgement;
- revision/event reconstruction and transactional outbox insertion;
- concurrent 16-client request for the last slot;
- all losing clients retry on the refreshed revision and hit actual capacity conflicts.

These tests use a local PostgreSQL 16 service container and a static test lease provider/signing keys. They do not prove:
- a live independent lease issuer or real key revocation;
- KMS/HSM availability, custody or rotation;
- production database grants and pg_control monitoring privileges;
- a failover/partition or split-brain drill;
- process restart after commit, backup/PITR reconciliation or DB restore;
- independent Jepsen history checking;
- outbox delivery and downstream deduplication;
- an actual owner ERP/MES/LIMS adapter;
- multiple resources atomically booked;
- physical resource existence, actual capacity, safe execution, accepted output or payment.

## 8. Next qualification stages

1. Green exact-head PostgreSQL 16 service-container tests, format and strict Clippy.
2. Add cancellation/expiry/execution/capacity-replacement transaction methods and tests.
3. Add independent outbox publisher with lease/claim, retry, duplicate delivery and consumer replay tests.
4. Add a real external write-lease provider integration, key rotation/revocation and signer threat model.
5. Inject dropped commit acknowledgements, process restarts, primary failover, stale-primary writes and restore/PITR scenarios.
6. Generate concurrent histories and check legal serial orders with an independent checker; use Jepsen or an equivalent fault-injection harness once a durable service is available.
7. Integrate one synthetic P006 resource conflict through #6790/#7099.
8. Compare against the resource owner's existing ERP/MES/LIMS system and a pinned PostgreSQL SERIALIZABLE/CAS baseline on the same hardware/workload.

A passing integration test qualifies only the tested database configuration and operations. It is not a field deployment, production owner authority, SOTA superiority claim or multi-resource guarantee.
