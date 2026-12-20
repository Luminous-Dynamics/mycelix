# Resource-owner booking reference v0.1

**Tracking:** #7111; depends on #6541 (immutable resource offers) and #6993 (temporal capacity arithmetic).  
**Implementation:** `crates/resource_booking_v1`.  
**Evidence tier:** synthetic reference model only.  
**Status:** experimental; not a production booking service.

## 1. Why this layer exists

The resource lifecycle is not one Boolean:

`offer != qualified capacity != snapshot feasibility != intent != hold != accepted booking != execution != accepted output`

- #6541 defines what a provider declares about a resource. A signed offer is not an authenticated owner, a free calendar slot, or a booking.
- #6993 computes whether a supplied set of intervals fits a declared capacity schedule. It does not reserve capacity or serialize competing writers.
- #7111 owns the physical resource owner's hold/booking authority boundary.
- MRP (#6992) and Foundry (#7069) may consume booking receipts but may not create or infer them.
- Finance remains the owner of prices, invoices, payments and settlement.

The first executable reference is intentionally one-resource and one-process. It supplies a behavioral specification and a concurrency test target while a durable owner-side adapter is still absent.

## 2. Implemented state machine

### Intent

A non-binding request is stored with:
- request, owner, resource and site identities;
- work-package, process and capability references;
- terms reference;
- exact unit, quantity and half-open time interval.

Submitting an intent does not consume capacity and does not advance the schedule revision.

### Hold

A resource-owner coordinator may turn a pending intent into a provisional hold:
- the hold has an explicit expiry;
- it consumes capacity immediately while unexpired;
- the operation checks the current schedule revision;
- exact retries return the original hold receipt;
- altered payloads using the same operation-scoped idempotency key are rejected.

### Accepted booking

A hold becomes a booking only through a separate owner-side transition:
- the current schedule revision is checked;
- an expired or cancelled hold cannot be accepted;
- the booking receipt includes the owner/resource/site references, request and work-package scope, capability/process/terms references, exact interval and quantity, and the before/after schedule revisions;
- conversion preserves occupancy: the provisional hold is replaced by a booking in one serialized state transition.

### Expiry, cancellation and execution

- Expiry is time-derived. An expired hold no longer counts against capacity even if the owner has not yet recorded its explicit expiry transition.
- An explicit expiry transition records the release in the revision history.
- An active hold can be cancelled by its owner.
- An accepted booking may be cancelled only before its start time.
- Execution is a separate transition. An executed booking cannot be released by ordinary cancellation.
- Execution evidence does not assert accepted output, safety/quality release or payment.

### Capacity revisions

A capacity schedule update is accepted only if all active holds and accepted/executed bookings continue to fit. Resource identity and units cannot be changed by a capacity update. Capacity reduction that would overbook existing commitments is rejected.

## 3. Revision and event-history model

Every capacity-affecting transition advances a monotonic resource schedule revision by exactly one:
- hold placed;
- hold accepted;
- hold expired;
- hold cancelled;
- booking cancelled;
- execution evidence recorded;
- capacity schedule replaced.

Each transition appends a local `OwnerScheduleEvent` with event sequence, predecessor revision, successor revision, kind, entity reference, event time and optional reason/reference. `verify_schedule_history()` reconstructs the latest revision and checks sequence continuity.

This is a local consistency witness, not a cryptographic proof:
- it is not durable across process loss;
- it is not signed;
- it cannot prove the referenced owner controls a physical resource;
- a privileged process can rewrite its in-memory state;
- it does not establish a Holochain global transaction or cross-node consensus.

A production adapter must persist the schedule update, idempotency record and event in one database transaction (or in a transactionally equivalent owner-authoritative system). The durable receipt must be emitted only when that commit is known. A lost acknowledgement after commit must be resolved by querying the exact request/idempotency identity; a timeout is not proof of non-commit.

## 4. Current reference implementation boundary

`ResourceBookingCoordinator` uses one process-local `Mutex` to serialize callers sharing the same instance. It is suitable for:
- deterministic transition semantics;
- one-process concurrency tests;
- idempotency and stale-revision regression tests;
- independent comparison with a small reference oracle;
- specifying a durable adapter contract.

It is not suitable for:
- multiple service processes or replicas;
- durable restart/failover;
- network partitions;
- actual signature verification or authority resolution;
- private-source query resistance under a deployed API;
- multi-resource atomicity or distributed reservation;
- ERP/MES/LIMS integration;
- physical verification, work authorization or production acceptance.

The snapshot read model exposes counts and schedule revision, not a detailed supplier calendar. Even aggregate availability can leak information through repeated queries in a deployed API; rate limits, query budgets, disclosure policies and privacy tests remain necessary.

## 5. Frozen synthetic test campaign

The Rust reference suite must include at least:
1. Intent does not consume capacity.
2. Intent → hold → booking produces a monotonic revision chain.
3. Multiple concurrent callers request the final slot; at most one hold commits.
4. Exact retry returns the identical receipt without a second event/revision.
5. Same idempotency key with changed semantics is a conflict.
6. Half-open touching intervals are accepted; a one-unit overlap is rejected.
7. Expired hold cannot be accepted and releases capacity only after its validity window.
8. Cancellation releases only the exact active hold or not-yet-started booking.
9. An accepted booking cannot be cancelled after start; executed work cannot be released.
10. Stale schedule revisions fail closed.
11. Capacity reduction cannot make active commitments exceed capacity.
12. Owner/resource/site/unit substitution is rejected.
13. Rejection does not reserve capacity.
14. Schedule-event history reconstructs the current revision and catches missing/reordered events.
15. Exact request lookup resolves a lost client acknowledgement while the coordinator process remains alive.

Add generated histories and mutation cases before any production claim:
- duplicate, reordered and delayed messages;
- thousands of simultaneous last-slot attempts;
- expiry races at `expiry - 1`, `expiry`, and `expiry + 1`;
- cancellation immediately before/at/after start;
- capacity reduction across multiple time segments;
- overflow, negative and extreme timestamps;
- repeated idempotency-key reuse with altered resource, site, interval, unit, quantity or terms;
- missing, stale, revoked or superseded capability evidence;
- event-history truncation, duplication and reordering.

Every counterexample becomes a frozen regression.

## 6. Industry and architecture comparators

A fair comparison keeps the operation and failure semantics identical.

| Comparator | What it can establish | Matched comparison |
|---|---|---|
| Owner's existing ERP/MES/LIMS booking system | The actual operational schedule/transaction authority | Same resource, permissions, interval, capacity, users, retries, cancellation and outage scenario; record product/version/configuration and all operator steps |
| Durable relational transaction (e.g. PostgreSQL SERIALIZABLE or an owner-side CAS row) | Durable atomic commit and crash recovery if correctly implemented | Same request history and conflict corpus; measure commit outcome, retry resolution, recovery, durability, throughput and p99 |
| Single-writer process with mutex | In-process serial ordering only | Use as a behavioral reference, not as evidence of cross-process safety |
| #6993 event-sweep arithmetic | Deterministic capacity snapshot calculation | Same capacity segments and reservation set; compare to an independent discrete-time/sorted-interval oracle |
| Holochain DHT/source-chain publication | Integrity/provenance dissemination under its validation model | Compare lineage and disclosure; do not treat publication as a serializable lock or multi-agent commit |

Do not set a numeric latency target until the resource owner's baseline workload and hardware are measured. Publish p50/p95/p99, throughput, memory, refusal rates, capacity stranded by holds, and reconciliation effort.

## 7. Durable adapter design and independent history checking

The reference coordinator is a behavioral model. A durable pilot adapter should first prefer the resource owner's existing ERP/MES/LIMS transaction system. Where a dedicated owner-side service is needed, a relational transaction is a defensible baseline.

### Minimum transaction boundary

The following operations must commit atomically for one resource:
1. Read and validate the current resource schedule revision.
2. Resolve the exact request/idempotency key and verify its immutable payload fingerprint.
3. Load active holds and accepted commitments for the resource and calculate the proposed interval against a versioned capacity snapshot.
4. Write the hold/booking lifecycle row.
5. Advance the resource schedule revision with a compare-and-set predicate.
6. Insert the owner schedule event and idempotency result.
7. Commit before emitting an accepted booking receipt.

A uniqueness constraint over `(owner_id, resource_id, operation, idempotency_key)` prevents duplicate operation rows, but is not sufficient alone. The capacity check, schedule revision, event and idempotency result must be protected by one serializable transaction or an equivalent per-resource transactional single-writer. Never check capacity outside the transaction and insert afterwards.

### PostgreSQL comparison baseline

PostgreSQL's current documentation says SERIALIZABLE permits successful commits only when concurrent effects are equivalent to some serial execution. Predicate locks detect read/write dependencies; they are not ordinary blocking row locks. A transaction aborted with a serialization failure must be retried by the application. PostgreSQL reports SQLSTATE `40001` for serialization failure; `40P01` denotes deadlock and may also be retryable.

For a matched benchmark, pin PostgreSQL major version, schema, query plan, indexes, isolation level, hardware and dataset. A single resource-frontier row with compare-and-set can be another baseline, but all active commitments still need validation within the transaction.

Pseudo-transaction (not executable SQL):

```text
BEGIN ISOLATION LEVEL SERIALIZABLE
  resolve operation idempotency key + immutable request fingerprint
  if exact prior result exists:
      return its persisted receipt
  read resource owner, resource and schedule revision
  assert expected revision matches
  load active holds/bookings and current capacity schedule
  run the interval-capacity predicate
  if conflict:
      return bounded conflict (no schedule revision increment)
  else:
      insert hold or booking lifecycle row
      update schedule revision where revision = expected_revision
      assert exactly one row changed
      append revision-linked schedule event
      persist idempotency result in the same transaction
COMMIT
only after successful COMMIT:
  return Accepted receipt
```

If COMMIT acknowledgement is lost, query the exact operation/idempotency identity. Do not interpret timeout as proof that no commit happened. An identical retry returns the existing receipt; changed semantics under the same key conflict. After `40001`, retry the entire transaction with the same key and payload, reloading the current frontier.

PostgreSQL references:
- Transaction isolation and SERIALIZABLE semantics: https://www.postgresql.org/docs/current/transaction-iso.html
- `SET TRANSACTION` isolation levels: https://www.postgresql.org/docs/current/sql-set-transaction.html
- Serialization failure and retry handling: https://www.postgresql.org/docs/19/mvcc-serialization-failure-handling.html

### Independent history checking

Generate histories with each operation's invocation time, response time, request/idempotency identity, expected revision, returned revision, disposition and receipt identity. Check each completed history against an independently implemented sequential owner model. Treat timeouts as indeterminate until lookup resolves them; they are not automatically successful or failed.

Use Jepsen or an equivalent checker for cross-process fault-injected histories once a durable service exists. It should verify that every completed hold/booking can be placed in a legal serial order respecting real-time precedence. Jepsen notes that linearizability checking can be expensive on long histories, so:
- repeatedly check short, adversarial histories with exhaustive interleavings where practical;
- also run longer randomized workloads with partitions, restarts, dropped acknowledgements and delayed/reordered retries;
- preserve minimized failing histories as frozen fixtures;
- report checker coverage and limits rather than treating absence of a counterexample as proof.

References:
- Jepsen linearizability checker examples: https://jepsen-io.github.io/jepsen/jepsen.tests.linearizable-register.html
- Jepsen linearizability-checking tutorial: https://github.com/jepsen-io/jepsen/blob/main/doc/tutorial/04-checker.md

This baseline does not require PostgreSQL specifically. An owner's existing system or another database can qualify if it demonstrates the same atomicity, idempotency, recovery and history-checking properties.

## 8. Proposed qualification gates

Hard safety gates:
- 0 over-capacity accepted bookings in the frozen corpus and concurrent race campaign.
- 0 duplicate accepted commitments from exact retries.
- 0 accepted stale-revision writes.
- 100% exact known-answer agreement with an independently authored reference state machine.
- 100% revision-chain reconstruction for all accepted transitions.
- 0 ordinary cancellation after start/execution.
- 0 promotion of a hold to accepted booking after expiry.
- 0 acceptance when resource/site/owner/unit identity is wrong.

Report liveness separately:
- valid requests committed;
- conservative refusals during stale/unknown/partition conditions;
- time to recover after authority resumes;
- capacity stranded by unresolved holds;
- operator/reconciliation time;
- exact commit outcomes versus indeterminate acknowledgements.

Durable adapter gates (not implemented here):
- zero lost committed bookings across crash/restart;
- zero double commit across failover and concurrent processes;
- all acknowledged bookings survive recovery;
- every ambiguous acknowledgement can be resolved by idempotency identity;
- process-level linearizability histories admit a legal serial order.

Privacy and governance gates (not implemented here):
- no reconstruction of detailed calendars from permitted responses;
- minimum-sufficient booking receipt disclosure;
- withdrawal/revocation and correction propagation;
- appeals and cancellation decisions remain attributable to the responsible authority.

## 9. Implementation order

1. Qualify this single-process reference state machine and frozen adversarial corpus.
2. Define a portable booking receipt and issuer-verification contract with explicit key lifecycle, authority scope and revocation.
3. Implement one durable resource-owner adapter (or adapter to an existing ERP/MES/LIMS system) with atomic schedule revision + idempotency + event persistence.
4. Add commit-acknowledgement loss, process restart, database failover and partition fault injection.
5. Run the independent linearizability checker on generated concurrent histories.
6. Integrate one synthetic Foundry / P006 resource-conflict case.
7. Add multi-resource workflow coordination as a separate saga/compensation problem; never report partial bookings as a whole-work-package booking.
8. Only then benchmark against an actual operator workflow or consider a field pilot.

## Claim ceiling

A green reference-model test proves only the specified in-process state-machine behavior for the tested source. It does not prove durable storage, cross-process linearizability, signer identity, legal authority, physical resource existence, actual capacity, qualified capability, safe execution, accepted output, payment or production impact.
