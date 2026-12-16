# Civic SQLite Two-Authority Saga Qualification v0.12

**Status:** executed local reference; not a production distributed service  
**Date:** 2026-12-16  
**Companion package:** CivOS reference 0.12.0

## 1. Executed evidence

The local reference uses two independent SQLite database files: one for the request authority and one for the provider authority. Each uses its own event chain, transactional outbox and inbox. Local state changes, event append and outgoing message are committed together in that authority's transaction. The receiver's inbox identity and local effect are committed together.

The protocol is request-intent-first and follows RFC v0.2. The provider serializes bind against cancellation in its own SQLite transaction. The request authority keeps allocation counted until it records the exact provider cancellation receipt.

## 2. Results

- Full dependency-free Python suite: **302/302 passed**.
- SQLite two-authority Saga tests: **28 passed**.
- Named durable fault/recovery scenarios: **30**.
- Negative controls in the durable-Saga corpus: **9**.
- Explicit child-process termination after authority-local commits: **5 boundaries** (request intent, provider hold, request bind, provider commit, request finalization).
- Independent SQLite connections tested provider bind/cancel contention and competing same-lot holds.
- Authority identity, provider organization, provider allowlist and request-side provider scopes are pinned to the local databases and fail closed on a changed configuration at reopen.
- Exact outbox replay after receiver commit and lost acknowledgement is an inbox duplicate/no-op.
- The finite in-memory Saga abstraction checks 48 reachable states / 68 transitions; its deliberately unsafe timeout-release mutation yields a counterexample.
- The TLA+ spec is authored and published; TLC was not executed.

## 3. Hard gates

| Property | Required result |
|---|---:|
| Request aggregate over-allocation | 0 |
| Provider lot over-reservation | 0 |
| Duplicate logical effect from exact replay | 0 |
| Changed intent under same message ID accepted | 0 |
| Commit accepted after cancellation tombstone | 0 |
| Request quantity released before provider cancel receipt | 0 |
| Restart loses a committed local outbox or inbox | 0 |
| Authority configuration drift silently accepted | 0 |
| Stale fencing generation accepted | 0 |
| Unkeyed digest treated as sender authentication | 0 |

## 4. Fault coverage

The 30-case fixture corpus covers happy path, persistence, process death, delivery retry, duplicate/reordered commands, same-revision concurrency, bind/cancel races, provider unavailability, stale authority configuration, request quota contention, provider stock contention and forged identity/lot/quantity/intent/fencing data. Nine named negative controls are retained. Tests include changed-payload messages with recomputed public digests, so they check persisted authority/grant binding rather than only checksum matching.

## 5. Explicit limits

- The two SQLite files run on one host.
- Messages are delivered through an in-process relay, not a broker or network.
- No cross-file ACID atomicity exists; this is a Saga with local commits and reconciliation.
- SHA-256 digests are unkeyed integrity/idempotency markers, not authenticated signatures.
- WAL and synchronous=FULL are SQLite configuration settings, not hardware power-loss evidence.
- No database failover, backup/restore, filesystem corruption, clock skew, multi-region or multi-host network partition was tested.
- No Byzantine fault resistance or secure key lifecycle is implemented.
- The Holochain DNA, Rust path and two-conductor Sweettest remain unexecuted.
- No physical custody, beneficiary receipt or human outcome is measured.

## 6. Matched industry baselines

The right comparison is architectural and workload matched, not marketing-score comparison:

1. One relational ACID database that owns both invariants (simplest baseline).
2. Two independently owned relational databases with transactional outbox/inbox and Saga orchestration (closest baseline).
3. Existing provider-native warehouse stock plus a request-authority CAS.
4. Choreographed Saga with idempotent consumers, durable inbox/outbox and explicit reconciliation.
5. The same transactional authorities with a Holochain provenance adapter (evidence distribution comparison, not inventory locking).

Report the same workload, failure schedule, schema, persistence settings, hardware and network topology. Measure p50/p95/p99 transition latency, outbox age, duplicate rate, pending allocation duration, stuck Saga count, recovery time after restart, reconciliation minutes and operator burden. The 302 local unit tests do not establish an SLO or SOTA performance advantage.

## 7. Next qualification steps

Use independent OS services and real broker/network transport; inject partitions, delayed/reordered/duplicate delivery and producer restarts; test database failover and backup/restore; implement signed receipts and key rotation; port the local contract to the pinned Rust runtime; run the exact-head two-conductor Holochain test; then obtain independent review and beneficiary/provider pilot evidence.
