# LFIT-0006 known counterexamples and hypotheses

| ID | Scenario | Required behavior | Status |
|---|---|---|---|
| KCE-001 | Clone a complete authority snapshot; both copies consume the same proof | Do not treat local snapshot replay state as globally single-use | Reproduced in local reference model |
| KCE-002 | Parent delegates 90 of 100 rights then tries to spend 20 | Reject; parent retains only 10 free | Local model |
| KCE-003 | Same proof consumed twice in one shared journal | Second consume is replay and denied | Local model |
| KCE-004 | Proof consumed, response lost, invocation start not observed | Preserve start-unobserved; do not release or claim execution | Local model |
| KCE-005 | New proof requested without durable no-start evidence | Reject reissue | Local model |
| KCE-006 | Provider accepts an asynchronous operation but has not completed it | Pending; retain full reservation | Local model |
| KCE-007 | Provider idempotency token reused with a different request digest | Reject | Local model |
| KCE-008 | Provider idempotency guarantee absent or retention expired | Do not retry automatically | Local model |
| KCE-009 | Instance retires while an operation is in flight | Deny new effects but keep existing obligation reconcilable | Local model |
| KCE-010 | Actual cost exceeds maximum reservation | Reject settlement and quarantine | Local model |
| KCE-011 | PostgreSQL transaction verifies lease then remains open across lease expiry | Determine whether late commit is possible; add DB-enforced control if necessary | Open hypothesis; no PostgreSQL integration test yet |
| KCE-012 | Full PostgreSQL snapshot keeps same system identifier, timeline, epoch, generation and still-valid lease | Prove external primary isolation or global admission serialization | Open adversarial integration test |

## Clone interpretation

An Ed25519 signature proves who signed a lease or proof. It does not prove only one copy of those signed bytes is live. A database-local generation row proves monotonicity relative to that database's history. If the entire history is cloned, two copies may each believe they are current.

The Mycelix-DeSci write-fencing documentation already notes that advisory locks cannot fence an isolated old primary and that an independent lease issuer and infrastructure-level database isolation are deployment responsibilities. LFIT-0006 adds an explicit application-level clone/replay test.

## Lease-expiry hypothesis

Current code inspection finds lease verification inside the SQL transaction before subsequent work. This is not enough to prove a post-expiry commit can occur. Run a controlled PostgreSQL test with an intentionally short remaining lease, process pauses, long transactions, server-side timeouts and failover. Do not classify this as a confirmed defect until reproduced.
