# Effect admission state machine

| State | Meaning | Budget | New provider call? |
|---|---|---|---|
| RESERVED | Maximum cost committed; proof not yet consumed | Reserved | Only after valid one-use proof |
| ADMITTED | Proof consumed; start not yet durably observed | Reserved | No; require durable no-start evidence before a new attempt |
| DISPATCH_STARTED | Adapter persisted dispatch intent before network I/O | Reserved | Only under exact provider retry contract |
| PROVIDER_ACCEPTED | Provider accepted request; terminal evidence not yet sufficient | Reserved | Reconcile; do not blindly create another effect |
| PENDING | Long-running operation not terminal | Reserved | Poll same operation |
| OUTCOME_UNKNOWN | Crash, timeout, split brain or conflicting observation | Unknown | Query or exact idempotency retry; otherwise quarantine |
| TERMINAL_SUCCESS | Provider terminal evidence and postcondition both verify | Actual cost settled; unused released | No |
| TERMINAL_NO_EFFECT | Evidence proves no external effect occurred | Reservation released | New effect requires new ID and authority |

A terminal provider failure is not synonymous with no effect. Partial mutation, charges or downstream actions may already exist.

## Transition outline

RESERVED -> ADMITTED -> DISPATCH_STARTED -> PROVIDER_ACCEPTED or PENDING -> terminal evidence + postcondition -> TERMINAL_SUCCESS.

At any ambiguous boundary, transition to OUTCOME_UNKNOWN and keep the full reservation encumbered. Proof consumption whose invocation start is not observed is recorded as authorized/start-unobserved, not rejected or executed.

## Recovery

1. Before reservation commit: re-evaluate from the beginning.
2. After reservation but before proof exposure: recover the same reservation/proof intent; do not mint a new effect.
3. After proof consume but without observed start: retain ADMITTED. Reissue only with a durable no-start receipt bound to proof reference and attempt.
4. After dispatch intent and lost provider response: query provider; retry only under exact token, request, scope and still-valid retention.
5. After asynchronous acceptance: store operation ID and poll it; do not treat acceptance as completion.
6. Release only with contract-specific terminal no-effect evidence. Unknown and partial effects stay encumbered.
7. Instance retirement blocks new calls but does not erase existing effect obligations.
8. Loss of authority quorum/fencing blocks new spendable operations; read-only reconciliation may continue where its evidence boundary remains valid.

## Audit linkage

Every attempt links a non-secret proof reference, attempt number, target ID, action digest, policy decision, consume time, start receipt, provider request digest/token reference, provider operation ID, terminal evidence, postcondition observer and final budget movement. Never store proof bytes in ordinary audit logs.
