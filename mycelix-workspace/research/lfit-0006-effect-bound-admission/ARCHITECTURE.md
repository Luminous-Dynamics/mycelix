# LFIT-0006 architecture

## Thesis

The next security boundary is not another reusable permission token. It is a bounded external effect with a durable reservation, an exact single-use admission and a verifiable outcome.

This design does not claim universal exactly-once execution. It defines narrower guarantees and explicit failure states:
- single-use admission in one globally serialized authority journal;
- provider idempotency only for the exact documented operation, scope, request and retention interval;
- terminal success only after provider terminal evidence and a postcondition;
- unresolved outcomes remain unknown and financially encumbered.

## Four security planes

| Plane | Question | Foundation | Missing composition |
|---|---|---|---|
| Instance identity | Which exact runtime instance acts? | WIMSE workload and agent-instance lifecycle work | Issuer-controlled instance, runtime/key binding, fork/retirement |
| Authority | Which rights and quantities may it exercise? | Mycelix grants, delegation and governance | Atomic conservation of quantitative rights |
| Admission | May this exact invocation begin once at this tool server? | WIMSE local per-call proof draft | Bind proof to effect ID, reservation, provider request and epoch |
| Provider effect | What did the provider actually do? | LFIT-0005 provider profiles and Mycelix receipts | State machine, terminal evidence, readback and settlement |

## End-to-end transaction

### 1. Issue instance

An issuer assigns an AgentInstanceId separate from AgentId. It asserts parent/root lineage, depth, runtime identity, public-key thumbprint, adapter identity, fencing epoch and maximum lifetime. A child cannot outlive its parent. A fork receives a new instance ID. A resume may keep its ID only after the issuer establishes that no prior runtime can use valid credentials; otherwise treat the event as a fork.

### 2. Conserve delegated rights

Amounts use integer base units, never floating point. At every committed point:

free + reserved + unknown + settled = total allocated rights

Delegation is a transfer, not a copy. The parent free balance falls by the exact child allocation before the child can spend it. Unknown or in-flight effects remain encumbered.

### 3. Reserve before proof issuance

The Call Authority identifies the caller from operating-system peer credentials or workload identity, never from a caller-supplied identity string. It validates current policy and instance authority, resolves an operation-specific provider profile, and commits a unique effect ID plus maximum-cost reservation in a serializable durable transaction.

The signed proof binds principal, logical agent, instance and lineage, runtime key, adapter, target server, method, tool, canonical action digest, provider and tenant/account, region/zone, operation, outbound request digest, provider idempotency scope/token/window, effect ID, reservation, maximum cost/currency, policy version, authority epoch, nonce and expiry.

Signing failure after reservation leaves a recoverable reservation. It must not mint a second effect.

### 4. Consume proof, then dispatch

The tool server recomputes the exact action digest from the request as received. The Call Authority atomically consumes the proof immediately before invocation start. Replay in the same authoritative journal is denied.

The adapter persists dispatch intent before network I/O. That record is not atomic with the remote provider. A crash after dispatch intent but before a response therefore requires provider-specific reconciliation.

A consumed proof whose start is not observed remains authorized/start-unobserved, not executed and not rejected. Reissue requires durable evidence that the earlier attempt did not start.

### 5. Reconcile external effect

The operation contract states its idempotency scope, request binding, retention window, lifecycle, terminal states, maximum cost, readback and compensation semantics. Provider acceptance or an asynchronous operation ID is not terminal success.

Settlement needs both terminal provider evidence and a postcondition observation. If provider cost or outcome is unclear, quarantine and retain the uncertain reservation.

## Required invariants

1. The agent cannot select its own instance ID, lineage, grant, nonce or authority epoch.
2. Instance IDs are non-reusable; forks receive new IDs.
3. Child scope, cost ceiling, subtree limit and expiry are no broader than parent authority.
4. Free + reserved + unknown + settled equals the initial allocated amount at all times.
5. An effect ID maps to one immutable action, request and cost binding.
6. A proof binds the exact target, method, tool, arguments digest and runtime.
7. Proof consumption is globally unique, not just process-local or snapshot-local.
8. No spendable proof is returned before reservation commit.
9. Provider dispatch cannot occur before proof consumption and durable dispatch-intent.
10. Accepted, pending, start-unobserved and unknown never count as success.
11. Success settlement requires terminal provider evidence and an external postcondition.
12. No-effect release requires evidence that no external effect occurred.
13. Actual cost cannot exceed the reserved ceiling.
14. Instance retirement blocks new effects but preserves old accounting obligations.
15. Unknown outcomes remain encumbered until reconciled.

## Clone and partition boundary

Mycelix-DeSci's external lease and epoch infrastructure is a strong database-primary fencing component. It is not, by itself, proof that two independent copies of a restored database or runtime cannot each consume the same valid local state.

Default mode is online serialized admission: each spendable operation reaches one linearizable journal. A partitioned copy cannot spend. Offline pre-allocation is a future restricted mode only if the holder has non-exportable keys, runtime attestation, rollback-resistant monotonic state and a disjoint budget shard. A VM snapshot, local mutex, filesystem lock, static adapter ID or copied generation value does not prove non-forking.

## Meaning of exactly once

- **Single-use admission:** one proof is consumed once by one authoritative journal.
- **At-most-once dispatch start:** a specific adapter's durable journal records one start, under its storage/fork threat model.
- **Provider idempotency:** the provider promises deduplication for a specific API operation, token, scope and retention interval.
- **Observable convergence:** a readback proves the desired resource/state exists.
- **Unknown:** the system cannot prove whether the remote effect occurred.

An outbox is at-least-once unless the receiver deduplicates. A stable effect ID does not create remote-provider idempotency.

## Luminous integration

- Symthaea: intent, planning, reasoning and reconciliation suggestions; no self-authorization.
- Mycelix: identity, grants, authority journal, signed evidence and governance.
- Xenia: cryptographic verification, signing, runtime trust and host evidence.
- Platform adapters: enforce proof and dispatch rules at the final boundary.
- Symtropy: deterministic clone, retry, partition and economic-outcome simulations.

The contribution to test is a provider-neutral effect ledger integrating these parts, not a new agent identity provider.
