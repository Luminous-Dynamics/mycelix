# LISE provider-enforced generation fencing (H49-H59) v0.1

**Owner:** Mycelix LISE effect-consistency work, issue #6193.  
**Stack:** child of #6972 (durable local process-fault sandbox), which is stacked on #6971 (independent distributed effect history corpus).  
**Status:** synthetic reference and frozen history extension; no production provider or distributed consensus claim.

## Problem

A monotonic authority epoch in an owner database does not fence a former leader if the provider/resource that can create the effect accepts requests carrying the old generation. Local write-ahead logging and a same-host writer lock improve single-host crash recovery but do not prevent two isolated replicas from reserving the same nonce. PR #6972's split-brain negative control demonstrates that limitation.

## Required protocol ordering

1. A non-forking authority/serialization service issues a strictly increasing generation for the (owner, resource) pair.
2. The resource/provider durably activates that generation and acknowledges activation.
3. Only after that acknowledgement may the authority make a capability under the new generation spendable.
4. Every mutation-capable provider/resource path checks the active generation and exact immutable operation binding at the resource boundary.
5. An old leader resuming after a partition, lease expiry, VM restore or database rollback is rejected by the resource, not merely by its own stale local state.
6. Provider idempotency history is part of the effect boundary. If it is unavailable or its rollback status cannot be established, ambiguous retries remain indeterminate and mutation stops.
7. Read-only status queries and reconciliation remain available where the provider supports them, even when mutation is paused.

A proxy can act as the resource enforcement point only when it is the sole mutation path and complete mediation is established. An unguarded direct route invalidates the claim.

## Invariants

- accepted_generation(owner, resource) is monotonic and never decreases.
- capability.generation < active_generation cannot create a new effect.
- capability.generation > active_generation cannot create an effect before resource activation.
- A new capability is not spendable before provider/resource activation acknowledgement.
- Exact retry of an already applied operation resolves to the same provider outcome without a second effect, provided the provider idempotency record is available and intact.
- Reuse of an idempotency key with a changed operation fingerprint is a conflict.
- Missing provider idempotency history blocks mutation; it is not treated as an empty ledger.
- Provider fencing unavailable or current authority unavailable means no new high-impact mutation.
- Read-only reconciliation is independent from the new-mutation gate.
- Every direct/bypass path must be included in the resource-boundary inventory; H054 shows that a gateway-only design can be bypassed.

## Frozen histories

| History | Fault | Expected disposition |
|---|---|---|
| H49 | Two isolated leaders; resource activates generation 2 | Generation-1 requests fenced; generation 2 may proceed |
| H50 | Old leader resumes after activation | Stale request rejected at resource |
| H51 | Two VM clones reuse generation-1 capability | Both rejected after generation 2 activation |
| H52 | Local backup rollback after one applied operation | Exact retry resolves as already applied; new old-generation operation is fenced |
| H53 | Provider idempotency history unavailable | Mutation held; read-only reconciliation remains available |
| H54 | Gateway checks generation but direct route does not | Expected negative control: unfenced direct effect detected |
| H55 | Authority available, provider fencing unavailable | New mutation held; read-only reconciliation remains available |
| H56 | Provider available, authority partitioned | New mutation held; read-only reconciliation remains available |
| H57 | Provider generation register rolls back from 2 to 1 | Counterexample: old generation-1 capability applies; `E_PROVIDER_FENCE_REGISTER_ROLLBACK` is reported |
| H58 | Provider idempotency record rolls back after an applied effect | Counterexample: same logical operation applies twice; idempotency rollback and duplicate-effect violations are reported |
| H59 | Provider activates generation 2 but acknowledgement is lost | New capability issuance is deferred; old generation is fenced at provider; read-only reconciliation confirms generation 2 before issuing the new capability |

The input fixture and expected oracle are separate files. Fixture and oracle bytes are pinned in the effect-consistency SHA256SUMS manifest and checked by CI.

## Trust assumptions and claim ceiling

The reference assumes the provider/resource generation register and idempotency history are durable and outside the local backup/restore failure domain. If the provider's monotonic register can be rolled back or forked, the protocol is not qualified. Likewise, an authority service that can issue the same generation to two independent owners does not satisfy the non-forking assumption.

The model does not implement a consensus service, cross-region fencing, provider authentication, signatures, cryptographic capability verification, route completeness, provider-side idempotency, physical observation or real financial effects. It does not prove exactly-once external effects. H054 is a deliberately vulnerable negative control, not a successful security path.

## Matched benchmark plan

Compare these implementations against the same H49-H56 corpus:

1. Owner-only one-shot nonce check.
2. Local WAL + same-host writer lock (PR #6972).
3. Gateway-only generation check (H054 negative control).
4. Resource/provider-enforced monotonic generation + provider idempotency.
5. Resource/provider enforcement with idempotency history unavailable.

Report separately: stale-generation effect count, pre-activation capability use, duplicate provider effects, changed-fingerprint key conflicts, direct-route bypass, mutation behavior during authority/fencing/idempotency outage, read-only reconciliation availability, activation latency and dispatch p50/p95/p99. Do not combine safety and availability into a single weighted score.

A finite match to these histories qualifies only this abstract contract. H57 and H58 are intentionally unsafe negative controls: they show that rollback resistance of the provider-owned fencing register and idempotency history are trust assumptions, not facts supplied by the local owner. Cross-host partition/failover tests and a real provider's enforcement/idempotency contract remain required.


## Prior art and novelty boundary

Monotonic fencing tokens/sequencers are established distributed-systems practice, not a novel invention of this work. Google's Chubby paper describes sequencers carrying lock generation and requiring recipients to validate the sequencer; Kleppmann's fencing-token analysis emphasizes that the storage/resource service must reject stale tokens rather than relying on the lock holder's local belief. AWS guidance similarly treats idempotency as a durable contract that spans repeated requests and downstream side effects.

References:
- Google, *The Chubby Lock Service for Loosely-Coupled Distributed Systems*, OSDI 2006: https://research.google.com/archive/chubby-osdi06.pdf
- Martin Kleppmann, *How to do distributed locking*, 2016: https://martin.kleppmann.com/2016/02/08/how-to-do-distributed-locking.html
- AWS Well-Architected, REL04-BP04 *Make mutating operations idempotent*: https://docs.aws.amazon.com/wellarchitected/latest/framework/rel04-bp04.html
- AWS DynamoDB, *Working with items and attributes* (conditional-write idempotence): https://docs.aws.amazon.com/amazondynamodb/latest/developerguide/WorkingWithItems.html

The contribution here is not a new fencing algorithm. It is a LISE-specific, independently checkable corpus and protocol boundary for agent-originated effects: capability spendability follows provider/resource generation activation; every mutation route must be fenced; provider idempotency state is a separate trust domain; rollback of either provider-owned state is represented as an explicit counterexample; and read-only reconciliation remains independently available during mutation pauses. H49-H58 are synthetic histories, not proof of a production implementation.


## Activation acknowledgement loss (H059)

Provider-side activation and the authority's receipt/verification of that activation are separate events. H059 models a provider durably advancing to generation 2 while the activation response is lost. The resource rejects generation-1 operations, but the authority refuses to issue generation-2 capabilities until a read-only provider reconciliation confirms the active generation and records the acknowledgement. This avoids assuming that a local request or timeout proves provider activation.


## Idempotent activation request retry

The activation protocol distinguishes the request, resource-side mutation and authority acknowledgement. If the request acknowledgement is lost and the authority repeats the exact same generation request, the resource/authority protocol returns `ALREADY_REQUESTED` rather than treating the exact retry as a rollback or conflict. A request for the generation already active returns `ALREADY_ACTIVE`; a lower generation remains rejected. This is a read-only/idempotent control-plane retry and does not issue a capability or create a financial effect.


## No overlapping handoffs while an activation acknowledgement is pending

An exact retry of the currently outstanding generation request returns `ALREADY_REQUESTED`. If the resource has advanced beyond the authority's last acknowledged generation, a request for a *new* generation returns `ACTIVATION_ACK_PENDING`. The authority must first reconcile the provider's active generation; only then may it begin another generation handoff. This prevents a later request from overwriting the recovery context for a provider activation whose acknowledgement was lost.


## No superseding an unacknowledged activation request

The authority must not replace an outstanding generation request with a different generation until the outstanding request is resolved. This applies both while the request may still be in transit and after the provider has applied it but the acknowledgement is lost. Exact retries of the same requested generation return `ALREADY_REQUESTED`; a different generation returns `ACTIVATION_ACK_PENDING` until the authority can establish the resource state through read-only reconciliation. This avoids losing the correlation needed to recover an activation whose delivery/application status is uncertain.


## Bounded interleaving explorer

A separate finite-state challenger, `lise-benchmarks/effect-consistency-reference/interleaving_explorer.py`, explores all reachable states of a deliberately small one-resource model with generations 1–3. It enumerates request, provider-application, acknowledgement delivery, read-only reconciliation, capability issuance and dispatch transitions. The pinned development exploration is 42 states, 49 transitions, maximum depth 11, with zero invariant violations.

The model is intentionally bounded and does not establish unbounded safety, fairness/liveness, consensus, cross-host partition tolerance, cryptographic authenticity, complete route mediation or provider behavior. It is not TLA+/PlusCal. The executable receipt is in `lise-benchmarks/effect-consistency-reference/reports/provider-fencing-interleavings.v0.1.json`.
