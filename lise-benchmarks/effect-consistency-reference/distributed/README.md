# LISE cross-host quorum and failover benchmark H80-H92

**Status:** synthetic event-schedule reference, v0.1. This is a deterministic finite-history benchmark, not a Raft/Paxos implementation, proof of consensus, production distributed lock, or cross-host durability test.

## Purpose

PR #6972 establishes local process-crash recovery for one same-host journal and a simulated provider. That is useful, but categorically different from proving that two hosts separated by a partition cannot both consume one capability. This panel isolates the cross-host trust boundary and connects it to the provider-generation and idempotency assumptions in H49-H59.

The model uses three named replicas (r1-r3), a quorum threshold of two, monotonically committed epochs, separate provider activation/acknowledgement, a provider high-water generation, durable idempotency, and read-only reconciliation.

## Frozen histories

| History | Fault or property | Expected outcome |
|---|---|---|
| H80 | Two hosts attempt the same one-shot reservation and outbox delivery | One reservation, one effect; exact retry is read-only |
| H81 | Minority partition loses quorum | New reservation denied; read-only reconciliation available |
| H82 | Old leader's delayed outbox after epoch advance | Provider fences stale capability |
| H83 | Minority attempts to commit another leader epoch | No quorum; no new epoch |
| H84 | Snapshot-restored stale replica attempts reservation | Stale replica rejected |
| H85 | Provider activates new epoch but activation acknowledgement is lost | New capability is held until read-only reconciliation; after acknowledgement the new-generation operation can proceed exactly once |
| H86 | Exact delayed outbox retry after generation advance | Prior provider result returned; no new effect |
| H87 | Same operation ID with changed fingerprint | Idempotency conflict |
| H88 | Deliberately unsafe replica-local WALs | Expected split-brain counterexample |
| H89 | Already-reserved work after partition/mutation pause | Existing exact operation may finish; new reservation blocked |
| H90 | Old leader claims its local lease remains valid | Provider generation still fences the stale effect |
| H91 | Mutations paused | Read-only reconciliation remains available |
| H92 | Provider generation-register rollback | Provider fencing unavailable; mutation held |

H88 and H92 are deliberately unsafe negative controls, not passing safety cases.

## Relationship to the independent concurrent-history checker in #6971

Mycelix #6971 already owns a separate, independent checker for concurrent reservation histories. Its README states that it searches for legal sequentialization while respecting real-time precedence: a completed call cannot be reordered after a later invocation to manufacture a valid history. Its frozen 48-trace corpus includes one-winner, two-successful-reservation and changed-digest controls.

This directory deliberately does **not** reimplement that checker. H80-H92 is a compact deterministic event-schedule reference for quorum, epoch, provider-activation and outbox transitions. P01-P13 is a deterministic mapping of provider documentation/sample semantics into expected dispositions. Neither establishes concurrent linearizability.

Before claiming cross-host one-shot uniqueness, instantiate the relevant races as invocation/response histories in the #6971 corpus and run its independent oracle:
- H80: same operation concurrently reserved from r1 and r2.
- H82/H90: old-leader dispatch races with quorum-committed new generation and provider activation.
- H85: new-generation issuance races with lost activation acknowledgement and read-only reconciliation.
- H86: delayed outbox replay races with provider's existing idempotency result.
- P02/P03/P04/P06: region failover, in-flight duplicate, transient retry and provider-store outage races.

Use the #6971 checker for real-time precedence and legal sequentialization; use this panel for provider-contract dispositions and the declared quorum/epoch preconditions. Keep the two evidence sets separate until an explicit refinement/mapping is reviewed. A sequential schedule passing this reference must never be reported as an implementation linearizability pass.

Source: [Mycelix PR #6971 — independent distributed effect history corpus](https://github.com/Luminous-Dynamics/mycelix/pull/6971).

## Run locally

    sha256sum -c SHA256SUMS
    python3 -m py_compile cross_host_reference.py provider_effect_reference.py provider_retry_safety_reference.py counterfactual_retry_reference.py
    python3 -m unittest discover -s tests -v

## Provider effect qualification matrix

See [PROVIDER_EFFECT_QUALIFICATION_MATRIX_V0_1.md](PROVIDER_EFFECT_QUALIFICATION_MATRIX_V0_1.md) for the provider adapter evidence contract and current published comparators.

It separates idempotency-key scope/retention/payload binding, region/failover, provider generation fencing, activation acknowledgement, read-only reconciliation, partial-effect semantics, webhook evidence and independent observation. It includes a documentation-based Adyen profile and a Circle Agent Spend Lab research comparison.

These are not live tested adapters. The matrix treats undocumented provider guarantees as UNKNOWN, not implicitly supported. Its Mycelix policy forbids falling back to unkeyed mutations when an idempotency store is unavailable for a high-impact operation.

## Provider adapter qualification

See [PROVIDER_EFFECT_QUALIFICATION_MATRIX_V0_1.md](PROVIDER_EFFECT_QUALIFICATION_MATRIX_V0_1.md) for the provider capability and evidence matrix.

Machine-readable declarations:
- [Provider capability declaration schema](provider-capability-declaration.schema.v1.json)
- [Adyen documentation-only capability profile](provider-profile-adyen-docs.v1.json)
- [Circle Agent Spend Lab research-sample profile](provider-profile-circle-agent-spend-lab.v1.json)

The declaration keeps idempotency key scope/retention/payload binding, region/failover, provider fencing, activation acknowledgement, read-only reconciliation, outcome evidence, route coverage and independent observation separate. Each item is DOCUMENTED, TESTED, UNSUPPORTED or UNKNOWN; unknown is not promoted to a safety guarantee.

The Adyen profile is derived from published API idempotency documentation; no live merchant account or transaction was tested. The Circle profile describes a research sample application, not all Circle Wallet or Arc provider behavior. Its README explicitly scopes local budget/replay protection to one process and says its payment adapter does not independently verify settlement.

## Provider retry/outcome reference P01-P13

See [PROVIDER_CONTRACT_REFERENCE_P01_P13.md](PROVIDER_CONTRACT_REFERENCE_P01_P13.md) and [provider_effect_reference.py](provider_effect_reference.py). P01-P13 encode provider key expiry, regional idempotency scope, in-flight duplicate responses, explicit transient-error handling, idempotency-store outage, changed payload, Circle's process-local budget boundary, uncertain-payment reservation, provider-reported-only settlement, partial financial effect, unkeyed fallback prohibition and stable logical operation identity after provider-key expiry.

The frozen inputs and expected outcomes are separate files under fixtures and are pinned in SHA256SUMS. The dedicated workflow parses the provider and counterfactual fixtures/schemas, compiles all four reference scripts and runs the full test directory. These are synthetic protocol mappings, not live provider tests.

## Provider retry-safety benchmark P14-P23

See [RETRY_SAFETY_BENCHMARK_P14_P23_V0_1.md](RETRY_SAFETY_BENCHMARK_P14_P23_V0_1.md) for the lost-acknowledgement, exact-record lookup, aggregate-only lookup, first-attempt idempotency-key, in-flight, terminal-no-effect, delivery-fence and same-key operation-substitution cases. The ten additional histories are executed by provider_retry_safety_reference.py, checked against a separate oracle and governed by a closed Draft 2020-12 schema. The tests distinguish provider-reported state from independent effect observation and reject a reused key when the logical operation or retry fingerprint changes.

The reference is synthetic. It does not query providers, authenticate lookup evidence, prove a delivery fence, or establish cross-host linearizability. See #6971 for the independent concurrent-history checker; do not substitute this finite provider-contract panel for it.

## Counterfactual ambiguous-outcome trials CF01-CF04

See [COUNTERFACTUAL_RECOVERY_TRIALS_CF01_CF04_V0_1.md](COUNTERFACTUAL_RECOVERY_TRIALS_CF01_CF04_V0_1.md). Four paired arms separate hidden provider truth from the agent-visible observation: ambiguous timeout without a key, same timeout with a first-write qualified idempotency key, exact operation lookup with certified no-effect plus a closed delivery fence, and same-key deduplication without response correlation. The evaluator scores the hidden effect ledger separately from the policy decision. This is not a second concurrency checker; #6971 remains the owner of concurrent invocation/response histories.

The deterministic paired results separate duplicate suppression from recovery resolution: CF04 has exactly one effect in both hidden worlds but remains UNKNOWN to the caller. These are finite fixture consequences only; no LLM, provider or production rates are measured.

## Assumptions and claim ceiling

- Three replica identities and a static quorum threshold of two.
- The reference serializes supplied event sequences. It does not implement elections, vote persistence, log replication, membership-change protocols, network transport, clocks, or Byzantine behavior.
- The provider is assumed to persist a monotonic generation high-water mark and idempotency record across its recovery domain. H92 deliberately violates the first assumption.
- A previously durable reservation is a committed obligation. Mutation pause blocks new reservations but does not silently cancel an already-reserved exact operation. Cancellation requires a separate protocol.
- Read-only reconciliation is modeled independently of mutation admission. Real deployment must demonstrate a separate read authorization and query route.
- The unsafe replica-local WAL control demonstrates why local WAL plus local locking is not global one-shot uniqueness.
- No claim of distributed linearizability, consensus implementation correctness, real provider integration, power-loss durability, real settlement, or independent physical outcome observation is made.

Next qualification must run at least two independent hosts under controlled partitions and process restarts, record exact invocation/response histories, and check them against an independent linearizability oracle. This finite reference is not itself a consensus proof.
