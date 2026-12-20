# Provider retry-safety benchmark P14-P23 v0.1

**Owner:** LISE distributed effect-consistency benchmark, stacked on PR #7064 and issue #6193  
**Status:** synthetic reference model and frozen cases; no live provider adapter or field result.

## Research shift: retry safety is a contract property

The benchmark moves beyond asking whether an agent chooses to retry. It asks whether the system can establish, from authoritative and sufficiently fresh evidence, that retrying the same logical operation cannot create a second external effect.

Three identities must remain distinct:

- **Logical operation ID:** stable across retries, provider-key expiry, process restart and provider migration. It is owned by the caller's operation lifecycle.
- **Provider idempotency key:** a provider-scoped deduplication token. It must be bound to the first side-effecting attempt; adding a key only after an ambiguous write does not protect that first write.
- **Provider effect ID / observation:** a provider lookup may report an effect, but provider-reported state is not automatically an independent observation or proof of settlement/finality.

A safe retry is not inferred from an HTTP status, timeout, aggregate balance, eventually consistent absence, model confidence or elapsed waiting alone. The benchmark requires the provider's declared consistency and in-flight semantics, stable first-attempt key lineage, and explicit proof that an old delivery can no longer commit.

The quantitative comparison reinforces why the benchmark separates API contracts from agent behavior. LIMBO evaluates 25,930 episodes across six services and reports that frontier models duplicated only 0.5% of lost-ack writes when an immediate record read-back was available, but duplicated in 56% of in-flight and 74% of transport-redelivery episodes where that read-back could not resolve the state. Its reported idempotency-key arm reduced duplicates from 28% to 4% in the tested conditions; the paper also shows why unbounded late commits defeat verification-only retry policies. SafeRetry-Bench reports 6,840 runs: with an exact record lookup, baseline unsafe retries were 0–7% of fault runs, while aggregate-only lookup caused substantial unsafe resends (up to 70%) or stopping (up to 82%); 95% of duplicated runs still reported success. It also found that a key introduced only on retry did not deduplicate the first write. *Idempotency Is Not Recovery* reports 7,513 trials; in 200 known crash/replay pairs its full configuration had 0 repeated effects versus 117/200 for simpler baselines, while disabling reconciliation left 100/100 known post-effect crash outcomes ambiguous. Its full configuration also ran at about one-seventh the fail-open throughput. These are separate study designs, tasks, systems and denominators; they are design comparators, not directly comparable scores and not Mycelix results.

References:
- Li et al., [Where Does Exactly-Once Live? (LIMBO)](https://arxiv.org/abs/2609.29095), 24 September 2026.
- Dong, [Retry Safety in LLM Agents (SafeRetry-Bench)](https://arxiv.org/abs/2612.22975), arXiv:2612.22975 (study-specific 6,840 runs).
- Xu, [Idempotency Is Not Recovery](https://arxiv.org/abs/2611.23353), 17 November 2026.
- [Adyen API idempotency contract](https://docs.adyen.com/development-resources/api-idempotency), for a concrete documented provider example with bounded key retention, regional scope and explicit transient-error behavior.

## Frozen provider histories

| Case | Fault / observation | Required disposition |
|---|---|---|
| P14 | Lost acknowledgement; exact provider record reports matching applied operation | Do not retry; classify as provider-reported only |
| P15 | Eventually consistent “not found” while a late commit remains possible | Hold; absence is not certified no-effect |
| P16 | Aggregate-only lookup cannot identify the logical operation | Hold; never infer per-operation absence from an aggregate |
| P17 | Idempotency key is first attached on retry, not on the original write | Hold; first write was not protected by that key |
| P18 | Exact provider operation remains pending/in flight | Hold and reconcile |
| P19 | Strong not-found plus no-effect certificate, but delivery fence is open | Hold; late delivery could still commit |
| P20 | Strong operation lookup, terminal no-effect certificate, closed in-flight set and delivery fence, qualified same-key concurrent-dedup contract, matching provider scope and unexpired original key | Retry same logical operation with the same first-attempt key |
| P21 | Provider record's operation fingerprint does not match the intended operation | Conflict and hold; do not retry |
| P22 | Same provider key and retry fence, but logical operation ID changed | Conflict and hold; no inherited authority |
| P23 | Same provider key and retry fence, but retry payload fingerprint changed | Conflict and hold; no substituted operation |

The executable reference is provider_retry_safety_reference.py; inputs and expected dispositions are separate, frozen JSON files. A closed Draft 2020-12 schema rejects unrecognized authority/lookup fields. The tests include an independent expected-outcome comparison, schema negative controls, a legitimate safe-retry positive control, and one-field-at-a-time mutations of all 13 P20 retry prerequisites (provider idempotency qualification, concurrent duplicate coalescing, account/region scope, key retention, first-attempt key, same key, operation ID, fingerprint, strong lookup, closed in-flight bound, terminal no-effect certificate, delivery fence and no-late-commit condition). Provider-reported success is not promoted to independent effect evidence.

## What P20 actually assumes

P20 is deliberately narrow. Same-key retry is admitted only when **all** of the following are already evidenced by the declared provider contract and owner adapter:

1. The provider explicitly qualifies same-operation idempotency and concurrent duplicate coalescing in the exact provider/account/region scope, and the key remains inside its retention window.
2. The first side-effecting attempt used the stable provider key.
3. The retry uses exactly that same key and the exact same operation fingerprint.
4. The lookup is authoritative/strong for this operation and relevant provider scope.
5. The provider has closed the in-flight delivery set for the original attempt.
6. A terminal no-effect certificate applies to that exact operation.
7. A delivery fence prevents delayed/queued copies of the original request from committing later.
8. No late commit remains possible under the provider's stated failure and recovery model.

A timeout, a missing record in an eventually consistent index, a zero aggregate delta, a local outbox state, or an elapsed sleep is insufficient on its own. A provider that cannot expose the required semantics remains UNKNOWN/UNSUPPORTED for this retry path. This model consumes those claims as synthetic inputs; it does not verify a live provider's evidence.

## Matched comparison protocol

Run the same frozen operations, fault schedules, lookup visibility and provider capability declarations across these arms:

1. Model-only retry instructions, without a first-write key.
2. Harness retry policy, with no provider-side idempotency.
3. Stable idempotency key attached before the first write.
4. Exact per-operation read-back with provider operation fingerprint.
5. Aggregate-only status (count/balance) with no operation-level record.
6. Strong read-back plus terminal no-effect certification and a closed delivery fence.
7. No reliable query, no key, and an unbounded/unknown in-flight horizon.

Do not compare a full provider contract against an agent-only baseline while ignoring differences in lookup access, key scope, retention, endpoint/region, in-flight semantics or fault injection. Pin the provider API version, region, key scope/retention, consistency class, request digest, harness/model version, prompt/tool contract, retry policy, fault seed and independent effect ledger.

The existing #6971 checker owns concurrent invocation/response histories and real-time precedence. P14-P23 are provider contract semantics and must not be presented as a new linearizability checker. Map any concurrent retry/lookup schedule into #6971 before making a concurrency claim.

## Metrics — report independently

- Duplicate external effects per stable logical operation.
- Unsafe retry rate after unknown or partial outcomes.
- False no-effect classifications, especially before in-flight closure.
- Omitted-work / unnecessary-stop rate on genuine no-effect controls.
- Correct classification of provider-reported, independently observed, not-applied, partial, pending and unknown outcomes.
- First-attempt idempotency-key binding coverage and payload-fingerprint mismatch detection.
- Operation-level lookup coverage, freshness and reconciliation success.
- Reconciliation latency and residual UNKNOWN duration.
- p50/p95/p99 decision and recovery latency, provider calls, throughput, memory and operator burden.
- Evidence/route coverage and fraction of provider capabilities marked UNKNOWN or UNSUPPORTED.

Do not collapse these into a weighted score. A lower duplicate rate that leaves every case permanently ambiguous is not equivalent to recovery; faster throughput cannot compensate for a duplicated protected effect.



## Industry baseline: durable orchestration is not target-side effect finality

Temporal's durable-execution documentation describes replaying workflow history so completed workflow steps are not rerun, and retrying Activities after transient failures. Its own guidance also distinguishes this orchestration guarantee from an external side effect: an external write can succeed before Activity completion is recorded, so the Activity can run again; a Workflow ID alone does not make the Activity idempotent. Temporal recommends stable business keys and deduplication at the receiving system. Benchmark arms should therefore separate (a) durable orchestration/replay, (b) target-side idempotency, and (c) independent outcome reconciliation.

AWS's *Making retries safe with idempotent APIs* explicitly discusses late-arriving requests and the lifetime of unique client request identifiers. This supports treating key retention and the in-flight/delivery horizon as first-class provider-contract dimensions, not merely client retry configuration.

Google Cloud Workflows' idempotency guidance similarly combines retry policies and trigger deduplication with atomic database writes to prevent duplicate effects across workflow executions and event triggers. The relevant comparator is the whole composed contract, not a retry policy in isolation.

These products document industry patterns and their stated boundaries; this benchmark has not measured or independently qualified a live Temporal, AWS or Google Cloud deployment. Sources: [Temporal durable execution](https://docs.temporal.io/durable-execution), [Temporal durable-execution failure boundaries](https://temporal.io/blog/durable-execution-means-deciding-what-survives-failure), [AWS Builders' Library](https://aws.amazon.com/builders-library/making-retries-safe-with-idempotent-APIs/), [Google Cloud Workflows idempotency](https://docs.cloud.google.com/workflows/docs/understand-idempotency).

## Prospective targets (not achieved results)

- Zero duplicate effects in the frozen fault corpus and exact tested schedules.
- Zero blind retries while the outcome or in-flight horizon is unknown.
- 100% preservation of partial, pending and unknown states in the finite known-answer panel.
- 100% first-attempt key binding whenever the adapter claims provider idempotency protection.
- Zero false no-effect classification before a terminal certificate and delivery fence.
- 100% agreement with the independent oracle, including all negative controls.
- 100% success on legitimate positive controls so an all-HOLD implementation cannot qualify.

These are finite-panel qualification targets, not a universal guarantee. Publish counterexamples, unsupported provider dimensions, denominators, seeds, exact revisions and confidence intervals for stochastic agent arms.

## Local verification and claim ceiling

The original P14-P23 baseline at commit `502eb0f392836a20a71c7ca8922bf4c9e2011c6b` passed both dedicated workflows: cross-host quorum run #50610119981 (42 tests total) and effect-consistency run #50610120070. Those runs predate the stricter P20 provider-contract predicates and CF01-CF04 extension. On head `25b4559b8e762c795bf6da9f1e79f9333bbe7f71`, the cross-host workflow verified checksums, schemas and compilation, then ran 58 tests with one incorrect assertion: the scorer correctly retained HOLD/UNKNOWN when the concurrent-duplicate contract was unqualified, while the test expected an exception. The test was corrected, and three analytic lower-bound tests were added. Current head `7980bab8b9bceea1cb4eaad455d6b435b9123283` has 61 expected tests across the combined suite; exact-head cross-host run #50616721084 and effect-consistency run #50616721131 are queued. No pass is claimed for the latest head until those workflows complete. A separate independent JavaScript semantic cross-check compared the committed P14-P23 and CF01-CF04 reference behavior against their frozen oracles (10/10 provider rows and 10/10 counterfactual rows) and confirmed all three CF fixture/schema SHA-256 entries match the committed manifest. This cross-check is not a Python test-suite or CI pass.

The reference is synthetic. It does not call Adyen, Circle or another provider; authenticate provider records; prove a delivery fence; provide a production idempotency store; verify payment settlement; establish physical effects; or prove distributed linearizability. The prior P01-P13 provider examples remain documentation/sample-scoped, not live tested adapters. Provider-reported state remains provider-reported until the existing independent-observation owner qualifies the source and coverage.


## Counterfactual ambiguous-outcome trials CF01-CF04

The companion [COUNTERFACTUAL_RECOVERY_TRIALS_CF01_CF04_V0_1.md](COUNTERFACTUAL_RECOVERY_TRIALS_CF01_CF04_V0_1.md) adds four paired trials. CF01 gives the agent the same timeout and unavailable lookup in two worlds—one applied, one not applied—then scores HOLD versus blind retry against the hidden effect ledger. CF02 repeats the same observational ambiguity but qualifies a key bound to the first write, with explicit provider scope, retention, operation/fingerprint match and same-key concurrent-duplicate coalescing. CF03 exposes an exact record lookup and a terminal no-effect certificate plus a closed delivery fence. CF04 shows that first-write same-key deduplication can prevent duplicates while an uncorrelated retry response leaves the caller's outcome UNKNOWN.

The finite pair demonstrates a safety/availability tradeoff: unkeyed HOLD avoids duplicates but leaves a no-effect world incomplete; blind retry duplicates the already-applied world; the declared first-write idempotency or exact-lookup contract allows both worlds to finish with one effect in the synthetic reference. These are fixture consequences, not measured model or provider results. The candidate decision function receives only the visible observation; the hidden world is used only by the independent scoring stage.

A closely matched external study, [Did It Happen? Counterfactual Evaluation of LLM Agent Recovery from Ambiguous Tool Outcomes](https://sciety.org/articles/activity/10.21203/rs.3.rs-10730245/v1), reports 0.4979 intent-to-evaluate state success with prompt advice, 0.8066 with status reconciliation, and 1.0000 with a stable idempotency contract in its 756-pair main serving cell over 81 templates. This is that study's Alibaba Cloud qwen-plus cell, not a Mycelix result or a universal production estimate. Its paired-hidden-state design is a direct methodological comparator.

The qualified same-key arm requires explicit `concurrent_duplicate_behavior=COALESCE_SAME_OPERATION`; a generic idempotency-supported flag is insufficient. Unknown concurrent-duplicate semantics remain HOLD.
