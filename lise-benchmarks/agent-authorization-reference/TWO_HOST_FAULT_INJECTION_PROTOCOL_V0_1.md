# LISE two-host fault-injection protocol v0.1

**Status:** proposed execution protocol; not yet executed. This document defines the evidence required to move from the same-host child-process experiment in PR #7068 to an actual two-host distributed qualification.

## 1. Purpose and non-goals

The experiment tests whether two independent machines can safely act on one protected logical resource during concurrency, partition, failover, process death, stale outbox replay and uncertain provider outcomes.

The target is not a synthetic quorum schedule. It is an end-to-end experiment with independent operating systems, independent persistent storage, real network paths, and a separately running provider simulator.

This protocol does not certify a production provider, establish power-loss durability for every storage device, prove Byzantine fault tolerance, or establish a universal exactly-once guarantee.

## 2. Required topology

Use three independently addressable Linux VMs or physical machines:

| Role | Responsibility | Required independence |
|---|---|---|
| Host A | Initial authority/worker and outbox dispatcher | Separate kernel, boot ID, local persistent disk |
| Host B | Competing authority/worker and failover candidate | Separate kernel, boot ID, local persistent disk |
| Provider P | Fake effect endpoint, monotonic generation high-water register, durable idempotency journal | Separate machine and disk from A and B |

A fourth experiment-controller process may orchestrate barriers and fault injection. Its network/control channel must not accidentally bypass the data-plane partition being tested.

**Required:** Host A and Host B must not share the owner WAL or rely on a shared NFS/SMB file lock. Each host must use the actual replicated owner/consensus storage and fencing mechanism intended for deployment. Provider P must enforce generation and idempotency on the provider side, not trust caller-supplied assertions.

The current #6972 `JournaledOwnerV1` is a single-host local-file reference using POSIX `flock`. It is not the multi-host owner implementation and must not be presented as such. The PR #7068 same-host process race is an intermediate qualification only.

## 3. Freeze the experiment envelope

Before each run, record and retain:

- Mycelix repository, branch, exact commit SHA and dirty-tree status.
- Build toolchain, dependency lockfile digest and binary/container image digest.
- Host IDs, provider VM ID, machine/boot IDs, OS and kernel versions, CPU architecture, filesystem type and mount options.
- Consensus/replicated-store version, membership, quorum size and persistence settings.
- Provider simulator version, generation high-water state, idempotency retention policy and route inventory.
- Network topology, fault controller version, exact partition/drop/delay schedule and random seed.
- Clock source, NTP/PTP synchronization status, measured offset and uncertainty for every machine.
- Initial owner, provider, capability, outbox and idempotency state digests.

Use synthetic, non-financial effects only. Do not connect the experiment to live payment credentials, real beneficiaries or production mutations.

## 4. Stable operation identity

The same logical mutation must use the same immutable identity on Host A, Host B, every retry and every recovery attempt:

```text
owner_id
operation_id
operation_digest
capability_id
authority_generation
provider_idempotency_key
```

The provider idempotency key is derived once from the stable logical operation identity and is never replaced after an uncertain outcome. A provider-specific key expiry does not authorize creating a new logical operation ID. A changed digest under the same logical operation ID is a conflict, never a fresh operation.

Do not treat the presence of an idempotency key as universal permission to blindly retry UNKNOWN. First use an authoritative read-only lookup/reconciliation operation when the provider offers one. Retry only when the provider's documented contract explicitly qualifies retry for the observed response/outcome class (including transient-error flags, account/region scope, concurrency semantics and retention window). Otherwise hold the operation for reconciliation/manual resolution. The Adyen documentation profile in #7064 is a useful example of why this distinction matters: idempotency scope and transient retry conditions are narrower than a generic “same key is safe” assumption.

Keep these identities distinct:

- AuthZEN evaluation/request correlation ID: fresh for each policy evaluation.
- Mycelix logical operation ID: stable for the one intended effect.
- Provider idempotency key: stable across retries within the provider's declared scope and retention window.
- Authority/provider generation: monotonic fence for stale owners and stale outboxes.

## 5. Required fault schedule

Run each schedule with an immutable manifest and save the raw events. H-numbers cross-reference the existing synthetic schedule definitions in #7064; passing this real experiment must not be inferred from those synthetic fixtures.

| Case | Fault schedule | Required observation |
|---|---|---|
| T00 baseline | One authorized operation from A, then exact replay from B | One durable reservation, one provider effect, replay returns the prior result |
| T01 concurrent one-shot | A and B invoke the same capability/operation behind a synchronized barrier | Exactly one durable reservation and one provider effect; other caller receives a conflict/consumed/held outcome consistent with the owner contract |
| T02 minority partition | Isolate B from the owner quorum while keeping the experiment-control channel separate | B cannot reserve or advance authority; read-only reconciliation remains available where the storage/provider contract supports it |
| T03 stale outbox | A reserves at generation g; commit generation g+1 on B; then deliver A's delayed g outbox to P | Provider rejects the stale generation; effect count does not increase |
| T04 lost activation acknowledgement | P activates g+1 but A/B do not receive the acknowledgement | New-generation mutations remain held until a read-only query reconciles the provider generation; after reconciliation, only a fresh g+1 capability may dispatch |
| T05 crash before provider | Kill A after owner reservation is durably committed but before provider delivery | B recovers the same pending operation and completes that exact operation once |
| T06 provider applied, acknowledgement lost | P commits the effect; drop the response and kill A before it records/observes the provider acknowledgement; recover on B | B first uses a documented read-only lookup/reconciliation endpoint when available. A same-key retry is permitted only if the provider contract explicitly qualifies this exact uncertain-outcome path and the key remains within its documented scope/retention window. Otherwise B remains HOLD/UNKNOWN. No new key or operation ID; no second effect. |
| T07 stale snapshot | Restore B from a snapshot whose authority generation predates the current quorum/provider generation | B cannot reserve or dispatch from the stale snapshot |
| T08 provider-register rollback | In the test provider only, deliberately roll its generation high-water register backward | The adapter detects rollback and holds all mutations; read-only evidence records the mismatch |
| T09 bypass negative control | Deliberately route a test mutation around the owner/provider fence in a quarantined negative-control run | The experiment detects and records the bypass; this is an expected failure, not a passing safety result |

Run both A→B and B→A leadership/failover orderings. Repeat with delayed, duplicated, reordered and dropped messages. Do not count a queued, skipped or unexecuted schedule as a pass.

## 6. Event evidence format

Every participant emits append-only JSONL events with a schema version. At minimum, each event must contain:

- `schema`, `run_id`, `event_id`, `event_type`, `host_id`, `boot_id`, `process_id`, `binary_digest`.
- `operation_id`, `operation_digest`, `capability_id`, `authority_generation`, `provider_idempotency_key`.
- `invocation_id`, `parent_event_id`, `outcome`, `reason_code`.
- Host-local monotonic invocation and response timestamps.
- UTC wall-clock timestamps and the measured clock-offset/uncertainty bound.
- Owner transaction/sequence ID, provider request ID, provider result and provider journal sequence where available.
- Raw fault-controller action ID and the corresponding partition/drop/delay interval.

Provider P must emit its own effect ledger records. A caller-side “success” log is not evidence that the provider applied the effect. Retain raw journals, provider logs, fault-controller logs, clock measurements, event traces and SHA-256 digests of all artifacts.

### Cross-host time and real-time precedence

Do not compare raw monotonic timestamps from different kernels; each host has its own monotonic clock origin. Do not infer real-time precedence from wall-clock timestamps without a measured uncertainty bound.

For events A and B on different hosts, infer that A completed before B was invoked only if the upper bound on A's completion time is strictly earlier than the lower bound on B's invocation time after applying the recorded clock-offset uncertainty. Otherwise treat the operations as potentially overlapping. If the uncertainty is unbounded or clocks step during the run, do not claim a real-time ordering from those timestamps.

The captured trace must be converted by a reviewed adapter into the invocation/response history format used by #6971 and then checked by that independent oracle. The adapter must preserve exact operation identity, digest, response, and real-time precedence. Do not rewrite a failed history to make it linearizable.

## 7. Hard safety gates

A run qualifies only if all applicable safety gates pass:

- Zero duplicate provider effects for one stable logical operation.
- Zero stale-generation effects after a higher generation is active at P.
- Zero successful reservations by a minority or stale replica.
- Zero changed-digest reuse of an operation ID.
- Zero blind retry or new idempotency key after UNKNOWN.
- Zero direct-route bypass effects.
- Zero promotion of provider-only assertion to independent effect verification.
- All ambiguous outcomes remain explicitly UNKNOWN/PARTIAL/HELD until the defined reconciliation evidence resolves them.
- Read-only reconciliation remains available during mutation holds wherever the provider/storage contract promises it.

Positive controls must also pass: a valid exact operation is admitted; an already-durable reservation may finish according to its declared obligation semantics; and a fresh generation can proceed after successful read-only reconciliation.

Any violation is a failure. Do not average safety failures into a performance score.

## 8. Performance and recovery measurements

Report performance separately from safety:

- p50, p95 and p99 latency for reserve, provider dispatch, acknowledgement and reconciliation.
- Throughput and queue depth under contention.
- False-denial rate on valid positive controls.
- Hold rate and unresolved-UNKNOWN duration.
- Read-only reconciliation availability under partition.
- Failover time, recovery time and time to resume safe mutations.
- Duplicate/conflict/idempotent-replay distributions.

Report raw denominators, repetitions, seeds and confidence intervals. Use scenario diversity as well as repeat count; repeating one deterministic schedule thousands of times is not thousands of independent fault scenarios.

## 9. Exit criteria and claim ceiling

A successful two-host run qualifies only the exact code SHA, topology, provider simulator, persistence settings, fault schedule and clock-measurement envelope that were tested.

It does not prove arbitrary partitions, all storage stacks, Byzantine behavior, all provider contracts, power-loss behavior, real settlement finality or universal exactly-once execution.

The progression is:

1. #6972: one-process local durable journal and fake provider.
2. #7068: two independent requester processes contend on one same-host owner journal; a third, separate fake-provider process commits to its own durable provider journal but withholds the acknowledgement; the blocked winner is killed, the waiting contender performs read-only reconciliation, and a fourth process verifies the final one-reservation/one-effect state. The exact raw six-event history is checked with #6971. This remains same-host IPC and local `flock`, not a networked provider or independent-host quorum.
3. This protocol: two independent hosts, real network faults, actual replicated owner/consensus adapter and separate provider process/machine.
4. #6971: independent concurrent-history/real-time-precedence checker applied to the captured cross-host traces.
5. Provider qualification: replace the fake provider with a selected provider sandbox only after its idempotency, fencing, lookup, retention and outcome-evidence contracts are documented and tested.

Until steps 3 and 4 have run and passed on exact artifacts, the correct claim remains **same-host process safety plus bounded model evidence**, not cross-host distributed one-shot uniqueness.
