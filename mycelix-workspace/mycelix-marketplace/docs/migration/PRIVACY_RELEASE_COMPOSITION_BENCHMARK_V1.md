# Privacy Release Authority Composition Benchmark v1

**Status:** Frozen research protocol; proposed gates, not product SLOs  
**Date:** 2026-12-16

## Objective

Compare whether a privacy-sensitive release can be stopped at every known effect owner after a revocation barrier, without accepting stale authority, while preserving exact operation, artifact, recipient and budget lineage.

The experiment compares complete implementations under the same workload, failure schedule, security scope, owner inventory, cryptographic profile, hardware and persistence guarantees. A candidate may not receive credit for claiming routes or owners outside the tested inventory.

## Implementations to compare

A. Transactional outbox plus idempotent consumer.  
B. Kubernetes Lease/resourceVersion plus sink-side generation enforcement.  
C. etcd transaction/lease plus sink-side generation enforcement.  
D. Holochain DHT-only revocation observation.  
E. Mycelix composition: request-scoped dependency cut, independently verified owner inventory, owner-local fencing, full signed barrier receipt, exact-operation reconciliation and release gate.

All candidates use identical sinks and test workloads. If a baseline does not claim strict revocation, report that mismatch instead of declaring it failed.

## Frozen topologies

- Local: one process and three logical owners; reference-model correctness only.
- Single-region: three independently operated owner processes, separate durable stores, one coordinator.
- Multi-region: three owners across three failure domains, independent network paths and separate storage.
- Holochain profile: two independent conductors and explicit partition/heal schedule; DHT visibility latency is measured separately from owner effect fencing.

## Required fault schedule

1. Effect acquires owner fence before revocation; revocation waits for the effect to finish or be accounted for.
2. Revocation installs first; a paused stale worker resumes and must be rejected.
3. Coordinator crashes after one or more owners ACK; exact resume must not regress generations.
4. Owner commits fence but ACK response is lost; independent durable read-back must recover the same ACK.
5. Missing, extra, duplicate, stale, forged, wrong-scope and substituted owner ACK.
6. Effect owner is unavailable; strict barrier stays pending.
7. Inventory/route topology changes during a pending barrier; old inventory receipt is invalidated.
8. Database restore or stale replica promotion attempts to regress the high-water generation.
9. Duplicate and reordered revocations, key rotation and revoked signer.
10. Authority dependency cut omits a required deny, key, membership, recipient or status dependency.
11. Decision predates the barrier, cut is stale, policy changes, or authority epoch advances.
12. Changed artifact/recipient under the same operation ID.
13. Effect commit returns unknown; retry must reconcile the same operation and cannot create a second output.
14. Materialisation succeeds but transport receipt is missing; UI must not claim network delivery.

For each scenario, record seeded schedule, injected fault, exact build/source digest, owner identities, action receipts, observation receipts, recovery path and independent oracle verdict.

## Non-compensatory safety gates

- Zero post-owner-ACK old-generation commits.
- Zero post-global-ACK old-generation commits.
- Zero global ACK with incomplete or non-exact owner coverage.
- Zero barrier completion from a digest-only or unverified proof.
- Zero release with incomplete authority dependency closure.
- Zero release with missing/unknown effect route inside the declared scope.
- Zero uncommitted privacy budget receipt at materialisation.
- Zero wrong recipient or changed artifact under an existing operation ID.
- Zero unknown outcome silently treated as no-effect.
- Zero incorrect network-delivery or prior-data-recall claims.

Any violation blocks qualification; latency or throughput cannot average it away.

## Metrics

Report median, p95, p99 and maximum for: owner fence install, old-effect drain, durable read-back, owner ACK, full barrier, coordinator recovery, independent barrier verification, release decision, artifact materialisation, and end-to-end intent-to-materialisation.

Also report: throughput under concurrency; owner count and route count; bytes/signatures per proof; CPU and memory; durable write amplification; recovery time; strict availability during partitions; percentage of requests held; false allow and false deny rates; stale-authority exposure duration; owner-inventory recall; and exact-operation duplicate count.

Include confidence intervals and raw per-operation outcomes. Separate cold start, warm steady state and failure/recovery runs. Freeze hardware, runtime, cryptographic library, durability settings and dataset before measurement.

## Proposed engineering targets (hypotheses)

These are candidate qualification goals, not measured achievements:

- 100% exact owner-set coverage for every completed strict barrier.
- Zero stale effect after owner/global ACK across all fault schedules.
- Healthy single-region, three-owner strict barrier p95 <= 1 second.
- Three-region, three-owner barrier p95 <= 5 seconds when all owners are reachable.
- No more than 20% p95 ordinary-release regression versus matched T7/outbox baseline.
- Owner-inventory recall 100% in finite synthetic worlds; unknown route means HOLD.
- Zero duplicate materialisation in all replay and unknown-outcome tests.

Do not relax safety requirements to meet time targets. If the owner is unavailable, strict completion should sacrifice availability rather than manufacture authority.

## Evidence format

Each run emits a content-addressed manifest binding: source revision, binary/container digests, configuration, topology, owner inventory, seed/schedule, fault hooks, toolchain, dataset, raw receipts, independent oracle build, summary and claim ceiling.

Queued, skipped, mocked, simulated and unrun checks are different statuses. A successful API response is not evidence of sink-side effect ordering. A signature proves who signed bytes, not that the claimed external event actually occurred.

## Claim ceiling

A passing three-owner experiment establishes only the tested topology, route universe, fault schedule and build. It does not establish internet-scale behaviour, arbitrary Byzantine tolerance, general production safety, globally atomic effects or physical fencing beyond the tested actuator evidence.
