# Privacy Release Authority Composition v1

**Status:** Research reference / proposed integration contract  
**Date:** 2026-12-16  
**Owner:** Commerce composition adapter only

## Thesis

A privacy-sensitive release is an irreversible information effect. An authorization decision is insufficient unless the exact artifact, recipient, budget commitment, current authority dependency cut, and every inventoried effect owner are bound to independently verifiable evidence at the effect boundary.

This RFC composes existing Mycelix owners. It does not create another identity registry, policy engine, capability authority, revocation service, effect owner, distributed lock service, or DP accountant.

## Mandatory upstream ownership

- Directory Fabric request-scoped causal dependency closure and decision/effect receipts: [#6441](https://github.com/Luminous-Dynamics/mycelix/issues/6441).
- Directory Fabric multi-owner revocation barrier: [#6476](https://github.com/Luminous-Dynamics/mycelix/issues/6476).
- Typed authority high-water and fencing proof envelopes: [#6562](https://github.com/Luminous-Dynamics/mycelix/issues/6562).
- LISE exact-operation authorization and outcome reconciliation: [#6136](https://github.com/Luminous-Dynamics/mycelix/issues/6136).

Commerce owns only the adapter that joins these receipts to the privacy budget, release intent, ciphertext, recipient, and materialisation event.

## Why this boundary matters

Tranche 7 established a locally serialized, signed release/revocation reference. A local database cannot prove that every independently executable route has stopped accepting an older authority generation. A revocation broadcast is not a barrier. A signed coordinator assertion is not evidence that all sinks installed a fence. A Holochain DHT observation is not a linearizable currentness read.

## Composition flow

1. Freeze the exact release request, recipient, purpose, policy and logical operation.
2. Obtain the request-scoped causal authority dependency cut from #6441. The cut binds the exact request digest, policy, graph snapshot, required dependencies, per-dependency frontiers, verifier identity/build and currentness window. Missing, unresolved or unverified dependencies yield HOLD.
3. Obtain an independently verified effect-surface inventory. It must enumerate every protected route and the authoritative owner that can materialise or expose the artifact. An unknown or non-fenceable route blocks strict completion.
4. Obtain the signed revocation request and owner-local fence receipts from #6476. Each owner must serialize effect commits against revocation, durably install the newer generation, read it back, and ACK only after older in-flight effects have drained.
5. Verify a global barrier receipt that embeds the full signed revocation request and every full signed owner ACK. Check exact one-to-one owner coverage, no extras/substitution/duplicates, signatures, scopes, route sets, owner epochs, generations, durability/read-back and external high-water proofs.
6. Obtain the exact-operation decision/attempt/outcome contract from #6136. Bind the same logical operation, request, recipient, budget receipt, effect route and artifact digest across decision and execution. Unknown outcome blocks a new mutation until reconciled under the same idempotency identity.
7. Materialise only after all proofs and the committed privacy-budget receipt verify. Record ARTIFACT_MATERIALIZED_FOR_RESPONSE before returning bytes.

## Owner-local linearization

Each effect owner must enforce its generation at the same serialization boundary that commits the protected effect.

An effect that acquires the owner's current-generation fence first may finish before that owner ACKs revocation. The owner ACK is issued only after that effect has committed or otherwise been accounted for, and the newer generation has been durably committed and read back. An effect attempting mutation after the fence commit is rejected. This is an owner-local property, not one atomic distributed transaction across all owners.

Partial progress remains PENDING. A global strict ACK is valid only after every owner in the independently verified, frozen inventory ACKs. If any owner is unavailable, route unknown, proof missing, or anti-rollback unavailable, strict status remains HOLD/PENDING. Do not silently switch to bounded staleness.

## Strict versus bounded staleness

Strict revocation requires all inventoried effect owners to install and read back the fence. Bounded-staleness availability is a separate declared profile with an explicit exposure horizon, allowed stale dependencies and prohibited effects. It must not be labelled immediate revocation or barrier completion.

Previously materialised data cannot be recalled. The system may block future materialisations, revoke future capabilities, and document exposure, but must not claim to claw back bytes already disclosed.

## Non-compensatory invariants

- Global ACK implies exact 100% coverage of the frozen independently verified owner set.
- Owner ACK implies durable fence commit, exact read-back, and no old-generation in-flight effect remains unaccounted.
- Old-generation effects cannot newly commit after an owner ACK or global ACK.
- Inventory or topology drift invalidates the pending barrier and requires re-closure.
- Authority dependency closure must exactly cover the independently verified required dependencies.
- Release decision must be newer than the barrier and current dependency cut.
- A release binds exact recipient, artifact, budget receipt, decision, dependency cut and owner generations.
- One logical operation ID cannot be reused with a different artifact or recipient.
- Unknown external outcome is not failure-no-effect.
- Materialised-for-response is not network delivery or recipient acknowledgement.

## Competitive evaluation

Compare, under the same fault schedule and sinks:

1. Transactional outbox plus idempotent consumer.
2. Kubernetes Lease/resourceVersion plus sink-side fencing.
3. etcd lease/transaction plus sink-side fencing.
4. Holochain DHT-only revocation observation.
5. The composed Mycelix strict barrier.

Do not claim the composed design is faster or safer until matched tests show it. A consensus KV does not by itself fence a cache, object store, worker, or gateway; those sinks must enforce generations. DHT gossip is useful for distribution and convergence, but delayed visibility under partitions must not be confused with immediate effect linearization.

## Required qualification

- Full typed high-water and owner-fencing proof verification from #6562, with anti-rollback outside the protected database.
- Independent verification of route-inventory completeness.
- Rust adapter and byte-identical cross-language vectors; the current Python profile is not RFC 8785 JCS.
- TLC/TLA+ model for effect-lock/fence races, partial completion, restart, stale failover, backup restore, inventory drift and partitions.
- Real two-process/three-owner fault runs including a worker paused before effect.
- Independent reconciliation of unknown outcomes and materialisation evidence.
- Exact-head Rust formatting, tests, WASM checks where applicable, and CI receipts.

## Claim ceiling

This reference proves only that its bounded executable test model rejects incomplete, stale, misbound, non-durable, duplicated or invalid proof inputs. It does not establish production multi-host security, real Directory Fabric integration, full physical fencing, a complete route inventory, DP mechanism correctness, global atomicity, or superiority to SOTA.
