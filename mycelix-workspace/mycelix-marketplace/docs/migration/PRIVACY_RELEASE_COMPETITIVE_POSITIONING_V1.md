# Privacy Release Authority Composition — competitive positioning

## Defensible contribution

The proposal is not a new message queue, consensus database, identity layer or privacy accountant. It is a composition contract for an irreversible information effect:

- the exact request and authority dependency closure;
- the complete inventoried set of effect owners;
- each owner's local generation fence and durable ACK;
- a global receipt embedding all owner proofs;
- a committed privacy-budget receipt;
- the exact recipient, artifact and logical operation;
- explicit reconciliation of unknown outcomes.

The claim to test is narrower: **after a strict barrier ACK, no inventoried owner can newly materialise an effect under an older authority generation.**

## Where established approaches fit

### Transactional outbox

Keep it. The outbox is an excellent durable dispatch mechanism. It atomically couples application state and intent to publish, while downstream delivery can be at-least-once. Idempotent consumers remain essential. It does not automatically establish complete effect-route inventory or sink-side revocation fences.

### Kubernetes Lease

Useful for electing/renewing a controller and coordinating a holder. It is not sufficient by itself: every protected sink still needs to enforce a monotonic generation and reject stale workers. A paused former leader is the adversarial test.

### etcd

Provides atomic compare-and-swap transactions and strong consistency for linearizable operations. It can be a coordination primitive or high-water authority. It does not prove that unrelated caches, storage gateways, download services or worker queues actually enforce the new generation.

### Holochain DHT

Useful for peer-held replicated evidence and eventual visibility across a network. During partitions, peers can see different local state before gossip/healing. A DHT entry announcing revocation is therefore not itself proof that all effect owners have fenced old authority. The marketplace's two-conductor conflict tests are a valuable network-validation foundation, but the strict revocation owner inventory and sink ACKs are a separate proof obligation.

### Tranche 7 local gate

Provides a local commit-before-delivery reference, signed local revocation and recovery. Tranche 8 adds a composition boundary for full external owner proofs; it does not upgrade that local model into production distributed security.

## Where Mycelix could outperform incumbents

The plausible win is not raw latency. It is auditable semantics and fewer false claims at the release boundary: exact owner coverage, proof-carrying barrier completion, explicit stale/unknown states, and a reproducible trace from authority to materialisation.

The design may be slower and less available than an event broadcast or cached revocation check. That is an intentional trade-off for strict mode, not a universal advantage. A bounded-staleness mode may offer better availability but must be separately declared and quantified.

## Minimum fair comparison

Use the benchmark protocol in PRIVACY_RELEASE_COMPOSITION_BENCHMARK_V1.md. Compare outbox, Kubernetes Lease, etcd, Holochain-DHT-only and the composed candidate with identical owner processes, route inventory, durable sinks and failure schedules. Report safety gates separately from latency and throughput. An unmatched or weaker baseline cannot substantiate superiority.

## Current verdict

- Architectural complementarity: plausible.
- Strict multi-owner correctness: reference-model hypothesis only.
- Rust/Holochain integration: not demonstrated in this tranche.
- Distributed performance: not measured.
- SOTA superiority: not established.
