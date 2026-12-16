# Civic Escrowed Quota Rights — Research Note v0

**Status:** hypothesis and comparative design; not a production implementation  
**Date:** 2026-12-16  
**Related:** #6929, #6936, RFC-0011, RFC-0012

## Motivation

The current Civic resource-allocation design has two safety boundaries: each provider serializes its physical lot inventory, while the request authority serializes aggregate allocations against the request. This is the safest reference architecture, but the request-side coordinator can become a latency and availability dependency for every allocation.

A possible optimization is an escrowed bounded-rights model: pre-allocate a request's quantity into holder-specific quotas, then permit each holder to spend locally within its grant. This is based on established escrow transactions, bounded-counter CRDTs and invariant-confluence research. It is not a claim that Mycelix invented those techniques.

## Invariant

For total request quantity Q, current holder grants G_i, consumed rights S_i and pending transfers T_j:

- sum(G_i) + sum(amount(T_j)) = Q
- 0 <= S_i <= G_i
- spendable_i = G_i - S_i
- sum(S_i) + sum(G_i - S_i) + sum(amount(T_j)) = Q

A transfer first reduces the sender's grant. Its rights are unavailable while the token is in transit. The recipient can spend them only after accepting the exact token. A lost or uncertain transfer strands the quota until reconciliation; it cannot be released merely because a timer elapsed.

## Civic mapping

A request for 10 units might initially allocate 6 rights to Provider A and 4 to Provider B. Each provider can allocate locally within its own grant, without a synchronous request-authority write for every operation. Unused quota can move through explicit, auditable transfer. Provider-side physical stock remains controlled by the provider's lot authority; a request quota is not evidence of inventory or delivery.

The optimization must be optional. The baseline remains the separately serialized request-allocation ledger. Escrow is appropriate only where the service can tolerate bounded quota stranding, explicit rebalancing and safe single-writer enforcement.

## Required protections

1. One durable writer per wallet, or further quota subdivision per device/worker.
2. Signed grant and transfer tokens bound to request, unit, resource type, provider, source, recipient, amount, policy epoch and idempotency key.
3. One-time acceptance and exact-retry semantics.
4. Safe policy-epoch/fencing behavior. Offline holders cannot learn an immediate revocation; high-risk actions may need to remain online.
5. Visible and appealable quota allocation, priority, denial and transfer policy.
6. Independent proof that the local quota was consumed under the right scope; separate evidence still required for inventory movement, receipt and need resolution.

## Deliberate negative control

The companion local-only reference prototype reproduces a critical limitation: two cloned copies of one six-unit wallet can each spend six. Therefore, the model's safety does not survive wallet-state cloning. Clone-resistant single-writer enforcement, or finer-grained quota partitioning, is a blocking requirement—not an implementation detail.

The prototype is not a CRDT, distributed merge protocol, cryptographic wallet, Byzantine-tolerant system or Holochain feature. Its transfer digest is unkeyed and cannot authenticate an issuer.

## Qualification programme

Compare identical workloads against:

1. a central linearizable request counter;
2. fixed escrow quotas;
3. escrow plus explicit transfers/rebalancing;
4. a bounded-counter CRDT implementation;
5. segmented invariant-confluent replication;
6. deterministic No-Op conflict resolution;
7. provider-native allocation systems.

Hard gates: zero aggregate overspend, zero double-credit, zero spend of in-transit rights, zero cross-scope acceptance, zero exact-retry duplication, zero spend beyond a holder's grant, and no cloned wallet accepted as a single writer.

Measure local spend p50/p95/p99, accepted local operations during partitions, stranded-right fraction, false denials despite unused quota elsewhere, transfer latency and age, quota utilization, stale-epoch rejection, wallet-fork detection, provider fairness, time-to-service and beneficiary burden. Safety and fairness are non-compensatory; a throughput improvement cannot offset an invariant violation.

## Research references

- Bailis et al., *Coordination Avoidance in Database Systems*: https://arxiv.org/abs/1402.2237
- Balegas et al., *Extending Eventually Consistent Cloud Databases for Enforcing Numeric Invariants*: https://asc.di.fct.unl.pt/~nmp/pubs/tr-corr-1-2015.pdf
- Whittaker and Hellerstein, *Interactive Checks for Coordination Avoidance*: https://mwhittaker.github.io/publications/iconfluence_vldbj2020.pdf
- Borrego et al., *Ensuring Convergence and Invariants Without Coordination*, ECOOP 2025: https://doi.org/10.4230/LIPIcs.ECOOP.2025.4

## Decision

Do not replace the current request-side CAS ledger with escrow rights yet. First prove the invariant formally, enforce single-writer wallet identity, authenticate transfers, test wallet clone/fork and stale revocation, and measure quota stranding under realistic provider demand. Escrow should be retained only if matched benchmarks show a meaningful availability/latency benefit without unacceptable fairness or service delay.


## Initial synthetic workload result (companion reference, not production)

A deterministic 45-case companion-package study compares a central linearizable counter, fixed equal escrow quotas, and demand-aware quota rebalancing. The matrix covers 2, 5, 10, 50 and 100 holders; equal, Zipf-like and bursty demand; and total demand at 0.8x, 0.95x and 1.2x a 10,000-unit quota. It uses largest-remainder integer allocation and records no wall-clock latency, throughput or network behavior.

A 10-holder case with quota 10,000 and demand 8,000 produced:

| Demand shape | Central accepted | Fixed equal quotas accepted | Avoidable denial from quota skew | Rebalanced accepted | Pre-partition transfer transactions |
|---|---:|---:|---:|---:|---:|
| Equal | 8,000 | 8,000 | 0 | 8,000 | 0 |
| Zipf-like | 8,000 | 5,484 | 2,516 | 8,000 | 9 |
| Bursty | 8,000 | 4,400 | 3,600 | 8,000 | 8 |

The rebalanced case assumes the demand profile is known before partition and all planned rights transfers complete. It is therefore an upper-bound structural illustration, not an online rebalancing algorithm or a distributed-system result. It does show why static equal quotas can be inequitable under skew: idle quota at one holder cannot serve another holder's urgent demand without a transfer. Transfer delay, forecast errors, failed delivery, wallet forks and fairness of the initial grants are not represented.

The decision remains unchanged: central request-side CAS is the safe baseline until realistic trace replay, wallet-fork safety, signed transfer verification, policy fairness and partition recovery qualify. No SOTA advantage or production performance claim is made.
