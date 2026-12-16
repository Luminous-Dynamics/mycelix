# Civic Provider/Request Saga Fault-Injection Contract v0

**Status:** companion reference evidence and proposed protocol qualification; not production implementation  
**Date:** 2026-12-16  
**Related:** #6929, #6935, PR #6936, RFC-0011

## Why this is a Saga

Provider inventory and request allocation are different serialisation domains. A provider owns the physical stock invariant for its lot; the request authority owns the aggregate quantity invariant. No cross-database ACID transaction exists between independently controlled providers and request owners.

The protocol is therefore a sequence of authority-local transactions with explicit recovery, not a single global transaction. This follows established Saga patterns: local commits, retries, and explicit compensating transactions. Saga workflows do not automatically provide global isolation; concurrent workflows need semantic locking, rereads/version checks and idempotency. See:

- AWS Prescriptive Guidance: https://docs.aws.amazon.com/prescriptive-guidance/latest/cloud-design-patterns/saga-patterns.html
- Azure Architecture Center: https://learn.microsoft.com/en-us/azure/architecture/patterns/saga

## Protocol states

| Provider hold | Request decision | Meaning |
|---|---|---|
| none | none | no hold yet |
| held | none | request decision unknown; keep stock held |
| held | pending | request quantity allocated; wait for provider commit |
| committed | pending | provider committed; request authority has not observed receipt |
| committed | committed | saga committed |
| held | rejected-no-grant | request rejected; release only after authoritative no-grant decision |
| released | rejected-no-grant | rejected and provider stock release recorded |

A timeout never implies rejection. It leaves state unchanged until each authority is queried or the exact idempotent command is retried.

## Authority-verified receipts

The local reference now cross-checks every boundary against the issuing authority's ledger:

1. Request authority checks that the exact hold exists in the provider inventory ledger.
2. Provider checks that the exact grant exists in the request allocation ledger before committing.
3. Provider checks that the exact no-grant decision exists in the request ledger before releasing a hold.
4. Request authority checks that the exact provider commit receipt exists in the provider ledger before finalizing.

This avoids the dangerous modelling shortcut where a caller-supplied SHA-256 digest is mistaken for proof of issuer authority. These checks are in-process object/ledger checks only. The digests are unkeyed and **not signatures**. Production requires canonical serialization, authenticated issuer keys, signatures, scoped delegation, rotation/revocation and independent verification.

Provider and request policy epochs are separated. A stale epoch blocks commit and keeps the reservation/allocation pending for reconciliation. Revocation does not silently release stock or erase the obligation.

## Fault-injection surface

The companion local-only CivOS 0.11.0 package injects failures before commit and after commit/before acknowledgement at five local boundaries:

- provider stock hold;
- request allocation or terminal no-grant decision;
- provider hold commit;
- request allocation finalization;
- provider release after terminal no-grant.

It also tests retries, duplicate commands, concurrent same-revision request writers, out-of-order provider commit/finalization, forged hold/grant/no-grant/commit receipts, stale policy epochs and indefinite pending/unknown states.

The full Python reference suite has **274 passing tests**, including **24 Saga tests**. The 25-case Saga fixture corpus and machine-readable model report are local-package artifacts; they are not GitHub CI results.

## Bounded state exploration

The companion includes a finite state exploration for two providers, one unit of stock per provider and a one-unit request. It visited **28 reachable states and 42 transitions**, checking aggregate allocation bounds, the relationship between active grants and unreleased stock, provider-commit preconditions, and request-finalization preconditions in every state.

An intentionally unsafe timeout-release mutant produces a counterexample: request grant is still pending while the provider hold has been released.

A reviewable TLA+ model/config is included in the local reference package. **TLC has not been executed.** The Python exploration is bounded to its finite state space; it is not an unbounded proof, liveness proof, Byzantine model, or validation of a production deployment.

## Holochain boundary

Holochain validation requires deterministic results for a given authored operation and its addressable dependencies. Current Holochain docs warn against relying on changing collections such as link sets as validation inputs; different validators may observe different collections. Its validation docs also state that a transaction containing several actions does not cause those actions to be validated together as one atomic unit.

Sources:

- https://developer.holochain.org/concepts/7_validation/
- https://developer.holochain.org/build/validation/
- https://developer.holochain.org/build/must-get-host-functions/

Therefore, use Holochain for action-author binding, immutable evidence, addressable dependencies and provenance—not a global inventory lock. The provider and request authorities still need durable local transactions and verifiable receipts.

## Current qualification limits

- The two-conductor Emergency Resources test in PR #6936 remains ignored and unexecuted.
- Rust formatting, compilation, Clippy and DNA packing remain unqualified in this environment.
- This Saga model is in-process; request allocation is not a durable production database.
- No real broker/outbox/inbox, failover, partition/clock-skew test or multi-region isolation is qualified.
- Receipt signing/key lifecycle, legal authority, physical custody and beneficiary receipt remain unqualified.
- TLC and unbounded formal verification remain unexecuted.

The reference demonstrates a testable fault contract and recovers simulated failures at local transaction boundaries. It does not establish a distributed transaction or production security guarantee.
