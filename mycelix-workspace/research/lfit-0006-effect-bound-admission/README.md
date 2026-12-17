# LFIT-0006 — Effect-Bound Admission and Conserved Agency

**Research tranche:** 0.6  
**Date:** 2026-12-17  
**Status:** design and reference-model research; no production runtime guarantee is claimed.

## Problem

Agent identity, delegated credentials, per-tool permission checks and provider idempotency are maturing independently. A safe system still needs to answer a harder question: can one bounded authorization create no more than its permitted external effects across forks, retries, crashes, provider ambiguity and database recovery?

LFIT-0006 treats the external effect as the unit of authorization and accounting. It reserves the maximum permitted cost in a durable authority journal, binds a one-use admission proof to that reservation and exact tool invocation, records dispatch intent before leaving the trust boundary, and settles only after provider-specific terminal evidence plus a postcondition.

## Four separate planes

1. **Instance identity:** which logical agent and exact runtime instance acts.
2. **Delegated authority:** which rights that instance owns, including quantitative ceilings.
3. **Call admission:** whether this exact instance may start this exact invocation at this exact tool server, once.
4. **Provider effect:** what the external provider accepted, completed and made independently observable.

No one plane substitutes for another. A database lease is not a workload identity; an identity token is not a spend ledger; a local one-use proof is not provider-side deduplication; an API acceptance response is not terminal completion.

## Protocol outline

1. Issuer assigns non-reusable instance identity and lineage; forks receive new instance IDs.
2. Parent-to-child authority transfer reduces parent free rights and creates the child allocation atomically.
3. Authority journal reserves maximum effect cost and commits a unique effect ID plus proof intent.
4. Call Authority issues a short-lived proof bound to instance, runtime key, adapter, target, method, exact action digest, effect ID, reservation and policy/authority epoch.
5. Tool server consumes the proof in one globally serialized journal transaction immediately before execution.
6. Adapter records dispatch intent before provider I/O.
7. Provider-specific profile governs retries, operation polling, terminal semantics and retention windows.
8. Independent postcondition evidence and terminal provider data settle actual cost; unknown outcomes remain encumbered.

## Reuse existing infrastructure

Build on Mycelix-DeSci signed authority-write leases, database epochs, authority signer and durable SQL journal. Preserve existing Supply Chain permit / lease / prepared-actuation steps. Use WIMSE identity, instance lifecycle, delegation-chain and per-call proof drafts as composable standards work. Do not duplicate their credential formats.

Relevant existing source: [Mycelix-DeSci PostgreSQL authority backend](../../mycelix-desci/docs/POSTGRES_AUTHORITY_BACKEND.md), [write fencing](../../mycelix-desci/docs/AUTHORITY_WRITE_FENCING.md), [database epochs](../../mycelix-desci/docs/AUTHORITY_DATABASE_EPOCHS.md), [hardware signer](../../mycelix-desci/docs/HARDWARE_BACKED_AUTHORITY_SIGNING.md).

## Hard safety rule

If the system cannot prove globally unique admission and a non-forking budget state, it must deny new spendable effects during the partition. Unknown provider outcomes retain their maximum reservation. There is no blanket exactly-once claim.

## Contents

- ARCHITECTURE.md — design, trust boundaries and invariants.
- EFFECT-ADMISSION.schema.json — strict structural envelope.
- BENCHMARKS-v0.6.json — targets, hard gates and adversarial suites.
- KNOWN-COUNTEREXAMPLES.md — reproduced and open failure cases.
- MODEL-RESULTS.md — local reference verification and remaining gates.

The complete local research pack also contains the Python reference model, unit tests, randomized stress harness and full integration plan. This PR is a documentation/specification tranche only.
