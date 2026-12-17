# LISE agent effect-interposition reference increment

## Existing ownership

- Mycelix #6189 owns the effect-interposition prototype and deterministic side-effect sandbox.
- Mycelix #6193 owns distributed one-shot consistency, concurrent histories, crash/restart, partitions, failover and independent history checking.
- Mycelix #6140 owns external-effect observation provenance, independence and completeness.
- Mycelix #6136 owns constitutional-epoch-bound exact-operation effectuation.
- Mycelix #6216 owns authenticated workflows, prompt/context lineage, trust anchors, policy binding and receiver-side enforcement.
- Xenia #505 owns matched authorization benchmark methodology and PDP/PEP comparisons.

This change adds no second identity system, policy engine, evidence store, provider integration, event ledger or distributed transaction service.

## Implemented model boundary

The new `effect_boundary` module adds a narrow in-process `ResourceOwnerV1` model.
It accepts an opaque `EffectCapabilityV1`. This increment deliberately has no
production capability-minting adapter: the `VerifiedOwnerGrantV1` stand-in and
its constructor are compiled only for unit tests. The future owner-native
verification adapter must be the sole production capability constructor.

Final commit rechecks exact owner/operation scope, the principal, actor and
workload bindings, recipient, currency, amount ceiling, current authority epoch,
validity window and one-shot nonce. It then records a modeled owner receipt in
one in-process transition.

Preflight is non-mutating. A previous Ready result is not accepted as a commit
token. The model is deliberately single-owner; a Mutex serializes concurrency
fixtures but does not prove cross-process or distributed linearizability.

## Tests added

Ten focused unit tests cover:

1. Non-mutating preflight and final commit.
2. Operation substitution after preflight.
3. Authority-epoch change between preflight and commit.
4. Expiry revalidation at commit.
5. Exact retry without a second modeled effect.
6. Operation-ID reuse with a changed request.
7. One-shot nonce replay against another operation.
8. Amount and recipient substitution.
9. Rejected attempt preserving the unconsumed nonce.
10. Concurrent identical retries and competing operation IDs under one owner lock.

## Required follow-on work

1. Connect grant construction to owner-native authority verification; application
   callers must never construct `VerifiedOwnerGrantV1`.
2. Replace in-memory state with a concrete transactional owner implementation
   and crash/fault injection.
3. Extend #6193 with durable concurrent histories and an independent checker.
4. Add owner-specific filesystem, process, network and API effect adapters.
5. Connect #6140 evidence dispositions to owner receipts and independently
   observed outcomes.

## Claim ceiling

Passing this reference suite demonstrates only the declared in-process model.
It does not establish production security, cryptographic authority, durable or
distributed one-shot consumption, complete effect-route mediation, provider-side
completion, independent real-world observation or SOTA superiority.


## Permission-set benchmark alignment

The companion [permission-set metrics crosswalk](PERMISSION_SET_METRICS_V0_1.md)
uses granted (G), authorized (A), needed (N) and exercised (X) effect sets to
separate latent over-grant, actual overreach, over-use, under-grant and
mediation bypass. This extends the evaluation plan without changing the
resource-owner model or duplicating Xenia #505.


## Validity and budget units

The bounded quantity is expressed as generic effect units rather than a currency.
The validity interval is half-open: `valid_from_unix <= now_unix < expires_at_unix`.
The exact-expiry and not-before boundaries are covered by negative controls.


## Durable process-fault sandbox (test-only)

A child-process fault harness now wraps the ResourceOwnerV1 admission path. It writes an append-only owner reservation record and calls sync_all before the caller is allowed to dispatch. A separate idempotent fake provider records the exact operation fingerprint under owner + operation ID. Tests terminate a child process after reservation/before dispatch and after provider apply/before acknowledgement, then reopen the journals and retry with the same identity.

The harness also tests same-host POSIX writer exclusion, torn-tail fail-closed recovery, changed-fingerprint provider-key conflict and a deliberate split-brain negative control where two replicas with isolated journals both accept the same nonce. This demonstrates local crash recovery and precisely exposes the missing distributed coordination layer. The code is cfg(test)-only; it is not a production adapter, real provider integration, power-loss test or independent observation. See [DURABLE_EFFECT_SANDBOX_V0_1.md](DURABLE_EFFECT_SANDBOX_V0_1.md).
