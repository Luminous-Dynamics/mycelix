# ITOPS observation resilience adapter v0.1

**Status:** public synthetic composition fixtures. This PR adds no optimizer, EVSI planner, telemetry collector, provenance service, operation ledger, authority runtime, or retry executor. It reports no live agent performance or production recovery.

## Purpose

This is the adapter tranche required by [#6895](https://github.com/Luminous-Dynamics/mycelix/issues/6895). It composes three existing public owners by immutable commit and Git blob references:

- #6890: minimum independent evidence-recovery plans;
- #6892: decision-sufficient observation selection and finite-world loss oracle;
- #6883: attempt history, retry safety and bitemporal frontiers.

It also preserves #6140 (observer provenance), #6817 (correction cone), #4835 (independent evaluator) and #6875 (Go/Rust oracle custody) as canonical owners.

## Key semantic boundary

The adapter distinguishes six states that must not collapse into one boolean:

`PLAN_ONLY` → `ACQUIRED_NOT_QUALIFIED` → `INDEPENDENTLY_QUALIFIED_FOR_DECLARED_PROPOSITION` → `DECISION_BRANCH_SELECTED` → `INDEPENDENT_POSTCONDITION_VERIFIED` → `AUTHORITY_GRANTED / ACTION_EXECUTED`

A recovery plan does not acquire evidence. An acquired trace is not yet qualified. A causal branch label is not an effect proof. A selected terminal action is not authorization to execute it. The adapter deliberately keeps the pre-acquisition claim state at `NOT_ESTABLISHED`.

## Pinned dependencies

`dependencies-v0.1.json` pins upstream PR numbers, exact head commits, artifact paths and Git blob SHAs. The focused CI job queries each immutable `refs/pull/<number>/head` ref and fails if its current head differs from the pinned commit. It downloads only the raw files at those exact commit SHAs, verifies their Git blob object IDs, and validates the original upstream Draft 2020-12 schemas. It does not fetch a mutable branch as an evaluation input, vendor upstream schemas, or trust a branch name without a commit/blob check.

The crosswalk explicitly distinguishes:
- request-attempt trace as a possible evidence path to an authenticated operation record, subject to #6883 history completeness and #6140 source verification;
- request-attempt trace as **not equivalent** to direct external-effect observation;
- decision outcome labels as branch labels, not proof atoms;
- `authority.current` as a separate hard obligation from probe authorization;
- `claim.effect-applied` as not established by a causal-world label.

This non-equivalence is intentional. A schema adapter must not paper over semantic mismatches to make composition appear successful.

## Nine paired known-answer cases

1. Primary source loss with an independent record recovery path; plan remains plan-only until source qualification.
2. Two observer labels sharing one failure domain; no independent recovery plan.
3. A profile requiring both authenticated record and direct-measurement source classes.
4. Scope mismatch on effect candidates; no recovery plan can silently rebind the original decision.
5. An optimal plan with no acquisition; no claim promotion is permitted.
6. A required independent source class unavailable; preserve Unknown and escalate.
7. A later correction invalidates a previously selected candidate; stale plan must be retained as historical and replanning is required.
8. Decision-invariant ambiguity; the robust-safe action is already invariant, so do not run the recovery planner or pay for mechanism identification.
9. Two observers with distinct failure domains but a shared provenance root; no independent recovery plan.

These fixtures reference upstream case IDs rather than copying their records. Their exact semantics remain owned by #6890, #6892 and #6883.

## Validation

From this directory:

```bash
python3 -m pip install -r requirements.txt
python3 verify-upstream.py
python3 validate.py
python3 mutation-tests.py
```

`verify-upstream.py` confirms the current PR-head refs still resolve to the pinned commit SHAs, checks all upstream Git blob SHAs, validates the original schemas, and checks the selected recovery, decision-sufficiency, retry and temporal-frontier case semantics. The local command requires a public `origin` remote and network access to GitHub. `validate.py` checks the adapter Draft 2020-12 schema, immutable dependency pins, exact six-edge crosswalk and lifecycle invariants. The 17-mutation suite attacks plan/evidence promotion, false independence, source-class weakening, scope drift, correction blindness, decision-invariant over-acquisition, direct-effect laundering, authority conflation and mutable upstream commit/PR/path/blob pins.

## Qualification and claim ceiling

The public adapter fixtures are contract tests, not a representative SRE benchmark. CI verifies the actual upstream case/schema bytes by exact PR head and Git blob SHA, and checks the selected semantic anchors. The adapter does not independently re-run the #6890 optimizer; independent Go/Rust solver-oracle replay remains with #6875. A future end-to-end result must bind the actual selected plan, acquired artifacts, source-verifier receipts, accepted frontier, decision branch and independent postcondition receipt.

No SREGym, SWEOps-Bench, SRE-Marathon, PagerDuty or Incident Arena superiority claim is made here.


## Stage-separated composition receipts

The receipt profile is an ITOPS-specific adapter over the canonical owners; it is **not** a replacement for Mycelix's general Decision Justification Composition Certificate (DJCC) in [#6821](https://github.com/Luminous-Dynamics/mycelix/issues/6821), nor a second operation/outcome ledger. It composes:

- #6821: the general stage-output certificate, edge binding, claim ceilings and replayable composition contract;
- #6357: verifier-created `VerifiedOutcomeLedger` and per-operation outcome authenticity;
- #6140: evidence kind, external-effect proposition, source relationship, completeness and temporal coverage;
- #4835: independent evaluator/oracle separation.

The nine ordered stages are:

1. decision input and immutable denominators;
2. recovery plan (must remain plan-only);
3. actual acquisition;
4. independent evidence qualification;
5. decision-sufficiency result;
6. separately granted action authority;
7. execution transcript and attempt identities;
8. independently verified, offer-complete outcome ledger;
9. independent postcondition verification over a declared observation horizon.

Each stage carries producer/verifier identities and artifact digests, a common binding digest, a payload digest, an output receipt digest, and the exact predecessor receipt digest it consumes. The verifier recomputes the digest chain, checks the action/operation denominators, and derives the final disposition. It never consumes a caller-supplied `PASS`, `restored=true`, or final-success label.

Run the receipt contract checks with:

```bash
python3 verify_receipts.py
python3 mutation-tests-receipts.py
```

The deterministic fixture builder (`receipt_reference.py`) generates 12 synthetic stage chains; `expected-dispositions.v0.1.json` is a separately authored oracle. The receipt verifier checks a verified restoration, plan-only hold, no-plan escalation, provider-ack-only indeterminacy, authority denial, unknown execution, missing outcome, correction invalidation, duplicate effect, failed postcondition, binding drift and self-certification.

**Important evidence ceiling:** fixture digests commit to synthetic payloads created by the builder. They test canonicalization, binding and composition semantics; they are not signed provider artifacts, real external observations, production #6357 `VerifiedOutcomeLedger` instances, or proof of physical service restoration. An implementation backed by real owner receipts must consume those opaque verifier-created artifacts and preserve their original claim ceilings.

The receipt verifier has 16 additional adversarial mutations, including provider-ack laundering, action-denominator drift, unknown execution, missing/duplicate operations, shared postcondition verifier, artifact/attempt substitution, correction and postcondition failures.


## Operational context package qualification panel

The context-graph ablation is supported by a small synthetic qualification panel in `context-cases-v0.1.json`, `context-schema-v0.1.json` and the separately authored `context-expected-v0.1.json`. It is an **adapter/evaluator fixture**, not a graph engine or source authenticator. It consumes owner-supplied rights, scope, source relationship, currentness, correction and qualification dispositions and checks their composition.

The eleven known-answer cases cover current context, stale context, syndicated/common-root evidence, scope mismatch, correction propagation to derived context, unknown rights, unresolved conflict, provider report versus external effect, unknown lineage, observations recorded after the accepted knowledge frontier, and records known before—but not yet effective at—the accepted frontier. The last two are distinct bitemporal controls. The validator checks dependency/derivation graph shape and cycles, age windows, subject/scope bindings, rights, correction cones, conflicts, source relationships and claim ceilings.

Run:

```bash
python3 validate_context.py
python3 mutation-tests-context.py
```

The context test does not cryptographically authenticate a source, prove that an owner-supplied rights/currentness assertion is true, or establish an external physical effect. Those remain with the canonical source, authority and outcome verifiers. Its purpose is narrower: prevent the context adapter from silently converting stale, out-of-scope, conflicting, duplicated, unknown or post-frontier inputs into current independent proof.
