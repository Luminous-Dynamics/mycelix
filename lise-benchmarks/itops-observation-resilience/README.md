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

`dependencies-v0.1.json` pins upstream PR head commits and the Git blob SHAs of the exact input, expected-plan and schema artifacts. CI does not fetch mutable branch names or dynamically trust an upstream PR. The adapter does not vendor or fork any upstream schema.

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
python3 validate.py
python3 mutation-tests.py
```

The validator checks the Draft 2020-12 adapter schema, immutable dependency pins, crosswalk ceilings and lifecycle invariants. The mutation suite tries plan-to-evidence promotion, false independence, binding drift, missing source-class requirements, correction blindness, evidence-without-qualification promotion, and unnecessary acquisition despite decision sufficiency.

## Qualification and claim ceiling

The public adapter fixtures are contract tests, not a representative SRE benchmark. They do not independently re-run the #6890 optimizer or verify the actual upstream PR artifacts at runtime; they pin the artifacts and crosswalk exact case IDs. Independent Go/Rust oracle replay remains with #6875. A future end-to-end result must bind the actual selected plan, acquired artifacts, source-verifier receipts, accepted frontier, decision branch and independent postcondition receipt.

No SREGym, SWEOps-Bench, SRE-Marathon, PagerDuty or Incident Arena superiority claim is made here.
