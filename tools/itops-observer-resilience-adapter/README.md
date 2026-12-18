# ITOPS observer-resilience adapter v0.1

This crate is deliberately stacked on Mycelix PR #6890's exact bounded independent evidence-recovery solver. It does not fork that solver or introduce an evidence store.

## Boundary

The adapter composes two decisions:

1. Symthaea / ITOPS decides whether the currently qualified evidence is sufficient, or names a required probe and its exact obligation atoms.
2. The canonical Mycelix evidence-recovery solver returns an exact minimum-cost plan, no admissible plan, a search-limit result or invalid input.

The adapter then enforces the following boundary:

- A solver plan remains **PLAN_ONLY_EVIDENCE_NOT_YET_QUALIFIED_NO_ACTION_AUTHORIZED**.
- A plan cannot be counted as acquired evidence or used to promote a terminal decision.
- A decision-invariant safe action can stop acquisition even when a preferred observer has failed.
- No admissible recovery plan and search-limit outcomes preserve Unknown and escalate without mutation.
- Recovery output must match the exact decision ID, obligation-plan digest and claim-set digest supplied by the decision requirement.
- Every required obligation must have a witness referencing a selected candidate; every required independence atom must carry a nonempty independent-source witness.

The adapter does not verify signatures, source independence, evidence content or operational authority. Those remain with the canonical source/evidence/authority owners. It only prevents the plan output from being mistaken for verified evidence.

## Test panel

Eight unit tests cover:

1. plan-only output cannot become qualified evidence or action authority;
2. the exact independent candidate set is projected;
3. decision-invariant action stops without unnecessary source recovery;
4. common-cause candidate identities do not form an independent recovery set;
5. search-limit is Unknown, never an optimal partial plan;
6. mismatched decision/obligation/claim basis is rejected;
7. missing obligation witnesses are rejected;
8. unresolved terminal decisions escalate even where an evidence recovery plan exists.

## Relationship to current work

- Mycelix #6887 / PR #6890 owns minimum independent evidence-recovery planning.
- Mycelix #6888 / PR #6892 owns decision-sufficient observation acquisition for ITOPS.
- Mycelix #6895 owns the broader observable-evidence resilience benchmark.
- Mycelix #6140 and #5904 own observer/source provenance and common-mode relationships.
- Mycelix #6817 owns correction-cone replanning.
- Mycelix #6872 / #6883 own retry/capacity interactions and attempt/effect history.

This crate adds no EVSI algorithm, telemetry collector, provenance graph, event ledger, retry runtime, evidence verifier or external-effect authorization path.

## Validation boundary

The test suite is authored against the public Rust API of PR #6890 and is intended to compile in the exact-head hosted workflow. The authoring environment does not contain rustc/cargo; no local Rust compile/test/Clippy result is claimed. It is a stacked PR: it must be reviewed and rebased only after #6890's public API is accepted or changed. Passing this crate cannot establish real source independence or successful collection of replacement evidence.
