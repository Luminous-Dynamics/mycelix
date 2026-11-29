# DJCC obligation compiler — exact finite reference prototype

**Status:** research prototype; not production code, not a decision authority, and not an independent evidence verifier.

This package explores one narrow slice of #6882: compile typed AND/OR proof obligations, match already-qualified evidence metadata to atomic obligations, and find minimum-cost evidence subsets by exhaustive search on small finite instances.

## What it does

- Accepts `atom`, `all_of`, and `any_of` obligation nodes.
- Pins exact subject, scope, accepted frontier and assurance-profile digests.
- Excludes evidence that is not `VerifiedWithinProfile`, mismatches those bindings, covers unknown obligations, or depends on declared failed domains.
- Enforces explicit independence constraints using distinct candidates and disjoint lineage IDs in named failure-domain classes. Such constraints must name obligations required on every satisfying branch; they cannot accidentally turn mutually exclusive OR alternatives into an AND. Missing lineage is not independence.
- Exhaustively evaluates up to 24 admissible candidates, returning minimum declared integer cost and then minimum evidence count, including ties subject to a visible output cap.
- Returns `SEARCH_LIMIT_REACHED` rather than claiming optimality when the caller's subset budget is insufficient.
- Canonicalizes expression/context ordering for deterministic digests and permutation invariance.

## What it does not do

- Does not load evidence bytes, recompute payload digests, verify signatures, validate COSE/SCITT receipts, or authenticate producers.
- Does not authenticate owner-universe closure or failure-domain lineage; it consumes metadata qualified by an owning verifier.
- Does not establish truth, lawful authority, physical effect, or real-world independence.
- Does not execute evidence acquisition, dispatch work, grant capabilities, or authorize actions.
- Does not prove the finite candidate universe is complete. Its optimum is exact only over the declared candidates.
- Does not implement multiobjective Pareto optimization. One explicit `cost_profile_ref` and `cost_unit` are used per run; hard admissibility constraints are never converted into costs.
- Does not implement large-instance heuristics or claim an optimality gap. Search-limit is an honest stop.

`PlanIsNotEvidenceQualification` is always true and `ActionAuthorized` is always false. The output is a plan over declared candidate metadata. Acquired evidence must still be loaded, hashed, and checked by the complete DJCC verifier at the exact request/profile/frontier.

## Local tests

Run from `tools/economic/evidence-execution-composition`:

```sh
go test ./compiler
go test -race ./compiler
go vet ./compiler
```

Tests cover AND/OR optimization, exclusions, failed-domain removal, independence, missing-lineage abstention, permutation invariance and search-budget exhaustion. They also compare 64 deterministic small atomic-cover instances against a separately written exhaustive reference enumerator and reject independence constraints spanning mutually exclusive OR alternatives.\n\nAn exploratory local microbenchmark (Linux x86_64, AMD EPYC 9V74, Go toolchain in the working environment, 20 repetitions per cell) measured approximately 0.19 ms for 8 candidates, 3.69 ms for 12, and 86.5 ms for 16. These are single-machine prototype observations, not a production performance claim or a comparison against ILP/SAT/SMT solvers. The benchmark is checked in at `compiler/obligation_plan_bench_test.go`; use repeated trials and record CPU/compiler/environment receipts before publishing comparisons.

## Integration

- #6876 supplies claim/disposition semantics.
- #6875 supplies the frozen byte corpus and independent oracle.
- #6882 owns the compiler contract and extension to full typed proof-obligation hypergraphs.
- #6884 supplies warrant requirements.
- #6887 owns post-failure recovery and minimal-defeater analysis.

This prototype does not satisfy or replace those workstreams.
