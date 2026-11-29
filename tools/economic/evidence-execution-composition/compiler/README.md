# DJCC obligation compiler — exact finite reference prototype

**Status:** research prototype; not production code, not a decision authority, and not an independent evidence verifier.

This package explores one narrow slice of #6882: compile typed AND/OR proof obligations, match already-qualified evidence metadata to atomic obligations, and find minimum-cost evidence subsets by exhaustive search on small finite instances. It also supplies the finite-model minimal-defeater analysis for #6887: exact inclusion-minimal evidence-channel and failure-domain cut sets over the same compiled expression and candidate model.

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


## Minimal defeater / cut-set analysis

`FindMinimalCutSets` computes inclusion-minimal removals that cause an originally established obligation expression to cease being established.

Two modes are deliberately separate:
- `EvidenceChannelCutSets`: remove named evidence channels.
- `FailureDomainCutSets`: remove a named failure domain and all admissible channels that depend on that ID. This mode rejects any candidate with missing lineage and rejects one domain ID declared with conflicting classes.

Every cut records affected and surviving channels, affected declared domains and residual shared lineage among survivors. Loss yields `Indeterminate`, never a claim that the underlying proposition is false. Results are structural under the declared finite model; no failure probability or exhaustive real-world threat claim is made.

Exact search is limited by `maxElements` (1–24), `maxSubsets` and `maxResults`. Search and output truncation are distinct; both are explicit. `EvaluatedSubsets` counts the evaluations used for both discovery and minimality checks, not just the initial mask enumeration. The model digest pins the canonical expression, context and normalized admissible candidate metadata.

The cut-set oracle should be compared with exhaustive small-instance enumeration before any SAT/SMT/BDD/branch-and-bound scale-up. These cuts are not assumed to be mathematical complements of minimum recovery plans under arbitrary admissibility/resource constraints.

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
