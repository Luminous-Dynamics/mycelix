# Minimum Independent Evidence-Recovery Reference v0.1

**Status:** bounded, dependency-free Rust reference solver and synthetic known-answer tests. It is a plan generator only. It does not collect or qualify evidence, decide authority, update an evidence store, or authorize an operation.

## Purpose

Given a decision-specific proof-obligation expression and a declared failure scenario, enumerate evidence-recovery plans that restore the exact original obligations without depending on removed failure domains or silently reusing common-cause sources.

This is the recovery-set slice of Mycelix [#6887](https://github.com/Luminous-Dynamics/mycelix/issues/6887). It consumes rather than replaces:
- #6822: declared failure-domain graph, lineage disclosure and scenario facts;
- #6882: typed proof-obligation plan and exact required claim set;
- #6884: bounded epistemic warrant/proposition requirements;
- #6875: independent fixture/oracle custody and cross-runtime qualification;
- #6252: broader EVSI/acquisition-planning workflow;
- #6817: correction-impact cone and re-planning trigger;
- #6140: source independence and evidence coverage;
- #6189: actual effect-boundary enforcement.

## Exact semantics

The obligation expression is a typed tree:
- Atom(id): one required proposition;
- All([...]): every child is required;
- Any([...]): at least one child is required.

A candidate is selectable only when its owner-supplied assessment is admissible; its lineage closure is complete; its subject, proposition, scope, action denominator, frontier, profile and authority epochs exactly match the original binding; its provenance roots and failure domains are disclosed; and it does not depend on a removed failure domain. Unknown and blocked candidates remain in the report and cannot be selected.

An independence rule requires a minimum number of selected candidates for a specific obligation atom. Those candidates must have pairwise-disjoint provenance roots and failure domains; optionally, they must also come from distinct source classes. A profile may additionally require named source classes, and every such class must occur inside the actual independent-source witness, not merely among unrelated selected candidates. A profile may additionally require named source classes, and every such class must occur inside the actual independent-source witness, not merely among unrelated selected candidates. Different IDs, signatures or observer labels do not establish independence.

Candidate prerequisites must be selected, mutually exclusive items cannot co-occur, and exact integer resource budgets are hard constraints. A candidate that cannot satisfy these conditions is never made admissible by a lower price.

## Optimization outputs

For bounded instances, the solver exhaustively enumerates every candidate subset under an explicit search-state ceiling. It returns:
- every tied minimum acquisition-cost plan (exact integer minor units);
- every tied minimum-cardinality plan;
- a non-dominated Pareto cost frontier over acquisition cost, delay, bytes, verification CPU, human review, trust-root dependencies and correction exposure;
- atom-to-candidate coverage witnesses;
- independent-source witnesses for each constrained atom;
- residual shared roots/failure domains;
- the exact search-state count and an explicit optimality status.

The primary minimum-cost objective is acquisition cost in the decision profile's declared minor unit. Other resource dimensions remain hard budgets and separate Pareto dimensions; no hidden weighted score is used. Candidate cost aggregation uses checked integer arithmetic; if the selectable candidate universe cannot be summed exactly within the declared integer range, the input is rejected rather than allowing wraparound. Candidate cost aggregation uses checked integer arithmetic; a candidate universe whose aggregate cost cannot be represented in the exact arithmetic type is rejected rather than wrapped. If the candidate universe exceeds the exact cap or the search-state limit is reached, the result is SEARCH_LIMIT_REACHED; no partial incumbent is mislabeled optimal. If all subsets are evaluated and none qualifies, the result is NO_ADMISSIBLE_RECOVERY_PLAN.

## Qualification boundary

The executable Rust structs are the in-memory reference API. The adjacent Draft 2020-12 input/output schemas define the language-neutral adapter contract; the crate intentionally has no JSON parser or evidence-store dependency. The caller must construct these types from owner-verified outputs. This crate does not authenticate those outputs.

A returned plan always carries the literal disposition:

PLAN_ONLY_EVIDENCE_NOT_YET_QUALIFIED_NO_ACTION_AUTHORIZED

Actual replacement evidence must still be acquired, admitted by the source owners, checked against the original proof obligations and verified by DJCC. A plan is not accepted evidence, not a justified decision and not permission to resume any external effect.

## Public known-answer fixture/oracle pair

The `fixtures/` directory provides a separate machine-readable development corpus:
- `known-answers.v0.1.json`: seven bounded recovery instances covering common-cause aliases, shared provenance roots, failed-domain removal, required source classes, typed AND/OR obligations and tied minima.
- `expected-plans.v0.1.json`: independently authored expected dispositions and plan sets; it is not generated from solver output.
- `fixtures.schema.json`: closed envelope schema for the candidate instances.

The initial reference oracle is intentionally small enough for exhaustive subset enumeration by a second implementation. It includes two distinct independence attacks: same provenance root despite different failure domains, and a required source class that exists in the candidate inventory but cannot occur in any valid independent witness. It is public calibration material, not a hidden holdout. The Rust unit tests and JSON expected-plan oracle are separate artifacts; the workflow validates the fixture envelope, corpus/oracle IDs and digests, while an independent implementation must compare the returned plan sets before any qualification claim.

## Tests in this tranche

The dependency-free unit suite contains 16 Rust test functions covering 17 behaviors:
1. minimum-cost independent replacement after a failed source domain;
2. common-cause aliases that look like separate sources but cannot satisfy independence;
3. exact AND/OR proof-obligation preservation;
4. unknown and blocked candidates never being selected;
5. exact subject/scope/action/frontier/profile/epoch binding;
6. prerequisites and mutual exclusion;
7. resource-budget infeasibility;
8. all tied minimum-cost and minimum-cardinality plans;
9. same provenance root across different failure domains still fails independence;
10. profile-required source class must occur in the actual independent witness;
11. Pareto alternatives with incomparable cost vectors;
12. no admissible plan when a mandatory source class is unavailable;
13. deterministic outputs under candidate/input permutation;
14. search-limit results never claiming optimality;
15. overflow rejection and prerequisite-cycle rejection;
16. plan-only disposition and explicit residual common-cause reporting.

These are synthetic reference tests. They are not a calibrated source-reliability estimate, a live evidence-acquisition trial, or production integration.

## Research comparison protocol

For the same frozen instances, compare the exact oracle with:
- branch-and-bound / bounded integer programming;
- SAT/SMT or MaxSAT encodings of the same AND/OR and independence constraints;
- minimum hitting-set / cut-set formulations where the obligation structure permits a sound reduction;
- greedy marginal obligation coverage per acquisition cost;
- no-recovery and full-reacquisition baselines.

Compare identical objective functions and hard constraints. Report exact optimality gaps, explored states, runtime, memory, plan cost, independent roots, residual common causes and post-acquisition requalification success. A heuristic result must be passed through the full verifier and must not claim optimality without an admissible bound.

## External optimizer comparison and scale-up path

The reference engine is intentionally a bounded exact oracle, not a replacement for mature general-purpose optimizers.

- Google OR-Tools CP-SAT is an appropriate Boolean/integer baseline. Its documented result states distinguish OPTIMAL, FEASIBLE, INFEASIBLE, MODEL_INVALID and UNKNOWN; its API can enumerate all solutions for a satisfaction model. The adapter must preserve the distinction between a feasible incumbent and a proven optimum.
  - To reproduce the all-tied-minimum-cost output correctly: first solve the optimization model and require OPTIMAL; add a hard equality fixing the objective to the proven minimum; then enumerate all solutions of the resulting satisfaction model. Do not treat FEASIBLE, UNKNOWN, a time-limited incumbent or a partial enumeration as a complete tie set.
  - https://developers.google.com/optimization/cp/cp_solver
  - https://developers.google.com/optimization/mip
- SCIP Optimization Suite 10.1.0 (September 2026) is an open-source MIP/MINLP and constraint-integer-programming baseline with branch-cut-and-price and an optional numerically exact solving mode.
  - https://scipopt.org/
  - https://scipopt.org/doc/html/
- Z3 Optimize is a useful SMT/MaxSMT comparator where source dependencies and typed proof obligations create logical constraints. It supports lexicographic, Pareto and independent objective treatment; the objective semantics must match this crate exactly.
  - https://microsoft.github.io/z3guide/docs/optimization/intro/
  - https://microsoft.github.io/z3guide/docs/optimization/combiningobjectives/

The next scaling study should freeze identical cases and compare:
1. this exact subset enumerator as the gold oracle on small instances (up to the declared 16 selectable candidates);
2. CP-SAT and SCIP/ILP on larger instances with the same binary candidate, obligation, prerequisite, incompatibility, source-class and cost constraints;
3. Z3/MaxSMT for logical encodings and infeasibility explanations;
4. greedy marginal obligation coverage per acquisition cost as a fast heuristic;
5. no recovery and full reacquisition as operational baselines.

Record for each run: exact input and graph digest, candidate count, obligation-node count, source-lineage edge count, failure-domain count, time and memory, explored states, incumbent objective, certified lower bound, optimality gap, all-ties enumeration status, minimum-cardinality plan, full cost-vector Pareto set, infeasibility core/diagnostic, and final independent-verifier acceptance. A solver timeout or FEASIBLE-only incumbent is never reported as an optimum.

This is not a vanilla weighted set-cover task. The solver objective is subordinate to owner-qualified evidence: candidates with unknown lineage, mismatched propositions, incomplete coverage or a removed common-cause domain are excluded before optimization. An optimizer cannot infer that two sources are independent from different names, keys or receipts. Nor can a mathematically optimal plan establish that future evidence will actually qualify.

## Research comparison protocol

## Reproduction

Run from repository root:
    cargo fmt --manifest-path tools/evidence-recovery-reference/Cargo.toml -- --check
    cargo test --locked --manifest-path tools/evidence-recovery-reference/Cargo.toml
    cargo clippy --locked --manifest-path tools/evidence-recovery-reference/Cargo.toml --all-targets -- -D warnings
