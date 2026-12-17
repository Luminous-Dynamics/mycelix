# Symtropy Batch Report Mapping — S1 Profile v0.1

**Status:** interface mapping note; effects-disabled.  
**Applies to:** Symtropy `symtropy-transport-optimization`, current `SharedCapacityBatchReport` and `DemandRouteCandidates` model in PR #1638's branch.  
**Related:** Mycelix #5044, #6968; Symtropy #1638 and #1639.

## 1. Output-field mapping

| Symtropy source field | S1 normalized field | Treatment |
|---|---|---|
| `SharedCapacityBatchReport.objective` | `objective` | Enum name preserved |
| `objective_value` | `objective_value` | Exact unsigned integer |
| `optimality_scope` | `optimality_scope` | Exact enum preserved; never upgraded |
| `candidate_completeness[*]` | `candidate_pools[*].completeness` | Per-demand source assertion preserved |
| `total_metrics` | `reported_metrics` | Recomputed independently |
| `assignments[*].demand_id` | `assignments[*].demand_id` | Stable demand identity |
| `assignments[*].route.edge_ids` | `assignments[*].route_edge_ids` | Ordered edge identity path |
| `capacity_uses[*]` | `reported_capacity_uses[*]` | Static edge-ID ledger, recomputed independently |
| `search_steps` | `search_steps` | Exact count preserved; not treated as a runtime or optimality guarantee |

## 2. Input binding (not present in the report output)

The following are inputs to `select_shared_capacity_batch` and must be retained from the exact invocation, not reconstructed from the output:

- The `Network` snapshot, including edge identity, endpoints, operation, capacity, quantity unit and edge metrics.
- Each `DemandRouteCandidates` demand: identity, origin, destination, quantity and quantity unit.
- Each supplied candidate route's ordered edge IDs.
- Each per-demand `CandidatePoolCompleteness` value and any declared search-domain identifier.
- The explicit `BatchAllocationLimits` value and the source commit/crate identity.

The S1 digests bind the admitted network snapshot, full demand set, scenario/model profile and exact supplied candidate pools separately. A digest is byte/structure identity, not producer authentication or proof that the source facts are physically true.

## 3. Metric semantics

The source model defines distance and elapsed time as route-level quantities; it deliberately does not scale them by demand quantity. The remaining metrics are per-demand-unit fields and are quantity-scaled when aggregating a batch:

- operator cost;
- user cash cost;
- external cost;
- energy;
- greenhouse-gas emissions;
- declared safety-risk proxy;
- declared disruption-risk proxy.

The verifier follows these semantics. It does not reinterpret summed trip distance as tonne-kilometres or passenger-kilometres, nor summed route elapsed times as fleet makespan. Currency and risk-model comparability require separately admitted metadata.

## 4. Important unserved-demand boundary

The current `SharedCapacityBatchReport` has **no native `unserved` field**. The present selector requires a non-empty candidate pool for each input demand and returns an error for an infeasible full batch or search-budget exhaustion; it does not return a partial assignment with an unserved list.

The S1 envelope includes `unserved` so a broader Mycelix demand/obligation context is not silently discarded during normalization. This is an envelope-level declaration, **not a field emitted by the current Symtropy batch report**. The v0.1 verifier checks that every declared demand is classified exactly once as assigned or unserved, but it does not prove the truth of an unserved reason, prove that no route exists, or authorize deprioritizing a demand.

For a direct, unextended mapping of a successful current #1638 report, `unserved` must be empty and every batch demand must have exactly one assignment. A non-empty unserved set requires an explicitly versioned upstream/normalization source and owner review before it can be treated as an admitted operational decision. It must not be synthesized from an infeasibility error, missing candidate data, or a timeout.

## 5. Exactness and claim ceiling

The selector is exact only over the candidate routes supplied to it. `ExactOverCallerAssertedSearchDomains` echoes a caller assertion and does not prove that the named search domain is complete for the physical network. Search-budget exhaustion returns an error rather than an optimal partial result.

The current model uses static capacity keyed by graph edge ID. It does not establish:
- time-windowed resource occupancy;
- identity or aliasing of distinct graph edges that use the same physical asset;
- capacity units/time bases beyond its current static quantity-unit contract;
- owner-issued live capacity or a resource reservation;
- current road, rail, terminal, charger or vehicle availability;
- legal authority, booking, dispatch or physical movement.

Those are not missing implementation details to infer. They are out-of-scope guarantees until Symtropy #1639 and the owner-authoritative Mycelix commit lifecycle are independently qualified.

## 6. Required next compatibility gate

Before a production adapter is considered:
1. Pin an exact Symtropy commit and schema/profile version.
2. Add a producer-side export fixture generated from the actual Rust types.
3. Cross-check the export against a separately implemented S1 parser/verifier.
4. Qualify #1639 physical-resource identity, aliases, operation intervals, units, freshness and conflict handling.
5. Keep proposal admission separate from owner-authoritative reservation/commit and dispatch.
