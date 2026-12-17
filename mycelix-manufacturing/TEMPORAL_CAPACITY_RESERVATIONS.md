# Temporal capacity reservations

Status: proposed reference utility in `manufacturing_common::capacity`.

## Problem

The existing manufacturing model stores a machine's maximum throughput as a scalar and exposes scheduled operations and capacity warnings in MRP results. A scalar rate does not represent concurrent occupancy of a shared machine, test bay, crew, lifting asset, or other constrained resource across time.

This utility adds deterministic arithmetic for a resource with piecewise-constant concurrency limits and time-bounded reservations.

## Semantics

- All intervals are half-open: `[start, end)`. A reservation ending at timestamp `t` does not overlap one beginning at `t`.
- All timestamps are signed microseconds on one agreed time basis. Callers must normalize timezone and clock-source assumptions before creating records.
- A pool has one resource identity and one unit. Examples include `parallel_machine_slots`, `test_bays`, or `qualified_crew_slots`.
- Capacity segments must be sorted, non-empty, contiguous, non-overlapping, and cover the complete assessment horizon.
- A reservation consumes an integer number of concurrent units for its interval.
- Reservations for other resource IDs are ignored. Same-resource reservations are validated, even if outside the horizon; intersecting intervals are clipped to the horizon.
- Duplicate reservation IDs for the same resource in one assessment are rejected.
- Arithmetic uses checked addition/subtraction. Overflow is an error, never saturation.
- The result lists every interval in which committed reservation load exceeds the segment's declared capacity. Adjacent conflict intervals with identical load, capacity and overage are coalesced, so irrelevant event points or equal-capacity segment splits do not alter the normalized result.

## Important unit boundary

This is a **concurrent occupancy** model. It does not interpret `max_throughput_per_hour` as concurrent slots and does not compare unlike dimensions. A rate such as pieces/hour, tonnes/day, km/year, or MVA/year needs a separate production-duration/quantity model that converts a job into resource occupancy using validated process parameters.

A machine that can produce ten parts per hour is not necessarily ten concurrent machine slots. Treating it as such would create false capacity.

## Evidence boundary

This crate is intentionally evidence-agnostic. It does not prove that:

- the resource exists or is controlled by the claimant;
- the declared capacity is measured or current;
- a machine, crew or test facility is qualified for the operation;
- a reservation was authorised, signed, paid for, or accepted by the resource owner;
- two independently supplied reservation ledgers are complete and mutually consistent.

The coordinator/evidence layer must verify source provenance, signer authority, facility and capability identity, calibration/qualification where relevant, validity interval, revocation state, and reservation authority before passing records to this function.

An assessment over incomplete or untrusted input is only an arithmetic result, not a production commitment.

## Concurrency and reservation authority

This function is a **snapshot checker**, not a distributed lock or atomic reservation service. Two agents can concurrently evaluate the same available capacity and both observe a feasible result. The function alone cannot prevent a double booking.

Before using it to commit reservations, the system needs an authoritative serialization/coordination mechanism. Options to evaluate include:

1. A single resource-owner coordinator with compare-and-set on a monotonic reservation revision.
2. A quorum/consensus-backed reservation authority where the resource owner explicitly opts in.
3. A time-bucketed escrow-capacity design in which non-overlapping capacity rights are allocated to agents and cannot be spent twice; transfers must be explicit and auditable.

Holochain DHT validation and eventual visibility should not be described as global serializable transactions. A distributed reservation protocol needs its own threat model, liveness analysis, partition behavior and adversarial tests.

## Complexity

Let `n` be the number of reservations and `s` the number of capacity segments. The implementation builds ordered event points and sorts/deduplicates them using ordered maps/sets, giving approximately `O((n+s) log(n+s))` time and `O(n+s)` memory.

## Planner integration

The current planning coordinator still returns empty `scheduled_operations` and `capacity_warnings` and derives `feasible` from material shortages. This helper does not fix that behavior by itself.

Follow-up work must:

1. Require a complete routing sequence for each order before asserting schedule feasibility.
2. Convert each routing step into resource occupancy with explicit, dimensionally valid setup/run durations and quantities.
3. Assess all constrained resources and persist the exact capacity snapshot/evidence references used.
4. Distinguish `MaterialFeasible`, `ScheduleFeasible`, `EvidenceComplete`, and overall `Feasible` rather than collapsing them into one boolean.
5. Return `Unknown`/incomplete when a mandatory route, machine capability, capacity source, or authoritative reservation is missing.
6. Make the final reservation commit atomic under the selected authority model.

## Acceptance tests in this module

The tests cover empty schedules, overlap conflicts, touching half-open intervals, changing capacity across shifts/maintenance windows, horizon clipping, resource isolation, duplicate reservation IDs, unit mismatch, zero capacity, missing/gapped/overlapping capacity segments, arithmetic overflow, invalid intervals, and zero-unit reservations.

## Status

This is a dependency-free arithmetic core added to the existing manufacturing common crate. It has not been compiled in this execution environment. It must pass the repository's pinned Rust toolchain, `cargo fmt --check`, `cargo test -p manufacturing_common`, `cargo clippy -p manufacturing_common -- -D warnings`, and relevant wasm/HDK workspace checks before merge.
