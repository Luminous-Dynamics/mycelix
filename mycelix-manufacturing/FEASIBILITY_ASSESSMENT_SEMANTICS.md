# Manufacturing Feasibility Assessment v1 — semantics and integration

Status: additive reference model in `manufacturing_common::feasibility`. Planner integration is tracked by issue #6992.

## 1. Why this exists

The current MRP coordinator determines its legacy feasibility Boolean from material shortages, while its current implementation leaves scheduled operations and capacity warnings empty. That can report an order as feasible without proving that its required route, machine/process capabilities or time-window capacity exist.

Feasibility is a conjunction of required decisions, not a synonym for “no material shortage”.

## 2. Versioned dimensions

FeasibilityAssessmentV1 contains exactly seven named dimensions:

1. Product specification.
2. Material availability.
3. Regulatory/designated compliance.
4. Routing completeness.
5. Process qualification.
6. Temporal capacity.
7. Supply evidence.

The fixed fields are intentional: a caller cannot omit a mandatory dimension by submitting a partial map. Future changes require an explicit schema version and migration.

## 3. Per-dimension states

- **Passed** — evaluation completed and supporting evidence references exist.
- **Failed** — a blocking failure is evidenced and has a stable reason code.
- **Unknown** — the dimension could not be resolved; a reason code is mandatory.
- **NotEvaluated** — no decision has been made; it carries no evidence or reason claims.
- **NotApplicable** — allowed only with a versioned applicability rule, an authority reference and supporting evidence.

The pure Rust module checks structural consistency, duplicate/blank evidence references, reason codes, and required fields. It does not dereference the evidence, verify signatures, check revocation, or authenticate the authority. The service boundary must verify those claims before recording an evidence-backed Passed or authoritative NotApplicable state.

## 4. Overall disposition

The decision is derived deterministically:

- Any Failed dimension -> **Infeasible**.
- Otherwise, any Unknown or NotEvaluated dimension -> **Incomplete**.
- Otherwise, every dimension is Passed or validly NotApplicable -> **Feasible**.

A failure and an unknown can coexist: the result remains Infeasible while preserving the unresolved dimensions for remediation. No unresolved dimension is silently dropped.

A structural validation error produces an error and must never be coerced to Feasible.

## 5. Why NotApplicable is authority-bound

A missing BOM/routing does not mean that the operation has no routing requirement. The product/process profile may explicitly state that a particular dimension is not applicable, but that decision must be tied to:
- a stable rule identifier;
- a rule revision;
- an authority reference;
- supporting evidence identifying the approved profile or applicability decision.

The module only validates that those references are present and nonblank. It does not establish that they are genuine or in force.

## 6. Integration with MRP

A safe follow-up sequence for `run_mrp`:

1. Fetch the work order and exact product/design revision.
2. Resolve the required BOM and routing. Missing objects remain Unknown unless an authoritative versioned profile says they are not applicable.
3. Evaluate material needs and inventory query status. A failed external inventory lookup is Unknown when that source is required; it must not be silently represented as zero stock or silently ignored.
4. Match each routing step to a process capability scoped to the exact facility, machine, product revision, and method.
5. Convert routing quantity/setup/run durations into resource occupancy using dimensionally valid process models. Do not treat `max_throughput_per_hour` as concurrent slots.
6. Evaluate temporal capacity using an authenticated capacity snapshot, and obtain an owner-authorised reservation before claiming a committed schedule.
7. Evaluate regulatory, designated local-content, customer and technical compliance with versioned rule references.
8. Construct FeasibilityAssessmentV1 and derive the overall disposition.
9. Only after migration review may the legacy `MrpResult.feasible` field be derived as `disposition == Feasible`. Keep the richer decision in a versioned result/receipt.

## 7. Compatibility and historical records

This module does not modify `MrpResult`, persisted MRP records, or historical Boolean interpretation. Existing records mean only what their original implementation established. Do not backfill old `feasible = true` values as though routing, capacity, qualification and supply evidence had been checked.

Planner integration needs an explicit result-schema migration, including a new version identifier and tests for old-record decoding.

## 8. Acceptance tests

The reference module contains unit tests for:
- default assessment remains Incomplete;
- material availability alone cannot create Feasible;
- all required dimensions pass before Feasible;
- any evidenced failure blocks Feasible;
- missing applicability rule rejected;
- authorised versioned NotApplicable accepted structurally;
- incomplete applicability rule rejected;
- Passed without evidence rejected;
- Unknown without reason rejected;
- failure and unknown dimensions are both preserved;
- duplicate evidence references rejected;
- unsupported schema version rejected;
- serde round-trip preserves dimension states and applicability references.

These are authored Rust tests; CI or the pinned local toolchain must execute them before they can be reported as passing.

## 9. Security and epistemic boundaries

- A status field is not proof. The authority boundary verifies referenced records before evaluation.
- A manufacturer self-declaration cannot satisfy an accreditation or independent test authority dimension unless the governing rule permits that exact claim type.
- A valid certificate may be expired, suspended, revoked or superseded at the decision date; signature validity alone does not make it current.
- A capacity snapshot is not an atomic booking.
- A material-feasible order may remain schedule-infeasible or incomplete.
- A simulated plan is not a physical execution result.
- Symthaea may recommend information requests or abstain; Mycelix and resource owners retain authorization.

## 10. Required follow-up gates

Issue #6992 remains open until the planning coordinator consumes this structured assessment, fetches real routing/machine evidence, calculates or obtains temporal capacity, handles inventory-source failures explicitly, writes versioned results, and passes real conductor/multi-agent tests.
