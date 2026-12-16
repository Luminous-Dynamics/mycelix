# FSRE service-trajectory floor binding v0.1

**Status:** research-only composition adapter and synthetic conformance corpus.  
**Related work:** Mycelix #6941; consumes the option qualification profile in PR #6940.  
**Not a trajectory evaluator, service simulator, source authenticator or operational authorization service.**

## 1. Objective

Bind the existing FSRE service-trajectory report to the existing dependency-aware service-substitutability result. A candidate is not a credible substitute merely because its recovery prerequisites are qualified: the declared trajectory must also cover the complete service/cohort interval without a known service-floor or required-quality breach.

This module deliberately calculates no trajectory metrics. It consumes the exact textual report emitted by `fsre-service-trajectory-report.v0.1`, checks its internal accounting invariants, and binds it to an owner-produced scope/model/floor manifest, a binding record, and the existing substitutability composition report.

## 2. Ownership boundaries

- `tools/fsre-service-trajectory` owns trajectory calculation: known/unknown intervals, quality, service floor, deficit integral and recovery times.
- PR #6940 owns dependency-aware recovery-option qualification, capacity/access/authority/resource evidence and accepted handoff semantics.
- Mycelix dependency/authority owners own the source evidence and its qualification.
- Symtropy owns scenario simulation and physical model adequacy.
- Symthaea can propose hypotheses and discriminating observations; it cannot authorize or self-qualify its output.
- Praxis/NRES owns service outcome assessment.
- This adapter owns only the exact composition contract, binding checks and claim ceiling.

The current adapter targets the v0.1 report text shape of `fsre-service-trajectory-report.v0.1`. The trajectory evaluator is present in the FSRE research branch associated with PR #6104, while PR #6940 is based on current `main` and does not contain that evaluator. The adapter can be independently tested against the frozen report contract now; native integration must follow after the branches are reconciled and the actual serialized interfaces are available together. It must not vendor or fork the trajectory evaluator.

## 3. Inputs and integrity binding

Each case contains:

1. `source_manifest_json`: strict UTF-8 JSON with service, cohort, scenario, scenario digest, interval, clock basis, `as_of`, floor policy, minimum safe service fraction, required quality, trajectory kind, owners, model version/domain, observation source reference/digest/availability and trajectory evaluator hold/stability parameters.
2. `trajectory_report_text`: the exact UTF-8/LF output of the existing trajectory CLI, with exact `report_schema=fsre-service-trajectory-report.v0.1` and metric fields.
3. `substitutability_report_json`: the exact output of the existing #6940 composition profile, with one uniquely matching `case_id`.
4. `binding`: repeats every manifest scope/policy field, the exact SHA-256 digests of all three input artifacts, and a copy of the trajectory metrics.

The adapter hashes the exact raw UTF-8 bytes of the manifest JSON, trajectory report text and substitutability report JSON. Whitespace changes to either JSON artifact intentionally change its digest. Duplicate JSON keys, unknown fields, trailing data, malformed line endings and stale bindings fail closed.

These are integrity commitments, not authentication. A digest does not establish who authored the manifest, whether the observation source is authentic, or whether the model is adequate. The owner-native admission and signature systems remain authoritative.

## 4. Disposition semantics

| Result | Meaning |
|---|---|
| `QUALIFIED_STANDBY_OPTION_WITH_SCENARIO_FLOOR_WITHIN_DECLARED_SCOPE` | The owner-qualified standby option and a complete, known, above-floor scenario simulation are bound to the same exact scope. This is a model result, not field delivery. |
| `QUALIFIED_ACCEPTED_HANDOFF_OPTION_WITH_SCENARIO_FLOOR_WITHIN_DECLARED_SCOPE` | Same floor gate plus a separately accepted, scope-bound handoff in the base composition result. Acceptance is not delivery. |
| `SERVICE_FLOOR_BREACHED` | A known scenario interval breaches the declared floor or required quality. A safe interval elsewhere or accepted handoff cannot compensate. |
| `OBSERVED_HISTORICAL_FLOOR_MET_WITHIN_DECLARED_SCOPE` | Historical observations met the declared floor over the named interval. This says nothing about future substitutability. |
| `OBSERVED_HISTORICAL_FLOOR_BREACHED` | Historical observations breached the declared floor or quality policy. |
| `UNKNOWN` | A required interval is unknown, evidence is stale/partial, the base qualification is unresolved, the model domain is not qualified, or the forecast uncertainty profile is not implemented. |
| `UNAVAILABLE_FOR_SCENARIO` | The base option is known unavailable for the declared scenario. |
| `INVALID_INPUT` | A scope, digest, identity, chronology, report, metric or binding contradiction is present. |

A known floor breach takes precedence over an unknown interval elsewhere: the service did breach the floor within the declared horizon. A forecast is not silently treated as a deterministic scenario simulation. Observed history is never promoted to prospective capability.

## 5. Non-inference rules

- A qualified recovery option is not proof that a service floor is met.
- A safe scenario simulation is not proof that a physical system will behave that way.
- A signed or digested measurement is not automatically accurate.
- `UNKNOWN` observation time is never healthy time.
- A pending handoff does not release the current owner.
- Accepted handoff is not service delivery or need resolution.
- A service trajectory that meets the floor does not prove that a recipient accepted responsibility.
- One cohort's surplus cannot compensate for another cohort's breach; each case is bound to one service/cohort lane.
- No result establishes physical/statistical independence, absence of hidden common causes, legal entitlement, causal benefit, operational readiness or authority to dispatch.

Every output sets `service_delivery_established=false` and `underlying_need_resolved=false`.

## 6. Benchmark corpus

The public corpus has 28 deterministic synthetic cases. The shared profile bounds time/duration integers to 1,000,000,000,000 seconds; source-manifest and substitutability JSON to 1 MiB each; trajectory report text to 64 KiB; decoded fixture JSON to 16 MiB; and fixture count to 1,000 cases. It includes a full-horizon safe simulation; quantity and quality breaches; unknown and stale gaps; service/cohort/scenario/time-base mismatches; missing policy; forecast abstention; historical-only observations; out-of-domain model; future-data leakage; altered report bytes; altered source-manifest bytes; a base report that overclaims delivery; and orthogonal handoff/base-qualification combinations.

It is an open regression corpus, not a sealed holdout or field validation. Python and Go are separately authored implementations of the same written contract and frozen fixture set. Exact equality is implementation-diversity evidence, not proof that the shared contract is true or that either codebase is free of common specification errors.

### Hard software targets

- 100% exact report agreement between Python and Go on the frozen 28 cases.
- Zero unknown-interval-to-safe promotions.
- Zero floor-breach-to-safe promotions.
- Zero cross-cohort binding acceptance.
- Zero future-evidence leakage.
- Zero accepted-handoff-as-delivery promotions.
- Zero base-report overclaim acceptance.
- 100% detection of stale manifest/report/base digests and scope mismatches.

These are internal conformance targets, not SOTA thresholds or operational reliability guarantees.

## 7. Industry comparison and stop conditions

The local contribution should be assessed against native FSRE trajectory and recovery-option evaluators, not an invented competing simulator. The exact trajectory math is already implemented upstream. This layer should be retained only if exact binding and cross-domain semantics prevent false qualification that the two underlying evaluators alone do not prevent.

Stop or simplify this adapter if the native FSRE owner interfaces provide an equivalent signed, scope-bound composition report and no additional false-promotion control is demonstrated. Do not turn it into a second trajectory engine, dependency graph, authority service, obligation state machine or generic assurance runtime.

## 8. Validation boundary

The local test corpus includes 45 Python unit tests and a separately authored Go implementation with 20 tests and exact JSON parity over all 28 cases. Both implementations enforce LF-only report parsing, an identical numeric bound and per-artifact/fixture-size limits; the Go deficit-range check uses exact rational arithmetic. The 45/20 local tests also cover a deficit just above the horizon using exact decimal comparison. JSON Schema Draft 2020-12 validates the fixture. These checks do not run the native Rust trajectory engine, authenticate live observations, reproduce source owner signatures, or prove physical service outcomes. The PR workflow runs the frozen Python/Go/schema suite without requiring an external CI runner to establish the local result.
