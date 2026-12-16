# FSRE service-trajectory floor binding — repository integration note

**Status:** draft research proposal for Mycelix FSRE issue #6941. This note does not claim the executable adapter is already present on this branch.

## Problem

PR #6940 qualifies recovery-option preconditions and accepted handoff semantics. The FSRE service-trajectory evaluator developed on the separate #6104 research line evaluates known/unknown time, service-floor and quality breaches, deficit integral, and recovery timing. A qualified recovery option does not by itself establish that the service floor remains satisfied over the declared cohort interval.

## Narrow proposal

Add a composition-only adapter that consumes:

1. the exact `fsre-service-trajectory-report.v0.1` CLI output;
2. the exact matching #6940 substitutability report row;
3. an owner-authored source manifest binding service, cohort, scenario, interval, time basis, `as_of`, floor policy, model/domain, observation source and handoff parties; and
4. a binding record committing to the exact bytes and copying the trajectory metrics.

The adapter must not reimplement trajectory calculations, service simulation, dependency qualification, identity/authority, or physical measurement. It must reject mismatched service/cohort/scenario/time/policy digests and internally inconsistent metric copies.

## Claim ceiling

A scenario simulation that meets a declared floor can support only a scenario-bounded model result. It does not establish physical delivery. Historical observation does not establish prospective substitutability. An accepted handoff does not establish service delivery. Every result must keep `service_delivery_established=false` and `underlying_need_resolved=false`.

A known floor or required-quality breach dominates an otherwise safe interval; an unknown interval remains unknown; a forecast without a calibrated uncertainty profile abstains; and model-domain failure cannot be promoted to a safe result. Cohorts remain separate; aggregate surplus cannot offset another cohort's breach.

## Local research workbench

A separately packaged executable workbench accompanies this note: `fsre-service-trajectory-binding-v0.1.zip`. It contains a Python reference adapter, 45 Python tests, a 28-case frozen synthetic corpus, JSON Schema, fixture generator, independently authored Go oracle with 19 tests, exact Python/Go report comparator, and an exact-head CI workflow. Locally, all 28 report rows matched exactly; Python/Go tests, schema validation, `gofmt` and `go vet` passed. Both implementations enforce LF-only report parsing, the same 10^12-second numeric bound, 1 MiB source/base JSON limits, 64 KiB trajectory-report limit, 16 MiB fixture limit and 1,000-case maximum.

The workbench is a research prototype and its files are not yet committed by this documentation-only integration note. The archive checksum and full implementation are available in the accompanying research artifact. The trajectory engine remains on the #6104 research line; the adapter must not vendor or fork it.

## Integration sequence

1. Review the report contract and disposition precedence with the #6940 and #6104 owners.
2. Reconcile the #6104 trajectory CLI's exact serialized output with the #6940 composition schema; preserve both owners' authority boundaries.
3. Move the executable adapter and frozen fixtures into `research/fsre/benchmarks/` as a separate commit, retaining the 28-case parity gate.
4. Add signed/owner-admitted source manifest bindings only through existing Mycelix trust services; local SHA-256 digests are integrity commitments, not authentication.
5. Keep the PR draft until the upstream interface owners confirm the native report versions and mapping.

## Stop condition

If the native FSRE owner interfaces add equivalent signed, scope-bound composition semantics and demonstrate the same or stronger false-promotion controls, keep this as a conformance corpus or remove the adapter. Do not create a second trajectory engine or generic assurance runtime.
