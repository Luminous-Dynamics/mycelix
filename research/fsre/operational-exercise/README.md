# FSRE-OCE-001 — Operational Continuity Exercise Evidence Profile

Research-only evidence-conformance profile for recording and validating the completeness of a declared continuity exercise against an exact service, cohort, scenario, configuration, time interval, upstream owner evidence set, and pinned exercise profile.

**Tracking:** [Issue #7002](https://github.com/Luminous-Dynamics/mycelix/issues/7002) · [Cross-owner evidence benchmark #7015](https://github.com/Luminous-Dynamics/mycelix/issues/7015)

## Scope

OCE is a narrow evidence and conformance layer between recovery-option composition and the later operational evidence produced by an exercise. It consumes exact, owner-qualified references; it does not reimplement their predicates or own their state.

It validates:
- exact exercise mode, scope, scenario, configuration and time window;
- pinned profile ID/version/digest, required steps, roles and input requirements;
- source-owner/type bindings, evidence digest and temporal/scope binding;
- ordered step coverage and known step outcomes;
- corrective-action closure linked to a completed, later retest;
- explicit nonclaims and deterministic disposition.

## Existing owner boundary

OCE is not a second FSRE, dependency graph, capacity scheduler, spatial reachability engine, authority service, obligation lifecycle, custody manager, finance ledger, simulator, legal resolver or exercise orchestrator. See `MYCELIX_OWNER_INTEGRATION.md` and `ITOPS_AND_LISE_INTEROPERABILITY.md`.

## Exercise modes are categorical

`TABLETOP`, `COMPONENT_TEST`, `PARTIAL_FAILOVER`, `FULL_FAILOVER`, and `LIVE_OPERATIONAL_EXERCISE` are distinct modes, not a maturity ladder. A tabletop is not a partial or full failover test.

## Claim ceiling

A positive disposition means only that the supplied record conforms to the pinned profile within its declared exercise scope. It does not prove that sources are authentic, actors are independent, the service was effective, operations are production-ready, future continuity is assured, a legal transfer is valid, or the underlying need was resolved.

## Research and benchmarks

- [Normative profile](OPERATIONAL_CONTINUITY_EXERCISE_PROFILE_V0_1.md)
- [Mycelix owner map](MYCELIX_OWNER_INTEGRATION.md)
- [ITOPS / LISE interoperability](ITOPS_AND_LISE_INTEROPERABILITY.md)
- [Industry standards and benchmark crosswalk](INDUSTRY_STANDARDS_AND_BENCHMARK_CROSSWALK_2026-12-17.md)
- [Evidence continuity benchmark](EVIDENCE_CONTINUITY_BENCHMARK_V0_1.md)
- [Initial benchmark strategy](SOTA_AND_BENCHMARKS.md)

## Companion reference package

A separately delivered research package contains Python and Go reference implementations, strict schema, frozen synthetic corpus, deterministic fixture builder, CI workflow, and local qualification receipt. Its archive SHA-256 is:

`cab54efe03029fcec341d8746d3c30a285b0cfcf2caa8c1b4d867490f370bb5a`

The package is a local research artifact; this documentation tranche does not claim that its executable source has been integrated into the repository or that hosted CI has passed.