# FSRE service-trajectory floor binding v0.1

**Status:** Research/conformance profile; public synthetic corpus only.  
**Parent:** Mycelix #6941; composition input #6940.  
**Version:** 0.1.0

## Objective

Bind the already-existing service-trajectory report to one exact service, protected cohort, scenario, time interval, service-floor policy and model-domain result. Consume the existing recovery-option/substitutability disposition without reimplementing it.

A qualified recovery option is not automatically a credible service substitute. The composition must separately establish that the named cohort's full-horizon service trajectory meets its declared quantity and quality floor. A passing result remains a model-bound prospective assessment unless independent observations establish actual delivery.

## Owner boundaries

- `tools/fsre-service-trajectory` owns service-trajectory metric calculation.
- Mycelix canonical dependency and authority owners supply time-qualified dependency, authority, source and obligation results.
- FSRE #6940 supplies the dependency-aware substitutability result.
- Symtropy owns physical scenario simulation and model-domain evidence.
- Symthaea may investigate alternatives and propose discriminating measurements; it does not authorize.
- Praxis/NRES retains outcome-evaluation ownership.
- This profile owns only the binding validation and composite claim disposition.

No new trajectory engine, simulator, dependency graph, scheduler, source registry, temporal ledger, authority service, obligation state machine or universal resilience score is introduced.

## Binding fields

The machine-readable contract requires the following to agree exactly between the canonical service/scenario manifest and the owner-qualified binding:

- `service_id`, `cohort_id`, `scenario_id`, `scenario_digest`;
- `interval_id`, inclusive start, exclusive end and `time_basis_id`;
- source-manifest digest and trajectory-report SHA-256;
- declared safe-service floor reference and fraction in `[0,1]`;
- required quality policy reference and boolean;
- `trajectory_kind`: `SCENARIO_SIMULATION`, `FORECAST` or `OBSERVED`;
- model owner, model reference/version, model-domain disposition and evidence reference;
- decision cutoff and latest source-frontier availability, with no information available after the cutoff;
- exact trajectory report reference and digest.

The binding is an owner-qualified assertion about which contract and source manifest produced the report. The checker validates the supplied bytes and cross-bindings, but does not authenticate the owner, verify signatures, or reconstruct the original simulation inputs. The original report producer and owner-authentication layer remain separate verification obligations.

## Report invariants

The checker accepts only the existing `fsre-service-trajectory-report.v0.1` key set and validates:

- report service identity and horizon exactly match the binding;
- `known_seconds + unknown_seconds = horizon_seconds`;
- full + safe-degraded + unsafe service seconds equal known seconds;
- below-floor time does not exceed unsafe time;
- longest unsafe episode does not exceed total unsafe time;
- first breach and recovery fields are internally consistent and inside the declared interval;
- service-deficit fraction-seconds are finite and bounded by known duration;
- a zero floor cannot have below-floor time; a full-service floor cannot have safe-degraded time;
- future source availability, non-finite values, malformed report fields, duplicate keys and digest mismatch fail closed.

Unknown intervals are not imputed or promoted. If required quality fails despite adequate quantity, the floor is breached. Cohorts are evaluated separately; no surplus in one cohort offsets a protected cohort's deficit.

## Composite dispositions

| Disposition | Meaning |
|---|---|
| `PROSPECTIVE_SUBSTITUTE_FLOOR_MET_WITHIN_MODEL_SCOPE` | Upstream substitutability is qualified and a complete in-domain scenario simulation meets the floor for the full interval. |
| `PROSPECTIVE_ACCEPTED_HANDOFF_FLOOR_MET_WITHIN_MODEL_SCOPE` | Same, with a separately accepted handoff and preserved owner transition. |
| `OBSERVED_HISTORY_FLOOR_MET_ONLY` | The historical observed interval met its floor; this does not establish future substitutability. |
| `SERVICE_FLOOR_BREACHED` | A known below-floor or required-quality interval exists. |
| `UNKNOWN` | Unknown service intervals, out-of-domain/unqualified model, unresolved upstream evidence, or forecast without a separate qualification profile. |
| `SUBSTITUTE_UNAVAILABLE_FOR_SCENARIO` | Upstream owner-qualified composition reports a known unavailability. |
| `INVALID_INPUT` | Scope, digest, time, report, owner transition or required field is malformed or inconsistent. |

Forecasts remain separate in v0.1. They cannot be silently promoted to deterministic scenario simulations. A later forecast profile must establish calibration, uncertainty coverage and forecast-horizon validity against independent observations.

Accepted handoff is never equated with service delivery. The checker always emits `service_delivery_established=false` and `underlying_need_resolved=false`. An accepted transfer can coexist with a failed/unknown service trajectory without changing the trajectory disposition.

## Public frozen challenge suite

The 21-case fixture covers: full-horizon pass; quantity breach; quality breach; unknown and expired-hold intervals; interval mismatch; cohort mismatch; scenario-digest mismatch; time-basis mismatch; missing floor reference; forecast/simulation distinction; historical/forecast distinction; out-of-domain model; a protected cohort failing despite apparent aggregate health; accepted handoff plus floor breach; pending handoff; explicit future-information use; altered report bytes with stale digest; unknown upstream substitutability; provider completion asserted as delivery; and a source frontier later than the decision cutoff.

The public case IDs and expected outcomes are not a blind holdout. The acceptance tests are deterministic software conformance checks only.

## Proposed hard gates

- zero unknown-interval-to-pass promotions;
- zero known floor/required-quality breach-to-pass promotions;
- zero cross-cohort compensation;
- zero source-frontier-after-cutoff admissions;
- zero report-digest or scope mismatch acceptance;
- zero handoff-to-delivery promotions;
- exact semantic agreement between separately authored Python and Go implementations on the frozen corpus;
- 100% output claim-ceiling preservation.

Do not interpret zero failures on 21 public synthetic cases as a field reliability estimate. Before production consideration, require an independently authored and sealed challenge set, reviewer adjudication, exact source-owner authentication and a field/service study with a declared baseline and independently measured outcomes.

## Competitive and benchmark position

This is not a claim to outperform EPANET, WNTR, IN-CORE, REFIT, or commercial water/infrastructure digital twins at hydraulic simulation, network optimization or asset management. The intended research comparison is a matched composition benchmark layered above each tool's native outputs: can the pipeline bind source, service, cohort, interval, model adequacy, safe floor, authority and accepted handoff without turning unknown or modelled output into a delivered-service claim?

For physical hydraulic quality and optimization, retain the published Hanoi benchmark, EPANET/WNTR baselines, and the source's own best-known Pareto archive as distinct task tracks. Compare like-for-like model and optimizer configurations; publish feasibility, constraint violations, Pareto quality, evaluations, runtime, memory and seeds separately from FSRE claim-integrity metrics.

The incremental hypothesis is only supported if the composition layer reduces false substitute/floor claims and improves independent reproducibility at acceptable integration and reviewer cost. If incumbent platforms plus an independent review process achieve the same result more cheaply, the differentiation claim should be narrowed or rejected.

## Claim ceiling

A pass means only that the supplied owner-qualified outputs and bound scenario simulation report satisfy this profile for one declared service/cohort/scenario/interval. It does not establish source authenticity, physical/statistical independence, hidden common-cause absence, actual service delivery, causal impact, legal entitlement, operational readiness, field safety or SOTA superiority.
