# LCI-001 — legislative change impact architecture

**Status:** Research profile, v0.1  
**Tracking:** [#7091](https://github.com/Luminous-Dynamics/mycelix/issues/7091)  
**Composes:** [LEGAL-INTEROP-001 / #7076](https://github.com/Luminous-Dynamics/mycelix/issues/7076), [LEGAL-TEMPORAL-INTEROP-001 / #7080](https://github.com/Luminous-Dynamics/mycelix/issues/7080)

## 1. Purpose

LCI-001 studies whether an institution can trace a legal instrument change through reviewed interpretations, jurisdiction-bound obligation profiles, institutional processes, forecasts and independently observed outcomes.

It is a **change-impact benchmark and composition profile**, not a legal engine, policy optimizer, legislative drafting assistant or generalized digital twin.

## 2. Typed chain

`SOURCE_CHANGE → PROVISION_DELTA → REVIEWED_INTERPRETATION → OBLIGATION_PROFILE → INSTITUTIONAL_DEPENDENCY → FORECAST → IMPLEMENTATION_OBSERVATION → RETROSPECTIVE_EVALUATION`

Each edge records:
- edge type and stable subject/object references;
- owner and exact receipt identifier;
- source/profile version and digest;
- valid-time and known-time scope where applicable;
- coverage state: COMPLETE, PARTIAL, UNKNOWN, CONFLICT or NOT_RUN;
- reviewer/authority state and contestability reference;
- assumptions and non-claims.

An edge is a declared dependency, not proof of causation. Graph reachability is not legal applicability, causal identification or proof of implementation.

## 3. Strictly separate epistemic layers

| Layer | Permitted assertion | Not established |
|---|---|---|
| Source change | Exact publisher/source expression changed | Legal effect or commencement |
| Interpretation | Reviewed meaning under stated scope | Universal or machine-inferred legal truth |
| Obligation profile | Exact owner-native obligation mapping | A person's compliance |
| Institutional dependency | Declared process/model references affected | That the process changed in practice |
| Forecast | Conditional model output with assumptions | Observed outcome |
| Observation | Measured event/outcome with provenance | Causal attribution by itself |
| Retrospective evaluation | Comparison of forecast, intervention and observation | Legal determination or exclusive causal attribution |

## 4. Owner reuse map

- #7076/#7080: source/provision identity, interpretation boundary, temporal handoff.
- #6069: bitemporal history and as-known-at reconstruction.
- #6219: change-triggered evidence invalidation and requalification.
- #6140: provenance, source coverage, dependency lineage and independence.
- #6998/#7017/#7018: water obligation and jurisdiction semantics.
- #6942: causal/temporal/rights-aware development evaluation and decision-basis replay.
- #7054: strategic measurement, disclosure, audit and observability capture.
- #6813/#6820: finite game/mechanism assumptions and property evidence.
- #5999: deliberation, dissent and AI influence.

No new temporal store, provenance ledger, obligation evaluator, causal engine, game solver, policy optimizer or governance lifecycle is proposed.

## 5. First domain

Start with synthetic South African water-service and shared-water amendment scenarios. Existing domain work supplies a bounded semantic context. Do not fabricate legal duties. Add real instruments only after source histories, effective dates, authoritative versions and provision-level interpretations receive independent legal review.

## 6. Change-impact graph completeness

The benchmark must state a finite declared scope: source families, jurisdiction, period, institutions, obligation profiles, dependency owners and known evidence feeds.

Missing edges are not proof of no impact. Every graph traversal must return:
- reachable declared dependencies;
- missing/unknown dependency coverage;
- conflicts and contested links;
- invalidated or stale receipts;
- owner referrals needed for requalification.

No global completeness claim is permitted from a partial graph.

## 7. Rights and non-compensatory constraints

Rights, consent, safety, lawful authority and appealability are constraints, not weighted objectives. A model must not trade away a declared hard floor to improve aggregate service, cost or KPI scores. Distributional effects, displacement, subgroup harm and cumulative burden remain separately visible.

## 8. Reproducibility

Each benchmark episode freezes:
- source and provision digests;
- jurisdiction and obligation-profile versions;
- valid_at / known_at cutoffs;
- owner receipt versions and digests;
- dependency graph snapshot and declared coverage;
- forecast model, parameters, calibration set and random seed;
- observation definitions, denominators and sampling frames;
- reviewer decisions, dissent and appeal state.

Historical forecasts are immutable. New evidence creates a new evaluation and an explicit impact relation; it must not overwrite what was forecast or known at the earlier decision point.
