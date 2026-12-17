# OCE v0.1 — Mycelix owner integration map

## Purpose

Place OCE at the narrow boundary between planned recovery composition and later operational exercise evidence. Reuse existing owner-native reports and lifecycle services. Do not create parallel domain state.

## Required upstream references

| Evidence family | Owner / existing line | OCE consumption |
|---|---|---|
| Recovery-option qualification | FSRE; #6938 / PR #6940 | Opaque exact-scope reference; no predicate recomputation |
| Dependency inventory / common-cause disposition | Temporal dependency lineage #5923/#5929; intervention discovery #5981 | Opaque reference; graph disjointness is not independence |
| Time-qualified capacity/resources | Resource / FSRE owner; time-expanded recovery portfolio | Opaque reference; no scheduler |
| Access and spatial scope | Sol-Atlas | Opaque reference; no reachability calculation |
| Purpose-bounded authority | Governance authority owner | Opaque reference; no authority issuance |
| Service trajectory/floor | FSRE trajectory report; PR #6941 | Opaque reference; no floor calculation |
| Obligation handoff/residual work | CivOS #6929 | Opaque reference; no obligation transfer |
| Current custody | MYC-CAP #1130 | Opaque reference; historical acceptance is not current health |
| Default/step-in/bounded remedies | MYC-CAP #1022 | Opaque reference; no step-in grant |
| Finance commitments/reservations | Finance owner | Opaque reference; no credit/funding/settlement |
| Model assurance | SDK economic model assurance; PR #6958 | Reuse exact evidence identity contract where applicable |
| Evidence independence | PR #7000 | Optional exact reference; not a truth oracle |

## OCE owns only

- versioned exercise-record profile;
- exact exercise mode, service, cohort, scenario, configuration and time window;
- pinned requirements, roles and required step sequence;
- input-reference completeness and declared owner/type/scope/time binding;
- corrective-action record linkage to a later completed retest;
- deterministic conformance report and hard-coded nonclaims.

## Strict boundary

OCE must not implement a second dependency graph, common-cause detector, recovery-option evaluator, resource scheduler, service-trajectory evaluator, identity verifier, authority service, service-obligation state machine, custody manager, finance ledger, legal resolver or production exercise orchestrator.

## Integration sequence

1. Agree exact serialized contracts and versions with FSRE, dependency, Governance, CivOS, Finance and Sol-Atlas owners.
2. Consume owner reports as opaque, time-qualified references.
3. Bind OCE steps to those exact upstream reports without copying their semantic algorithms.
4. Preserve evidence frontier/as-of time and configuration digests.
5. Begin with synthetic tabletop corpus; add controlled staged tests only under independent safety and authority approval.
6. Keep independent evaluator and corrective-action owner separate from service operator where profile requires.
7. Consider operational-readiness claims only after multi-agent conductor tests and real-world controlled exercise evidence.

## Related work

- #6938, #6940, #6941: service substitutability and trajectory floors.
- #6929: service-obligation continuity.
- #1022, #1130: bounded step-in, continuity and custody.
- #5923, #5929, #5981: dependency lineage and intervention-based common-cause discovery.
- #4806, #4816, #5698: economic power, Civilization Twin and feedback/lock-in.
- PR #6958: model assurance.
- PR #7000: evidence-independence assessment (opt-in, not a truth oracle).
