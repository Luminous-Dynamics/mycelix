# IPB-S17 — adaptive transboundary cooperation benchmark

**Status:** research specification and synthetic method-test fixture; not a deployed system, legal opinion, allocation decision or field study.  
**Tracking issue:** Mycelix #7118  
**Version:** 0.1.0

IPB-S17 tests whether independently governed institutions can sustain cooperation across repeated physical-resource shocks when bargaining power, evidence quality, information access and local needs differ.

The first scenario family is a synthetic shared-water basin. Its purpose is to connect existing Luminous work on sovereignty-preserving cooperation, strategic evidence production, legal instrument interoperability, water obligations, physical basin models and claim-ceiling assurance.

## What's included

- A benchmark protocol and matched-baseline ladder.
- A source-pinned state-of-the-art and standards crosswalk.
- Draft 2020-12 scenario, composition-manifest, owner-receipt and multidimensional run-report schemas.
- A schema-valid NOT_RUN evaluation report covering all eight baselines and five cooperation interventions.
- A pinned E0 composition-plan manifest with exact Git blob references to the scenario, casebook, schema, protocol, run-report schema and NOT_RUN report fixture.
- Separate plan-only arms for eight benchmark baselines (B0–B6 plus B3a) and five cooperation interventions (M0–M4: no mechanism, repetition, reputation, voluntary mediation and outcome-contingent contracting).
- An independent preflight tool that verifies source pins and keeps all eight baseline arms and five intervention arms NOT_RUN until qualified owner receipts exist.
- A 13-arm NOT_RUN report fixture and a non-aggregating report contract that keeps physical, distributional, mechanism, institutional, epistemic and operational metrics separate.
- A three-period synthetic basin trajectory with hand-checkable water-balance identities.
- A 37-case public adversarial/benign casebook with stable case IDs and typed dispositions.
- A standard-library semantic validator (with pinned jsonschema for schema validation).
- An independent candidate-allocation outcome oracle with versioned proposal/outcome schemas and six synthetic controls (reference pass, essential-service breach, ecological-flow breach, mass-balance invalidity, benign distribution shift and inter-period storage discontinuity).
- A manifest-pinned allocation-oracle control suite and evaluator source; these controls do not count as execution of any B0–B6 or M0–M4 mechanism arm.
- Reference-only pins to EXTREL-COMPOSE-001's owner-local partial-order trace (10 owner streams, 18 events, exact commit/schema/trace blobs, 87 structural tests) and five-axis source-dependency assurance (804 cases, 4,020 axis checks, exact evaluator/schema/results pins); both remain NOT_CONSUMED and are not copied into duplicate S17 stores/evaluators.
- `IPB_S17_EXTREL_TRACE_GAP_REVIEW_001.md`: static trace review of explicit request, wait, decision, notice, late mandate revocation, source dependency, partial outcome and remedy-completion gaps; no new trace engine or legal finding.
- Deterministic metamorphic tests for actor-order invariance, floor monotonicity, physical-tolerance boundaries and non-aggregated per-actor distributions.
- Mutation tests and a path-scoped GitHub Actions workflow.
- **74 test methods** across the fixture validator, composition/report contract and independent allocation oracle.

## Reproduce

From this directory:

```bash
python -m pip install "jsonschema==4.26.0"
python tools/validate_ipb_s17.py
python tools/validate_ipb_s17_composition.py
python tools/evaluate_ipb_s17_allocation.py
python -m unittest discover -s tests -v
```

The fixture is deliberately small enough to hand-check. It is not intended to be a realistic hydrological model or a forecast.

## Current execution boundary

The v0.1 validator checks the schema, synthetic fixture invariants, water-balance identities, actor-level service floors, environmental minimums and casebook structure/identity. The 37 casebook rows are a specified conformance and challenge inventory; **they are not yet 37 executed mechanism experiments**. This increment does not execute B0–B6, solve a bargaining game, run a hydrological model, or produce comparative policy-effect results. Those require qualified owner-native game and basin execution receipts plus an independent outcome oracle.

## Independent allocation outcome oracle

`tools/evaluate_ipb_s17_allocation.py` evaluates candidate allocation outputs against the frozen synthetic trajectory. It does **not** generate an allocation, run a bargaining mechanism, model hydrology, or authorize a water transfer.

A proposal can specify only actor-level essential/discretionary deliveries, environmental release and closing storage. Opening storage, inflow, evaporation, actor floors and ecological minima are read from the pinned scenario and cannot be overridden by the candidate. The oracle independently computes:

- period-by-period water conservation residuals;
- each actor's essential-service floor shortfall;
- environmental-flow shortfall;
- per-actor essential and discretionary deliveries;
- minimum service ratio and between-actor service-ratio difference.

The allocation-oracle test suite also checks actor-order permutation invariance, monotonicity under stricter essential-service and ecological floors, exact tolerance boundaries, and preservation of actor-level distribution rather than scalar aggregation.

The six control cases include a conserving reference, separate essential-service and ecological failures, a mass-balance-invalid proposal, a benign discretionary redistribution, and a stock-continuity failure where every period's local balance closes but one year's closing storage does not equal the next year's opening storage. This prevents a candidate from silently resetting basin stocks between periods. Distribution is exposed rather than collapsed into a fairness score.

The control suite is **not** an execution of B0–B6 or M0–M4. It validates the independent outcome evaluator against transparent synthetic inputs. The service-floor and ecological-flow breach controls each preserve per-period water-balance closure and inter-period storage continuity. A separate mass-balance-invalid proposal and a separate storage-discontinuity proposal are both rejected as `INVALID`. The ecological control releases 199 m³ against a 200 m³ minimum while reassigning the difference to discretionary delivery so no unrelated physical invariant is violated. No policy is recommended; no real allocation, legal right, human consent, hydrological forecast or field outcome is inferred.

## E0 composition plan

`fixtures/ipb-s17-composition-manifest-v0.1.json` pins the v0.1 scenario, 37-case casebook, schema and protocol to one immutable source commit and their Git blob IDs. The owner-receipt schema defines the minimum provenance, qualification, input/output and claim-ceiling envelope for future Mycelix, Symtropy, Sol-Atlas and Symthaea outputs.

The current manifest is deliberately `PLAN_ONLY`: it records eight baseline arms as `NOT_RUN`, five owner dependencies as not consumed, zero consumed receipts and no result receipt. All five intervention arms also remain NOT_RUN. `validate_ipb_s17_composition.py` checks benchmark inputs, report schema and fixture pins, and report/plan consistency. A successful preflight means only that the plan and source pins are internally consistent; it does not mean any baseline or cooperation mechanism ran.

## Result contract

`schema/ipb-s17-run-report-v0.1.schema.json` defines the eventual comparison-report shape for all 13 arms. Each arm reports separate physical/service, distribution, mechanism, institutional/legal-process, epistemic and operational vectors. Unmeasured dimensions keep a typed `measurement_state`; absent values remain `null`, not zero. There is no aggregate cooperation/fairness/trust score (`aggregate_score` is required to be `null`).

`fixtures/ipb-s17-e0-run-report-v0.1.json` is a schema-valid **NOT_RUN** report: every arm is `NOT_RUN`, no metrics are present and no result is implied. The preflight checks its 13 ordered arm IDs and source pins against the plan manifest. This defines what future run reports must look like; it does not execute the arms.

## Source-dependency assurance and common-cause limits

The composition manifest also pins EXTREL-SOURCE-DEPENDENCY-001 from the exact owner commit `f6b8c22e0832642530b37ec93400184708f3b5d4`. That owner profile checks five separate dependency axes: observation lineage, measurement process, chain of custody, analysis process, and governance influence. It reports declared overlaps conservatively and retains incomplete, unknown and disputed inventory states. It never emits `independent=true`.

The referenced synthetic adversarial benchmark contains 804 cases (800 generated) and 4,020 typed-axis checks. In its published results:
- 802/802 explicitly represented shared dependencies were detected;
- 378/378 hidden common causes absent from the observed graph were left as abstentions;
- zero of 105 deliberately false “complete inventory” claims were cleared;
- 48 false-declared overlaps occurred among 2,840 true-negative axes (1.69%).

Two observationally identical twin groups had opposite latent truth and identical evaluator predictions. This is an important identifiability limit: hidden common causes cannot be recovered from graph intersection when the necessary lineage is not present. The right result is UNKNOWN/ABSTAIN, not a guessed independence claim.

This is a public, deterministic, oracle-separated synthetic benchmark, **not an independent blind trial, statistical independence proof, vendor comparison or real water-evidence assessment**. Its five-axis evaluator remains owned by EXTREL; S17 pins its exact source/results and consumes no receipt. The reference result can inform future S17 scenario design, especially S17-015, but does not change E0 mechanism execution status.

## Evidence dependency and common-cause limitations

The manifest pins EXTREL-SOURCE-DEPENDENCY-001 (v0.2.0) as a reference-only owner dependency at commit `f6b8c22e0832642530b37ec93400184708f3b5d4`. The owner evaluator keeps five dependency axes separate: observation lineage, measurement process, chain of custody, analysis process, and governance influence.

Its public deterministic synthetic benchmark contains 804 cases and 4,020 axis checks. Published results: 802/802 explicitly visible shared dependencies detected; 378/378 hidden common causes absent from the observed graph abstained on, zero false clears; 105 deliberately false complete-inventory claims, zero cleared; 48 false declared overlaps among 2,840 true-negative axes (1.69%). Two observationally equivalent twin groups have identical observed graphs but opposite latent truth, demonstrating that unobserved common causes cannot be inferred from graph intersection alone.

This is **not** an independent blind trial, statistical independence proof, field observation or real water-sensor assessment. The correct interpretation of absent/incomplete dependency information is UNKNOWN/ABSTAIN—not “independent.” S17 pins the owner's schemas, evaluator, fixtures and results; it does not copy or consume the evaluator.

## External-relations and temporal composition

The three-graph design reuses the existing [EXTREL-COMPOSE-001 #6978 / draft PR #6979](https://github.com/Luminous-Dynamics/mycelix/pull/6979) partial-order trace and [LEGAL-TEMPORAL-INTEROP-001 #7080](https://github.com/Luminous-Dynamics/mycelix/issues/7080) valid-time/knowledge-time handoff. The current S17 manifest pins the EXTREL branch commit, trace/schema/profile/benchmark blobs and its exact structural-validation run. This is a **reference-only dependency**: the owner PR remains draft, the trace is not yet consumed as an execution receipt, and S17 does not create a duplicate event store or legal temporal engine.

## Ownership boundaries

IPB-S17 owns only the scenario, benchmark design, baseline protocol, cross-owner mapping and benchmark-level acceptance semantics.

- Mycelix retains identity, mandate, evidence, rights, federation, dispute, appeal and legal-source/obligation ownership.
- Symtropy retains physical accounting, hydrological models, model qualification and deterministic scenario execution.
- Sol-Atlas retains spatial source applicability, conservation composition, source registry and claim-ceiling composition.
- Symthaea may provide bounded scenario analysis, value-of-information and alternative comparison; it does not authorize an allocation, interpret a treaty authoritatively or actuate a physical system.

See the protocol and SOTA crosswalk for exact existing references and claim limits.
