# IPB S15 — W3 Measurement Admission and Water-Resilience Benchmark v0.1

**Date:** 17 December 2026  
**Status:** Proposed LISE research specification; owner review pending.  
**Programme owner:** LISE-INTEG-001 / #6113.  
**Application vertical:** CivBench Johannesburg water resilience / Symtropy #3319.  
**Purpose:** qualify whether evidence is structurally fit for owner review before any claim of independently observed service is made.

## 1. Central research proposition

The next useful frontier is not another water-network simulator or another high-accuracy leak classifier. It is a traceable, operational assurance path:

**service obligation → expected measurement plan → instrument and calibration → time-/space-scoped observations → source/dependency qualification → hydraulic/resource interpretation → exact authorized intervention → repair verification → measured service recovery → independent reconciliation.**

Current industry tools already provide important pieces:
- EPA EPANET 2.2 is a mature hydraulic and water-quality simulator for pressurised pipe networks, including pumps, valves, tanks, pressure-dependent demand and extended-period simulation.
- EPA WNTR is EPANET-compatible and adds resilience analysis: disruptive incidents, repair/mitigation strategies, probabilistic component failure and hydraulic, water-quality and economic resilience metrics.
- AWWA Free Water Audit Software v6.1 (2025) is an established water-audit / water-loss-control comparator and adds carbon calculations and a carbon balance.

LISE should compose and evaluate these capabilities. It should not claim to replace EPANET, WNTR, AWWA water-audit methods, the Symtropy resource ledger, or Sol-Atlas's EPANET/reference and field-localisation work.

## 2. Paradigm shifts

### 2.1 From sensor values to measurement contracts

A number is not a measurement claim by itself. Every proposed observation must bind to its exact metric, unit, site, time interval, instrument, measurement method, calibration evidence, uncertainty, quality flags, expected sampling schedule, source artifact and dependency context.

The benchmark must separately preserve:
- value integrity (are these the exact bytes?);
- publisher/issuer identity (who produced the artifact?);
- measurement-process qualification (was the method and instrument fit for purpose?);
- source independence (do the observers share a source, operator, clock, power, network or data platform?);
- scope/coverage (which zones, assets, people, intervals and obligations are represented?);
- proposition sufficiency (what does this evidence actually establish?).

A SHA-256 match establishes byte identity, not publisher identity, sensor accuracy or truth.

### 2.2 From assets to service obligations

Do not stop at pipe-break detection or modelled asset failure. Evaluate the service experienced by a defined zone or population: quantity, pressure, continuity, quality, interruption duration, restoration time and distribution of burden. Each output must preserve its spatial and temporal denominator.

### 2.3 From random splits to adversarial transfer

Partition by entire network topology, DMA, utility, temporal period, leak/incident family, sensor configuration and source lineage. Do not split nearly identical EPANET simulations or adjacent rows randomly across train and test. Keep a sealed topology and time period for confirmation.

### 2.4 From model accuracy to operator economics

Report false alarms per DMA-day, sensitivity at a declared alarm budget, detection delay, localization distance, crew dispatch, repeat visits, repair confirmation, water recovered and service restoration. A model with 99% row-level accuracy can still be operationally unusable if it produces excessive alarms or fails on a new DMA.

### 2.5 From point predictions to calibrated uncertainty

Publish confidence or prediction intervals, reliability diagrams and risk-coverage curves. The system must abstain when a topology, pressure regime, demand pattern, sensor configuration or incident is out of distribution. Unknown is an acceptable output; invented certainty is not.

### 2.6 From intervention counts to verified outcomes

Installed sensors, controllers, budgets, maintenance spending and pipe replacement lengths are inputs, activities or outputs. Verified leakage reduction, improved continuity, water quality, restoration and reduced household burden are outcomes. Causal impact requires an appropriate counterfactual and independently measured outcomes.

### 2.7 From optimization to rights-constrained service

Water-loss reduction cannot compensate for unsafe water, denial of basic access or worse service to vulnerable zones. Publish disaggregated service outcomes and hard minimum-service constraints, rather than a single composite utility or institutional score.

## 3. Industry, regulation and state-of-the-art comparison

### South Africa: compulsory measurement requirements

The revised Compulsory National Water and Sanitation Services Standards were gazetted on 6 June 2025 in Government Gazette 52814. Part D, clause 17 requires water-services institutions to use appropriate measurement devices to account for abstraction, treatment and consumption; measure user-connection consumption as technically applicable; maintain measuring devices and implement in-situ verification and/or calibration; and conduct monthly water balances using daily abstraction/treatment volumes and quantities supplied to each supply zone.

This directly motivates explicit source, period, zone, instrument and calibration fields. This prototype is not a legal compliance assessment and does not certify that a utility meets those standards.

### Measurement management

ISO 10012:2026 (second edition, published February 2026) specifies measurement-management-system requirements intended to provide confidence in the validity and reliability of measurement results. It is a reference for measurement-process governance; this package is not an ISO conformity assessment or substitute for accredited calibration.

### Water audits and hydraulic modelling

- AWWA Water Audit Software v6.1 (2025): top-down water balance, data grading and leakage-emissions carbon balance.
- IWA / DWS water balance and No Drop: preserve authorised consumption, apparent/commercial losses, real/physical losses and non-revenue water as separate components.
- EPANET 2.2: physical hydraulic/water-quality reference for supported pressurised-network models.
- WNTR 1.5.0: resilience, incident and repair scenario modelling built around EPANET-compatible network models.
- Bentley OpenFlows: relevant commercial engineering comparator; vendor feature claims must be tested on a matched, declared workload and version rather than treated as independent performance evidence.

### 2026 research frontier

A May 2026 leak-detection benchmark used EPANET/WNTR to generate more than 47,000 Net3 scenarios. It reports detection accuracy above 95%, while identifying localization as the more difficult task. Those results are simulation-benchmark-specific and cannot be assumed to transfer to a real utility or held-out hydraulic topology.

A 2026 systematic review of 90 studies found substantial inconsistency in dataset generation, split design and metrics. It reports 32 studies using random splitting, only 9 adopting temporal or independent holdouts, and 42 providing no or insufficient validation detail. A separate 2026 review of 86 studies highlights data leakage, fragmented sensing modalities and the need to report operational false alarms and SCADA/GIS integration.

The practical opportunity is therefore to outperform the field's *evaluation discipline and transfer reliability*, not merely to claim a higher simulated accuracy number.

## 3A. Legally grounded service-obligation profiles

The revised Compulsory National Water and Sanitation Services Standards were published in Government Gazette 52814 on 6 June 2025. The following clauses provide concrete service-obligation profiles for the first South African S15 vertical. This is a benchmark crosswalk, not a legal opinion or evidence that any specific utility complies.

| Profile | Requirement | Measurement/record needed |
|---|---|---|
| SA-WATER-BASIC-2025 / cl.2(2) | At least 6 kL/household/month; minimum flow 10 L/min; service available at least 358 days/year; no interruption longer than 48 consecutive hours; drinking water meets SANS 241 | Connection/household-scoped quantity and flow; time-bounded availability and interruption events; separate qualified drinking-water sample/lab results |
| SA-WATER-LEAK-REPAIR-2025 / cl.16(1) | Record leaks and repair within 48 hours of awareness | Awareness time, incident denominator, asset/location, work order, repair time and independently measured restoration |
| SA-WATER-BURST-ISOLATION-2025 / cl.16(2) | Isolate 95% of detected/reported pipe bursts within four hours of awareness | Complete event cohort, awareness and isolation timestamps, verified affected segment; unknown/unclosed incidents stay in denominator |
| SA-WATER-PRESSURE-2025 / cl.16(6)-(7) | Pressure-management programme for 20–90 m; control domestic connection pressure above 90 m where it could occur | Time-aligned pressure-head observations, site/zone, sensor calibration, operating/controller state and coverage |
| SA-WATER-MEASUREMENT-2025 / cl.17(1)-(8) | Measure relevant abstraction/treatment/consumption, maintain and verify/calibrate meters, monthly water balance with daily volumes and supply-zone quantities, IWA basis for water losses/NRW | Instrument/source, units, time, zone, expected coverage, calibration and water-balance components |
| SA-WATER-REPORTING-2025 / cl.17(9) | Report water-balance results and quantity records quarterly to the Department's regulatory information system | Submission record, reporting period, exact source artifact and receipt/reference |

A supply zone is a WSA-defined area whose connections are served from the same pressure zone linked to a reservoir or direct bulk supply point. The benchmark must bind to the exact WSA zone definition/version rather than a friendly name.

These obligations must remain separate. Monthly volume does not prove the 48-hour interruption limit; a pressure sensor does not prove flow or water quality; a zone average must not hide household failures; work-order closure is not independent confirmation of repair; and a modelled pressure trajectory is not a field measurement. Quality sampling must be evaluated separately against the applicable SANS 241 method/parameter and sample-point/time scope.

The detailed profile crosswalk is maintained in `docs/SA_SERVICE_OBLIGATION_PROFILES.md`.

## 4. W3 measurement-package disposition

The local reference harness implements a structural check with three outcomes:

| Output | Meaning |
|---|---|
| READY_FOR_OWNER_REVIEW | Structural package checks pass; owner and independent evidence review is still mandatory |
| BLOCKED | Explicit invalidity, missing required evidence, scope/units/coverage error, digest mismatch, invalid declared calibration interval or known shared dependency |
| INDETERMINATE | Unknown dependency closure, unresolved owner/export status, unsupported clock assurance or another unresolved proposition |

Every output is explicitly `w3_admitted=false`. The evaluator does not verify publisher identity, authenticate a laboratory, determine real sensor accuracy, prove source independence, decide a legal authority question or certify service delivery.

The structural checks include:
- SHA-256 verification of the exact raw measurement artifact;
- SHA-256 verification of the exact expected-sample/coverage manifest;
- SHA-256 verification of the actual calibration-certificate bytes;
- timezone-aware and ordered sample times;
- exact match between expected and observed (time, site, metric, unit) keys;
- missing/duplicate sample, scope, unit and quality-flag detection;
- calibration interval, positive uncertainty and coverage-factor presence;
- instrument-to-observation identity binding;
- explicit known-shared and unknown dependency handling;
- claim ceiling fixed to `STRUCTURAL_PACKAGE_COMPLETENESS_ONLY`.

Current local validation covers 27 fully synthetic controls: 2 structurally ready for owner review, 21 blocked, and 4 indeterminate. All 27 output records retain `w3_admitted=false`. The combined W3-admission and obligation-metric suite now passes 32 focused tests; the four Draft 2020-12 schemas and the 50-obligation profile v0.3 validate. The development oracle is public and author-generated, not blinded. These numbers prove deterministic local regression only—not owner approval, hidden-oracle correctness, field validity or an observed service outcome.

## 5. Benchmark programme and proposed ambition

Keep these tracks separate; do not combine them into one leaderboard score.

| Track | Reference / competitors | Primary measures | Proposed ambition |
|---|---|---|---|
| A. Physical accounting | CivBench #3320 independent water oracle and golden vectors | stock-flow residual, demand conservation, non-negative stocks, capacity, failure atomicity | zero invariant violations on all valid vectors; invalid/overflow cases fail atomically |
| B. Hydraulic model | EPA EPANET 2.2; WNTR; calibrated utility model | pressure/flow residuals, convergence, mass balance, parameter sensitivity, runtime | match the declared EPANET reference within pre-registered solver/input tolerances; disclose calibration uncertainty |
| C. Leak detection | best compatible ML/DL/GNN/Transformer, statistical and rule baselines | sensitivity at fixed false-alarm budget; false alarms/DMA-day; detection delay; precision-recall | seek ≥95% detection sensitivity on in-domain held-out incidents at a utility-approved alarm budget; report OOD/field results separately |
| D. Leak localization | EPANET/WNTR baselines, graph/geometric heuristics, GNN/Transformer | median/P90 distance error; Top-1/Top-3 within declared radius; segment hit rate | target ≥20% lower median location error than the strongest matched baseline on held-out topologies; treat as a research target, not an established result |
| E. Transfer and uncertainty | leave-one-topology/DMA/utility/season out | worst-group performance, calibration, OOD detection, risk-coverage | no hidden random-split leakage; abstention must reduce error as coverage is reduced; publish all subgroup failures |
| F. Measurement integrity | W3 structural harness plus Mycelix #6140 | false-ready, digest tamper, missing coverage, calibration, scope/unit and dependency errors | zero false-ready across pre-registered hard-negative metadata controls; zero W3 admission by this tool |
| G. Operational value | utility's present dispatch/repair workflow | alerts/crew-day, time to localize, repeat visits, verified repair success, cost per m³ recovered, downtime | prospective shadow mode first; report net benefit and workload impact, not only classifier metrics |
| H. Institutional assurance | LISE #6113; Mycelix #2953/#6136/#6140; Symtropy #3684/#3894 | authority conformance, exact-operation integrity, time to repair, service restoration, appeal/override, distributional outcomes | zero unauthorized operations on the hard-negative panel; independent evidence for every claimed effect |

The ≥95% detection and ≥20% localization-improvement thresholds are proposed research ambitions. They must be adjusted only before a confirmatory run, against a declared operational alarm budget, data distribution and reference version. Never tune thresholds on the held-out panel.

### Statistical discipline

For zero observed errors in (n) independent Bernoulli trials, a one-sided 95% exact upper bound is (1 - 0.05^{1/n}). Thus:
- 0/3,000 hard negatives gives an approximate upper bound of 0.10%;
- 0/300 positive controls gives an approximate upper bound of 0.994%.

These are panel-specific bounds, not real-world failure rates. Challenge variants sharing a topology, incident, data source or root cause are clustered; publish cluster-aware intervals and unique root-scenario counts.

## 6. Anti-leakage and reproducibility requirements

1. Group by EPANET INP topology, base hydraulic parameter set, scenario family, random-seed lineage, leak location/size, sensor placement and operational period.
2. Hold out full topologies and time periods; never rely on random row splitting alone.
3. Fit scalers, imputation, feature selection, thresholds, calibration and hyperparameters on training/validation only.
4. Include no-leak and benign events: demand variation, pump/valve operation, sensor drift, stuck/biased meters, clock shifts, packet loss, historian outage and planned maintenance.
5. Report performance by leak size, topology, sensor density, noise, pressure regime, demand regime, weather/season, data modality and utility.
6. Use incident/topology-clustered confidence intervals; treat synthetic and field panels as separate evidence classes.
7. Freeze model, data, normalizer, calibration, software, reference and analysis digests before the blind run.

## 7. Owner and integration boundaries

- Symtropy #3319 owns CivBench water/resource scenario comparison.
- Symtropy #3320/#3361 owns the small water-accounting reference and explicit event-order semantics.
- Symtropy #3803/#8152 owns the synthetic matched model path and output-integrity receipt.
- Symtropy #3371 owns the Johannesburg public aggregate evidence register.
- Symtropy #378 / #3391 remains production resource-ledger state owner.
- Sol-Atlas #139/#144/#147/#174 owns EPANET reference, water-power coupling and field/localisation research.
- Mycelix #4814 owns physical production/dependency semantics.
- Mycelix #2953/#3117 and #6136 own current authority and exact-operation/effectuation lineage.
- Mycelix #6140 owns observation provenance/coverage/dependency assessment.
- Mycelix #6113 owns LISE orchestration and comparative evaluation.

This proposal creates no second hydraulic solver, water ledger, sensor platform, telemetry store, evidence graph or authority engine.

## 8. Minimum requirements for W3 field admission

A named domain owner must provide an approved, immutable export; exact file digest; schema/normalizer version; measurement period and timezone; metric/unit/method; instrument identity and calibration evidence; uncertainty; site/DMA/zone scope; expected sampling/obligation schedule; missing-data and quality flags; source/dependency inventory; and lawful sharing/retention basis.

Mycelix #6140 must independently assess evidence kind, expected-action coverage and source relationships. A source-owner signature or digest is not by itself proof of independence or physical accuracy. If these records are unavailable, classify the W3 field outcome as not assessed; do not infer it from an annual report or simulation.

## 9. Versioned service-obligation metrics and denominator controls

The companion machine-readable profile is `research/lise-w3-measurement-admission/obligations/sa_water_obligations_v0.1.json`, schema-checked against Draft 2020-12. It crosswalks ten obligations from Government Gazette 52814 (6 June 2025): household-month volume; connection flow; yearly availability; maximum interruption; SANS 241 quality; leak repair; burst isolation; pressure management; monthly water-balance measurement; and quarterly reporting.

The companion denominator protocol is `research/lise-w3-measurement-admission/docs/OBLIGATION_METRIC_DENOMINATORS.md`. It requires independent expected connection/incident/sample rosters, exact numerator and denominator, missing/unknown/invalid counts, coverage and conservative rate bounds. Unexpected or duplicate records prevent a confident pass; missing events are not silently dropped.

The executable helpers in `src/obligation_metrics.py` intentionally implement only:
- per-subject minimum thresholds (reference cases for 6 kL/household/month and 10 L/min connection tests);
- elapsed-time cohort thresholds (reference cases for leak repair within 48 hours and at least 95% burst isolation within four hours).

The 23 local unit tests include exact boundary conditions, missing household meter records, late repair, 95% lower-bound burst calculation, unresolved incidents, incomplete rosters, duplicate records and unexpected incidents. The profile schema and package validator are included in `run_all.sh`.

The helper does **not** compute the 358-day availability requirement, reconstruct connection-level 48-hour outage limits, evaluate SANS 241 parameters, determine pressure-programme compliance, compute the clause 16(8) KPI bands, certify an IWA monthly water balance, or verify quarterly submission. Those require additional source-owner methods, applicable standard editions, full denominators and qualified artifacts. The schema/profile is a research crosswalk, not legal advice, compliance certification or evidence that any utility meets a requirement.

The authoritative profile crosswalk is [South African Water-Service Obligation Profiles v0.2](SA_SERVICE_OBLIGATION_PROFILES_v0.2.md). It supersedes the earlier selective v0.1 crosswalk and corrects the basic-service clause references.\n\n## Operational benchmark extension

The companion [CivBench Water Operations Benchmark v0.1](CIVBENCH_WATER_OPERATIONAL_BENCHMARK_v0.1.md) defines held-out topology/time evaluation, multi-modal sensing, sensor-placement co-optimization, operational economics, localization and service-level outcome metrics. It is a proposed protocol, not a measured performance result.

The local evaluator was also hardened to require expected-sample manifests to span the entire declared interval, calibration units to match measurement units, and expanded uncertainty/coverage factors to be finite and positive. Incident-response metrics censor future completion events at the evaluation cutoff, preventing future information from leaking into historical compliance scores. An unresolved incident at exactly the response deadline remains pending; it becomes a known miss only strictly after the deadline. Regression tests cover these boundaries.

## References

- South African Government Gazette 52814 (6 June 2025), Part D cl.17: https://www.gov.za/sites/default/files/gcis_document/202506/52814gon6292.pdf
- ISO 10012:2026: https://www.iso.org/standard/10012
- EPA EPANET 2.2: https://github.com/USEPA/EPANET2.2/blob/master/User_Manual/docs/1_introduction.rst
- EPA WNTR overview: https://usepa.github.io/WNTR/overview.html
- AWWA Water Loss Control / FWAS 6.1: https://www.awwa.org/resource/water-loss-control/ and https://awwa.org/toolbox/free-water-audit-software
- 2026 EPANET/WNTR leak benchmark: https://www.sciencedirect.com/science/article/pii/S2214714426006720
- 2026 systematic review of 90 leak-detection studies: https://www.mdpi.com/2073-4441/18/18/2267
- 2026 review of 86 AI leak-detection studies: https://iwaponline.com/jh/article/28/9/1143/113064/AI-based-leak-detection-in-water-distribution
- LISE composition programme: https://github.com/Luminous-Dynamics/mycelix/issues/6113
- CivBench water vertical: https://github.com/Luminous-Dynamics/symtropy/issues/3319


## Exact obligation binding

The W3 package now binds an exact registry profile ID and SHA-256 digest, stable obligation ID, metric code, unit and scope level. The resolver returns RESOLVED only when the binding matches; evaluator status is separately SUPPORTED_NOT_EVALUATED or UNSUPPORTED. It does not determine legal applicability or W3 admission. See [registry binding design](IPB_S15_OBLIGATION_REGISTRY_BINDING_v0.1.md), the [50-obligation profile](SA_SERVICE_OBLIGATION_PROFILES_v0.3.md), and Mycelix issue [#6998](https://github.com/Luminous-Dynamics/mycelix/issues/6998).
