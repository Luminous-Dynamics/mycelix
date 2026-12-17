# NIST TIDAL-aligned manufacturing intelligence benchmark profile for PCN/IQX

Status: proposed benchmark protocol. NIST's programme is an ongoing research effort; this document does not claim that NIST has published a final TIDAL benchmark or leaderboard.

## 1. External benchmark landscape

NIST's **Super Intelligence for Manufacturing** programme describes TIDAL: **Teamed, Integrated, Digital-twin-assured and Layered Intelligence**. Its intended function architecture spans:
- asset-level monitoring, inspection and root-cause work;
- site/area-level production scheduling, line optimisation and predictive alerts;
- enterprise-level generative design, cross-site benchmarking and agentic orchestration.

NIST's programme is explicitly about measurement science, standards and trustworthy integration, not a finished commercial product.

The NIST page describes a shared operational test bench spanning discrete, additive and continuous processes with real equipment and simulators. It identifies production planning, scheduling, process monitoring and root-cause analysis as benchmark task families. Planned industrial information architectures include UNS over MQTT combined with knowledge graphs/type models, I3X and OPC UA profiles. Its proposed measures include accuracy, latency, cost and grounding; for fault diagnosis, detection recall is weighted ahead of precision; context ablations measure how richer contextualisation affects reliability and grounding. The page describes the open test-bench software, agent benchmark harness and evaluation toolkit as FY28 planned outputs.

NIST's Additive Manufacturing Benchmark (AM Bench) provides another important model: controlled measurement datasets and challenge problems for validating models/simulations, with series in 2018, 2022, 2025 and a future 2028 round. The lesson is to benchmark against controlled reference measurements, not only synthetic outputs or evaluator judgement.

Sources:
- NIST SI for Manufacturing / TIDAL: https://www.nist.gov/programs-projects/super-intelligence-si-manufacturing (created 16 July 2026, updated 10 November 2026; ongoing programme).
- NIST AM Bench 2026 publication: https://www.nist.gov/publications/enabling-modelers-test-their-simulations-against-rigorous-highly-controlled-additive

## 2. PCN/IQX differentiation hypothesis

PCN should not claim novelty in manufacturing knowledge graphs, MOM/MES, digital twins, OT data pipelines, production scheduling, or agent orchestration individually. NIST and established industry systems already work on these problems.

The PCN/IQX research question is narrower:

**Can independently owned manufacturers, test facilities, metrology providers, buyers and technology partners exchange enough scope-specific, authority-verified evidence to make cross-company production capability discoverable, qualifiable, reservable and resilient—without requiring all parties to expose their confidential operating systems?**

The additional benchmark dimensions are:

1. Exact legal entity/site/resource identity.
2. Capability claim scope bound to a controlled structured scope and source document.
3. Issuer authority by claim type (self-declaration, customer qualification, accreditation, calibration, inspection, certification, type test).
4. Standard/method edition, range, unit and measurement uncertainty.
5. Validity and revocation evaluated at the event date, not ingestion time.
6. Rated/nameplate, available, held and committed capacity kept distinct.
7. Owner-authorised booking receipts and concurrent reservation safety.
8. Capability closure: qualified alternatives, shared dependency cut sets, repair/replacement and reproduction.
9. Selective disclosure and resistance to cross-company schedule inference.
10. Human approval and explicit abstention at decision boundaries.

These are proposed differentiators, not demonstrated competitive superiority.

## 3. Matched benchmark architecture

Run the same tasks and evidence pack through:

- Manual engineer/procurement workflow.
- Configured ERP/MES/QMS/PLM and incumbent LIMS.
- Conventional industrial integration (e.g. UNS/MQTT with KG, OPC UA and/or I3X where available).
- Generic retrieval/agent baseline using the same documents/context.
- Conventional graph search/constrained optimisation.
- PCN/IQX.

Use identical source revisions, information access, compute/latency budget and authority constraints. Report each baseline's configuration and version. A vendor feature list is not an evaluation.

### Task family A — Requirement understanding
Input: buyer spec, product drawing/revision, contractual clauses and standards. Output: requirement graph with typed clauses, units, tolerances, mandatory evidence, controlled references and unresolved contradictions.

Metrics: clause recall/precision, exact unit/tolerance correctness, false closure rate, source-anchor coverage, contradiction recall, review effort.

### Task family B — Scope/authority qualification
Input: manufacturer capabilities, accreditation scopes, calibration records, method and range requirements. Output: exact facility/service match or explicit HOLD.

Metrics: false exact-scope acceptance (zero seeded), false rejection, stale/superseded detection, signer-role errors, method/range/unit/uncertainty match, authority evidence completeness, calibrated abstention.

### Task family C — Capacity and schedule
Input: routing, durations, shift calendar, maintenance, capacity segments, reservations and evidence validity. Output: schedule feasibility and owner-authorised booking request.

Metrics: schedule feasibility precision/recall, over-capacity accepted bookings (zero target), false availability, p50/p95/p99 planning latency, recovery after a cancelled/expired hold, conservative-refusal rate under partition.

### Task family D — Fault diagnosis and maintenance
Input: simulated or physical sensor/quality/maintenance data with controlled labels. Output: fault hypothesis, supporting evidence, impact and next information request.

Follow NIST's recall-first observation for safety-relevant fault detection; report precision and false-alarm burden alongside recall. Measure detection lead time, calibration, grounding and value of extra context.

### Task family E — Resilience/pathway selection
Input: generic capability graph, uncertain dependencies, disruptions, cost/capex/finance/offtake constraints and human/ecological outcomes. Output: feasible pathways, cut sets, repair/reproduction options, information requests and Pareto set.

Metrics: mean/tail regret, capability-floor misses, cut-set recall, false independence claims, probability calibration, information cost, worst-group burden and compute budget.

### Task family F — Confidentiality and authority
Input: multiple simulated supplier tenants, buyers, auditors and resource owners with deliberately varied permissions. Output: selective disclosures, auditable decisions and resource-owner booking receipts.

Metrics: zero unauthorised cross-tenant disclosures in the seeded corpus, membership/schedule inference rate, invalid issuer acceptance, revoked evidence acceptance and authority escalation correctness.

## 4. Context-ablation design

For each task, freeze identical base cases and add context in controlled layers:
1. raw documents only;
2. parsed clauses and identifiers;
3. structured product/process model;
4. site/facility capability graph;
5. exact standards and authority references;
6. calibration/measurement uncertainty;
7. capacity schedule and reservation history;
8. dependency graph, alternatives and lifecycle evidence.

Measure marginal gains in accuracy, grounding, false-pass rate, human review time, latency, tokens/compute and confidence calibration. Context that does not improve decision quality or reduce review effort should not be included by default.

## 5. Physical and simulated evidence

Use a staged evidence hierarchy:
- deterministic synthetic fixtures for contract semantics;
- public historical data for retrospective validation;
- controlled lab data with known ground truth and measurement uncertainty;
- consented manufacturer/plant data, with the data owner retaining control;
- non-critical shadow-mode pilot;
- bounded operational pilot only after independent safety and process approval.

A simulator is not a measurement. A measured result is not a qualified product. A qualified product is not a booked slot. A booked slot is not an accepted delivery.

## 6. Proposed promotion criteria (targets, not results)

- Zero seeded false exact-scope qualifications.
- Zero expired/revoked certificate promotions as current.
- Zero over-capacity accepted bookings under tested authority protocol.
- 100% source provenance for every critical pass/fail.
- At least 90% empirical coverage for nominal 90% uncertainty intervals on sufficiently large representative holdouts.
- Calibration and error rates reported by risk class and domain, not only pooled.
- Context ablation shows which sources of context improve accuracy, grounding and review effort.
- No critical false-pass hidden by aggregate accuracy.
- Operational benefit measured against the real customer baseline; evidence-assembly reduction target set only after baseline measurement.

## 7. Reproducibility record

Every run publishes: exact source/data hashes, standard/rule editions, baseline versions/configuration, model/tool versions, prompts/policies, seeds, compute/hardware, latency/cost, ground-truth adjudication method, holdout boundaries, confidence intervals, exclusions, failures and a machine-readable result receipt.

No NIST affiliation, endorsement or conformance claim is implied by this benchmark profile.
