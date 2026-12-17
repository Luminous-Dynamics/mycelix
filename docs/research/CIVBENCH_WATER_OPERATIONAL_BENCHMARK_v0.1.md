# CivBench Water Operations Benchmark v0.1 — Beyond Accuracy

**Date:** 17 December 2026  
**Status:** Proposed research protocol; not preregistered and not field validated.  
**Owner composition:** Symtropy CivBench #3319 + Mycelix LISE #6113.  
**Scope:** Compare leak detection, localization, sensor placement and repair prioritization under matched operating conditions, then connect only verified actions to service outcomes.

## 1. Strategic position

Do not build another hydraulic solver. Use:
- EPA EPANET 2.2 for supported hydraulic/water-quality reference cases.
- EPA WNTR 1.5.0 for resilience/disruption/repair scenario construction.
- AWWA Free Water Audit Software 6.1 for top-down water-balance and leakage-emissions comparison.
- BattLeDIM/L-Town and LeakDB as established leak-detection comparison resources.
- DiTEC-WDN as a large multi-network simulated hydraulic-state substrate. Its published dataset assumes normal operating conditions and excludes leakage/pipe breaks, so use it for healthy-state modelling and OOD/representation learning, not as a leak-labelled test set without additional valid annotations.
- The CivBench accounting oracle (#3320/#3361), existing resource ledger (#378/#3391), causal-path (#3803/#8152), and Sol-Atlas EPANET/field-localisation work (#139/#144/#147/#174) as composable internal owners.

The expected differentiator is not a new model architecture. It is a reproducible, multi-modal, topology-held-out evaluation that measures operator economics, calibration, transfer and verified service impact.

## 2. What the current literature says

A September 2026 systematic review of 90 leak-detection studies reports:
- only 36/90 (40%) explicitly addressed benchmarking, standardization, public datasets or reproducibility;
- only 23/90 reused one of the named common resources BattLeDIM/L-Town, LeakDB or Aghashahi acoustic data;
- pressure-based and acoustic/vibration studies are mostly evaluated on separate data substrates;
- for primary modalities, 48 studies were pressure-based and 35 acoustic/vibration; 38/48 pressure studies used public benchmarks or bespoke simulation, while 26/35 acoustic/vibration studies used laboratory or field data;
- 32 studies explicitly reported random splitting, versus 9 temporal/independent holdouts;
- the review found inconsistent task definitions and metrics, making reported results difficult to compare.

A May 2026 unified Net3 study used 47,000+ EPANET/WNTR simulations. Its reported binary detection accuracy exceeded 95% for model families, while Top-1 localization was approximately 75–77% for leading ensemble methods. This is a synthetic benchmark result, not a field deployment result.

WNTR 1.5.0 was released 1 July 2026. EPANET models extended-period hydraulic and water-quality behaviour, including flow, pressure, tank level, water age and source tracing. AWWA FWAS v6.1 (2025) adds leakage-emissions carbon calculations and a carbon balance to its water audit.

Important comparability boundary: the Net3 paper reports binary **accuracy**, whereas this protocol's primary detection ambition is **event recall at a pre-registered alarm budget**. Those are not interchangeable metrics; the 95% published accuracy is a reference point, not proof that the 95% event-recall target is met or that a candidate is superior.\n\nThe implication: an accuracy-only leaderboard is already weak. The field needs held-out network transfer, cross-modal comparisons, event-level false-alarm budgets and economic/operational validation.

## 2A. Dataset crosswalk

The [CivBench Water Dataset Crosswalk v0.1](CIVBENCH_WATER_DATASET_CROSSWALK_v0.1.md) distinguishes blind historical SCADA (BattLeDIM/L-Town), scenario-labelled synthetic hydraulics (LeakDB), a single-topology Net3 simulation benchmark, normal-regime multi-topology DiTEC-WDN, laboratory multi-modal sensor data, and future utility shadow-mode evidence. Their labels, modalities and evidence classes must not be merged.

## 3. Benchmark tracks

Keep each track separate; publish a Pareto surface rather than a universal composite score.

### Track A — Leak detection

**Unit:** incident and zone-time window, not individual overlapping time-series rows.

**Baselines:** pressure thresholds and residual rules; hydraulic-model residuals; statistical change detection; random forest; XGBoost/LightGBM; CNN/LSTM; Transformer; GNN; calibrated ensembles.

**Metrics:** event recall by leak size and type; precision-recall; false alarms per DMA-day; detection delay median/P90; missed-leak duration; water-loss volume estimate; calibration and abstention/coverage.

**Proposed ambition:** at least 95% event recall on the declared in-domain held-out panel at a pre-agreed utility false-alarm budget, while reporting every leak-size stratum. Do not trade away small/incipient leaks by reporting only the aggregate.

### Track B — Localization

**Unit:** pipe segment/node or declared repair-search area.

**Baselines:** nearest instrument / simple graph-distance heuristic; EPANET residual sensitivity; pressure-centroid and inverse-model methods; RF/XGBoost/LightGBM; LSTM/Transformer/GNN; ensemble.

**Metrics:** network-distance error median/P90; segment hit rate; Top-1/Top-3 within declared hydraulic/network radius; search-area length; probability calibration; operator-confirmed location.

**Proposed ambition:** on sealed topologies, reduce median network-distance error by at least 20% against the strongest matched baseline and improve Top-1 by at least 5 percentage points, with paired confidence intervals. Publish negative and non-localizable events; do not silently count zone identification as exact pipe localization.

### Track C — Sensor placement and active sensing

**Paradigm shift:** optimize where to measure jointly with what model to run. Do not assume a fixed sensor layout is the only experimental design.

**Baselines:** current utility layout; random placement; highest-degree/centrality; greedy coverage; hydraulic sensitivity / observability; information-gain placement; robust multi-objective placement.

**Metrics:** recall and localization at fixed sensor count/capital budget; worst-zone coverage; marginal information per sensor; communication/power cost; maintenance/replacement burden; performance under sensor outage and drift.

**Proposed ambition:** hold operational performance constant and reduce required sensing cost by 20%, or hold the sensor/capex budget fixed and improve the worst-zone detection/localization risk by 20%. These are alternative Pareto targets, not simultaneous requirements.

### Track D — Cross-modal fusion

Pressure, flow, acoustic/vibration, transient, smart-meter and operational work-order data must be evaluated both separately and jointly where real synchronized data exist.

Report:
- marginal improvement of each modality;
- performance when one modality disappears;
- clock alignment and data-latency sensitivity;
- common sensor/operator/data-platform dependencies;
- missingness and selection bias;
- whether fusion improves calibration and operational outcomes, not only accuracy.

A pressure-only model trained on simulated data must not be described as a multi-modal field system.

### Track E — Robustness, transfer and uncertainty

**Partitions:** hold out complete topologies, DMAs, incident families, leak sizes, time periods, sensor vendors/configurations and utilities where available. Keep a sealed temporal holdout and a sealed topology holdout. Group related synthetic rows by simulation lineage.

**Faults:** demand shifts, pump/valve events, tank controls, pressure transients, sensor drift/stuck-at/bias, clock skew, packet loss, historian downtime, calibration expiry, valve status error, unknown pipe roughness and compound failures.

**Metrics:** worst-group event recall; false alarms/DMA-day; calibration (Brier/log loss/reliability); risk-coverage and abstention; out-of-distribution detection; performance under missing modalities; topology transfer.

**Proposed ambition:** publish no random-row-split result as primary evidence. Require temporal and topology holdouts. Seek expected calibration error ≤0.05 on in-domain calibration data as a research target, and show that abstention decreases error as coverage falls. An OOD detector score without a meaningful held-out OOD panel does not qualify.

### Track F — Operational decision and repair economics

This is the central benchmark. Evaluate a complete maintenance decision, not just an alert.

Measure:
- alerts per operator and crew-day;
- dispatches per confirmed leak;
- time from detection to triage, isolation, repair and independently verified restoration;
- repeat truck rolls / reopened incidents;
- measured water recovered after repair;
- crew-hours and parts used;
- direct operating cost per independently verified m³ recovered;
- energy/carbon impact where measured;
- outage/customer-minutes and affected connections;
- whether the intervention displaced service to another zone.

The benchmark must compare against the utility's current workflow and a competent rule/hydraulic baseline. Define the cost vector with the utility before the blind run. Publish sensitivity over cost ranges; do not choose weights after seeing results.

**Proposed ambition:** in prospective shadow mode, reduce false dispatches by 20% at non-inferior confirmed-leak recall, or improve independently verified m³ recovered per crew-hour by 20%, with no degradation of quality, continuity, pressure safety or vulnerable-zone service. A successful pilot must demonstrate at least one of these outcomes with uncertainty intervals and a matched baseline.

### Track G — Service and institutional outcomes

Bind actions to exact service obligations and current authorization:
- whether the maintenance action was authorized for the exact operation;
- whether the needed parts, crew, skills and supplier path were available;
- whether the repair physically occurred;
- whether service recovered at the named zone/connection scope;
- whether quality/continuity/pressure obligations were restored;
- whether appeals, overrides and explanations were available.

Report household/connection distribution, zone, median, P90/P95 and worst-decile service. Do not let a city-wide mean hide a cluster of households with extended interruption or inadequate supply.

## 4. Evaluation protocol and anti-leakage

1. Freeze the source dataset bytes, licenses, topology, EPANET INP files, hydraulic parameter sets, sensor layouts, random-seed lineage, feature extraction, normalization, model code and evaluation script.
2. Split by topology and simulation lineage before extracting overlapping time windows. Overlapping windows from one event must remain in one split.
3. Train, tune thresholds and fit calibration only on train/validation. The evaluator must not tune on the sealed panel.
4. Publish primary and secondary metrics, denominators, missingness and subgroup results before running the confirmatory set.
5. Use event/topology-clustered confidence intervals; row-level IID uncertainty is not appropriate for correlated time-series.
6. Separate synthetic, laboratory, utility-field and prospective intervention evidence classes.
7. For the blind track, hide leak start/location labels. Reveal after predictions and decisions are frozen.
8. Log every abstention, manual override, operator query, model update and data outage.
9. Treat unmatched baselines, unpinned versions and incomplete incident rosters as non-comparable.

## 5. Metric definitions

- **False alarm / DMA-day:** count of non-actionable alarm episodes divided by monitored DMA-days; define merging/refractory windows before evaluation.
- **Event recall:** unique confirmed incidents detected within the declared response window / all confirmed eligible incidents.
- **Detection delay:** first qualifying alert time minus earliest defensible awareness/onset reference, with left/right censoring and uncertainty.
- **Localization distance:** shortest network-path distance from predicted point/segment to adjudicated leak segment; report median, P90 and hit-at-radius.
- **Dispatch precision:** independently confirmed leak dispatches / all dispatched alarms.
- **Verified m³ recovered:** metered or qualified modeled/measured difference after repair under a defined counterfactual and uncertainty; never substitute potential savings.
- **Cost per verified m³:** actual cost of accepted interventions divided by independently verified recovered volume; show component costs and confidence ranges.
- **Service-loss minutes:** affected connection-minutes below the named service obligation; report distribution and missing coverage.
- **Carbon:** energy/carbon balance under declared boundary and factor versions; do not infer avoided carbon from hypothetical water savings.

## 6. Proposed target board

| Measure | Initial ambition | Evidence class required |
|---|---:|---|
| Binary leak event recall | ≥95% at pre-registered alarm budget | Synthetic and independent topology holdout first; utility field separately |
| Small/incipient leak recall | Publish separate target; initial research target ≥90% | Calibrated held-out scenario and field |
| False alarms | Utility-agreed max DMA-day rate; no universal threshold | Shadow-mode utility baseline |
| Localization | ≥20% lower median network-distance error and +5 pp Top-1 vs strongest matched baseline | Sealed topology holdout |
| Calibration | ECE ≤0.05 in-domain research target; risk-coverage monotonic improvement | Independent temporal/topology panel |
| Sensor efficiency | 20% lower sensing cost at same performance OR 20% better worst-zone performance at same budget | Matched sensor-placement panel |
| Dispatch efficiency | 20% fewer false dispatches at non-inferior recall | Prospective shadow-mode/operational |
| Repair productivity | 20% more independently verified m³ recovered per crew-hour | Prospective operational with metrology |
| Service protection | No worsening of minimum-service, quality or worst-decile continuity in intervention arm | Qualified field evidence and independent review |
| Reproducibility | Exact source/config/model/analysis digests; deterministic replay on declared reference environment | All tracks |

The values are proposed ambitions. Baselines, alarm budgets, costs, confidence intervals and utility context must be frozen before confirmatory evaluation. No single number can establish superiority.

## 7. Industry comparison and intended contribution

| Industry/field reference | Established value | LISE/CivBench should add |
|---|---|---|
| AWWA FWAS v6.1 (2025) | Top-down water balance, data grading, leakage carbon balance | Link accounting to measured operational work and verified service restoration |
| IWA/DWS/No Drop | Standardized water-balance components and institutional demand-management assessment | Preserve definitions, add source coverage, calibration and exact period provenance |
| EPANET 2.2 | Hydraulic/water-quality simulation | Differential test and model-to-field uncertainty, not a replacement engine |
| EPA WNTR 1.5.0 | Resilience scenario and repair/disruption modelling | Verify predicted consequences against independent observations |
| BattLeDIM/L-Town | Multi-team blind SCADA benchmark and economic performance metric | Extend economic scoring to verified repairs, service outcomes and multi-modal evidence |
| LeakDB | Shared simulation benchmark across recognized network topologies | Strict group/lineage splits and explicit simulation claim ceiling |
| DiTEC-WDN | Large multi-network hydraulic simulation substrate | Use as unlabelled/pretraining/robustness substrate only unless valid leak labels are independently added |
| 2026 Net3 47k scenario study | Unified ML/DL/GNN/Transformer comparison | Go beyond same-topology simulated accuracy into transfer, event economics and field validation |

The literature indicates that shared data and validation are the bottleneck. A contribution that publishes a transparent, reproducible, cross-modal and operationally meaningful benchmark could be more useful than another marginal model-accuracy gain.

## 8. Dependencies and claim ceilings

- #3320/#3361 accounting only; no hydraulics.
- #378/#3391 remain resource state owners.
- #139 EPANET differential reference; #144/#147 water-energy coupling; #174 field/localisation transfer work.
- #3803/#8152 are synthetic causal-path and byte-integrity conformance only.
- #3371 is public aggregate Johannesburg evidence; source content must be snapshotted and claim-scoped.
- #6140 owns observation evidence/coverage/dependency assessment; it is not a physical sensor.
- #2953/#3117/#6136 own authority and exact operation/effectuation.
- #6113 owns orchestration.

No field result, W3 admission, utility compliance or causal policy impact is established by this protocol.

## References

- 2026 review of 90 studies: https://www.mdpi.com/2073-4441/18/18/2267
- 2026 unified Net3 benchmark: https://www.sciencedirect.com/science/article/pii/S2214714426006720
- 2026 review of 86 studies: https://iwaponline.com/jh/article/28/9/1143/113064/AI-based-leak-detection-in-water-distribution
- BattLeDIM/L-Town resource overview discussed in the 2026 review above.
- DiTEC-WDN dataset description in the 2026 review above.
- EPA EPANET: https://www.epa.gov/water-research/epanet
- EPA WNTR 1.5.0: https://usepa.github.io/WNTR/whatsnew.html
- AWWA FWAS 6.1: https://awwa.org/toolbox/free-water-audit-software
- South African Gazette 52814: https://www.gov.za/sites/default/files/gcis_document/202506/52814gon6292.pdf
