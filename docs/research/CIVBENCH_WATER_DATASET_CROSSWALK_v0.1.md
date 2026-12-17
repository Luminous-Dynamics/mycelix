# CivBench Water Dataset Crosswalk v0.1

**Date:** 17 December 2026  
**Status:** Research plan; dataset intake and licensing checks still required.  
**Owners:** Symtropy CivBench #3319 and its existing Sol-Atlas/EPANET work; LISE #6113 composes evidence and evaluation.

## 1. Principle: datasets are not interchangeable

A realistic water-resilience benchmark needs distinct datasets for:
- normal hydraulic state and demand regimes;
- synthetic leak simulation with known labels;
- blind historical leak incidents in operational SCADA;
- laboratory acoustic/vibration modalities;
- prospective utility measurements and verified maintenance outcomes.

Do not merge these into one undifferentiated row table. Every record must preserve provenance, modality, network topology, simulation lineage, event truth source, label uncertainty, sampling cadence, spatial support and evidence class.

## 2. Dataset crosswalk

| Dataset / reference | Content | Strength | Limitation / correct use |
|---|---|---|---|
| **BattLeDIM / L-Town** | Hypothetical L-Town EPANET network derived from a real Cyprus city network; historical 2018 SCADA for method development and a 2019 evaluation period with leak timing/location withheld from participants | Blind operational-style benchmark and economic comparison; good reference for event discovery under hidden incident labels | It remains a single benchmark network and synthetic/derived SCADA; it is not a multi-utility transfer test or an unrestricted real-city deployment |
| **LeakDB** | 1,000 one-year 30-minute scenarios each on Net1 and Hanoi; pressure, demand, flow, leak outflow and per-time-step leak labels; abrupt/incipient leaks; WNTR pressure-driven hydraulics | Labelled scenario-level training/validation/test splits; reproducible detection/localization and controlled robustness | Two small networks; synthetic demand/leaks and no genuine utility sensor fault process. Keep every scenario and its overlapping windows in one split. The current Hugging Face repackaging flags stale leak files and some labels not fully explained by leak metadata; inspect QC fields rather than trusting all annotations |
| **2026 Net3 unified benchmark** | 47,000+ EPANET/WNTR simulations on Net3; ML, DL, GNN and Transformer comparison | Recent common synthetic reference for detection and localization; reports >95% binary detection accuracy and 75–77% ensemble Top-1 localization | One topology and synthetic conditions; accuracy is not event recall at an operational alarm budget. It is a reference, not a field SOTA claim |
| **DiTEC-WDN** | 36 networks, 36,000 synthetic scenarios and 228 million graph states; hourly node/edge hydraulic time series across 24-hour and one-year simulations | Large multi-topology normal-operation substrate for graph representation, demand/operating-regime modelling, sensor coverage and out-of-distribution healthy-state evaluation | Its published scenarios assume normal functioning and exclude anomalies such as leakage, negative pressure, firefighting and pipe breaks. Do not label it as a leak-detection test set without independently valid leak annotations |
| **Laboratory acoustic/transient benchmark (2023)** | 280 sensor measurements on two laboratory topologies; accelerometer, hydrophone and dynamic-pressure sensors; four leak types plus no-leak and six background/noise conditions | Adds physical acoustic/vibration and transient measurements missing from pressure-only simulation benchmarks | Small laboratory rig; not utility-scale transfer. Treat sensor and trial condition as grouping units; do not pool with hourly synthetic hydraulics as if resolution and labels were equivalent |
| **Johannesburg public aggregate evidence (CivBench #3371)** | Public DWS/utility annual-report and regulatory figures for NRW, water balance, asset renewal, meters, sensors, expenditure and reported operating conditions | Real institutional reporting and local context; useful for source fidelity, assurance grading and KPI trend crosswalk | Source documents remain not-snapshotted in the register; aggregates are not household service telemetry or independent causal outcomes |
| **Prospective utility shadow-mode data** | Future approved DMA/zone telemetry, maintenance incidents, work orders, calibration and independently observed repair/service outcomes | Necessary evidence for operational false alarms, verified water recovered, service restoration and real-world transfer | Not currently supplied. Requires a named data owner, approved export contract, lawful data minimization, a frozen expected incident/connection roster and independent adjudication |

## 3. Recommended experimental sequence

### Stage A — Reproduce reference benchmarks

1. Re-run official/author reference baselines on LeakDB train/validation/test splits, preserving scenario grouping and its quality flags.
2. Reproduce the 2026 Net3 evaluation as closely as possible with exact simulator/model parameters; label it SYNTHETIC_SINGLE_TOPOLOGY.
3. Use BattLeDIM/L-Town with a blind evaluation discipline. Do not inspect 2019 incident labels until predictions and model configuration are frozen.
4. Use DiTEC-WDN for no-leak/normal-regime forecasting and graph representation; keep it as a separate task from labelled leakage detection.
5. Use the laboratory acoustic/transient dataset to qualify multi-modal signal pipelines and sensor-failure controls, not to claim direct utility-scale performance.

### Stage B — Transfer and domain shift

- Train on LeakDB and selected synthetic networks; test on a held-out topology or benchmark family.
- Hold out complete scenario IDs, topologies, time periods and generator seeds before creating overlapping time windows.
- Use DiTEC-WDN for healthy-state topology/demand-domain adaptation and false-alarm robustness, not as leaked positive cases.
- Calibrate and tune only on validation domains. Freeze thresholds, features, normalizers and model artifacts before test evaluation.
- Report worst-topology, worst-leak-size, sensor-density, noise and temporal strata. A high macro-average must not hide a catastrophic failure on one DMA.
- Include sensor placement, clock skew, packet loss, stuck-at values, drift, stale calibrations, pump/valve actions and changing demand.

### Stage C — Prospective utility shadow mode

Before any dispatch automation:
- agree the false-alarm budget with operations staff;
- run in shadow mode against the existing operator workflow;
- record every alert, dismissal, override, site visit, repair, repeat visit and time to isolation/restoration;
- verify repair with a distinct physical measurement source;
- calculate measured water recovered using a declared counterfactual and uncertainty;
- publish effects by zone and vulnerable connection group, including worst-decile continuity and quality.

Only after shadow-mode evaluation should a matched intervention be considered. A pilot should have a pre-registered control/comparator, a frozen expected-incident/connection cohort, an independent data custodian, and prospective outcomes.

## 4. Benchmark partitions and anti-leakage

| Split | Grouping boundary | Use |
|---|---|---|
| Development | Scenario-level groups with overlapping windows kept together | Feature/code development |
| Validation | Distinct scenarios/seeds; ideally one network-specific temporal block | Threshold/calibration/model selection |
| Synthetic topology holdout | Entire network topology unseen during training | Structural transfer |
| Temporal holdout | Entire later operational period | Drift/generalization |
| Blind historical event holdout | Hidden leak onset/location and incident adjudication | Honest historical comparison |
| Field shadow holdout | Future period and/or unseen DMA | Operational transfer, not tuning |
| Prospective intervention cohort | Pre-registered matched control/treatment and independent verification | Causal or quasi-experimental service-impact evaluation |

Never split individual time rows randomly. Keep all time windows, labels, leak metadata, simulation parameter seeds and augmented samples with their parent scenario/topology in one split. Any preprocessing that estimates statistics from test data is leakage.

## 5. Required metadata for every dataset row/package

- Dataset and artifact ID, canonical source URL, license/terms, retrieval date and raw byte digest.
- Network topology and exact EPANET INP/source version digest.
- Simulator/version, hydraulic parameter profile, demand trace, event/seed lineage and simulation time basis.
- Sensor type, location, calibration and clock status, sampling rate, measurement unit, missingness and quality flags.
- Incident ID, type, onset/awareness/isolation/repair time, location certainty and label source; unknown labels remain unknown.
- Split partition with group key and leakage-prevention rationale.
- Evidence class: SYNTHETIC, LABORATORY, HISTORICAL_BLIND, UTILITY_REPORTED_AGGREGATE, FIELD_OBSERVED, or PROSPECTIVE_INTERVENTION.
- Claim ceiling and exclusions.

## 6. Metrics must follow task and evidence class

- Detection: event recall/precision, PR-AUC, false alarms per DMA-day, detection delay, missed duration; not only sample-wise accuracy.
- Localization: network-path distance median/P90, Top-1/Top-3 within declared radius, segment hit rate and search area.
- Multi-modal sensing: marginal contribution and missing-modality robustness per modality.
- Transfer: worst-group metrics, calibration, risk-coverage/abstention, OOD detection and false alarms in healthy regimes.
- Operations: dispatch precision, repeat truck rolls, crew-hours, time to isolation/repair/restoration, cost per independently verified m³ recovered.
- Service: connection-minutes affected, maximum interruption, minimum allocation, pressure/flow and SANS 241 quality, with denominators and missing coverage.

No single leaderboard score may collapse physical validity, detection, localization, human workflow and service equity.

## 7. Sources

- BattLeDIM 2020 official competition page: https://battledim.ucy.ac.cy/
- LeakDB dataset card and QC notes: https://huggingface.co/datasets/KIOSCoE/LeakDB
- LeakDB original research repository: https://github.com/KIOS-Research/LeakDB
- 2026 Net3 benchmark: https://www.sciencedirect.com/science/article/pii/S2214714426006720
- DiTEC-WDN data descriptor: https://www.nature.com/articles/s41597-025-06026-0
- Laboratory sensor benchmark: https://www.sciencedirect.com/science/article/pii/S2352340923002676
- 2026 90-study benchmarking review: https://www.mdpi.com/2073-4441/18/18/2267
- 2026 86-study operational readiness review: https://iwaponline.com/jh/article/28/9/1143/113064/AI-based-leak-detection-in-water-distribution
- CivBench programme: https://github.com/Luminous-Dynamics/symtropy/issues/3319
- LISE composition: https://github.com/Luminous-Dynamics/mycelix/issues/6113
