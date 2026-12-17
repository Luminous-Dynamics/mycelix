# E93 — Rate-matched event/frame crossover for polarimetric sensing

**Status:** new benchmark protocol; not yet executed on raw recordings or physical hardware.  
**Date:** 2026-12-16.  
**Scope:** classical polarimetric sensing, event cameras and hybrid event/frame acquisition.  
**Related:** Event Ellipsometer (CVPR 2025), Active Hyperspectral Imaging Using an Event Camera (CVPR 2025), MMPD-Bench (ICML 2026), PMPC-001 and the December 2026 measurement-science perspectives on event sensing.

## 1. Why this experiment is necessary

Event cameras do not automatically outperform frame cameras. Their output rate follows scene activity; refractory time, pixel latency, low-pass filtering, arbitration and bus throughput impose activity-dependent limits. A low event count is not proof that useful information was retained, and a high event rate is not evidence of high useful information.

A December 10, 2026 event-based velocimetry perspective makes the throughput crossover explicit. For one illustrative system using 1280×720 pixels, a sustained event budget of 4×10^7 events/s and a 100 μs pixel-latency ceiling, the paper estimates a throughput advantage over frame streaming for scene activity α ≲ 0.06, with full-sensor operation near the pixel-latency ceiling requiring α ≲ 4×10^-3. The authors explicitly state that this is a throughput argument, not an accuracy or spatial-resolution result, and that α is a property of the experiment, not the camera. These values are motivation for a crossover experiment, not parameters to copy as universal camera constants.

The August 2026 event-sensing measurement-science perspective proposes virtual eventization of high-rate conventional captures as the first step: compare reduced-state estimation error at matched average event rate, effective latency, robustness to threshold drift/noise, energy per useful state update and closed-loop performance. We adopt that benchmark discipline for polarimetric inference.

## 2. Falsifiable hypotheses

- **H1 — sparse/intermittent regime:** event acquisition can preserve or improve task-relevant polarimetric state estimation at a matched communication budget when informative changes are sparse and temporally localized.
- **H2 — dense/broadband regime:** event acquisition loses its advantage when the scene produces sustained high activity; refractory suppression, low-pass response, timestamp/arbitration latency and bus drops create missing or distorted observations.
- **H3 — crossover policy:** a calibrated local activity/observability monitor can select among event-only, frame/keyframe and hybrid acquisition more reliably than a fixed global modality choice.
- **H4 — model calibration matters:** a policy based on a measured sensor profile (threshold maps, refractory period, temporal transfer and transport limit) beats the same policy under an ideal-threshold-only model on held-out devices or bias settings.
- **H5 — abstention is a real outcome:** when the selected acquisition mode cannot meet the declared information/uncertainty envelope, the system should request an anchor/keyframe/recalibration or abstain rather than return a falsely precise estimate.

A result that shows no event advantage at matched task quality and actual system cost is a valid negative result. It should narrow the operating envelope rather than trigger post-hoc threshold relaxation.

## 3. Measurement boundary

The experiment must distinguish three separate comparisons:

1. **Matched update count:** compare the same number of state updates or measurement opportunities per second.
2. **Matched communication budget:** compare total transmitted bytes, including event coordinates, timestamps, polarity, packet headers, keyframes, frame metadata, retries and retransmissions.
3. **Matched physical budget:** compare incident/detected photon dose, acquisition time and complete-system wall-plug energy, including source/laser, modulators/motors, sensor, readout/interface, host/accelerator, storage, cooling and calibration.

Passing the first comparison does not imply passing the second or third. A frame can carry more intensity information per update; an event can have lower update latency in sparse regimes. Report both strengths.

## 4. Data and split protocol

### Phase A — virtual eventization

Start from high-rate synchronized polarimetric measurements or raw frame sequences with the modulation/encoder state recorded. Virtual eventization tests the information value of an event representation without a physical event sensor.

- Freeze raw capture digests, specimen/scene IDs, illumination conditions, modulation schedule, analyzer state, exposure, acquisition clock and any reference measurements.
- Construct a high-rate ground-truth/reference time series from the source capture and independent metrology where available.
- Apply candidate ON/OFF event thresholds and measured temporal-response/refractory profiles offline.
- Keep the eventization algorithm blind to target labels and held-out specimen identity.
- Compare to uniform subsampling and frame/keyframe schedules at both matched update count and matched bytes.
- Do not claim measured sensor latency, physical energy or source-side hardware drop behavior from virtual eventization.

### Phase B — measured sensor profiles

Use a physically characterized event-camera response profile. A September 2026 Prophesee EVK4 calibration study reports an experimentally measured profile with ON threshold variation of 5–190%, OFF threshold variation of 5–65%, refractory periods of 12–480 μs and low-pass corner frequencies of 1–11 kHz under the studied hardware/bias range. These are EVK4-specific observed ranges, not universal defaults.

For every candidate instrument record:
- Device/model/serial, sensor revision and firmware.
- Bias settings and ROI/masking configuration.
- Per-pixel or declared low-rank ON/OFF threshold response, with uncertainty.
- Refractory/dead-time profile.
- Low-pass/temporal transfer function and frequency response.
- Timestamp quantum, clock drift/jitter and synchronization evidence.
- Pixel-level activity, arbitration/transport event rate, bus occupancy and actual drop counters.
- Saturation, hot/dead pixels, background activity and illumination flicker.

The 2025 JRC parametric event-camera campaign is an additional reference for sensor/bias sweeps: it reports distinct EVK4 and DAVIS346 settings, raw streams and calibration data, and notes noticeable event drop rates for some high-speed configurations. The benchmark should include sensor-drop controls rather than assuming events are lossless after threshold crossing.

### Phase C — physical polarimetric capture

Use the same specimen/scene, illumination, optical path, modulator/retarder sequence and reference standard across event, frame and hybrid acquisition. Include:
- Stationary and slowly varying optical states.
- Sparse abrupt transitions.
- Intermittent/bursty changes with varied duty cycles.
- Smooth broadband motion/illumination modulation.
- Multiple transitions and unknown change points.
- Mixed pixels, edges, occlusions and motion.
- High event-activity and transport-saturation stress.
- Calibration drift, instrument restart, timebase perturbation and profile transfer.

Split by specimen/scene, acquisition session, physical device, calibration profile and modulation schedule. Never randomly split image patches or pixels from the same acquisition into train and test. Hold out at least one device/profile and one physical specimen/scene for transfer evaluation.

## 5. Required methods

1. Frame-only Mueller acquisition and the strongest available classical reconstruction baseline.
2. Published Event Ellipsometer pipeline, independently reproduced on its public example before extension.
3. Ideal event-threshold estimator with explicit ideal-model assumptions.
4. Sensor-calibrated event estimator with separate ON/OFF thresholds, refractory and temporal filtering.
5. Sensor-plus-transport-aware event estimator with explicit packet/source completeness handling.
6. Hybrid event plus periodic keyframe/absolute-scale anchor estimator.
7. Fixed-rate frame subsampling at matched bytes.
8. Fixed-rate frame subsampling at matched update count.
9. Fisher-information or other declared model-based fixed measurement schedule.
10. PMPC-001 adaptive event/frame/keyframe policy.
11. MMPD-Bench decomposition models where the input/output task is genuinely aligned. MMPD-Bench maps Mueller tensors to six Lu–Chipman decomposition modalities; it is a substantial external static decomposition benchmark, not an event acquisition benchmark or an independent ground-truth oracle for all biological parameters.
12. For downstream optical-feature classification tasks only, the 2026 event-based photonic extreme-learning-machine readout is an adjacent baseline; it is not a Mueller-reconstruction competitor.

## 6. Primary metrics

Do not collapse these into one score.

| Axis | Measurement |
|---|---|
| Task quality | Mueller error, normalized error, six decomposition-modality errors where relevant, downstream task loss |
| Statistical reliability | Prediction interval coverage, calibration error, selective risk, risk–coverage curve, false-confident-output rate |
| Observability | Requested-subspace singular-value spectrum, parameter ambiguity, partial-identification width, prior contribution |
| Event integrity | True/missed/spurious events, event burst tails, source sequence gaps, transport loss/reorder/duplication, per-pixel refractory suppression |
| Activity regime | α per pixel/pseudo-frame, event-rate p50/p95/p99, peak burst rate, active-pixel fraction |
| Temporal | Detection delay, update latency and reconstruction latency p50/p95/p99, worst-case delay |
| Communication | Bytes/s including all headers, timestamps, event coordinates, frame/keyframe payloads, retries and metadata |
| Photons | Incident/detected photon budget and specimen dose |
| Energy | Complete-system wall-plug joules and joules per accepted, independently verified state update |
| Calibration | Threshold drift, per-pixel spread, profile age, calibration exposure and transfer error |
| Stability | Performance under device, temperature, illumination, firmware, scene and modulation shifts |
| Physical validity | Mueller physicality violations before/after projection and projection displacement |

## 7. Crossover map and target claims

Report a task-specific crossover surface rather than one universal threshold:

`mode* = f(activity, intermittency, observability, threshold profile, refractory, bandwidth, task loss, photon budget, latency budget)`

At minimum sweep:
- Activity α, including sparse, intermediate and dense/broadband regimes.
- ON/OFF threshold mismatch and threshold drift.
- Refractory period and temporal low-pass response.
- Modulation ratio and initial phase.
- Keyframe cadence / anchor quality.
- Packet drop, burst loss, reordering, duplicate delivery and sensor restart.
- Spatial resolution/ROI and active-pixel fraction.
- Calibration-profile mismatch and clock uncertainty.

Proposed promotion gates:
- At matched bytes and matched task risk, demonstrate a repeatable useful advantage in at least one predeclared sparse/intermittent regime.
- At matched task quality, report the event/frame/hybrid crossover and include regimes where event acquisition is worse.
- The hybrid selector must not underperform the best fixed modality outside its declared uncertainty envelope; when it cannot decide safely, it must abstain.
- No accepted predecessor may silently bridge a source or transport gap.
- No unmeasured power domain may be treated as zero.
- Hardware energy and latency superiority require physical wall-plug and end-to-end measurements, not event-byte proxies.
- Report results by device/profile and held-out scene, not only pooled averages.

Do not set α=0.06 or α=0.004 as PMPC admission constants. Those values belong to the cited velocimetry paper's illustrative hardware/throughput assumptions and should only motivate a sweep.

## 8. Relationship to current SOTA

- **Event Ellipsometer (CVPR 2025):** direct dynamic event-Mueller reference; reported 30 fps on its apparatus and known-Mueller samples. Its event model, per-pixel thresholds, calibration and spatiotemporal processing are prior art.
- **Active Hyperspectral Imaging Using an Event Camera (CVPR 2025):** event-pair null constraints, explicit scale augmentation with constant illumination, nonnegativity and temporal/spectral regularization are prior art. Do not claim generic event-null equations or absolute-scale anchoring as novel.
- **MMPD-Bench (ICML 2026):** strong external static Mueller-to-decomposition benchmark with 21,412 physical observations, 16 model variants and multi-faceted fidelity/physicality/robustness/efficiency evaluation. Use only where task alignment and data-use rights permit.
- **Event-camera measurement science (August/December 2026):** virtual eventization, rate-matched comparisons, task-relevant information, activity-dependent throughput and hybrid sensor roles motivate the core E93 protocol.
- **EVK4 measured calibration (September 2026):** motivates explicit threshold, dead-time and temporal-filter profiles, not ideal-threshold-only evaluation.
- **Event-based photonic extreme learning machines (October 2026):** shows event-camera readout can provide first-event-time, binary and event-count features for optical computing, but reports drift sensitivity and does not solve Mueller reconstruction.

The differentiating opportunity is not "events are faster" or "our neural network is more accurate." It is a reproducible measurement-policy and evidence system that identifies when each sensing mode is scientifically admissible and economically useful.

## 9. Rights and data governance

The MMPD-Bench Hugging Face dataset card lists CC BY-NC 4.0. Treat that as non-commercial data. Do not mirror it into the Mycelix repository, train a commercial model on it, or fold it into a product benchmark without a compatible written license. Its public availability does not remove the non-commercial restriction. Preserve citation and data-use records for any research reproduction.

Event Ellipsometer code/source rights and the licenses for its public recordings remain separate questions; do not infer source-code permission from a dataset record or a paper link.


## Initial executable oracle

A deterministic scalar-trace prototype is now implemented in the Rust
photonic-observation package:

- Virtual-eventizes a high-rate log-intensity trace while retaining the first
  source sample as a trace-domain reference anchor and interval-valued event
  times. The first sample is not an independent absolute irradiance calibration.
- Selects frame samples approximately uniformly in source time, not merely
  uniformly by array index, with the same total number of updates as the event
  stream (anchor plus events). For irregular source timestamps it chooses
  unique nearest available samples while preserving first/last endpoints.
- Reconstructs both traces using zero-order hold and reports log-intensity RMSE.
- Reports update counts, trace event/frame-update rates, a trace-specific event
  activity fraction and encoded byte totals from explicit caller-supplied record
  sizes.


The virtual oracle only sees the supplied source samples. A threshold excursion
that rises above the event threshold and returns below it entirely between two
source samples cannot be recovered from that trace and will be missed. The
sampling density/temporal bandwidth of the source capture must therefore be
qualified for the event rates being studied. The trace-start anchor is the
absolute value in the supplied source data, not independent physical scale
evidence; physical absolute scale still requires a calibrated standard, keyframe
or monitor measurement with its own evidence receipt.

This makes the first E93 algorithmic comparison executable without waiting for
hardware. It is intentionally a scalar ideal oracle: the record sizes are not a
measured camera transport format, and no refractory, low-pass, sensor-noise,
packet, photon, power or energy model is included. Matched update count,
matched encoded bytes and matched physical cost remain three different
comparisons. The prototype only directly implements the first.

The package has 55 authored deterministic tests. The original 38-case interval
and virtual-eventization state passed focused CI:
https://github.com/Luminous-Dynamics/mycelix/actions/runs/49762285274
The five rate-match, ten calibration-profile and two irregular-time selection
tests await the current focused run. No E93 accuracy, crossover, energy or
hardware result is claimed by adding this oracle.

## 10. Current status and next steps

This document is a benchmark protocol plus an initial scalar virtual-comparison oracle, not an experiment result. The interval-aware timestamp/lineage contract, ideal virtual-eventizer and equal-update event/frame comparator are now implemented in Rust. The next implementation sequence is:
1. Version the wire-record layout and count real packet headers, batching, retries and spatial coordinates.
2. Add sensor-profile transfer functions (per-pixel ON/OFF thresholds, first-order low-pass response, refractory and saturation) with explicit evidence class.
3. Add matched-byte frame and event selection, without confusing it with matched update count.
4. Freeze held-out specimen/device/session split and evidence-receipt schema.
5. Reproduce the public Event Ellipsometer baseline and MMPD-Bench's aligned static decomposition task, respecting their separate data/code licenses.
6. Run physical calibration and hardware-in-the-loop acquisition before claiming latency, energy or crossover.

No event/frame crossover threshold, accuracy improvement, energy saving or hardware qualification is claimed yet.
