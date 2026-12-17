# Photonic Mycelium: benchmark and industry comparison

Status: benchmark protocol; targets are proposals, not measured results.
Date: 2026-12-16

## Competitive landscape

| Work | Demonstrated scope | Implication for Photonic Mycelium |
|---|---|---|
| Event Ellipsometer, CVPR 2025 | Experimental event-based Mueller video at 30 fps; rotating QWPs; per-pixel threshold calibration; QWP-offset and refractory calibration; per-pixel fitting plus spatial/temporal propagation | This is the direct reproduction baseline. Those calibration capabilities and event-based Mueller imaging are prior art. Compete on explicit sensor/transport missingness, observability, calibrated abstention and adaptive acquisition. |
| Receding-Horizon Maximum-Likelihood Estimation of Neural-ODE Dynamics and Thresholds from Event Cameras, arXiv 2603.05011 (2026) | History-dependent marked point-process likelihood with compensator/no-event term and joint unknown-threshold estimation | Generic point-process/no-event modeling is prior art. Differentiate through polarimetric physics, sensor front-end semantics, transport integrity and qualified physical inference. |
| Event-camera calibration study, Remote Sensing 18(18), 3201 (2026) | Measured contrast thresholds, refractory periods and low-pass response on an EVK4 | Use measured sensor-response profiles. Do not assume a static ideal threshold or transport continuity proves sensor-side completeness. |
| MMPD-Bench, ICML 2026 | 21,412 observations in the paper; 16 model variants and four specialized test sets, including physical-consistency, robustness and efficiency evaluations | External static polarimetric decomposition reference, not an event-stream benchmark. Treat Lu–Chipman reference decompositions as solver targets, not independent ground truth for biological parameters. Check the released dataset configuration and its CC BY-NC 4.0 license. |
| Photonic Extreme Learning Machines using Event-Based Detection, Optics Letters 2026 | Experimental event-camera readout for optical random features using first-event time, binary activation and event count; reports sensitivity to optical intensity drift | Relevant adjacent event-readout baseline, not a direct Mueller-imaging competitor. Compare task-conditioned event coding and drift-calibrated inference. |
| Programmable Three-dimensional Photonic Neural Network Chip, Nature Communications 2026 | Reports 6,554 TOPS as an idealized/detector-limited throughput figure, plus 93% MNIST accuracy and 94% optical pattern-generation fidelity; prototype throughput is constrained by laboratory SLM/camera interfaces | Do not compare its theoretical optical throughput to complete-system measured TOPS. Compare matched tasks, precision, interfaces, data movement, energy and latency. |
| Optical metasurfaces for general vision processing on the edge, Nature 2026 | Hybrid optical front end with a digital backend for multiple vision tasks | Supports optical-electronic co-design. Do not impose all-optical execution where hybrid processing is more efficient or verifiable. |
| Memory in integrated photonic neural networks: from physical mechanisms to neuromorphic architectures, 2026 review | Separates physical retention, computational role, temporal behavior and holding conditions across photonic memory mechanisms | E87 should benchmark memory as a measured physical process, not only nominal capacity or optical throughput. |

## Direct reproduction requirements

The Event Ellipsometer public implementation is at https://github.com/elerac/EventEllipsometer; its project and data page is https://elerac.github.io/projects/eventellipsometer/ and raw recordings are linked from Zenodo record 15163547.

Before comparing a new estimator:
1. Pin the upstream commit, Python/dependency environment, calibration files and raw recording hashes.
2. Reproduce the published reconstruction pipeline and its reported output on the public example recording.
3. Preserve the released per-pixel ON/OFF threshold maps, QWP calibration and refractory calibration; do not replace them with invented constants.
4. Record the machine, CPU, thread settings, event count, frame count, run time, memory and all reconstruction parameters.
5. Reproduce the paper's reported 500 × 500, 30-frame software example where data and environment permit: approximately 153 million events/s and 62 s per-pixel estimation plus 68 s propagation/refinement on the reported AMD Ryzen 7 7800X3D.
6. Distinguish baseline reproduction from the new contribution. Add independently implemented sensor/transport fault injection only after the published pipeline reproduces.

The released host-side event arrays do not, by themselves, provide an independent sensor-generation and transport-delivery sequence ledger. Use them to reproduce reconstruction, not to claim that all source-side event losses are detectable.

## Benchmark roles and mandatory comparators

Every paper-quality experiment should include the comparators appropriate to its task:

1. Frame-only Mueller polarimetry at matched scene, photon dose and task quality.
2. Published Event Ellipsometer estimator, reproduced from its public implementation.
3. E79 ideal threshold-pair estimator under its explicit ideal event assumptions.
4. History-dependent marked point-process event estimator, with parameters and assumptions declared.
5. Proposed polarimetric sensor-plus-transport likelihood (E80/E84).
6. Hybrid event plus periodic frame/keyframe estimator.
7. Classical constrained optimization and Mueller physical projection.
8. MMPD-Bench representative decomposition baselines where the task and dataset align.
9. Digital task-specific baseline for downstream classification or inference.
10. Event-based photonic random-feature readout baseline for ELM-style tasks, not for Mueller reconstruction.

## E84–E87 benchmark extensions

| Experiment | Core comparison | Primary outcome |
|---|---|---|
| E84 joint likelihood | Ideal threshold; Event Ellipsometer; marked point process; sensor-only; sensor-plus-transport | Worst-decile reconstruction error and false-confident-output rate under separate sensor faults and transport faults |
| E85 observability | Full-rank vs rank-deficient modulation; data-only vs prior-regularized inference; full estimate vs partial estimate | Observable-subspace accuracy, false-certainty rate, selective risk and calibrated coverage |
| E86 dual control | Fixed modulation; Fisher design; information gain; robust task-loss policy; event+keyframe; frame-only | Photons, complete-system energy and time to reach matched task quality and risk |
| E87 information/memory | Known codebooks through measured channel; alternative memory mechanisms; fixed vs learned vs uncertainty-aware decoder | Recoverable mutual information, retention/retrieval fidelity, refresh cost and false-recall probability |

## Non-compensatory scorecard

Never average these into one score. Report separately:

- Numerical fidelity: normalized Mueller error, elementwise error and derived optical parameter error.
- Physical validity: pre-projection invalidity rate, post-projection validity and projection displacement.
- Calibration: ON/OFF threshold error, drift, calibration sample count, calibration age and transfer across devices.
- Observation integrity: source-side completeness availability, sequence gaps, event/packet loss, burst loss, duplication, reordering, restart and clock uncertainty.
- Robustness: saturation, background activity, timestamp jitter, scene dynamics, illumination drift and domain shift.
- Observability: singular-value spectrum, unresolved parameter directions, profile-likelihood/posterior ambiguity and prior contribution.
- Statistical reliability: predictive likelihood, confidence intervals, independent seeds, uncertainty coverage, sharpness, abstention, selective risk and false-confident output.
- Change detection: false alarms per pixel-minute, delay, precision/recall and segmentation-conditioned reconstruction error.
- Temporal: acquisition time and reconstruction latency p50/p95/p99.
- Data: events/pixel/s, event bytes, keyframe bytes, metadata and retransmissions.
- Photons: incident/detected photon budget and dose.
- Energy: source/laser, modulators/motors, detector, event interface/ADC, FPGA/CPU/GPU, memory, cooling, calibration and host.
- Manufacturability: calibration transfer across devices, run-to-run variation, temperature, aging and maintenance burden.
- Memory: retention vs time, read/write/refresh/erase energy, effective state capacity, cross-talk, endurance and read disturbance.

## Proposed go/no-go targets

| Gate | Proposed target | Qualification condition |
|---|---:|---|
| Mueller error | At most 5% worse than frame reference | Same scene, photon budget and task; external holdout |
| Data reduction | >=2x | Count all event packets, keyframes, headers, retries and metadata |
| Coverage | 93–97% for nominal 95% intervals | Independent calibration and test distributions |
| Packet loss | Zero silent predecessor bridging | Separate sensor-side suppression and random/burst/reorder/restart transport fault injection |
| Physical validity | 100% of accepted estimates pass declared physical test | Also report pre-projection invalidity and projection size |
| Observability | No false certainty on declared rank-deficient controls | Held-out physical states and prior ablation |
| Dynamic scene | Blind change detection with bounded false alarms | Split by scene, device and modulation, not random pixels |
| Active acquisition | Lower photons and complete-system energy at matched task risk | Fixed and adaptive policies with all actuator/source/detector costs included |
| Memory | Report recoverable information and full-cycle energy | Independently generated codebooks and measured physical retention |
| Energy-delay | >=2x improvement | Measured wall-plug complete system at matched quality |
| Reproducibility | Independent rerun and signed receipts | Fixed code/data/firmware/calibration identity |

Targets are deliberately stringent and may prove infeasible. Failure is informative; do not relax gates after observing test results. Synthetic success cannot satisfy hardware qualification.

## Claims discipline

- A simulated result is not a physical result.
- A synthetic dataset is not an external benchmark.
- A projected energy estimate is not measured energy.
- A high optical-core or detector-limited theoretical throughput is not complete-system throughput.
- Physical projection can make an estimate valid but cannot restore information lost to poor observability.
- A supplied change point is not blind change detection.
- A generic point-process compensator or no-event likelihood is not a novelty claim by itself.
- A calibrated threshold map or refractory measurement already present in Event Ellipsometer is not a new capability.
- A host packet counter cannot prove analog sensor event-generation completeness.
- A learned prior's reconstruction of lost information is not physical information preservation.

## Reproduction reference lock and source-code rights

The Event Ellipsometer default-branch HEAD inspected on 2026-12-16 was `0bcdcb741c29d79d79c1f0d8a41cb82c31ac1133`:
https://github.com/elerac/EventEllipsometer/commit/0bcdcb741c29d79d79c1f0d8a41cb82c31ac1133

Record this exact revision in the run manifest and re-check the upstream head before every reproduction. The inspected recursive upstream tree contained no repository-root LICENSE, COPYING or NOTICE file. Do not copy or redistribute upstream source code into Mycelix without establishing the applicable license or obtaining permission. Reproduce the published algorithm independently where appropriate, preserve attribution, and keep source-code permissions separate from the Zenodo dataset license and terms.

## Executable observation-contract coverage

The dependency-free Rust crate at `mycelix-workspace/crates/photonic-observation/` now includes 75 passing focused tests. Coverage includes:

- Valid complete empty intervals versus refractory, saturated, masked/unpowered, reconfiguring and unknown sensor states.
- Unknown/stale calibration, empty calibration identity and uncertain clocks.
- Packet gaps, unknown transport, discontinuous packet sequence and insufficient source watermark.
- Source-versus-per-pixel sequence semantics, including interleaved events from other pixels, per-pixel gaps, missing pixel counters, pixel mismatch, timestamp regression and epoch changes.
- Asymmetric ideal ON/OFF threshold boundaries and timestamp quantization/overflow.
- Overlapping versus definitely ordered timestamp intervals; ideal virtual eventization with an explicit absolute anchor and bounded event-time intervals.

This is contract-level test coverage, not a benchmark result. The full 75-test suite passed formatting and offline Rust tests on current PR head `5424a95afe0321ac2f3e2b74bea31e26cf47eaa0`: https://github.com/Luminous-Dynamics/mycelix/actions/runs/49768693959. No likelihood accuracy, physical reconstruction, throughput, photon efficiency or hardware energy claim follows from these tests.

## Internal Luminous Dynamics workstreams

| Workstream | Existing scope | How Photonic Mycelium should relate |
|---|---|---|
| Symthaea PEK, draft PR #14434 | Event-Mueller RFC; synthetic E80–E86 experiments; E87 modulation-ratio screen; synthetic E88–E92 calibration and Mueller-ensemble results | Reuse as research hypotheses and development targets after obtaining exact source, seeds, splits and result receipts. Mycelix supplies instrument/calibration/event lineage, evidence custody and independent verification rather than duplicating the estimator. |
| Symthaea QARCH-001, issue #8878 / research branch | Quantum photonic architecture families (DV/FBQC, emitter/time-bin, CV/GKP, hybrid, boson sampling, modular quantum networks) and loss-aware architecture/resource models | Adjacent but distinct quantum-computing research. Do not mix quantum logical-loss thresholds or source-success models with classical event-camera/Mueller observability benchmarks. |

PEK's reported numbers are synthetic and the associated Symthaea PR remains a draft. E87's 5:1 modulation ratio is a candidate physical sweep point, not a universal optimum. E91's stale-versus-fresh calibration contrast supports instrument/profile-bound calibration custody, but is not evidence of real device transfer performance. The detailed mapping and evidence limitations are in [SYMTHAEA-PEK-INTEGRATION.md](SYMTHAEA-PEK-INTEGRATION.md).

## Measurement-plan compiler benchmarks

The proposed PMPC-001 design must be evaluated against fixed published-style modulation, development-optimized fixed schedules, Fisher-information design, greedy expected-information-gain, robust task-loss-driven acquisition, frame-only and event-plus-keyframe alternatives. Compare only at matched physical task quality and false-confident-output risk.

Keep the cost vector separate: photons, wall-plug joules, acquisition time, reconstruction latency, data bytes, calibration burden and residual risk. Test stability under calibration/model uncertainty and deliberately unobservable parameter directions. A compiler-produced plan is not evidence that the physical instrument executed it; compare planned versus actual telemetry and independently verified receipts.

The compiler is a specification only; no optimizer or hardware controller is claimed as implemented.

## 2026 measurement-science updates and E93

The competitive baseline has changed since the initial matrix was written:

| Work | New verified evidence | Consequence for our programme |
|---|---|---|
| MMPD-Bench, ICML 2026 | 21,412 high-resolution physical Mueller observations; 16 model variants; four specialized test sets; six decomposed modalities; fidelity, physical consistency, robustness and efficiency protocol. Its public summary reports UNO-b at 27.3 dB PSNR for fast-axis orientation, FF-b at 99.8% SSIM for depolarization, and FNO-b 1.55 1-D Wasserstein distance for orientation. | This is a major external benchmark for Mueller-to-decomposition, not merely a small static reference. It is not an event acquisition, temporal reconstruction or sensor-calibration benchmark. Compare our decomposition stage to it only on aligned inputs/outputs. |
| EVK4 metrology, Remote Sensing 18(18), 3201 (17 Sep 2026) | Measured EVK4 ON thresholds 5–190%, OFF thresholds 5–65%, refractory periods 12–480 μs and low-pass corner frequencies 1–11 kHz across the reported bias range. | Ideal-threshold-only simulation is inadequate for hardware claims. Bind measured temporal response and profile identity to the run. These ranges are device/study-specific, not generic constants. |
| Event-based sensing for turbulent-flow measurement (25 Aug 2026) | Proposes virtual eventization and matched-average-rate comparison; calls for state-estimation error, effective latency, threshold-drift robustness, energy per useful update and closed-loop performance. | Run E93 first on high-rate recorded data, then distinguish the resulting algorithmic evidence from hardware latency/energy. |
| Event-based velocimetry development perspective (10 Dec 2026) | Derives an activity-dependent throughput envelope. For one illustrative 1280×720, 40 Mevents/s, 100 μs pixel-latency case, event-camera throughput advantage begins around α ≤ 0.06; full-sensor operation near the pixel-latency ceiling needs roughly α ≤ 0.004. The authors explicitly do not claim accuracy/resolution from that throughput analysis. | E93 must map the crossover as a task/device/activity surface; do not hard-code the paper's α values as universal admission thresholds. |
| Photonic extreme learning machines with event-based detection, Optics Letters 51(21), 5970–5973 (published 19 Oct 2026) | Experimental event-camera photonic readout using first-event time, binary activation and event count; reports 93±3% on nonlinear two-spiral classification and sensitivity to systematic representation drift. | Add as an adjacent optical-computing baseline for feature-readout tasks, not as a Mueller-imaging competitor. Test representation drift and calibration freshness. |

### MMPD-Bench use and rights boundary

MMPD-Bench maps Mueller-matrix tensors to six Lu–Chipman decomposition reference modalities. It benchmarks 16 state-space, transformer, diffusion and neural-operator variants, including physical-consistency and Gaussian-noise robustness evaluations. Its data are valuable for the decomposition subproblem, but the reference targets are solver-derived modalities, not independent ground truth for every biological property or event-camera acquisition claim.

The currently published Hugging Face dataset card identifies the dataset license as **CC BY-NC 4.0** and lists healthy-bone-cell train/validation/test data plus external waveplate and multi-wavelength configurations. Treat this as non-commercial data: do not mirror it into the Mycelix repository, train a commercial model on it or incorporate it into a product workflow without obtaining compatible written rights. Keep the paper/code license, dataset license and any raw-capture terms separate.


### E93 executable status

A first scalar rate-matched oracle now exists in the Rust crate. It virtual-
eventizes a high-rate log-intensity trace, chooses frame indices approximately
uniformly in source time (including irregular timestamps) with the same number
of updates (anchor plus events), reconstructs both with zero-order hold, and
reports RMSE, update rates and encoded bytes from explicit record-size
assumptions. It is suitable for checking the comparison protocol and synthetic
development only. It does not model pixel coordinates, batching, headers/retries,
measured camera latency, calibrated sensor dynamics, photon budget or wall-plug
energy. Its five rate-match tests passed in the 75-test focused run; no physical
crossover result is claimed.

### E93 promotion test

See [E93](E93-rate-matched-event-frame-crossover.md). Its central endpoint is not an event-count reduction alone. It is task quality and false-confident risk at three separately reported budgets: matched update count, matched transmitted bytes, and matched physical budget (photons, acquisition time and wall-plug energy). It must include regimes where event sensing loses, and show whether a local hybrid policy safely selects event, frame/keyframe or abstention.


### Calibration identity and freshness gate

A calibration receipt is not transferable by calibration ID alone. The Mycelix
contract now checks exact instrument, firmware, optical-channel and environment
profile identity and temporal validity over the entire acquisition interval, and checks exact
SHA-256 references for both the canonical calibration manifest and raw
independent-standard capture. Benchmark stress tests must vary all identity,
digest and validity dimensions independently and jointly.
Any profile mismatch or acquisition extending beyond calibration validity must
be rejected or trigger a fresh independent-standard acquisition; it must not
be absorbed as a small penalty in a scalar objective.

The check does not authenticate the calibration evidence or prove physical
stability. The receipt must be independently verified and tied to raw standard
captures, the measured threshold/temporal-response model, residuals, uncertainty
and device/environment identity.

The Rust contract suite now has 75 tests. The full suite passed focused CI on
2026-12-16: formatting passed and 75 tests passed, 0 failed. Run:
https://github.com/Luminous-Dynamics/mycelix/actions/runs/49768693959

## E94 — sensor-dynamics model adequacy

The ideal threshold-only virtual eventizer is a useful algebraic baseline, not
a sufficient sensor model. E94 adds a one-pole low-pass approximation and two
explicit refractory reference policies (hold/defer versus track/discard).
Benchmark both policies against measured temporal-response and dead-time
captures rather than selecting one by intuition.

Promotion criteria:
- Held-out frequency-response residuals meet a predeclared tolerance across
  modulation amplitudes, frequencies, temperatures and device bias profiles.
- Predicted dead-time suppression and recovery distributions match independently
  recorded repeated-event tests, including bursty activity.
- Per-pixel profile transfer and threshold drift are measured or represented as
  uncertainty; a pooled profile must not hide a tail of dead pixels or large
  refractory intervals.
- Joint low-pass + refractory stress results are reported separately from either
  ablation, with uncertainty and model-adequacy failures retained.
- A single-pole model is rejected for a device if residuals show multi-pole or
  state-dependent behavior outside its frozen operating envelope.

The Rust implementation is an offline one-pole approximation, not a hardware
model. Its seven tests passed in the 75-test focused workflow. No real-device
response fit is claimed.

## Commercial event-camera stack comparison (December 2026)

The industry baseline is more mature than a raw event-stream API. Prophesee's Metavision SDK already exposes C++/Python processing APIs, event file reading/recording, tuning, event-to-tensor preprocessing, computer-vision/CV3D/analytics modules, and calibration tools. Its calibration pipeline performs event-based pattern detection, camera intrinsics estimation/validation, and synchronized multi-camera extrinsics estimation/validation. Metavision Studio also exposes bias tuning, ROI/masks, event-signal processing, triggers and recording/export. We should **integrate and qualify these capabilities**, not recreate general-purpose camera viewers, geometric checkerboard calibration or ordinary tracking primitives.

| Industry capability | Current commercial baseline | Photonic Mycelium / Luminous differentiation target |
|---|---|---|
| Event sensor hardware | Prophesee/Sony IMX636 class: 1280×720, 4.86 μm pixels, high-speed event output; vendor specs quote sub-100 μs ROI latency at 1 klux and peak event throughput around 1 Geps (sensor/vendor condition dependent). | Treat event rate, pixel latency, bias, ROI, dynamic range and sensor power as device-specific measured profile fields. Never transfer peak throughput into a sustainable application guarantee. |
| General event processing | Metavision Core/CV/CV3D/Analytics modules: transforms, event-frame generation, event filters, tracking, 3D localization, patterns and measurement utilities. | Consume vendor outputs as inputs; focus on physical inference, uncertainty and measurement admission rather than generic event vision. |
| Camera geometric calibration | Vendor pipeline: event-based pattern detection; intrinsics estimation and validation; synchronized multi-camera extrinsics estimation and validation. | Add instrument-bound receipts and calibration-profile digests, while distinguishing geometric calibration from photometric/polarimetric calibration, source stability, ON/OFF threshold maps and temporal transfer. |
| Sensor bias/temporal calibration | Metavision exposes bias tuning and event-rate tools; the 2026 EVK4 study experimentally maps ON/OFF thresholds, refractory periods and low-pass corner frequency. | Preserve raw standard capture, per-pixel distributions, time response, uncertainty, temperature/bias profile and held-out residuals. Compare model policies with measured event traces. |
| Event/frame combination | SDK supports event-to-frame generation and event tensor preprocessing; this is not itself an inference-optimal acquisition policy. | PMPC chooses event/frame/keyframe/hybrid measurement plans from task observability, activity, uncertainty and a non-compensatory physical cost vector. |
| Polarimetric event inference | Event Ellipsometer (CVPR 2025) demonstrates event-based Mueller-matrix video using rotating QWPs and an event camera. | Compete on calibration transfer, time-varying ON/OFF response, event-loss custody, physicality, observability and risk/coverage—not by claiming the generic event-Mueller concept is new. |
| Reproducibility and claim qualification | Vendor SDKs support calibration and recording, but physical calibration and application claims still depend on capture-specific data and analysis. | Mycelix binds device/firmware/bias/optics, raw standard/data digests, event/transport lineage, uncertainty and independent verifier receipts. A digest proves identity of bytes, not truth of the physical claim. |

Vendor SDK references:
- [Metavision SDK modules](https://docs.prophesee.ai/stable/modules.html)
- [Metavision calibration samples](https://docs.prophesee.ai/stable/samples/modules/calibration/index.html)
- [Metavision calibration pipeline](https://docs.prophesee.ai/stable/samples/modules/calibration/calibration_pipeline.html)
- [IMX636 sensor specification](https://docs.prophesee.ai/stable/hw/sensors/imx636.html)
- [Metavision Studio functions](https://docs.prophesee.ai/stable/metavision_studio/index.html)

### Vendor integration rule

For any hardware trial, capture the actual SDK version, camera plugin, firmware, bias snapshot, ROI and event-processing settings. Preserve the raw device recording before transforms. For every processed stream, record the exact filter/algorithm chain and configuration digest. Vendor intrinsics/extrinsics output may qualify geometry but must not be silently treated as proof of per-pixel contrast thresholds, refractory response, low-pass dynamics, modulator timing, Mueller physicality or absolute intensity scale.

The strongest path is a compatibility layer that ingests vendor raw events and calibration outputs, wraps them in Mycelix evidence receipts, and evaluates independent Symtropy sensor/optical models. The initial Rust contracts are the first evidence boundary, not a replacement for the Metavision SDK.

## E95 — per-pixel calibration adequacy

E95 prevents pooled calibration statistics from hiding weak pixels or polarity-
specific failure. Each requested ROI must have exactly one held-out quality
record per pixel. ON and OFF sample counts, maximum normalized residual and
empirical interval coverage are each checked separately. Missing, duplicated or
unexpected pixels reject the request. A single failed pixel/polarity rejects
the full ROI under this policy; the caller may propose a smaller explicitly
re-scoped ROI as a new measurement request, not silently omit failures.

The Rust contract implements the acceptance predicate, while the raw standard
capture, residual and coverage computation remain in the measurement pipeline
and must be independently verified. The ten E95 tests passed in the 75-test
focused package run: https://github.com/Luminous-Dynamics/mycelix/actions/runs/49768693959.
