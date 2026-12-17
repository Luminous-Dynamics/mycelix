# Photonic Mycelium: E80–E83 Research Plan

Status: research proposal and mathematical specification; no hardware result claimed.
Date: 2026-12-16

## E79 handoff audit (must be resolved before a holdout claim)

The available E71 package's STATUS records E79 at an exploratory residual-improvement threshold of 0.35, with 24/24 dynamic detections and 4/24 stationary false detections. It explicitly labels that threshold exploratory and not independently calibrated. A later conversational note proposed freezing 0.50 on a development set, but the corresponding E79 script, split manifest, threshold-selection receipt and held-out results are not present in the inspected E71 package. Therefore, **the 0.50 freeze is not accepted as verified**. Recover the exact E79 source and receipts, or rerun E79 from a clean deterministic source; preserve the 0.35 result as the historical exploratory result. Do not reuse any E79 trials as a new test set.

## Scope and prior-art boundary

This work continues the E65–E79 exploratory Photonic Mycelium programme. The relevant established baselines include:

- Maeda, Moon & Baek, *Event Ellipsometer: Event-based Mueller-Matrix Video Imaging*, CVPR 2025. It already demonstrates event-based Mueller-matrix video at 30 fps and uses a local temporal-derivative approximation for event constraints.
- *Photonic Extreme Learning Machines Using Event-Based Detection*, Optics Letters 2026. Event-camera readouts for photonic random features are prior art.
- MMPD-Bench (ICML 2026) reports 21,412 measured Mueller observations, 16 model baselines and multiple physical-consistency/robustness/efficiency evaluations. It is a relevant benchmark ecosystem, not a result from this project.
- 2026 photonic accelerator reviews emphasize full-system electro-optic I/O, calibration, reconfigurability, footprint, drift and system-level energy rather than optical-core TOPS alone.

Novelty must therefore not be claimed for event-based Mueller imaging, event-based photonic readout, or generic physical-cone projection. Candidate contributions are narrower: event-stream likelihoods that use both event and no-event information; packet-loss-aware event lineage; calibrated uncertainty and abstention; dynamic-scene segmentation; and task-level acquisition policies evaluated against measured baselines.

## E80 — interval-censored event likelihood

### Motivation

A threshold event is not simply a noiseless equality. Real event sensors exhibit threshold mismatch, polarity asymmetry, timestamp quantization, refractory effects, leakage, hot pixels, missed events and finite bandwidth. In addition, intervals with no event carry information: they imply that the log-intensity trajectory did not cross the relevant threshold during that interval.

Represent each pixel's latent log intensity as
\[
z(t;\theta)=\log I(t;\theta),
\]
where \(\theta=\operatorname{vec}(M)\) or a lower-dimensional physical parameterization.

For an event with polarity \(p_k\), reference time \(r_k\), and timestamp interval \([t_k^-,t_k^+]\), model a threshold-crossing likelihood rather than imposing exact equality:
\[
p_k\,[z(t_k;\theta)-z(r_k;\theta)] = C_{p_k}+\epsilon_k.
\]
Here \(C_+\) and \(C_-\) are separately calibrated thresholds and \(\epsilon_k\) includes threshold noise and timestamp uncertainty.

For an observed no-event interval \([a,b]\), include the censored constraint that the latent log-intensity increment did not cross either threshold:
\[
-C_- < z(t;\theta)-z(r;\theta) < C_+
\]
over the interval, with a probabilistic relaxation for noise and unobserved subthreshold excursions.

The objective is a robust negative log-likelihood combining event timestamps, polarity, no-event intervals, packet-loss state, and sensor nuisance parameters. Do not treat a lost host packet as a no-event interval: the sensor's internal reference may have advanced even though the host did not receive the event.

### Required controls

1. Equal-threshold and asymmetric ON/OFF thresholds.
2. Timestamp quantization and jitter.
3. Refractory interval and event bandwidth saturation.
4. Random event loss, burst loss and packet reordering.
5. Hot pixels and background activity.
6. Illumination drift and source flicker.
7. Static and changing Mueller matrices.
8. Missing-data and no-event intervals separately represented.

### Comparators

- Published Event Ellipsometer derivative formulation, reimplemented from its stated forward model.
- E79 exact threshold-pair estimator under its ideal event assumptions.
- Proposed interval-censored likelihood.
- Frame-based Mueller polarimetry with matched acquisition-time and photon budgets.
- Hybrid event + periodic frame/keyframe estimator.

### Metrics

Report normalized Mueller error and parameter-specific errors; physical realizability violation before projection; post-projection distortion; event count and packet bytes; wall-clock reconstruction latency; p50/p95/p99; photon dose; calibration overhead; failure/abstention rate; uncertainty coverage; and full system energy when hardware is available.

No one metric may compensate for a physical-validity failure or a false confident reconstruction.

## E81 — event lineage and loss-aware reconstruction

Maintain separate sensor-side and host-side sequence state. Each event packet should carry a monotonic sequence number or an equivalent loss-detectable transport identity. A gap invalidates any threshold-pair equation whose predecessor is unknown. The estimator must not silently bridge a gap.

Evaluate random loss, burst loss, duplication, reordering, clock drift and restart/reconnection. Required negative controls: deliberately suppress gap indicators; deliberately reuse stale predecessor events; compare against fail-closed abstention.

## E82 — blind change-point detection

Do not provide the change time or ramp width to the estimator. Freeze detector thresholds and candidate complexity on development seeds, then evaluate on held-out seeds and held-out modulation trajectories. Include stationary controls, gradual drift, abrupt material changes, occlusion, moving boundaries and mixed pixels.

Report change-point precision/recall, detection delay, false alarms per pixel-minute, segmentation-conditioned Mueller error, and the cost of abstention. A two-segment fit is not evidence of change detection if the split point or ramp width is supplied.

## E83 — active modulation and acquisition policy

Choose illumination/analyzer modulation and keyframe timing based on predicted Fisher information, event rate, saturation risk, photon budget and calibration uncertainty. Optimize task-level utility, not matrix condition number alone.

Compare:
- fixed published-style modulation;
- fixed high-event-rate modulation;
- information-optimal modulation under a declared model;
- adaptive modulation with safety constraints;
- frame-only and hybrid baselines.

The controller must be fail-closed: if predicted observability is inadequate, event rate exceeds the sensor budget, or calibration is stale, request a keyframe or abstain rather than emit an unqualified Mueller estimate.

## Qualification gates (proposed, not achieved)

- Physical validity: no accepted estimate outside the declared physical Mueller set; report projection correction magnitude.
- Coverage: nominal 95% uncertainty intervals achieve 93–97% empirical coverage on held-out physical regimes.
- Change detection: report false alarms and delay; no universal threshold selected on test data.
- Packet loss: no silent use of an unknown predecessor; all injected loss patterns are detected or bounded.
- Data efficiency: at least 2x fewer transmitted bytes than frame baseline at matched task error, including keyframes and metadata.
- Energy: at least 2x complete-system energy-delay improvement before claiming a hardware advantage; include source, modulators, detectors, ADC/event interface, compute, calibration, memory and host.
- Reproducibility: independent seeds, fixed splits, environment manifest, source hashes and immutable result receipts.

These are research targets. Synthetic success cannot satisfy hardware qualification.

## Architecture placement

- Symthaea: representation discovery, task-conditioned modulation hypotheses and uncertainty-aware planning; cannot self-authorize measurements or certify its own output.
- Symtropy: deterministic optical forward models, Mueller physicality, likelihood evaluation, calibration uncertainty and reproducible numerical evidence.
- Mycelix: provenance, dataset/model/firmware identity, signed acquisition receipts, authorization and independent verification.
- Platform/compiler: execution selection and digital/frame fallback based only on qualified measured profiles.

## Immediate execution order

1. Recover or cleanly rerun E79 and establish a verifiable development/holdout manifest; do not claim the 0.50 threshold freeze until receipts exist.
2. Implement E80 event/no-event likelihood on a small deterministic synthetic oracle before scaling.
3. Add event lineage and packet-loss negative controls (E81).
4. Implement blind change-point detector with held-out stationary controls (E82).
5. Only then evaluate adaptive modulation (E83).
6. Reproduce at least one published dataset or hardware trace before any SOTA claim.


## 2026-12-16 baseline-reproduction findings and E84–E87 expansion

The follow-on specification is [E84–E87-research-expansion.md](E84-E87-research-expansion.md). It is part of this same research workstream and does not claim implementation or hardware validation.

### Direct Event Ellipsometer baseline: calibration already exists

The public [Event Ellipsometer implementation](https://github.com/elerac/EventEllipsometer) and its [CVPR 2025 paper](https://openaccess.thecvf.com/content/CVPR2025/papers/Maeda_Event_Ellipsometer_Event-based_Mueller-Matrix_Video_Imaging_CVPR_2025_paper.pdf) are the primary reproduction target.

Inspection of its public reconstruction and calibration scripts confirms that the baseline already includes:
- Separate calibrated, per-pixel ON and OFF threshold maps.
- QWP offset calibration.
- Refractory-period calibration and use during event-map construction.
- Per-pixel Mueller estimation followed by spatial/temporal propagation and refinement.
- Public example event recordings and a path to the raw Zenodo records.

These features are established baseline capabilities. Photonic Mycelium must not describe generic per-pixel threshold calibration, ON/OFF asymmetry, QWP-offset calibration, refractory calibration or event-based Mueller video as novel.

The paper's reported 500 × 500, 30-frame software example processes an average event rate of approximately 153 million events/s and reports 62 s for per-pixel estimation plus 68 s for propagation/refinement on an AMD Ryzen 7 7800X3D. Reproduce these conditions before using them as a software comparison; they are not hardware-independent throughput claims.

### Point-process novelty boundary

The 2026 work *Receding-Horizon Maximum-Likelihood Estimation of Neural-ODE Dynamics and Thresholds from Event Cameras* already formulates event-camera inference using a history-dependent marked point process, with a compensator/no-event contribution and joint threshold estimation. Therefore, the generic use of a point-process likelihood or no-event information is not a standalone novelty claim.

The narrower proposed contribution is the integration of polarimetric forward physics, measured sensor response and dead-time semantics, explicit source/transport missingness, Mueller physicality, observability qualification and acquisition control in one tested pipeline.

### Important observation-integrity qualification

A host-side packet counter can detect loss after packet generation only when the transport protocol exposes the necessary sequence/watermark information. It does not prove that the sensor's analog front end generated every event expected from the optical signal. Archived event arrays without sensor-side and transport-side integrity telemetry cannot, by themselves, establish complete observation history.

Valid no-event intervals may contribute negative evidence only over intervals for which sensor operation, calibration, reference epoch and observation/transport completeness are established. Refractory/dead-time, saturation, unpowered/masked intervals, transport gaps and unknown sensor histories must not be silently represented as no-event intervals.

### E84–E87 relationship to E80–E83

- E84 formalizes the end-to-end physical/sensor/event/transport likelihood and the observation-state contract.
- E85 adds observability certificates and partial-identification/abstention semantics.
- E86 extends E83 to risk-sensitive, task-loss-driven dual control with measured acquisition costs.
- E87 studies physical information preservation and photonic memory, distinguishing recoverable physical information from information supplied by priors.

The execution priority remains: recover E79 evidence; reproduce Event Ellipsometer; implement a small deterministic event/sensor/transport oracle; qualify lineage and observability; then scale blind change detection and active acquisition. E87 requires a separately identified physical memory platform and does not block the core E80/E84 experiments.
