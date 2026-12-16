# PMPC-001: Photonic Measurement-Plan Compiler

**Status:** architecture proposal; not implemented.  
**Scope:** classical optical measurement and event/frame/hybrid polarimetric sensing.  
**Related work:** Photonic Mycelium E80–E87; Symthaea PEK PR #14434; Mycelix `photonic-observation` contract prototype.  
**Explicit non-scope:** photonic quantum-computing architecture selection (QARCH-001), quantum resource states, logical-code thresholds and quantum loss budgets.

## 1. Problem statement

Today, each optical experiment tends to choose a fixed illumination, polarization, analyzer, modulation and acquisition schedule. That schedule is often optimized for one assumed state and one calibration profile.

Photonic Mycelium's research direction suggests a stronger abstraction: compile a declared physical-inference request into a measurement plan that is safe, observable, calibrated, and economical under explicit uncertainty.

The compiler should answer:

- Which physical quantities can this instrument identify under the current calibration?
- Which polarization/analyzer/modulation sequence will expose the required parameter subspace?
- How should event acquisition, keyframes and frame fallback be scheduled?
- What will the plan cost in photons, time, energy, data movement and calibration?
- Which conditions force recalibration, an additional measurement or abstention?
- What evidence must be captured so an independent verifier can determine what physically happened?

The compiler does not invent capabilities or convert a simulated plan into evidence of physical execution. It consumes qualified device profiles, calibration bundles and deterministic physical models, then monitors actual execution against the plan.

## 2. Core paradigm: compile inference requirements into observations

The target is not a universal optical accelerator. It is a compiler for the measurement process.

`Inference request → candidate measurement plans → robust observability analysis → safe plan admission → instrument execution → evidence receipt → independent qualification`

A single inference request may admit multiple Pareto-optimal plans:
- Event-only acquisition.
- Frame/keyframe-only acquisition.
- Event plus scheduled keyframes.
- Fixed modulation.
- Adaptive modulation.
- Recalibration-first acquisition.
- Partial parameter recovery with declared abstention.

The output is therefore a qualified plan and a set of alternatives, not an unconditional command to use one modality.

## 3. Typed input contracts

### 3.1 Inference request

A request should declare:
- Target physical parameters or parameter subspace (e.g. selected Mueller components or derived polarimetric quantities).
- Required absolute-scale or relative-scale semantics.
- Maximum acceptable uncertainty and required interval coverage.
- Whether a complete estimate is necessary or a qualified partial estimate is acceptable.
- Photon/dose limit, acquisition deadline, data-volume limit and complete-system energy budget, where known.
- Scene dynamics and expected change regime, expressed as assumptions rather than truth.
- Required robustness regimes and maximum tolerated false-confident-output risk.
- Allowed modalities: event, frame, keyframe, hybrid, or a qualified digital fallback.
- Physical safety constraints and permitted illumination/analyzer/actuator envelope.
- Required evidence and provenance level.

Missing limits must remain explicitly unknown; they must not silently default to zero cost or unlimited capability.

### 3.2 Device capability manifest

Every candidate device profile must bind:
- Instrument and sensor identity, model and firmware.
- Optical source identity, wavelength, controllable intensity and calibrated output range.
- Input polarization generation and analyzer configurations.
- Retarder/modulator type, commanded and measured state, timing/encoder accuracy and settling time.
- Event sensor properties: ON/OFF response, threshold maps/curves, refractory/dead time, temporal filtering, bandwidth, timestamp behavior, saturation and source telemetry.
- Frame sensor properties: exposure, read noise, dynamic range, cadence and timing.
- Synchronization and clock domains.
- Detector and actuator constraints.
- Measured power domains and where power cannot yet be measured.
- Provenance and evidence class for every capability value.

A capability is one of: measured-and-qualified, measured-but-unqualified, paper-derived, simulated, assumed, or unavailable. Only capabilities meeting the plan's declared admission policy may constrain a hardware-qualified plan.


### 3.2.1 Vendor adapter and interoperability boundary

The compiler must not recreate mature event-camera SDK capabilities. Prophesee's
Metavision stack already supplies event processing APIs, recording/playback,
bias and ROI configuration, event-rate tools, CV/CV3D/analytics modules and
camera calibration pipelines for event-based pattern detection, intrinsics and
multi-camera extrinsics. PMPC should ingest vendor outputs through versioned
adapters and retain the original raw stream.

A vendor camera geometry calibration (intrinsics/extrinsics) is not a
photometric or polarimetric calibration. It does not by itself qualify the
source intensity, per-pixel ON/OFF contrast thresholds, refractory behavior,
temporal transfer function, retarder/analyzer angles, absolute intensity scale
or Mueller model.

A vendor adapter should preserve:
- SDK version, camera plugin/driver version and firmware.
- Device identity, sensor mode, bias values, ROI/masks and event-signal
  processing chain.
- Raw event-file digest before filtering or time-surface conversion.
- Every event filter, rate controller, frame-generation operation and
  configuration digest applied after acquisition.
- Intrinsic/extrinsic calibration outputs with source capture and calibration
  receipt digests.
- Sensor-specific threshold, temporal-response and refractory calibration as
  separate metrology artifacts.

The Mycelix evidence layer verifies the provenance chain. Symtropy independently
qualifies the sensor/optical model. PMPC consumes the qualified profile and
chooses a task-specific measurement plan. Vendor SDK outputs are valuable
evidence inputs, not automatic proof that a polarimetric or physical inference
claim is valid.

### 3.3 Calibration bundle

A calibration bundle must be tied to instrument, firmware, optical path, source/analyzer configuration and environment. It contains:
- Raw known-standard captures and immutable digests.
- ON/OFF threshold curves or maps, with model family and rank.
- Retarder/analyzer offsets and uncertainties.
- Sensor temporal response and refractory profile.
- Calibration sample count, fit residuals and held-out validation.
- Date, temperature/environment and freshness policy.
- Transfer evidence for any profile reuse.
- Explicit unknowns and invalid regions.

The E88–E92 synthetic PEK results motivate candidate low-rank threshold models, but a rank-1 model is only eligible when held-out residuals stay within a frozen envelope. The compiler must support rank escalation or recalibration; it must not assume that a low-rank fit generalizes to every device.

## 4. Compile pipeline

### Stage A — validate authority and device evidence

Check that the request is authorized, the device profile is identified, the calibration profile matches the instrument and optical path, all mandatory capabilities have admissible evidence classes, and the requested illumination/actuator settings lie within the permitted envelope.

A failure at this stage rejects the candidate plan; it is not a soft penalty in an optimization objective.

### Stage B — generate physically meaningful candidate schedules

Generate a bounded set of legal measurement actions:
- Input Stokes states and source levels.
- Analyzer settings.
- Retarder/modulator settings, sequence and speed ratios.
- Event acquisition windows and keyframe placement.
- Frame exposure and cadence.
- Synchronization and trigger configuration.
- Calibration or reference-standard actions.

The candidate generator must respect instrument kinematics and timing, not just matrix algebra. It must not assume ideal retarders, perfect encoder timing or instantaneous switching unless the device profile supports those assumptions.

### Stage C — evaluate task-specific observability

For a physical parameter vector `theta`, let `J` be the sensitivity of the predicted observations to the requested parameter directions and let `Sigma` describe the declared observation uncertainty. A local information matrix is:

`F(theta) = J(theta)^T Sigma(theta)^(-1) J(theta)`

For a requested parameter subspace with basis `P`, evaluate information in that subspace rather than demanding full rank for every nuisance or unrequested parameter.

A robust local screening statistic can be:

`gamma = inf_{theta, eta in U} lambda_min(P^T F(theta, eta) P)`

where `U` is the declared uncertainty set over physical state and sensor/calibration parameters.

This statistic is only a local screen. It is not a global identifiability proof and cannot detect every nonlinear ambiguity or model error. The compiler must supplement it with profile-likelihood/posterior checks, multi-start reconstruction, alternative-model tests and synthetic adversarial controls where needed.

Important rule: regularization or Mueller physicality projection does not turn an unobserved parameter direction into measured information. If the requested subspace is not observable at the requested precision, the compiler must propose another action, return a partial estimate contract or abstain.

### Stage D — simulate the actual observation process

Use the validated Symtropy model bundle to propagate candidate optical schedules through:
- Optical Mueller transformation and analyzer model.
- Illumination fluctuations and background.
- Sensor temporal response and thresholds.
- Event generation, timestamp quantization and refractory behavior.
- Detector noise, saturation and event bandwidth.
- Transport/packet loss models where the transport path is declared.
- Scene-change and motion assumptions.

No-event intervals contribute negative evidence only over intervals certified observable and complete. Refractory, saturation, masked/unpowered, reconfiguration, transport gaps and unknown sensor history are excluded or handled with an explicit missingness model.

### Stage E — build a non-compensatory cost and risk vector

For each candidate plan, report a vector rather than hiding distinct costs in a single score:

`C(plan) = (photons, joules, acquisition_time, reconstruction_latency, bytes, calibration_burden, risk)`

Keep each component separate, with units, uncertainty interval, source and measurement boundary. An unmeasured energy term is `unknown`, not zero.

First construct the admissible set using hard constraints (safe illumination, calibrated operating range, minimum task observability, detector capacity, uncertainty and false-acceptance limits). Only then compare admissible plans on a Pareto frontier or a declared application-specific preference. No reduction in photons may compensate for a safety, physical-validity or evidence-integrity failure.

### Stage F — emit a plan and runtime monitor contract

An admitted plan includes:
- Plan/schema version and digest of all input manifests.
- Requested physical quantities and acceptance tolerances.
- Ordered measurement actions and expected timestamps.
- Sensor/modulator configuration and allowed deviations.
- Predicted observation/observability envelope.
- Expected resource-cost intervals and unknown quantities.
- Recalibration/keyframe/abstention triggers.
- Fallback policy and explicit forbidden transitions.
- Required run-time telemetry and evidence receipt fields.

The runtime monitor compares actual telemetry to the plan. A plan is not proof that the actions occurred. Any material deviation must invalidate the affected prediction or produce a degraded/abstaining result.

## 5. Fail-closed admission policy

A plan may be admitted only when all mandatory hard constraints pass. At minimum:
- Device and firmware identities are established.
- Calibration is valid for the active instrument/channel profile and within its freshness envelope.
- Requested parameter directions meet the minimum observability requirement under the declared uncertainty set.
- Source, detector, modulator and actuator settings remain in measured operating envelopes.
- The event-rate estimate remains within the qualified sensor budget.
- Timestamp and clock requirements can be met.
- Complete-system costs are either measured or explicitly unknown with a request that does not require those unknowns.
- Evidence telemetry is sufficient for the claim level requested.

During execution:
- If a source or transport gap occurs, invalidate affected event-predecessor constraints.
- If calibration drifts beyond its envelope, request recalibration or abstain.
- If observation history becomes unknown, do not represent silence as no-event evidence.
- If a scene/material change is detected or suspected, do not pool measurements across the boundary without an explicit change model.
- If observability falls below the declared requirement, request a keyframe/measurement or return a qualified partial result.
- If the device leaves its measured operating envelope, stop or switch only to an explicitly qualified fallback.

## 6. Ownership and API boundary

| Component | Owns | Must not claim |
|---|---|---|
| Symthaea | Generate candidate representations, measurement policies and task-level decisions; compare plans and propose the next observation | Physical truth, hardware calibration validity or self-certification |
| Symtropy | Deterministic optical/sensor forward models, uncertainty propagation, physicality checks, model adequacy and numerical qualification | That a simulation is a physical measurement |
| Mycelix | Authorization, instrument/dataset/calibration custody, lineage and observation-integrity contracts, signed receipts and independent verification | That a digest or signed claim proves the underlying physical model is correct |
| Platform/runtime | Execute admitted plans, enforce limits, collect telemetry, use only qualified fallbacks | Capability beyond its measured profile |

The existing `photonic-observation` crate is only an initial Mycelix-side observation contract. It does not implement this compiler, an optical forward model, a Mueller estimator or cryptographic verification.

## 7. Benchmark and falsification programme

Compare the compiler against:
1. Published/fixed Event Ellipsometer-style modulation.
2. A fixed schedule optimized on development captures.
3. Classical Fisher-information-optimal design under a declared model.
4. Greedy expected-information-gain scheduling.
5. Robust task-loss-driven schedule selection under calibration/model uncertainty.
6. Frame-only and event-plus-keyframe baselines.

Split by physical specimen, scene, sensor/device, calibration session and modulation schedule. Freeze selection policies on development data. Keep final holdout sealed until the plan generator, cost boundary and acceptance criteria are fixed.

Primary measurements:
- Requested-subspace observability and held-out reconstruction error.
- False-confident-output rate, risk/coverage curve and abstention cost.
- Photon dose, complete-system wall-plug energy and acquisition time at matched task quality.
- Event, frame, keyframe, header, retry and metadata bytes.
- Change-point false alarms per pixel-minute and detection delay.
- Calibration burden, drift, device transfer and recalibration cadence.
- Plan compliance and independently verified receipt completeness.
- p50/p95/p99 end-to-end latency.

Falsifiers include: no improvement over fixed/Fisher/greedy policies at matched quality and risk; gains disappearing when full source/modulator/detector/compute costs are counted; plans unstable under small plausible calibration perturbations; or overconfident accepted estimates on deliberately unobservable controls.

Do not publish one universal composite score across modalities or devices.

## 8. Roadmap

1. **Schema-only:** freeze inference request, capability manifest, calibration bundle, plan, telemetry and receipt schemas.
2. **Synthetic oracle:** compile small deterministic Mueller tasks with known physical truth and fault injection.
3. **PEK handoff:** connect the compiler's proposed schedule and estimator result to Mycelix observation/calibration receipts; independently rerun PEK synthetic cases before using them as baselines.
4. **Public reproduction:** reproduce the Event Ellipsometer public sample using a clean independent implementation and pinned data/configuration.
5. **External polarimetric validation:** evaluate on MMPD-Bench where dataset/task/license permit; distinguish static decomposition from dynamic event acquisition.
6. **Hardware-in-the-loop:** acquire measured sensor, modulator, photon, source, detector, energy and clock telemetry.
7. **Promotion:** only promote plans/device profiles that pass independent held-out physical validation and complete-system accounting.

## 9. Domain boundary with QARCH-001

PMPC-001 compiles **classical optical measurement plans** for polarimetry/event sensing. Symthaea's QARCH-001 addresses quantum photonic architectures and logical resource costs. Both can share high-level ideas such as evidence classes, uncertainty-aware planning and complete optical path accounting, but they require distinct physical models, APIs and benchmark protocols. Quantum loss thresholds, fusion-state models or GKP resource costs must not be reused as classical event-camera constraints.

## 10. Current status

This is a design specification only. No compiler implementation, schedule optimizer, hardware capability manifest, measured device profile or physical result has been delivered. The next implementation should begin with the typed request/device/calibration/plan schemas and a deterministic synthetic oracle, not a hardware-control path.
