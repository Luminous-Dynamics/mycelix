# Symthaea PEK ↔ Mycelix Photonic Mycelium integration contract

**Status:** cross-workstream integration note; documentary handoff only. The synthetic results below are reported by the Symthaea draft, not independently reproduced by this Mycelix PR. No physical camera, polarimeter, optical bench or hardware qualification is claimed.

**Date inspected:** 2026-12-16.

## 1. Related active work

Symthaea has an open draft PR:

- [Symthaea PR #14434 — PEK event-Mueller photonic kernel RFC](https://github.com/Luminous-Dynamics/symthaea/pull/14434)
- Branch: `research/photonic-kernel-fabric-pek-e86`
- Head inspected: `4888331f8c8d1f24e8c717493de456cc0decd6bd`
- Three documentation files, three commits, 189 added lines.
- Open, draft, not merged. The check-runs endpoint reported 42 total; the returned first page contained 30 skipped runs. The separate commit-status endpoint was pending with zero contexts. No conclusion is inferred for check runs outside the returned page.

The PR adds:
- `PEK_EVENT_MUELLER_RFC.md`
- `E87_MODULATION_SCREEN.md`
- `PEK_E88-E92_CALIBRATION_RESULTS.md`

The PEK RFC explicitly assigns Symthaea representation/kernel work, Symtropy deterministic optical models and numerical cross-validation, Mycelix instrument/dataset/calibration provenance and evidence custody, and downstream backend admission to the execution layer. Photonic Mycelium should implement the evidence boundary rather than duplicate PEK's estimator work.

## 2. What PEK already reports

The Symthaea draft reports the following **synthetic or analytic software results**:

| PEK item | Reported result | Limitation that must travel with the result |
|---|---|---|
| E80 derivative identity | Maximum finite-difference error 3.77e-7 | Mathematical/numeric identity only |
| E81 ideal event constraints | 410 events; relative vector error 4.47e-7 | Ideal threshold model; one constructed diagonal depolarizer |
| E82 loss + timestamp quantization | 8% drop setting; 2 μs quantization; relative error 1.24e-4 | Synthetic packet-loss simulation; predecessor constraints excluded |
| E83 independent ON/OFF calibration | Error 0.0685 → 0.00600 | Synthetic threshold-drift profile |
| E84 held-out change detection | Sensitivity 89%; specificity 94% | 16-component time-series proxy; threshold selected on a separate 300-sequence stable development set at 5% empirical FPR |
| E85 shifted change detection | Sensitivity 66%; specificity 98% | Distribution shift materially lowers sensitivity |
| E86 backend admission | `no_safe_backend` | Expected because no backend has a complete measured system boundary |
| E87 modulation ratio | 5:1 gave 1.41e-6 relative error with 509 events; 3:1 and 4:1 were poorly conditioned | Three seeds, one diagonal depolarizer, ideal retarders/thresholds; not a universal optimum |
| E88 calibration model | Shared time-varying ON/OFF curve × pixel scale nearly matched full per-pixel curves in the synthetic six-pixel family | Calibration time, compute, latency and energy savings not measured |
| E89 Mueller ensemble | 24 Kraus-derived targets; median error 2.716e-6, p95 4.957e-6 | Ideal thresholds, exact modulation angles, no event loss/noise |
| E90 joint stress | 16 cases; median error 0.01234, p95 0.02284 | Calibration and target capture share the same synthetic per-pixel threshold profile |
| E91 profile transfer | Stale calibration median error 0.07761 versus fresh calibration 0.01595 (per-pixel) | Eight synthetic cases; not a real device or cross-device distribution |
| E92 heterogeneous drift | Rank-1 shared temporal shape × pixel scale remained competitive with per-pixel models | Eight synthetic cases; model-rank choice needs held-out residual controls |

These values are transcribed from the Symthaea draft documents. They are not results of this Mycelix PR and have not been independently rerun here.

The PEK RFC also says it has a machine-readable receipt at `results/pek_e80_e87_event_mueller_cycle.json`. That receipt was not one of the three files changed by PR #14434. Until the raw receipt, generating source, frozen seeds, environment, and exact data inputs are available and independently checked, treat the table as author-reported synthetic evidence, not a reproducible benchmark artifact.

## 3. What the Mycelix implementation should own

Mycelix should not implement a second Mueller estimator or duplicate PEK's synthetic forward model. It should make the evidence accompanying any estimator output inspectable and independently verifiable.

| Responsibility | Owner | Boundary |
|---|---|---|
| Mueller measurement design, event constraints, kernels and HDC representation | Symthaea / PEK | Proposes and computes an estimate; cannot self-certify physical execution |
| Deterministic optical/sensor forward model, physicality, uncertainty propagation and numerical cross-check | Symtropy | Independent model/evidence qualification; simulation is not a measurement |
| Instrument identity, firmware/configuration identity, calibration custody, raw-data digests, source/transport lineage, authorization, signed receipts and independent verification | Mycelix | Evidence custody and verification; a receipt does not make a physical claim true |
| Event/frame/hybrid backend selection and admission | Platform / backend policy | Select only from qualified measured device profiles; retain a fail-closed fallback |

### Required PEK → Mycelix handoff fields

A versioned run receipt should carry, at minimum:

1. **Run and software identity:** run ID, source repository/commit, estimator/model version, schema version, deterministic seed, environment digest, and evidence class (`synthetic`, `recorded`, or `physical-measurement`).
2. **Instrument identity:** device/model/serial identity where available, firmware, sensor mode/bias settings, optics/channel identity, and clock domain.
3. **Raw evidence:** raw event stream digest, associated frame/keyframe/monitor digest, dataset/specimen identity and rights metadata, plus all derived-file digests.
4. **Event lineage:** sensor epoch, global source sequence, source-assigned per-pixel sequence when available, predecessor/reference identity, polarity, timestamp bin, packet sequence/watermark and explicit gaps/reordering.
5. **Calibration custody:** calibration ID and raw standard capture digest; instrument/channel/firmware identity; per-pixel ON/OFF threshold maps or declared low-rank model; uncertainty and residuals; calibration time/environment; profile identity and freshness/expiry decision.
6. **Observation windows:** sensor state over the entire interval (active, refractory, saturated, masked/unpowered, reconfiguring or unknown), clock qualification, source-side completeness watermark, transport continuity and explicit unknown spans.
7. **Physical result:** Mueller estimate, intensity-scale anchor, coherency/Cloude physicality diagnostics, pre/post-projection residual and displacement, parameter uncertainty, observable/unresolved dimensions, scene-change state and abstention/reacquisition decision.
8. **Independent verification:** verifier identity/version, input/output digests, checks performed, verification outcome, exceptions and signature/attestation reference.

A non-empty calibration ID is a reference, not proof of calibration authenticity. A host-side packet count is not proof that the sensor generated all physically expected events. Mycelix must validate evidence records and signatures independently before constructing a qualified observation window.

## 4. Consequences for E84/E85/E86

### E84 — joint sensor/channel likelihood

PEK E82 already simulates packet loss and timestamp quantization, while the Mycelix contract prototype implements the separate evidence predicate and lineage semantics. Keep these roles distinct:

- PEK determines how an invalid predecessor affects estimation.
- Mycelix determines whether the supplied source/transport history supports a valid predecessor or complete no-event interval.
- Symtropy independently checks the deterministic sensor/optical model.
- The estimator must abstain when source-side completeness cannot be established.

Pixel-local event predecessor continuity and whole-stream transport completeness are different facts. A valid same-pixel pair can survive events from other pixels interleaving, but it cannot prove that the entire sensor stream or a no-event interval is complete.

### E85 — calibration observability and freshness

PEK E88–E92 suggests a promising calibration model:

`C[p, polarity, t] = scale[p, polarity] × shared_curve[polarity, t] + residual[p, polarity, t]`

The Mycelix receipt should preserve both the raw calibration capture and the derived threshold model, its rank, residual and uncertainty. The low-rank form should only be selected when residuals on an independent standard remain within a frozen envelope. The E91 stale-versus-fresh result is a reason to bind calibration to instrument/channel/firmware profile and freshness, not merely a timestamp.

The calibration model and its rank-selection policy belong to the estimator/physical-model layer. Mycelix preserves and verifies the inputs, provenance and result.

### E86 — modulation and acquisition

PEK E87's 5:1 modulation result is a candidate starting point for a physical schedule sweep, not a fixed system constant. Mycelix should bind each acquisition to the actual modulator/encoder settings, calibration profile, source clock, photon/illumination telemetry and actuator state. Symtropy evaluates the physical consequences; Symthaea can propose the next action; Mycelix verifies the permitted acquisition and preserves the receipt.

A ratio with lower event count is not automatically lower energy. Motor, source, modulator, sensor, compute, calibration and host power must be measured at a matched task-quality boundary.

## 5. Distinct adjacent programme: QARCH-001

Symthaea also has a separate open research issue, [QARCH-001](https://github.com/Luminous-Dynamics/symthaea/issues/8878), and branch `research/qarch-001-photonic-codesign-20261029`.

That work is about **photonic quantum-computing architectures** (integrated DV/fusion-based, emitter/time-bin fusion, CV/GKP, hybrid DV–CV, Gaussian-boson sampling and modular interferometers). Its loss-budget and logical-operation accounting are not the same physical model as classical event-camera polarimetry or Mueller reconstruction.

The shared cross-cutting principle is to account for optical loss, uncertainty, routing and complete-system cost. Do not transfer a quantum loss threshold, source-success formula or resource-state model into the PEK event-Mueller programme without a task- and device-specific derivation. QARCH-001's branch is substantially diverged from current Symthaea main (27 commits ahead and 395 behind at inspection); it is a research reference, not an integration target for this PR.

## 6. Integration gates

1. Obtain the PEK synthetic source, exact seed/split manifests and machine-readable result receipt; independently rerun the deterministic cases before citing their numbers as reproduced.
2. Preserve the PEK synthetic results as development evidence, not external validation or physical qualification.
3. Bind PEK estimator outputs to Mycelix observation/calibration receipts using a versioned schema and exact digests.
4. Add Symtropy independent cross-checks for Mueller forward model, derivative identity, physicality and calibration-profile transfer.
5. Reproduce Event Ellipsometer on its public capture with an independently implemented baseline and pinned inputs.
6. Obtain real event-camera + polarimetric captures with device-side sequence/watermark telemetry; where source completeness is unavailable, mark affected no-event intervals unknown.
7. Only then run held-out scene/device/profile tests and complete wall-plug/photon/latency accounting.

No cross-project evidence is promoted merely because a branch or draft PR exists. No synthetic result is relabelled as a physical measurement, and no estimator is allowed to self-authorize or self-certify its hardware execution.

## E79 provenance status

On 2026-12-16, an organization-scoped search was made across the connected
Luminous-Dynamics GitHub code search, issues, pull requests and commit search
for an E79 photonic/Mueller artifact. No matching E79 source, issue, PR or
commit was returned. This is not proof that no artifact exists: branch-local,
unindexed or differently named work may not appear in those search surfaces.

Until the original E79 source, result receipt, exact seed/configuration and raw
inputs are located, E79 remains an unresolved provenance item. Do not cite an
E79 pass count or reproduce an E79 result from memory or a secondary summary.

## E93 event/frame crossover connection

Mycelix's new [E93 benchmark protocol](E93-rate-matched-event-frame-crossover.md)
compares event, frame and hybrid acquisition at matched update count,
communication bytes and physical budget. It incorporates recent measurement-
science work on virtual eventization and activity-dependent throughput, plus
measured EVK4 threshold/refractory/low-pass profiles. This is complementary
to PEK: PEK owns the Mueller estimator; Mycelix specifies source/transport
evidence and mode-admission receipts; Symtropy owns deterministic sensor/optical
models and independent numerical qualification.

No E93 experiment result is claimed yet.
