# E94 — Measured-profile event-sensor dynamics and refractory semantics

**Status:** new deterministic model/benchmark specification; no device model is yet physically qualified.  
**Scope:** classical event-sensor response for polarimetric acquisition and E93 virtual event/frame comparisons.  
**Related:** E84 joint sensor/transport likelihood, E85 observability/abstention, E93 rate-matched crossover, EVK4 measured-calibration study (Remote Sensing 18(18), 3201, 17 Sep 2026).

## 1. Why E94 is needed

The original virtual eventizer uses ideal instantaneous ON/OFF thresholds. A measured event camera does not necessarily respond that way. Its analog front end may low-pass filter the photoreceptor signal, suppress repeated events during refractory/dead time, exhibit per-pixel threshold dispersion, and impose bandwidth/transport limits.

The 17 September 2026 EVK4 calibration study reports, across the tested bias range, measured ON threshold variation of 5–190%, OFF threshold variation of 5–65%, refractory periods of 12–480 μs, and low-pass corner frequencies of 1–11 kHz. These values are device- and bias-specific measurements, not universal defaults. They show why event generation must be evaluated from a measured sensor profile rather than an ideal threshold alone.

## 2. Research questions

1. How much do low-pass response and refractory suppression alter event count, event timing intervals, and reconstruction error at a matched acquisition schedule?
2. Under refractory suppression, does a device hold the comparator reference, or does it track the filtered input? Which policy best explains measurements on a given instrument/bias profile?
3. How does uncertainty in threshold, low-pass time constant and refractory duration affect the identifiable polarimetric parameter subspace?
4. Can a robust event/frame selector avoid operating in regimes where model uncertainty or sensor dead time creates false confidence?

## 3. Explicit model boundary

The first executable E94 prototype is a **one-pole offline approximation**:
- First-order low-pass response with declared time constant `tau = 1/(2π f_c)`.
- Independent ideal ON/OFF thresholds, supplied from a separately qualified calibration.
- Refractory interval after an emitted event.
- Two explicit reference policies during refractory:
  - `HoldUntilRefractoryEnds`: preserve comparator reference; a still-present threshold excursion may produce an event once refractory ends.
  - `TrackFilteredSignalDuringRefractory`: update the reference with the filtered signal during dead time, discarding sub-threshold/blocked contrast.

These are model variants, not assertions that every physical sensor implements either policy exactly. Device-specific behavior must be identified from measurements. Multi-pole response, pixel heterogeneity, background activity, shot/read noise, hot/dead pixels, saturation, event arbitration and packet transport remain separate additions.

## 4. Required evidence for a device profile

Bind each profile to device identity, firmware, sensor bias settings, ROI, temperature/environment, optical channel, source capture and calibration receipts. Preserve:
- raw threshold-calibration standard captures and digests;
- ON/OFF threshold maps/curves and uncertainty;
- temporal transfer function/frequency response, not merely a single corner frequency;
- measured refractory distributions (per-pixel where possible);
- source timestamps, event IDs and measurement clock uncertainty;
- source-side suppression/overflow counters when available;
- packet/bus loss and reordering telemetry;
- model family, fitted parameters, held-out residuals and uncertainty.

A single-pole `f_c` approximation is admissible only if its held-out residuals meet a predeclared profile envelope. Otherwise retain the measured transfer response or abstain from profile-qualified simulation.

## 5. Benchmark and ablations

Compare:
1. Ideal instantaneous ON/OFF threshold oracle.
2. First-order low-pass only.
3. Refractory only with hold-reference policy.
4. Refractory only with track-filtered-signal policy.
5. Low-pass plus each refractory policy.
6. Measured transfer-function replay (when the raw profile is available).
7. Matched frame and event/frame hybrid baselines from E93.

Sweep threshold mismatch/drift, (f_c), refractory duration, sample cadence, scene activity, burst duration, illumination changes, and model-profile transfer. Keep each sensor parameter dimension separately reported; no aggregate score may hide a catastrophic dead-time failure.

Primary outputs:
- event count and event timing-interval width;
- suppressed threshold crossings and recovery delay;
- missed/spurious event rate against measured ground truth;
- per-pixel event-rate tails and effective pixel availability;
- scalar/log-intensity reconstruction error and downstream Mueller error only when the optical forward model is coupled;
- observability singular values, selective risk and false-confident rate;
- performance against held-out bias settings and devices.

## 6. Falsification and promotion

The one-pole model is rejected for a device profile if it fails held-out temporal-response residual limits or cannot predict measured refractory/event suppression behavior. The selected refractory reference policy is rejected if it systematically mispredicts measured recovery or event counts under a frozen test matrix.

No simulation parameter is promoted to a device default merely because it reproduces a synthetic trace. Physical profile promotion requires raw calibration data, independent repeat measurements, uncertainty, and Mycelix-verifiable provenance.

## 7. Current status

This document specifies E94. The initial implementation is intended as a deterministic offline oracle to explore model consequences, not a physical camera simulator or hardware result. It will remain separate from the ideal E80/E93 eventizer and report its model assumptions in each result.

## 8. Initial Rust prototype

A dependency-free offline prototype is now implemented in
`mycelix-workspace/crates/photonic-observation/src/sensor_dynamics.rs`:

- One-pole exponential low-pass response over irregularly sampled source
  timestamps.
- Independent ideal ON/OFF thresholds applied to the filtered log-intensity.
- Refractory hold/defer and track/discard reference policies as two explicit
  hypotheses.
- Crossing-time intervals clipped to refractory expiry where a held crossing
  is emitted after dead time.
- A conversion helper for `tau = 1/(2*pi*f_c)`, explicitly scoped to a
  single-pole model.

Seven deterministic tests cover ideal-limit equivalence, low-pass delay,
deferred hold behavior, contrast tracking/discard, invalid inputs,
under-sampled multiple crossings and corner-frequency conversion. The full
65-test focused package suite passed on 2026-12-16 with Rust 1.96.0:
- `cargo fmt -- --check`: passed.
- `cargo test --offline`: 65 passed, 0 failed.
- Doc tests: 0 tests, successful.

Run: https://github.com/Luminous-Dynamics/mycelix/actions/runs/49766807274
Tested commit: `38d4cf9ffeacbd769c3fc2cac37ddafeac5a02bc`.

The model is intentionally incomplete: no per-pixel maps, sensor noise,
saturation, background activity, multi-pole transfer, arbitration or transport
is implemented. The device profile must be supported by measured data and
held-out residuals before promotion.

