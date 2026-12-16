# E95 — Per-pixel calibration adequacy and model-rank promotion

**Status:** executable quality-contract prototype plus benchmark protocol; not yet evaluated on physical sensor captures.  
**Scope:** classical event-camera calibration and per-pixel ON/OFF threshold-model qualification.  
**Related:** PEK E88–E92 synthetic calibration studies, Mycelix calibration receipt contract, E94 sensor temporal response.

## 1. Paradigm shift

A calibration should not be promoted because its global mean residual is low. A pooled score can hide a tail of pixels with poor ON response, poor OFF response, stale calibration, or misfit under a new sensor/firmware/environment profile.

E95 treats calibration qualification as a **non-compensatory spatial coverage problem**:
- define the exact requested ROI;
- require every pixel to have independent held-out standard evidence;
- evaluate ON and OFF response separately;
- test predictive interval coverage and normalized residuals independently;
- preserve spatial failures rather than averaging them away;
- escalate model rank or recalibrate when low-rank structure fails locally.

The compiler may still offer a partial-region plan, but it must explicitly change the requested region and return a new receipt. It cannot quietly omit failing pixels while claiming full-ROI qualification.

## 2. Calibration quality data model

For each pixel, preserve:
- ON and OFF independent held-out sample counts;
- maximum absolute residual normalized by predictive uncertainty, separately for each polarity;
- empirical interval coverage of the held-out standard samples, separately for each polarity;
- the calibration model family/rank and its parameters;
- raw standard-capture digest, instrument/firmware/optical-channel/environment identity;
- calibration time and validity interval;
- per-pixel uncertainty and invalid/failed state.

The first Rust contract accepts per-pixel quality summaries and applies a declared policy. It does not compute statistics from the raw capture or verify the evidence; those remain separate pipeline responsibilities.

## 3. Non-compensatory acceptance

The initial gate requires:
1. Exact equality between the requested pixel set and the set of reported quality records.
2. No duplicate or unexpected pixel record.
3. Minimum independent held-out sample count for ON and OFF separately.
4. Maximum normalized residual below the declared threshold for ON and OFF separately.
5. Empirical interval coverage above a declared minimum for ON and OFF separately.
6. All metric values finite and inside their mathematical domains.

There is no averaging across pixels or polarities. A single failure rejects the full requested ROI under this policy. The caller may create a new explicitly smaller ROI request and re-evaluate it as a distinct acquisition plan.

## 4. Low-rank model promotion and escalation

PEK E88–E92 reports promising low-rank shared temporal ON/OFF curve × per-pixel scale models in its synthetic families, sometimes nearly matching full per-pixel curves. E91 also shows a substantial synthetic error increase when a stale calibration profile is reused against a different threshold profile.

The correct field rule is therefore:
- a low-rank model is a candidate compression, not a universal physical law;
- held-out independent-standard residual and coverage gates must pass for every requested pixel and polarity;
- inspect residual structure against pixel coordinates, time, temperature, bias and illumination;
- if spatial or temporal structure remains, escalate rank or switch to local per-pixel calibration;
- if the full per-pixel model still fails, recalibrate or mark those pixels/regions unknown;
- calibration profile transfer to a different device, firmware, optical channel or environmental envelope requires its own held-out validation.

A low-rank model should be promoted only when it is materially simpler and statistically adequate under the same held-out test, not because its pooled average is close to a full model.

## 5. Benchmark matrix

Compare the following model families on exactly the same held-out standard captures:
1. Global ON/OFF thresholds.
2. Shared temporal ON/OFF shape × per-pixel scale (rank-1 family).
3. Higher-rank shared temporal shape × per-pixel coefficients.
4. Per-pixel piecewise temporal curves.
5. Full per-pixel temporal curves.
6. Robust nonparametric per-pixel profiles where enough standard exposure exists.

Report separately:
- distribution of ON and OFF normalized residuals across pixels;
- minimum/median/p95/worst-pixel empirical interval coverage;
- worst-pixel ON and OFF error and its spatial location;
- fraction of requested pixels accepted, rejected or requiring rank escalation;
- held-out performance under new firmware/bias/temperature/light profiles;
- calibration photons, time, compute, storage and operator burden;
- rank escalation and recalibration frequency;
- downstream observability and Mueller reconstruction risk.

The primary safety metric is not mean calibration error. It is the fraction of the requested ROI for which calibration claims are independently supported, plus the risk among accepted pixels. No single composite score may compensate for a failed pixel or polarity.

## 6. Adversarial controls

Include:
- one deliberately miscalibrated ON pixel among otherwise good pixels;
- one miscalibrated OFF pixel;
- a hot/dead pixel with no valid held-out samples;
- a pixel whose calibration uncertainty is under-reported;
- a spatially clustered drift patch;
- a firmware/bias profile change affecting only a subset of pixels;
- a temperature-dependent low-rank structure not represented in the training profile;
- an ROI change that includes a previously uncalibrated pixel;
- duplicated, missing or wrong-coordinate quality records.

Expected behavior: reject the affected full ROI or explicitly re-scope it; never let unaffected pixels compensate.

## 7. Initial Rust implementation

The `photonic-observation` crate now includes:
- `PolarityCalibrationQuality`
- `PixelCalibrationQuality`
- `CalibrationQualityPolicy`
- `validate_calibration_quality`

The validator checks exact ROI coverage, duplicates/unexpected pixels, ON/OFF sample counts, normalized residual envelopes and empirical interval coverage. It validates supplied metrics only and does not hash raw captures or independently authenticate the receipt.

Ten deterministic tests cover complete ROI acceptance and negative controls
for missing/duplicate/unexpected pixels, duplicate expected ROI entries,
ON/OFF sample insufficiency, polarity-specific residual failure, coverage
failure, non-finite values and invalid policy.

The complete 75-test suite passed focused GitHub Actions on current PR head
`5424a95afe0321ac2f3e2b74bea31e26cf47eaa0` with Rust 1.96.0:
- `cargo fmt -- --check`: passed.
- `cargo test --offline`: 75 passed, 0 failed.
- Doc tests: 0 tests, successful.

Run: https://github.com/Luminous-Dynamics/mycelix/actions/runs/49768693959.

## 8. Promotion status

No physical calibration model has been promoted by this document. The first step is replaying the PEK E88–E92 synthetic calibration families with frozen seeds and exact raw receipts, then validating the gate on public and independently captured calibration traces. Real multi-device/profile transfer remains required before the model is qualified for hardware use.
