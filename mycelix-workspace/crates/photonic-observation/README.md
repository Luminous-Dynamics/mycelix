# photonic-observation

Fail-closed observation-integrity primitives for Photonic Mycelium.

This crate is an initial Rust contract/oracle layer for E80/E81/E84. It is not a
physical event-camera simulator and does not implement a Mueller estimator or a
marked point-process likelihood.

## Implemented primitives

- Asymmetric ideal ON/OFF threshold classification, clearly scoped to the ideal
  point-increment model.
- Timestamp quantization represented as validated half-open intervals.
- Timestamp-interval ordering that distinguishes definite order from overlap;
  overlapping bins preserve clock ambiguity instead of being collapsed to an
  exact timestamp.
- Explicit sensor, calibration, clock and transport observation states.
- No-event evidence accepted only when the sensor is active, calibration and
  clock are qualified, packet sequence is continuous, and a source-side
  completeness watermark covers the entire interval.
- Event predecessor validation with global source and optional source-assigned
  per-pixel counters; a definite timestamp reversal is rejected, while
  overlapping timestamp intervals remain ambiguous.
- An ideal virtual-eventization oracle that preserves an absolute log-intensity
  anchor, emits crossing-time intervals and rejects unresolved multiple
  crossings from an inadequately sampled trace. It deliberately omits physical
  low-pass, refractory, noise and transport behavior.
- A deterministic rate-matched event/frame comparison that gives both encodings
  equal update counts, reports zero-order-hold trace RMSE and byte counts under
  explicit record-size assumptions, and leaves physical energy unestimated.
  Uniform frame indices are selected against source timestamps, not merely array
  positions, so irregular source sampling does not silently create a nonuniform
  temporal baseline.
- Calibration profile coverage checks that bind a calibration receipt to the
  exact instrument, firmware profile, optical channel and environmental profile,
  and require the complete acquisition interval to fit inside the calibration
  validity interval. Signature authentication remains external.

## Fail-closed invariants

1. Refractory, saturated, masked, unpowered, reconfiguring or unknown sensor
   states never produce negative evidence.
2. Unknown/stale calibration or uncertain clock never produce negative evidence.
3. A transport gap, discontinuous packet sequence, unknown transport state or
   insufficient source watermark never produces negative evidence.
4. A source/per-pixel event-sequence gap or epoch change cannot be silently bridged.
5. Timestamp quantization is retained as an interval. Overlapping bins are not
   converted to a false exact-time ordering.
6. Virtual eventization rejects under-sampled intervals when more than one
   threshold crossing cannot be localized from the source samples.
5. A host-side packet count alone does not establish sensor-side event
   generation completeness. Hardware without a suitable source watermark must
   report completeness as unknown.

## Test

Run from this package directory:

cargo test --offline

The tests are authored but have not yet been compiled or executed in this
research cycle. The crate has no external dependencies.

## Event lineage scope

The global source event sequence orders events across the entire sensor. It may
skip between two events from one pixel because events from other pixels are
interleaved. The optional pixel event sequence is pixel-local and must be
assigned at the source before transport.

When both predecessor records contain pixel-local sequence numbers, those
numbers must be consecutive. If either is absent, the conservative fallback
requires global source-sequence adjacency. Never reconstruct a pixel-local
counter by counting only host-received events after a possible transport gap.

Pixel-local predecessor continuity does not prove whole-stream completeness.
No-event evidence still requires a separate source watermark and continuous
packet-delivery evidence covering the entire interval.

Timestamp intervals must remain attached to events through estimator input.
A predecessor pair can be valid by source/pixel sequence while its timestamp
intervals overlap. That pair has valid lineage but unresolved time separation;
the downstream optical likelihood must propagate the interval rather than use
a midpoint as if it were exact.

The package is intentionally excluded from the aggregate Mycelix Cargo
workspace member glob so it can be tested without resolving unrelated
application/Holochain workspace members. It is still maintained in this
repository under the Mycelix workspace tree.

A dedicated path-filtered GitHub Actions workflow checks formatting and tests
for qualifying events. A workflow file or authored tests are not evidence of a
successful run.

## Trust boundary

The contract evaluator checks the state supplied to it; it does not authenticate
the sensor, verify calibration signatures, attest source-side counters, or prove
that hardware telemetry is truthful. The sensor/calibration/transport states
must first be validated by an independent evidence-custody layer. A
non-empty calibration identifier is a reference, not cryptographic proof.

All supplied sensor and transport states must describe the entire half-open
observation interval, not merely a point at its end.

## CI verification record

On 2026-12-16, GitHub Actions ran the focused workflow with Rust 1.96.0 on
commit `efb68277f7675ee74f850ca3057086840aa73b97`:

- `cargo fmt -- --check`: passed.
- `cargo test --offline`: 29 passed, 0 failed.
- Doc tests: 0 tests, successful.

Run: https://github.com/Luminous-Dynamics/mycelix/actions/runs/49737666241

This verifies the package source at that commit. Later changes to the photonic
research documents did not modify the crate source; this README update itself
is intended to trigger a fresh focused workflow on the current branch head.

## Virtual eventization scope

The virtual eventization function is a deterministic ideal offline oracle for
high-rate log-intensity traces. It preserves the first source sample as a
trace-domain reference anchor and bounds a threshold crossing between the last
known sub-threshold source sample and the first source sample that observes the
crossing. This anchor is not independent absolute-irradiance calibration; a
physical scale claim requires a separately qualified standard, keyframe or
monitor measurement. The oracle rejects multiple unresolved crossings within
one source-sample interval.

The oracle only sees the supplied samples. An excursion that crosses a threshold
and returns below it entirely between two source samples is unobservable to this
algorithm and will be missed. Source capture bandwidth and sampling density must
be sufficient for the event rates under study.

It does not simulate a real event sensor. In particular, it does not include
refractory suppression, analog low-pass response, shot/read noise, pixel
threshold dispersion, bus arbitration, event drops or wall-plug energy. Results
from this oracle belong to the virtual-eventization evidence class only.

## E93 rate-matched virtual benchmark

The rate-match module compares the ideal virtual eventization and uniform-frame
representations over the same high-rate scalar log-intensity trace. It matches
the number of updates, places frame samples approximately uniformly in source
time (including irregularly sampled traces), reports each method's zero-order-
hold RMSE, computes encoded byte totals from caller-supplied record sizes, and
reports trace event and frame-update rates. The record sizes are assumptions supplied by the caller;
they are not asserted to match any specific camera wire protocol.

The current oracle is scalar, deterministic and offline. It does not include
pixel coordinates, packet headers/retries, bus arbitration, real sensor
refractory/low-pass response, noise, photons, electrical power or wall-plug
energy. Equal update count is not equal byte budget or equal physical budget.
The returned activity fraction is relative to the supplied source trace's
sample intervals; it is not a universal event-camera activity coefficient.

The first 38 tests passed focused GitHub Actions on 2026-12-16:
https://github.com/Luminous-Dynamics/mycelix/actions/runs/49762285274

Five rate-match tests, ten calibration-profile tests, two time-uniform
sampling tests and three digest-binding tests bring the suite to 58 authored
tests. The 20 tests added after the original 38 cover equal-update counts,
timestamp-uniform frame selection on irregular source traces, encoded-byte
accounting, single-sample undefined rates, undersampled multiple crossings,
calibration/device/profile mismatch, not-yet-valid and expired acquisitions,
half-open validity boundaries, manifest/standard digest mismatch and malformed
digest syntax. They require a new focused run before being described as
verified. The latest completed focused run passed the preceding 55-test version.

## Calibration-to-acquisition binding

The calibration module checks that an already verified calibration manifest
matches the instrument, firmware, optical channel and environmental profile
used for an acquisition. It also checks the exact calibration manifest digest,
the raw independent-standard capture digest, and that the full half-open
acquisition interval is contained in the calibration validity interval. This
makes stale, future-dated, wrong-device, wrong-channel and changed-evidence
calibration use explicit contract failures.

The function checks only SHA-256 string syntax and identity equality. It does
not compute hashes, verify signatures, and does not establish that the
calibration standard, sensor response or residual envelope is physically valid.
It must be called only after the independent Mycelix evidence verifier has
hashed the source bytes and authenticated the calibration receipt. A successful
metadata check must never be described as physical calibration qualification
by itself.

## Rate-matched comparator boundary

The E93 comparator forces equal update counts but uses caller-supplied record
sizes for event and frame records. It reports encoded bytes separately, because
equal update counts do not imply equal communication budget. It has no measured
camera transport format and does not estimate photons, electrical power or
wall-plug energy.

## First-order sensor dynamics oracle (E94)

The sensor-dynamics module is a deterministic offline approximation. It applies
an explicitly declared first-order low-pass time constant before ON/OFF
thresholding and models refractory behavior using one of two declared
comparator-reference policies:
- Hold the comparator reference during dead time and defer a still-present
  crossing until refractory release.
- Track the filtered signal during dead time, discarding contrast accumulated
  during the refractory interval.

The conversion from corner frequency to time constant is
`tau = 1 / (2*pi*f_c)` and is valid only for a single-pole first-order model.
A measured multi-pole temporal transfer function must not be collapsed to one
corner frequency without a declared fit and held-out residual qualification.

These policies are model alternatives, not assumptions about all event-camera
hardware. The module omits per-pixel heterogeneity, threshold drift, shot/read
noise, saturation, background activity, multi-pole transfer, arbitration and
packet transport. It does not authenticate a physical device profile. Hardware
promotion requires independent measurements, raw capture digests, uncertainty,
and an accepted model-adequacy envelope.

Seven E94 tests cover ideal-limit equivalence, low-pass delay,
deferred/track refractory variants, invalid input, unresolved multiple
crossings and corner-frequency conversion. The full 65-test suite passed
focused GitHub Actions on commit `38d4cf9ffeacbd769c3fc2cac37ddafeac5a02bc`:
- `cargo fmt -- --check`: passed.
- `cargo test --offline`: 65 passed, 0 failed.
- Doc tests: 0 tests, successful.

Run: https://github.com/Luminous-Dynamics/mycelix/actions/runs/49766807274

## Per-pixel calibration adequacy gate (E95)

The calibration module also provides a non-compensatory held-out quality gate.
For the exact requested ROI, it requires one and only one quality record per
pixel. Each pixel must independently meet minimum ON and OFF held-out sample
counts, maximum normalized residual limits and minimum empirical interval
coverage limits. One failed polarity or pixel rejects the requested ROI; no
spatial average can compensate for it.

The validator checks caller-supplied metrics and exact ROI membership. It does
not compute residuals or predictive intervals, authenticate the raw held-out
capture, verify traceability of the standard or make a physical calibration
claim. It must be used after evidence verification and a frozen held-out
calibration protocol.

Ten E95 negative/positive tests have been authored for exact ROI coverage,
missing/duplicate/unexpected pixels, duplicate expected coordinates,
per-polarity sample counts, residual limits, empirical coverage, non-finite
metrics and invalid policy. They await a new focused CI run; the earlier 65-test
suite passed.
