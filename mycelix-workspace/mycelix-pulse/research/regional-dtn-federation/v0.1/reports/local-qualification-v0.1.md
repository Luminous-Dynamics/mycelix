# Regional DTN Federation Profile v0.1 — Local Qualification

**Qualification date:** 2026-12-20  
**Result:** local reference suite passed; no network, operator or hardware qualification.

## Executed

| Check | Result |
|---|---:|
| `./run-tests.sh` | Exit 0 |
| Python unit/negative-control tests | **60/60 passed** |
| Draft 2020-12 schema self-validation | **3/3 passed** |
| Synthetic route composition | `ELIGIBLE_FOR_OWNER_BOOKING` |
| Synthetic three-owner booking result | `UNKNOWN_REQUIRES_RECONCILIATION` |
| Python compileall | Passed |
| Shell syntax check | Passed |

The partial-booking fixture holds the first owner resource, records a rejection from the passageway owner, and has no receipt from the final owner. The evaluator preserves the held resource and reports unknown/reconciliation required. It does not release or mark the route active.

## Local synthetic microbenchmark

A same-candidate comparison was run on Linux 6.18.64 / Python 3.13.5 (processor identification unavailable), seed `20261220`. Composition was measured separately from Pareto ranking. The ranking comparison used 30 interleaved repetitions per algorithm and asserted exact frontier equality on every repetition.

| Candidate routes | Composition p95 per route | Exhaustive rank p95 | Incremental skyline p95 | p95 speedup |
|---:|---:|---:|---:|---:|
| 64 | 2.73 ms | 2.58 ms | 1.12 ms | 2.30× |
| 256 | 2.62 ms | 25.03 ms | 10.46 ms | 2.39× |
| 1,024 | 2.33 ms | 314.66 ms | 44.35 ms | 7.09× |

This is a local Python microbenchmark over synthetic candidates, not an ION/SABR/IRF, commercial-network or SOTA comparison. The skyline remains worst-case quadratic when most candidates are non-dominated. Full data is in `reports/benchmark-comparison-v0.1.json`.

## Not executed / not claimed

- No live ION/SABR/CGR/IRF route computation or ION PR #111 test run.
- No CCSDS SMURF/SPDF request exchange or conformance test.
- No BPv7/BPSec wire encoding, custody-transfer interop or application-delivery test.
- No Mycelix owner-booking API call, durable owner journal, multi-process or multi-host resource contention test.
- No signature, certificate, revocation or credential-chain verification by this Python reference validator.
- No router/gateway actuation, packet transmission, contact execution, independent delivery measurement, RF/optical, satellite or physical path-diversity test.
- No performance comparison against SABR, ION CGR/IRF or commercial provider systems.

CI status is checked on the exact GitHub PR head; a queued/skipped workflow is not a pass.