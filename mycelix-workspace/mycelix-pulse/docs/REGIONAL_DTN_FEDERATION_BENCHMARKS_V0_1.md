# Regional DTN Federation Benchmark Plan v0.1

All thresholds below are proposed qualification targets, not achieved field results. The v0.1 Python suite is a structural/reference test, not an industry performance benchmark.

## Baselines to pin

1. **CCSDS 734.3-B-1 SABR**: use the native route algorithm for scheduled-contact, earliest-arrival/volume-constrained routing. LCF is not a replacement or an assertion of faster SABR route computation.
2. **ION CGR**: pin ION commit, contact-plan fixture, configuration and route result. Compare native regional route production to the offer adapter.
3. **ION IRF**: pin `nasa-jpl/ION-DTN` PR #111 head `3393019454273f0ac49dd18fa89baffbb5fbb0b4` or later merged/current revision. The head inspected 2026-12-20 had no GitHub combined status entries and no workflow runs returned. Reproduce its `tests/irf` scenarios before using any result as a baseline.
4. **Owner booking**: compare with the owner's current ERP/MES/mission resource booking system and Mycelix #7119 exact-head owner-side booking semantics. LCF must not replace local owner authority.
5. **CCSDS service management**: test SMURF/SPDF adapters against the applicable CCSDS 902.9-B-1 request types and 902.4-B-1 package/resource semantics. Preserve standard version and mapping-loss metadata.

## Release-blocking correctness gates

| Metric | Proposed gate | Evidence required |
|---|---|---|
| Offer issuer/scope binding | 100% reject wrong issuer, scope, digest, expired evidence and stale plan controls | Frozen negative corpus and exact verifier version |
| Bridge membership/authorization | 100% reject wrong operator, region pair, membership epoch and expired authorization | Membership churn, revocation and replay fixtures |
| Time semantics | 100% reject mixed time scales unless an explicit qualified converter is supplied | UTC/TAI/GPS/DTN-epoch controls with uncertainty |
| Service-window feasibility | Zero accepted payloads that exceed byte volume, serialization time, clock margin or deadline | Independent arithmetic oracle, exact unit tests |
| Failure-domain honesty | Zero promotion to independent solely from ASN/operator/region/offer count | Ground-truth physical dependency corpus and independent appraisal |
| Owner capacity | Zero overbooking in the owner authority under its declared concurrency/crash model | Owner-side #7119 exact-head concurrency, restart and storage durability test |
| Partial outcome truthfulness | Zero false rejection/false success when one hold exists and another owner is unknown | Crash after durable hold and before acknowledgement; exact read-only reconciliation |
| Receipt correctness | Zero acceptance of mismatched transaction/route/offer/resource revision/owner | Mutation tests and owner signature verification |
| Activation/delivery | Zero `HELD_NOT_ARMED` → forwarding or delivery promotion | Independent device read-back and recipient receipt tests |

## Multi-objective routing quality

Apply hard constraints first (eligibility, exact route continuity, deadline, contact volume, owner resource admission, authority, expiry, protocol support). On feasible candidates, retain a Pareto frontier over:

- predicted arrival time and p95/p99 delivery-by-deadline;
- transit/clock/OWLT uncertainty;
- money, energy, bytes forwarded;
- metadata exposure and privacy policy;
- peer/relay burden and fairness;
- measured common-cause failure exposure, only when supported by calibrated evidence.

Do not collapse these into a weighted scalar that permits a faster route to compensate for unauthorized access, a privacy violation or resource overbooking. Unknown dimensions remain unknown. Compare only candidates with compatible currency, unit, time-scale and evidence profiles.

## Proposed performance screen

Reuse the existing Pulse routing agenda's candidate-ranking screening target as a starting point: p95 <=10 ms for 64 candidate offers and <=40 ms for 256 candidates on a pinned reference machine. This is a proposed target for a pure composition/ranking slice, not a network or provider SLA. Report p50/p95/p99, CPU, RSS, allocations, offers examined and Pareto-frontier size.

Scale points: 3, 10, 64, 256 and 1,024 offers; 2, 3, 5, 10 and 20 regions; 1, 2, 4 and 8 passageway alternatives; payload sizes 1 KiB, 64 KiB, 1 MiB, 16 MiB and the offered maximum.

## Resilience and outcome metrics

- Message/file delivery probability by deadline, not relay acceptance or custody alone.
- p50/p95/p99 time to verified recipient receipt and to application processing, reported separately.
- Reconciliation time after owner response loss, bridge withdrawal, contact cancellation and partition heal.
- Fraction of reserved resource-time stranded by partial/unknown owner outcomes; never optimize this by unsafe auto-release.
- False bridge authorization, stale membership acceptance, false path independence and duplicate user-visible effects (all target zero).
- Per-operator/per-relay burden, fairness and starvation; record Jain fairness as a diagnostic rather than a universal substitute for policy.
- Metadata inference success by observer vantage, plus volume/timing/price side-channel leakage.

## Comparative delivery targets

Use the existing routing agenda's preregistered resilience goals where workload/profile match: target at least +20% relative verified-delivery success under designated resilience scenarios against the preferred baseline, with no more than a 2-percentage-point regression in stable-network delivery success. This applies to the end-to-end routing evaluation, not just route composition time. Reuse its seeded workload strategy (30 independent seeds × 10,000 messages) and hold out complete outage episodes/topologies rather than random individual packets from the same outage.

## Statistical discipline

- Pin source SHA, ION/SABR revisions, kernel, contact plan, plan/evidence digests, owner booking revision, toolchain and scenario corpus.
- Use matched topologies and workload traces; randomize run order and repeat independent seeds.
- Report raw traces, p50/p95/p99, confidence intervals, failure episodes, exclusions and negative controls.
- Split train/holdout by full outage episode or topology, not message rows.
- Distinguish synthetic, emulated, lab, field and production evidence.
- A queued/skipped workflow is not a pass. Any surviving critical safety mutant invalidates the qualification.


## Local synthetic microbenchmark — 2026-12-20

The validator uses an optimized Pareto dispatcher: exhaustive all-pairs for up to eight candidates, then an incremental skyline for larger sets. It is compared with the original exhaustive definition on the same composed candidate set. Every 30-repetition comparison asserts exact frontier ID equality.

Observed on one Linux 6.18.64 / Python 3.13.5 host (processor identification unavailable; seed `20261220`):

| Candidate routes | Composition p95 per route | Exhaustive rank p95 | Incremental skyline p95 | p95 speedup |
|---:|---:|---:|---:|---:|
| 64 | 2.73 ms | 2.58 ms | 1.12 ms | 2.30× |
| 256 | 2.62 ms | 25.03 ms | 10.46 ms | 2.39× |
| 1,024 | 2.33 ms | 314.66 ms | 44.35 ms | 7.09× |

At these host conditions, the pure ranking slice meets the proposed p95 screen at 64 candidates (≤10 ms) and 256 candidates (≤40 ms). This is **one local synthetic microbenchmark** and must not be presented as a network, provider, ION/SABR/CGR/IRF or SOTA comparison. The candidate offer distribution and Python implementation are specific to this fixture. Worst-case Pareto complexity remains quadratic when most candidates are non-dominated. The 1,024-candidate p95 is 44.35 ms; no 1,024-candidate target was declared. The 10-candidate p95 sample was noisy and slower than exhaustive, although p50 was 1.32× faster, so no small-set p95 benefit is claimed. The exhaustive and incremental algorithms produce exactly matching frontier IDs for each measured set.

Raw result: `reports/benchmark-comparison-v0.1.json`. Reproduce with:

```bash
python3 tools/bench_route_composition.py --counts 3,10,64,256,1024 --repeats 3 --output reports/benchmark-comparison-v0.1.json
```

Treat timings as screening data only; repeat on pinned reference hardware and CI, and use operator/ION traces before adopting an SLO.
