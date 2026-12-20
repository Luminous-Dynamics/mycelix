# Changelog

## v0.1 — 2026-12-20

- Added regional offer, route request and owner booking receipt schemas (Draft 2020-12).
- Added fixed-route composition validator for time scale, plan/evidence freshness, digest/scope binding, region/boundary continuity, payload serialization, volume, uncertainty and deadline.
- Added Pareto-frontier logic over arrival, uncertainty, price, energy, bytes, metadata exposure and relay burden; no weighted scalar score.
- Added structurally bound owner booking receipt reconciliation, including partial holds and ambiguous/missing receipts.
- Added a three-region synthetic route and partial-booking fixture.
- Added research/benchmark profile for CCSDS SABR, ION CGR/IRF, CCSDS SMURF/SPDF, BPv7 custody and Mycelix existing owner work.
- Added 60 unit/negative-control tests, including seeded exhaustive-vs-incremental Pareto equivalence and mixed-currency rejection.
- Added an interleaved, same-candidate Pareto benchmark comparing the exhaustive all-pairs oracle with an incremental skyline implementation; exact frontier equality is asserted at every scale.
- Added a small-set exhaustive path (up to eight candidates) and fail-closed rejection of mixed currencies before Pareto ranking.

All evidence and booking signatures remain unverified by the reference code. No live network protocol, resource owner or device adapter was implemented.