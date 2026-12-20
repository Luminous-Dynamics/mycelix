# Regional DTN Offer Federation v0.1 — Release Manifest

**Date:** 2026-12-20
**Release type:** research/conformance reference package
**Qualification report:** `reports/local-qualification-v0.1.md`

## Payload

- Draft 2020-12 schemas for regional offers, route requests and owner booking receipts.
- Python reference validator and deterministic synthetic fixture generator/evaluator.
- 60 unit/negative-control tests, including seeded Pareto-equivalence and mixed-currency controls.
- Three-region partial-booking fixture and machine-readable evaluation.
- Interleaved same-candidate exhaustive-vs-incremental Pareto benchmark, with raw JSON results.
- Regional federation architecture profile and benchmark plan.
- Source mapping to Mycelix existing issues/owners and a path-scoped GitHub Actions workflow.

## Qualification results

- Local `bash run-tests.sh`: **60/60 passed** with `ResourceWarning` treated as an error.
- Draft 2020-12 schema self-validation: **3/3 passed**.
- JSON files in the local release tree: **16 parsed**.
- The synthetic route is `ELIGIBLE_FOR_OWNER_BOOKING`; partial owner outcomes are `UNKNOWN_REQUIRES_RECONCILIATION`.
- Local synthetic Pareto comparison at 64/256/1,024 candidates showed exact frontier equivalence and 2.30×/2.39×/7.09× p95 speedups for optimized Pareto dispatcher vs exhaustive oracle on this host. At 256 candidates, optimized Pareto p95 was 10.46 ms; at 1,024 it was 44.35 ms. This is not a network/SOTA performance claim.
- No full Cargo workspace, live ION/SABR/CGR/IRF, SMURF/SPDF, BPv7, router, physical or provider test was executed.

## Claim limits

This is not a production router, route optimizer, resource booking ledger, cryptographic verifier, BPv7 implementation or service provider. Signature/credential checks are references for trusted adapters; route/plan digests do not attest to undisclosed physical topology or actual execution. The Pareto skyline remains worst-case quadratic when most candidates are non-dominated. No performance superiority over SABR, ION, commercial systems, or physical path independence is claimed.
