# OIRB v0.5 — Mycelix Evidence Independence

This directory contains the first repository-native OIRB v0.5 contribution.

## Implemented on this branch

- SDK module: `mycelix-workspace/sdk/src/dkg/independence.rs`
- SDK export: `mycelix-workspace/sdk/src/dkg/mod.rs`
- Confidence-score documentation clarification: `mycelix-workspace/sdk/src/dkg/confidence.rs`
- Knowledge app epistemic limitation clarification: `mycelix-knowledge/README.md`

The new API is opt-in and orthogonal to the existing weighted heuristic. It requires an exact target claim digest; the configured verifier must authenticate evidence, bind it to that proposition, and canonicalize aliases/common-origin copies. Every verified assertion is classified as `Supports`, `Refutes`, `Mixed`, `Contextual` or `Unclear`: only supporting origins count toward the support lower bound, while counterevidence remains separately visible. Any supplied upper bound must be a verified cap on possible supporting origins—not merely total source records—and must be authenticated against the claim digest, numeric cap, evidence reference and lineage-coverage declaration. A sufficient support count is not a truth verdict.

## Documents

- [Evidence Independence RFC](EVIDENCE_INDEPENDENCE_RFC.md)
- [Benchmark and industry plan](BENCHMARK_AND_INDUSTRY_PLAN.md)
- [Luminous integration map](INTEGRATION_MAP.md)
- [External references](REFERENCES.md)
- [Follow-up source audit](FOLLOW_UP_AUDIT.md)
- [Frozen synthetic fixtures](independence_cases.jsonl)

## Qualification

The module contains 25 Rust unit tests, retains metadata-only per-assertion evidence receipts (including unverified and invalid assertions), and exports a schema-v1 profile converter matching Symthaea's shared DTO, but Rust formatting/compilation/tests must run in the pinned Nix development environment before merge. The production verifier adapter and Knowledge hApp `get_truth` integration are not included. No claim-level truth proof or SOTA superiority is asserted.
