# OIRB v0.5 — Mycelix Evidence Independence

This directory contains the first repository-native OIRB v0.5 contribution.

## Implemented on this branch

- SDK module: `mycelix-workspace/sdk/src/dkg/independence.rs`
- SDK export: `mycelix-workspace/sdk/src/dkg/mod.rs`
- Confidence-score documentation clarification: `mycelix-workspace/sdk/src/dkg/confidence.rs`
- Knowledge app epistemic limitation clarification: `mycelix-knowledge/README.md`

The new API is opt-in and orthogonal to the existing weighted heuristic. It requires an exact target claim digest; the configured verifier must authenticate evidence, bind it to that proposition, and canonicalize aliases/common-origin copies. Any supplied upper bound must also be authenticated against the claim digest, numeric cap, evidence reference and lineage-coverage declaration. Only verified canonical origins count, and unverified/invalid upper bounds cannot prove insufficiency.

## Documents

- [Evidence Independence RFC](EVIDENCE_INDEPENDENCE_RFC.md)
- [Benchmark and industry plan](BENCHMARK_AND_INDUSTRY_PLAN.md)
- [Luminous integration map](INTEGRATION_MAP.md)
- [External references](REFERENCES.md)
- [Follow-up source audit](FOLLOW_UP_AUDIT.md)
- [Frozen synthetic fixtures](independence_cases.jsonl)

## Qualification

The module contains Rust unit tests, but Rust formatting/compilation/tests must run in the pinned Nix development environment before merge. The production verifier adapter and Knowledge hApp `get_truth` integration are not included. No claim-level truth proof or SOTA superiority is asserted.
