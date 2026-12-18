# ORSE-18 dependency core

This crate contains the deterministic, host-independent OIRB independence-profile validator and ORSE-18 typed dependency evaluator.

It is intentionally separate from the Holochain SDK crate so the Knowledge WASM app can use the exact same Rust evaluator without importing SDK custom-randomness, signing or runtime dependencies.

Runtime dependencies are limited to `serde` and `thiserror`. The crate:
- validates the base evidence-independence profile;
- validates typed graph/policy bindings, attestation observations and claim evaluation time;
- constructs claim-scoped origin conflict pairs from shared required failure modes;
- reports a selected conflict-free origin set, lower/upper bounds, exactness and search effort;
- preserves unresolved, unverified, partial and out-of-scope states rather than guessing.

It does **not** verify signatures, resolve issuer identities, fetch evidence, establish physical truth, calculate statistical independence or make authorization decisions. Those observations must come from separately reviewed adapters.

The SDK keeps its stable public paths under `mycelix_sdk::dkg` by re-exporting this crate. Browser clients should depend on `mycelix-orse18-core` directly.
