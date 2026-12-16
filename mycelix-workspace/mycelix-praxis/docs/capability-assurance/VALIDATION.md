# Local validation

From the Mycelix repository root:

~~~bash
python -m pip install -r mycelix-workspace/mycelix-praxis/scripts/requirements-capability-assurance.txt
python mycelix-workspace/mycelix-praxis/scripts/validate_capability_assurance.py
rustfmt --edition 2024 --check mycelix-workspace/mycelix-praxis/crates/praxis-core/src/capability_assurance.rs
rustfmt --edition 2024 --check mycelix-workspace/mycelix-praxis/crates/praxis-core/src/attempt_receipt.rs
cargo test --manifest-path mycelix-workspace/mycelix-praxis/Cargo.toml -p praxis-core --bin praxis-attempt-receipt-verify -- --nocapture
cargo test --manifest-path mycelix-workspace/mycelix-praxis/Cargo.toml -p praxis-core attempt_receipt::tests -- --nocapture
cargo test --manifest-path mycelix-workspace/mycelix-praxis/Cargo.toml -p praxis-core capability_assurance::tests -- --nocapture

cd mycelix-workspace/mycelix-praxis/pilot-labs/linux-admin
python3 -m unittest discover -s scripts -p 'test_*.py' -v
nix build .#linux-admin-vm --no-link --print-build-logs
nix build .#checks.x86_64-linux.linux-admin-runtime --no-link --print-build-logs
python3 scripts/emit_environment_binding.py > environment-binding.json
~~~

Expected contract/fixture output:

- all five Draft 2020-12 schemas are valid;
- the four semantic fixtures pass schema and Python semantic checks;
- the additional attempt-receipt fixture passes schema validation only (its signature/event hashes are placeholders);
- the existing thirty-eight deliberate capability-contract negative controls are rejected;
- the 33 native Rust attempt-receipt tests verify event digests, nonce binding, monotonic ordering, offline launch policy, producer-phase ordering, invalidated lifecycle prefixes, artifact-byte bundles, Ed25519 signatures and receipt-to-manifest binding/custody gates;
- the native verifier CLI has parser tests for explicit trust roots, duplicate/missing artifact mappings and strict Ed25519 public-key hex.

The native Rust module lives in the existing praxis-core crate. It deserializes and validates the v1 assessment contract, evidence manifest, holder-authorized challenge request and non-issuable capability envelope. Evidence manifests bind attempts to an environment/runtime profile, blueprint version and digest, task version, and tool-policy version; digest strings are shape-checked and cross-document references are compared, not cryptographically recomputed. Envelope claims are bound to exact criteria, evidence references, full taxonomy review provenance, exact environment/runtime bindings, and the complete contract performance-condition set; issuer and assessor authority remain explicitly unverified. It explicitly invalidates infrastructure-failed or integrity-compromised attempts and abstains when attempt validity is unknown.

At code-bearing head `fc723c699dd7d76a3c3e7f153d72ef069a81af86`, [Praxis Capability Assurance run #49823733281](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49823733281) passed: 5 schemas valid, 38 contract negative controls rejected, rustfmt passed, 4 CLI tests, 33 attempt-receipt tests and 27 capability-assurance tests passed.

The matching [Praxis Linux Administration Pilot Lab run #49823733056](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49823733056) has passed Python/shell checks, Nix flake evaluation, static isolation assertions and production VM build. Its booted guest recovery check is in progress; production QEMU/QMP topology inspection and smoke artifact upload are still pending. A previous run at head `411792343945f7ae5e0103157aa5d9af5b5156bf` passed the booted guest recovery test, observing the seeded `203/EXEC` failure, applying a runtime-only `ExecStart` repair, and checking health response, loopback binding, service identity, effective systemd hardening and service-mount-namespace path boundaries. That run advanced to production QEMU host-observation, but no completed production-smoke receipt is yet claimed. Neither the NixOS test harness nor the unsigned QEMU smoke report is candidate evidence or a signed attempt receipt.

The native decision path is authoritative for its Rust callers; the Python helper remains a CI schema/fixture cross-check. The attempt-receipt verifier uses a fixed v1 typed-JSON signing profile with explicit domain separation; this is not W3C RDFC or general-purpose JCS. Artifact hashes are recomputed only when the verifier is given the actual artifact bytes. The preferred Rust `verify_integrity` function requires both a caller-selected trusted supervisor key ID/public key and the exact artifact byte set. The contract-aware `verify_against_manifest` function additionally requires the source `AssessmentContract`, validates the Evidence Manifest, checks exact attempt/environment binding, and requires one `EnvironmentRecord` artifact in `IndependentCustodian` scope whose digest matches the stored receipt bytes. Invalidated attempts cannot carry graded criterion outcomes. The `praxis-attempt-receipt-verify` CLI accepts `--receipt`, `--key-id`, `--public-key-hex`, and repeated `--artifact ID=FILE` options. It does not implement supervisor key custody, trust distribution/rotation, issuer/assessor authority, or host-side capture; the manifest-binding API is not yet wired into a durable capture pipeline or Holochain coordinator.

Example invocation (replace the key and file paths with values from an independently managed trust policy):

~~~bash
cargo run --manifest-path mycelix-workspace/mycelix-praxis/Cargo.toml -p praxis-core --bin praxis-attempt-receipt-verify -- \\
  --receipt attempt-receipt.json \\
  --key-id pilot-supervisor-key-v1 \\
  --public-key-hex 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef \\
  --artifact host-launch=artifacts/host-launch.json \\
  --artifact guest-observation=artifacts/guest-observation.json
~~~
 The Linux pilot also contains a standard-library Python build adapter that emits the environment binding from the actual Nix closure metadata and versioned task/policy source set. Unit tests cover the metadata normalizer. The collector is not an independent authority or assessor, and it does not attest candidate performance. The Rust implementation is not yet wired into the Holochain zomes or production issuance path. Credential issuance is unconditionally held until proof verification, issuer and assessor authority, credential status, and a separately audited issuer adapter are implemented and tested.

A green schema or Rust test does not establish that a credential signature is valid, that an issuer or assessor is accredited, that a human actually performed the task, that an assessment is psychometrically valid, or that the Holochain credential zome is production-ready. These are separate assurance obligations.
