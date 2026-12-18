# Agentic finite-game qualification harness

This standalone Cargo workspace compiles the exact production source files:

- `mycelix-workspace/sdk/src/agentic/game_theory.rs`
- `mycelix-workspace/sdk/src/agentic/game_theory_validation.rs`
- `mycelix-workspace/sdk/src/agentic/game_theory_verified.rs`

The harness declares these files through Rust `#[path]` modules; no production implementation is copied. It uses only the pinned Serde/Serde JSON dependencies and is intentionally isolated from the rest of the SDK and Holochain dependency graph so unrelated workspace failures cannot mask this qualification slice.

## Reproduce locally

The resolved dependency graph is committed in `Cargo.lock`. Run from this directory with Rust 1.96.1:

```bash
cargo +1.96.1 fmt --all -- --check
cargo +1.96.1 metadata --locked --format-version 1
sha256sum Cargo.lock
cargo +1.96.1 test --locked --all-targets
cargo +1.96.1 clippy --locked --all-targets -- -D warnings
```

Committed Cargo.lock SHA-256:

`60898d4e1e10d46abae9e8e6977b1e37f817b89f4d18df1eaeb1b5e8fbcf4034`

The GitHub Actions workflow asserts exact PR head and pinned Rust toolchain identity, checks the production source formatting, verifies the committed lock with `cargo metadata --locked`, executes tests and strict Clippy, and uploads a receipt containing exact source/fixture/lock digests.

## Evidence boundary

The harness qualifies structural validation and pure-strategy Nash analysis for finite normal-form games. It does not qualify the legacy mechanism heuristic API, mixed or Bayesian equilibrium, repeated/extensive-form games, real human behaviour, fairness, legitimacy, or legal enforceability.

The ordinary Mycelix CI workflow may be skipped by path filtering; the dedicated exact-source workflow is the qualification signal for this isolated component. A pass is not a full SDK/Holochain workspace build or production governance integration.

## Independent comparator

See [COMPARATOR_PROTOCOL.md](COMPARATOR_PROTOCOL.md). Nashpy 0.0.43 independently matched the expected pure-equilibrium labels of the four canonical fixtures; Gambit/OpenSpiel comparisons remain NOT_RUN.
