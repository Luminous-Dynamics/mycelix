# Agentic finite-game qualification harness

This standalone Cargo workspace compiles the exact production source files:

- `mycelix-workspace/sdk/src/agentic/game_theory.rs`
- `mycelix-workspace/sdk/src/agentic/game_theory_validation.rs`
- `mycelix-workspace/sdk/src/agentic/game_theory_verified.rs`

It declares the exact SDK files through Rust `#[path]` modules; no production implementation is copied into the harness. The harness has only the serde derive dependency. It is intentionally isolated from the rest of the SDK and Holochain dependency graph so unrelated workspace failures cannot mask this qualification slice.

## Local commands

From this directory:

```bash
cargo fmt --all -- --check
cargo generate-lockfile
cargo test --locked --all-targets
cargo clippy --locked --all-targets -- -D warnings
```

## Evidence boundary

The harness tests structural validation and pure-strategy Nash analysis for finite normal-form games. It does not qualify the legacy mechanism heuristic API, mixed or Bayesian equilibrium, repeated/extensive-form games, real human behaviour, fairness, legitimacy, or legal enforceability.

The dedicated workflow generates and uploads its resolved Cargo.lock, its SHA-256, exact source/fixture blob identities, test and Clippy logs, and a qualification receipt for each exact PR head. The lock remains per-run evidence; it is not committed as a long-term workspace lock.

## Independent comparator

See [COMPARATOR_PROTOCOL.md](COMPARATOR_PROTOCOL.md) for the exact Gambit/OpenSpiel cross-check contract, expected canonical equilibrium sets, metamorphic controls, and the required `MATCH` / `MISMATCH` / `UNSUPPORTED` / `NOT_RUN` result receipt. Nashpy 0.0.43 `support_enumeration` independently matched the expected pure-equilibrium labels for all four canonical fixtures. This checks fixture labels, not the Mycelix implementation. Gambit/OpenSpiel comparisons remain NOT_RUN.


## Exact-head qualification result — 18 December 2026

The dedicated workflow passed on commit `5fac693f3c91ef7f1f46c1abfa93e7fa8ca7b2a8`:
- pinned rustc 1.96.1 identity and exact production-source formatting;
- 31 tests passed (30 unit + 1 canonical-fixture integration), 0 failed;
- strict Clippy with `-D warnings` passed;
- exact-source receipt and lock/test/Clippy artifacts uploaded.

Run: https://github.com/Luminous-Dynamics/mycelix/actions/runs/50195042254  
Artifact: https://github.com/Luminous-Dynamics/mycelix/actions/runs/50195042254/artifacts/17181198905  
Archive SHA-256: `34fb6c403195186c801f2647ea8853432997dfc912c925ffa81ce6e1db414162`

Claim ceiling: isolated finite-game validator and pure-strategy Nash analysis only. This is not a full SDK/Holochain workspace test, production governance integration, mechanism-property proof, mixed/Bayesian/repeated/extensive-form result, or human/field validation.
