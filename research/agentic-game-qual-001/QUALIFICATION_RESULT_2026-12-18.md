# Agentic finite-game qualification result — 18 December 2026

**Status:** dedicated exact-source harness PASS  
**PR:** #6814  
**Issue:** #6813  
**Exact subject commit:** `5fac693f3c91ef7f1f46c1abfa93e7fa8ca7b2a8`

## Workflow

- Run: [Agentic Game Qualification 001 #50195042254](https://github.com/Luminous-Dynamics/mycelix/actions/runs/50195042254)
- Result: success
- Rust toolchain: `rustc 1.96.1 (31fca3adb 2026-06-26)`
- Exact production-source rustfmt: pass
- Isolated Cargo dependency resolution and lock receipt: pass
- Tests: **31 passed, 0 failed** (30 unit tests + one canonical fixture integration test)
- Strict Clippy (`--all-targets -- -D warnings`): pass
- Qualification receipt: emitted and included in workflow artifact.

## Artifact

- Artifact ID: `17181198905`
- [Download/view workflow artifact](https://github.com/Luminous-Dynamics/mycelix/actions/runs/50195042254/artifacts/17181198905)
- Artifact archive SHA-256: `34fb6c403195186c801f2647ea8853432997dfc912c925ffa81ce6e1db414162`
- Validator source blob: `07fb52c2614ab37f5d7aa4b53107ee7ef585eaa3`
- Solver source blob: `331756b13cf957af5281c85d15dae5ca9ae51865`
- Canonical fixtures SHA-256: `0474863bca2db6aa44963b7076a5efc3929c253df040d6ba45c1ab974c245c34`
- Isolated Cargo.lock SHA-256: `60898d4e1e10d46abae9e8e6977b1e37f817b89f4d18df1eaeb1b5e8fbcf4034`

## Scope

The exact SDK source files were compiled through Rust `#[path]` module declarations in the isolated harness. No production implementation was copied. The result qualifies only the additive finite normal-form validation and pure-strategy Nash analysis under declared legal strategies, complete finite payoff tables, explicit tolerance and profile limits.

It does **not** establish:
- full Mycelix SDK/Holochain workspace compilation or integration;
- production governance/treasury authorization;
- budget balance or individual rationality;
- DSIC/BIC, Sybil resistance, collusion/coalition-proofness;
- mixed/Bayesian/repeated/extensive-form equilibrium;
- human behavioral validity, fairness, legitimacy or legal enforceability.

The ordinary Mycelix CI workflow was skipped by path/draft filtering and is not counted as a pass.

## Independent comparator boundary

Nashpy 0.0.43 independently matched all four canonical expected pure-equilibrium labels. This is a reference check of fixture labels. Gambit/OpenSpiel comparisons remain NOT_RUN.
