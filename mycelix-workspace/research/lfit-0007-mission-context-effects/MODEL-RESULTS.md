# LFIT-0007 local reference-model results

**Date:** 2026-12-17  
**Scope:** Python reference model and collector-side inventory prototype only.

## Final local validation

- 77/77 unit tests passed on the final reference model.
- 20 distinct `PYTHONHASHSEED` runs will be recorded against the exact final 77-test revision after the final repeatability batch.
- The suite includes a deterministic 50,000-effect resource-vector conservation trajectory. This is one seeded scenario, not 50,000 independent mission corpora.
- 11 JSON files parsed.
- 4 Draft 2020-12 schemas passed meta-schema validation.
- 5 fixtures passed schema/format validation, including verified and missing context-attestation envelopes.
- Python compilation passed for the model, collector, tests and verifier.
- Cross-artifact verification confirmed required step-up bindings and the signed `inventory_complete` claim.

## Implemented reference properties

- Mission contracts bind principal, approved tools, targets, destinations, effect classes, data classification, outcome contract, lifetime and non-fungible vector budget.
- Context origin taint and attestation integrity remain separate axes.
- Verified context admission requires complete inventory plus a canonical active-context root.
- Root artifacts have opaque source-origin references; derived artifacts cannot redeclare origin and inherit taint through explicit parent edges.
- Collector content root is independent of attestation metadata; the collector attestation payload is separately committed.
- Parent context inventories must be same-mission, verified, complete, current and non-rollback relative to child epoch and mission/policy version. Active-context roots bind exact mission and policy versions.
- Step-up receipts bind exact mission/policy/outcome, context, plan, target, destination, effect/data class, resource vector, approver and issuer claims.
- Effect authority cannot outlive mission or context-attestation validity.
- Every invocation, including reads, consumes an effect-count unit; unknown outcomes retain vector reservations.

## Not executed / not claimed

- No Rust/Cargo build, rustfmt, clippy or Nix build: these tools are absent from the execution environment.
- No TLC/Apalache model-check: the model checker is absent. The TLA+ file is a formalization sketch only.
- No PostgreSQL serializable-concurrency, snapshot-rollback, lease-expiry or failover test.
- No live context collector connected to Symthaea/Platform runtime; the collector is a Python prototype and its completeness flag is a claim that production instrumentation must substantiate.
- No Xenia signature/HSM/TPM, runtime-attestation, key-rotation or anti-rollback test.
- No live Prism, MCP, A2A, OAuth or provider-adapter enforcement test.
- No mission-compiler semantic evaluation, human-approval quality evaluation, production latency or throughput measurement.
- No differential-privacy accountant guarantee; `privacy:accountant_invocation_count` is a reservation unit only.

All benchmark values in `BENCHMARKS-v0.7.json` are targets, not results. The repository PR is a research/specification proposal, not a production security certification.