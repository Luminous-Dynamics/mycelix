# LFIT-0006 local reference-model results

**Date:** 2026-12-17  
**Environment:** Python 3.13.5; local reference model only.

## Results

- 30/30 unit tests passed.
- 20/20 repeat runs passed under distinct PYTHONHASHSEED values (30 tests each).
- 25,000 randomized effect trajectories across 25 child grants passed budget-conservation assertions after each mutation.
- JSON Schema meta-validation and concrete fixture validation passed with JSON Schema Draft 2020-12.
- Python compilation and JSON parsing passed.

The clone-snapshot test is intentionally expected to demonstrate the failure: two independent copies each consume the same proof. Its passing test result means the counterexample was reproduced, not that clone safety was achieved.

## Not tested

Rust/Cargo build, PostgreSQL SQL concurrency, real database failover, TLA+/Apalache, live cloud provider conformance, TPM/HSM non-exportability, anti-rollback, and production latency/throughput were not run. No benchmark target is being reported as achieved.

The executable Python model and randomized stress harness are included in the accompanying local LFIT-0006 research archive. The GitHub change is deliberately a research/specification PR, not a production code merge.
