# Validation Record — Mycelix Participatory Budgeting Reference v0.2

**Validation date:** 2026-12-16  
**Source baseline:** Luminous-Dynamics/mycelix@85e00d2a225169e878032b14357f43b723dd4657  
**Scope:** local reference-tool tests and two checked-in fixtures only.

## Executed locally

| Gate | Result | Interpretation |
|---|---|---|
| SHA-256 manifest | PASS | All 12 listed local files match SHA256SUMS.txt. |
| make test | PASS | 48 unit tests passed. |
| make compile-check | PASS | Python compileall completed for the module, benchmark scripts and tests. |
| make benchmark-example | PASS | 2 local fixtures discovered, 2 processed, 0 rejected. |
| External Pabulib Checker | NOT RUN | Distribution pabulib-checker==1.0.9 at exact Git revision is not installed. |
| External Pabutools | NOT RUN | Distribution pabutools==1.2.3 at exact Git revision is not installed. |
| Public Pabulib corpus | NOT RUN | No third-party corpus files were imported; per-dataset rights and privacy review has not been completed. |
| Mycelix Rust/Holochain integration | NOT RUN | No Rust, DNA, zome, or live governance/finance behavior was changed in this tranche. |

The two .pb fixtures are one synthetic HFI known-answer example and one Pabulib format example. They are not a representative public corpus and do not support a population-level or SOTA claim.

## External oracle status probe

The pinned oracle runner was invoked against the two local fixtures with Checker and Pabutools uncompleted/Add1 comparisons requested. It made no network requests and installed no packages.

Observed statuses:

- pabulib-checker:not_installed: 2
- pabutools:not_installed: 4

These are skipped/unavailable oracle runs, not passes. They must be rerun in a benchmark environment with the exact pinned versions and VCS revisions installed.

## Claim ceiling

This validation establishes only that the local pure-Python reference implementation passes its current authored unit suite, compiles, processes its two checked-in fixtures, and verifies its declared local source hashes.

It does not establish:

- correctness against Pabulib's public corpus;
- agreement with the official Checker or Pabutools;
- exact reproduction of any municipal historical outcome;
- real-world fairness, legitimacy, welfare or causal impact;
- equal-civic constitutional legitimacy;
- Finance acceptance, capacity reservation, payment settlement or project delivery;
- production readiness or deployment safety.
## Focused GitHub Actions workflow

A path-scoped workflow was added at `.github/workflows/participatory-budgeting-reference.yml`. It runs checksum verification, the 48-test suite, compileall and the two local fixtures. The first workflow run (`49859542789`) was queued at the time this record was updated; no CI pass is claimed here.
