# Validation Record — Mycelix Participatory Budgeting Reference v0.2

**Validation date:** 2026-12-16  
**Source baseline:** Luminous-Dynamics/mycelix@85e00d2a225169e878032b14357f43b723dd4657  
**Validated PR head:** `6e504bac2257c24fe2f0529d9dbc81c7b1af01f8`  
**Scope:** pure-Python reference tool, checksum manifest, and two checked-in fixtures only.

## Focused GitHub Actions qualification

Workflow: `.github/workflows/participatory-budgeting-reference.yml`  
Pull-request run: [run #8](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49867001150)  
Push run: [run #7](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49866989349)

| Gate | Result | Evidence |
|---|---|---|
| SHA-256 manifest | PASS | `sha256sum --check SHA256SUMS.txt`; all 12 listed package files passed. |
| Unit tests | PASS | 48 tests, 0 failures. |
| Python compile check | PASS | `compileall` completed for the allocator, benchmark scripts and tests. |
| Local-fixture benchmark | PASS | 2 `.pb` files discovered, 2 processed, 0 rejected. |
| Overall pull-request job | PASS | All seven qualification steps succeeded. |

### Checksum failure and correction

The first focused run failed at the checksum gate because the manifest still contained the SHA-256 of the pre-upload local source, rather than the exact committed GitHub file bytes. The committed source blob was fetched, its UTF-8 SHA-256 was recomputed, and the manifest was updated to bind to those exact committed bytes. The subsequent PR run passed checksum verification, the full test suite, compile check and fixture run. No test was weakened or skipped to obtain the passing result.

## External oracle status

The pinned oracle runner was invoked against the two local fixtures with Checker and Pabutools uncompleted/Add1 comparisons requested. It made no network requests and installed no packages.

Observed statuses:

- `pabulib-checker:not_installed`: 2
- `pabutools:not_installed`: 4

These are skipped/unavailable oracle runs, not passes. They must be rerun in a benchmark environment with the exact pinned versions and VCS revisions installed.

## Public corpus status

Not run. No third-party dataset files were imported. Per-dataset source, license/terms, privacy, voter-disclosure and experimental-status review remains required before a corpus can be scored or redistributed.

The two `.pb` fixtures are one synthetic HFI known-answer example and one Pabulib format example. They are not a representative public corpus and do not support a population-level or SOTA claim.

## Integration status

No Rust, DNA, zome, live Governance, Finance, payment or settlement behavior was changed in this tranche. The code is an offline research/benchmark reference only.

## Claim ceiling

This validation establishes only that the committed pure-Python reference implementation passes its 48-test authored suite, compiles, processes its two checked-in fixtures, and verifies its declared source hashes under the focused GitHub Actions workflow.

It does not establish:

- correctness against Pabulib's public corpus;
- agreement with the official Checker or Pabutools;
- exact reproduction of any municipal historical outcome;
- real-world fairness, legitimacy, welfare or causal impact;
- equal-civic constitutional legitimacy;
- Finance acceptance, capacity reservation, payment settlement or project delivery;
- production readiness or deployment safety.
