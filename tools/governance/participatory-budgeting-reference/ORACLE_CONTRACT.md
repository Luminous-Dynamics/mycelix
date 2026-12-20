# External Oracle Contract — Pabulib and Pabutools

**Status:** optional benchmark adapters; not a runtime/product dependency.

## Pinned reference sources

| Oracle | Version | Exact source revision | License | What it establishes |
|---|---:|---|---|---|
| Pabulib Checker | 1.0.9 | `pabulib/checker@6aa5646c72c743b3cb9ab0f993fba9d91753b583` | MIT | `.pb` schema/consistency checks and its documented historical selection-rule checks. |
| Pabutools | 1.2.3 | `COMSOC-Community/pabutools@654111ee2adc370573edb772f718e1c5ac87cfe1` | GPL-3.0-or-later | Independent rule implementation, Cost_Sat semantics, and separately parameterized MES completion. |
| Pabulib file snapshot | snapshot | `pabulib/pabulib_files@433d5522e8c20f554695f7b18e8567405fcac4b5` | Per-dataset terms review required | Public discovery source and immutable Git history for `.pb` files. |

The runner verifies both distribution version and installed VCS `commit_id` from the distribution's `direct_url.json`. It will not run an oracle when the source revision cannot be attested from installation metadata. This is intentionally stricter than accepting any package with the same version string.

## Semantic comparison contract

### HFI v0.2 profile

- Approval ballots only.
- Single global discretionary budget.
- Equal virtual endowment per valid ballot.
- Cost_Sat interpretation: an approved project contributes project cost as that voter's additive satisfaction.
- Uncompleted MES.
- Exact rational arithmetic.
- Project order: highest effective vote count (`project_cost / equalized_payment_cap`), lowest project cost, highest initial approval count, then the HFI committed seeded lottery.

### Pabulib Checker

The pinned Checker source implements the approval equal-shares score as `project_cost / max_payment`, and breaks ties by lower cost then higher initial approval count. If a tie remains, the Checker reports that its tie-breaking failed instead of applying a lottery. Therefore HFI and Checker are aligned on the published score and first two tie-break stages, but the HFI final lottery is an explicit extension. A Checker-valid file is a format/consistency result, not proof of welfare, democratic legitimacy, or delivery.

### Pabutools

The pinned Pabutools `Cost_Sat` implementation returns the project's cost for an approved project and zero otherwise. Its `method_of_equal_shares` uses the Cost_Sat satisfaction profile and defaults to lexicographic tie-breaking. The external adapter records any difference from the HFI tie profile rather than describing the methods as equivalent.

Pabutools' `voter_budget_increment` is a separate iterated-completion mode. `None` means uncompleted MES; an increment of `1` is the Add1 comparator. HFI's profile is uncompleted MES. Add1 is emitted as a separate named comparison and never substituted for the HFI profile.

## Installation and execution

Install only in an isolated benchmark virtual environment. Do not add Pabutools to the Mycelix runtime or product dependency graph. Pabutools is GPL-3.0-or-later; the source adapter invokes it as an optional external research tool and does not vendor its code.

```sh
python3 -m venv .venv-oracles
. .venv-oracles/bin/activate
python -m pip install --upgrade pip
python -m pip install 'git+https://github.com/pabulib/checker.git@6aa5646c72c743b3cb9ab0f993fba9d91753b583'
python -m pip install 'git+https://github.com/COMSOC-Community/pabutools.git@654111ee2adc370573edb772f718e1c5ac87cfe1'

python benchmarks/run_external_oracles.py /path/to/reviewed-local-corpus \
  --checker --pabutools --pabutools-variant uncompleted --pabutools-variant add1 \
  --output /path/to/private/oracle-results.json
```

The runner makes no network request, downloads no dataset, and does not install dependencies. If an exact package version/source revision is absent, the corresponding oracle is reported as not installed or unverified and is not executed. A skipped oracle is not a pass.

## Data provenance and licensing

Public availability of a dataset does not establish redistribution permission. Do not commit or redistribute third-party `.pb` files until terms/license, provenance, privacy, voter disclosure, and purpose compatibility have been reviewed. Pabulib datasets may contain voter IDs, detailed ballot patterns, and optional voter attributes. Keep source material in an access-controlled local corpus unless publication rights and privacy review are explicit.

Use `corpus_manifest.example.json` as the required manifest shape. Every corpus entry should bind:

- canonical source URL, source repository, source path and exact source commit;
- Git blob SHA-1 plus SHA-256 of the retrieved bytes;
- retrieval timestamp with UTC offset;
- terms review status and reference;
- privacy review status and reference;
- institutional/experimental/synthetic classification.

Run the corpus harness with `--require-source-review` for a scored/public benchmark report. Entries with pending or excluded review states are not admitted. The runner does not publish voter IDs, ballot patterns, raw metadata comments, or voter-level demographics.

## Claim ceiling

- Checker PASS means the pinned Checker accepted the specific file under its own rules. It does not mean the HFI allocator is correct.
- Pabutools/HFI agreement on one dataset means the selected sets agreed under the exact input, Cost_Sat, completion, and tie policies used in that run. It does not establish the official historical rule unless those parameters and the original process are independently confirmed.
- A historical selected flag may reflect additional funding, offline ballots, manual screening, category caps, district sub-budgets, or custom procedures. Jaccard overlap is descriptive only.
- None of these tools establishes that a selected project was delivered, useful, equitable, or causally beneficial.
