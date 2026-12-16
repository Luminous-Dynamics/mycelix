# Mycelix Participatory Budgeting Reference Tool v0.2

**Status:** research/benchmark tooling only; not a production allocation authority.
**License:** Apache-2.0, under the repository root license.

This bounded reference tool is the first executable slice for [CIV-GOV-PB-001 / #5996](https://github.com/Luminous-Dynamics/mycelix/issues/5996). It contains a strict Pabulib approval/single-global-budget subset parser, exact-rational approval-MES using the Cost_Sat satisfaction profile, two descriptive greedy baselines, a pinned algorithm profile, source-manifest validation, local synthetic fixtures, tests, and optional separately pinned external oracle adapters.

It is deliberately not a second Governance zome or Finance ledger. Outputs are counterfactual benchmark recommendations; they do not authorize a proposal, allocate real funds, reserve Finance capacity, or prove delivery, welfare, legitimacy or causal impact.

## Run the local reference tool

Requires Python 3.11+; the parser, allocator, corpus runner and unit tests use only the Python standard library.

```sh
make test
make benchmark-example
```

The repository also includes a path-scoped GitHub Actions workflow at
`.github/workflows/participatory-budgeting-reference.yml`. It runs the same
checksum, unit-test, compile-check and local-fixture gates without installing
external packages or waiting for the Holochain workspace CI.

To process an externally acquired corpus, review each dataset's source, terms/license, privacy conditions, offline-ballot coverage and custom-rule metadata first. Preserve exact source URL, retrieval timestamp, Git commit/blob and SHA-256 in a corpus manifest. Use local files only:

```sh
python3 benchmarks/run_pabulib_corpus.py /path/to/reviewed/pabulib-corpus \
  --source-manifest /path/to/corpus-manifest.json \
  --require-source-review \
  --output /path/to/private/results.json
```

The manifest must mark both terms and privacy reviews `approved` for every included dataset when `--require-source-review` is used. The runner rejects missing, tampered, pending, or excluded source records. The example manifest contains no real dataset entries.

## Optional external oracles

Pabulib Checker and Pabutools are kept out of the runtime dependency graph. Their exact source pins, licenses, installation commands, Cost_Sat/completion semantics and claim limits are recorded in [ORACLE_CONTRACT.md](ORACLE_CONTRACT.md).

```sh
python3 benchmarks/run_external_oracles.py /path/to/reviewed/pabulib-corpus \
  --checker --pabutools \
  --pabutools-variant uncompleted --pabutools-variant add1 \
  --output /path/to/private/oracle-results.json
```

The script makes no network requests and installs no packages. It refuses to run an oracle unless the distribution version and installed VCS revision match the recorded pins. A missing/unverified oracle is a skipped gate, not a pass.

## Supported profile and limits

- Approval ballots only.
- One global discretionary budget.
- Uncompleted approval-MES with Cost_Sat satisfaction: an approved project contributes its cost as satisfaction.
- Exact rational arithmetic.
- HFI tie order: highest effective vote count, lowest cost, highest initial approval count, then a committed deterministic lottery.
- Two greedy comparators.
- Unsupported ballot/constraint/rule profiles are rejected; no silent coercion.
- The exact algorithm profile digest is bound by the implementation.

The HFI lottery is not identical to Pabutools' default lexicographic tie-break. Pabulib Checker rejects an unresolved tie after its cost/approval tie-break. HFI `uncompleted` is not interchangeable with `equalshares/add1`; Pabutools Add1 is a separate benchmark comparator. See the profile and oracle contract for the exact boundaries.

The two checked-in `.pb` fixtures are local examples, not a representative public corpus. The official Checker and Pabutools differential adapters have not been executed in the current environment. No public-corpus or SOTA claim is made.

## Authority and safety boundary

- Eligibility is supplied with an external screening reference; this tool does not decide eligibility.
- Public receipts are minimized and contain no voter IDs or ballot patterns.
- Equal virtual MES endowments are algorithm inputs, not money or civic authority.
- Never use this allocator to ration statutory benefits, emergency aid, essential services, or individual service eligibility.
- Never map its result directly to `BudgetProject.allocated_amount`, Finance Treasury acceptance, or a payment.
- Governance remains authoritative for the mandate and ratification; Finance remains authoritative for monetary allocation and settlement.
- Equal-civic, quadratic, and delegated decision profiles remain distinct. Wealth, stake, Phi, reputation, contribution or AI-assigned merit must not silently alter equal-civic baseline standing.
