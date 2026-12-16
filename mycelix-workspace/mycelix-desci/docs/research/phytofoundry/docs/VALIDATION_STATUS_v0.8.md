# PhytoFoundry v0.8 validation status

- Python unit tests: 16/16 passed locally.
- JSON Schema: Draft 2020-12 check passed.
- Dataset, source and work-package CSV registers passed.
- Synthetic XLSX inventory test passed (hidden sheet, formula, candidate headers).
- Synthetic JSONL validation passed, including identity evidence, sample-origin and duplicate-record gates.
- Decision metrics tested with synthetic inputs: top-k enrichment, selection gain/regret, interval coverage, RMSEP, external transfer, tree-group leakage, effective biological N and strict mass balance.
- The five-fruit raw XLSX is not acquired or analyzed.
- Local checks do not establish biological validity, field performance, food safety or prospective selection gain.
- GitHub Actions for the earlier draft PR were skipped because repository CI intentionally excludes draft pull requests; no CI pass is claimed.
