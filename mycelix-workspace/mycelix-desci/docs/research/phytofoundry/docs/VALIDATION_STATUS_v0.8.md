# PhytoFoundry v0.8 validation status

## Local checks
- Python unit tests: 20/20 passed in the companion research package.
- CSV register validation: dataset, source and work-package registers passed.
- JSON Schema: Draft 2020-12 schema check passed.
- Synthetic JSONL semantic validation passed.
- Workbook inventory synthetic fixture passed (hidden sheet, formula and candidate-header handling).
- Decision metrics tested with synthetic inputs: top-k enrichment, fixed-threshold enrichment, selection gain/regret, interval coverage and width, RMSEP, external error degradation, cluster bootstrap, value-of-information, effective biological N, tree-group leakage and strict mass balance.
- Archive integrity verified.

## Exact-head GitHub validation
- PR: https://github.com/Luminous-Dynamics/mycelix/pull/6962
- Branch: `research/phytofoundry-evidence-first-v0.7-20261216`
- Exact head: `9c6d8b559c7fb7a0d287bcf8269ec428f81ed618`
- Dedicated PhytoFoundry Research Checks: **success** on push run [49868954326](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49868954326) and PR run [49868784784](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49868784784). All register, schema, JSONL, regression and no-raw-workbook steps passed.
- Generic Mycelix CI: **success** on run [49868954442](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49868954442). The formatting and change-detection jobs passed; unrelated cluster test jobs were skipped because this PR changes research docs/tooling outside those clusters. The aggregate `ci-pass` job succeeded.
- The PR is ready for review, open, not merged, and reported mergeable.

## Scientific and dataset blockers
- ARC five-fruit Mendeley XLSX: identified by name/size in GALA metadata; not acquired or inspected.
- Strychnos 2023 SSR biological-unit mapping: unresolved.
- Strychnos 2026 metabolomics measurement basis and calibration anomalies: require full methods/raw data/author clarification.
- Mimusops sensory origin/consumer-region confounding: requires prospective crossed design.

## Explicit boundaries
These checks validate local and remote software/data contracts using synthetic examples. They do not validate biological measurements, food safety, cultivar quality, field performance, sensory outcomes or prospective selection gain.
- No field, greenhouse or laboratory work was performed.
- No germplasm was collected or transferred.
- No institution or study author was contacted.
- No new cultivar, health, genetic engineering or commercial-readiness claim is made.
