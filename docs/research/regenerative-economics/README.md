# ZA regenerative water + enterprise profile

This directory contains a bounded, synthetic-only composition profile for issue #7095.

- Main specification: docs/research/ZA_REGEN_WATER_ENTERPRISE_PROFILE_V0_1.md
- Scenario: research/za-regen-water-enterprise-v0.1/scenario-v0.1.json
- Schema: research/za-regen-water-enterprise-v0.1/schema/scenario-v0.1.schema.json
- Hostile panel: research/za-regen-water-enterprise-v0.1/hostile-panel-v0.1.json

The profile composes existing owners. It does not create another ledger, water model, enterprise registry, causal engine, or authority system. The fixture and panel are synthetic; they do not represent Johannesburg Water operational data or a real SME cohort.

## Comparative evaluation and portfolio stress

- Paired baseline and Luminous workflow evaluation: [ZA_REGEN_WATER_ENTERPRISE_COMPARATIVE_EVALUATION_V0_1.md](../ZA_REGEN_WATER_ENTERPRISE_COMPARATIVE_EVALUATION_V0_1.md)
- 12-scenario regional portfolio stress corpus: [portfolio-stress-v0.1.json](../../research/za-regen-water-enterprise-v0-1/portfolio-stress-v0.1.json)
- Paired evaluation runner: [paired_evaluation.py](../../tools/regenerative/za-regen-water-enterprise/paired_evaluation.py)
- Portfolio contract validator: [validate_portfolio.py](../../tools/regenerative/za-regen-water-enterprise/validate_portfolio.py)

Both are synthetic-only. The paired runner provides descriptive workflow comparison; neither file establishes field impact or market additionality.

- Fair industry comparator matrix: [ZA_REGEN_WATER_ENTERPRISE_BENCHMARK_COMPARATOR_MATRIX_V0_1.md](../ZA_REGEN_WATER_ENTERPRISE_BENCHMARK_COMPARATOR_MATRIX_V0_1.md)

- Portfolio-to-owner execution coverage map: [ZA_REGEN_WATER_ENTERPRISE_PORTFOLIO_OWNER_COVERAGE_V0_1.md](../ZA_REGEN_WATER_ENTERPRISE_PORTFOLIO_OWNER_COVERAGE_V0_1.md)
