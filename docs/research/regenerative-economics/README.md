# ZA regenerative water + enterprise profile

This directory contains the bounded, synthetic-only composition profile for Mycelix #7095 and its comparative-evaluation / portfolio-stress follow-ups.

## Core specification

- [ZA regenerative water and enterprise profile](../ZA_REGEN_WATER_ENTERPRISE_PROFILE_V0_1.md)
- [Metric registry](../ZA_REGEN_WATER_ENTERPRISE_METRIC_REGISTRY_V0_1.md)
- [Comparative evaluation protocol](../ZA_REGEN_WATER_ENTERPRISE_COMPARATIVE_EVALUATION_V0_1.md)
- [Industry comparator matrix](../ZA_REGEN_WATER_ENTERPRISE_BENCHMARK_COMPARATOR_MATRIX_V0_1.md)
- [Portfolio-to-owner execution coverage map](../ZA_REGEN_WATER_ENTERPRISE_PORTFOLIO_OWNER_COVERAGE_V0_1.md)

## Synthetic benchmark inputs

- [Single-episode scenario](../../../research/za-regen-water-enterprise-v0-1/scenario-v0.1.json)
- [Scenario schema](../../../research/za-regen-water-enterprise-v0-1/schema/scenario-v0.1.schema.json)
- [62-case hostile panel](../../../research/za-regen-water-enterprise-v0-1/hostile-panel-v0.1.json)
- [12-scenario regional portfolio stress corpus](../../../research/za-regen-water-enterprise-v0-1/portfolio-stress-v0.1.json)
- [Six-pair matched-workflow smoke fixture](../../../research/za-regen-water-enterprise-v0-1/paired-smoke-v0.1.csv)

## Executable validation

- [Synthetic scenario validator](../../../tools/regenerative/za-regen-water-enterprise/validate.py)
- [Paired workflow evaluation runner](../../../tools/regenerative/za-regen-water-enterprise/paired_evaluation.py)
- [Portfolio contract validator](../../../tools/regenerative/za-regen-water-enterprise/validate_portfolio.py)
- [Dedicated GitHub Actions workflow](../../../.github/workflows/za-regen-profile-validation.yml)

The profile composes existing owners. It does not create another ledger, water model, enterprise registry, causal engine, hydraulic solver, resource registry, matcher or authority system. All fixtures are synthetic; they do not represent Johannesburg Water operational data or a real SME cohort. The paired runner reports descriptive workflow comparisons only. No field impact, project additionality or market transformation is established.
