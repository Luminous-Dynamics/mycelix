# EXTREL-COMPOSE-001 research tranche

This folder contains a bounded external-relations profile and synthetic composition benchmark. It composes existing Mycelix owners; it does not create another authority, treaty, identity, evidence, mediation or execution subsystem.

## Engagement profile and first fixture
- `EXTREL_COMPOSITION_PROFILE_001.md`: actor taxonomy, owner crosswalk, engagement boundaries and composition sequence.
- `EXTREL_WATERSHED_COMPACT_FIXTURE_001.json`: initial synthetic compact fixture.
- `EXTREL_BENCHMARK_CASEBOOK_001.csv`: 40 initial adversarial engagement cases.
- `EXTREL_BENCHMARK_PROTOCOL_001.md`: B0–B3 matched evaluation.
- `INDUSTRY_AND_RESEARCH_CROSSWALK.md`: standards and industry comparison boundaries.

## Partial-order composition trace
- `EXTREL_COMPOSITION_TRACE_001.json`: 18 synthetic events over 10 owner streams.
- `EXTREL_COMPOSITION_TRACE_001.schema.json`: JSON Schema Draft 2020-12.
- `trace_replay_reference.py`: owner-local sequence validation, causal DAG construction, deterministic topological replay, causally closed frontier checks and typed synthetic projections.
- `test_trace_replay_reference.py`: executable mutation and semantic regression tests.
- `TRACE_COMPOSITION_BENCHMARK_001.md`: partial-order research, standards crosswalk and baseline results.
- `TRACE_MUTATION_CASEBOOK_001.csv`: 33 trace-level adversarial cases with local test-method mappings.
- `TRACE_ORDERING_BASELINE_RESULTS_001.json` and `TRACE_SCALE_RESULTS_001.json`: fixture-specific ordering and structural microbenchmark results.
- `validate_extrel_fixture.py` and `test_validate_extrel_fixture.py`: initial profile/fixture structural checks.

## Source dependency assurance
- `source_dependency_assurance.py`: typed, per-axis dependency closure and conservative comparison evaluator.
- `SOURCE_DEPENDENCY_FIXTURE_001.json` and `source_dependency_schema.json`: synthetic fixture and JSON Schema Draft 2020-12.
- `test_source_dependency_assurance.py`: adversarial tests for shared causes, incomplete inventories, graph defects and deterministic replay.
- `SOURCE_DEPENDENCY_ASSURANCE_001.md`: model, claim ceiling, research crosswalk and microbenchmark caveats.

The evaluator reports declared shared dependencies; no declared shared dependency only within an explicitly complete, reviewed scope; or unknown/incomplete. It never asserts statistical independence, truth, authority or legal effect. Dependency axes are kept separate rather than silently propagating edges across them.

## Run locally
```sh
python validate_extrel_fixture.py
python -m jsonschema --instance EXTREL_COMPOSITION_TRACE_001.json EXTREL_COMPOSITION_TRACE_001.schema.json
python trace_replay_reference.py
python source_dependency_assurance.py
python -m jsonschema --instance SOURCE_DEPENDENCY_FIXTURE_001.json source_dependency_schema.json
python -m unittest -v
python -m py_compile *.py
```

The GitHub Actions workflow runs structural, schema, replay and unit checks on the exact PR head. Larger companion oracles and microbenchmarks are reported separately; they are not substituted for the committed GitHub checks.

## Claim ceiling
These are synthetic structural/reference checks. They do not authenticate owner references, credentials, signatures, authority or consent; determine law or diplomatic recognition; establish evidence truth or observer independence; validate Holochain DHT behavior; prove physical effects; or demonstrate field outcomes. No external actor contact or field deployment is authorized.

See issue #6978 and draft PR #6979.

## Long-chain regression

The suite contains 30 tests, including 1,500-edge acyclic and cyclic dependency-chain regressions. Additional local stress checks validate and reject cycles in 10,000-edge chains without recursion-depth failure. Structural scale results are recorded in `SOURCE_DEPENDENCY_SCALE_RESULTS_001.json`; these are single-host Python measurements, not vendor/SOTA comparisons.


## Hidden-common-cause benchmark

`benchmark_dependency_blind_001.py` generates 800 deterministic adversarial cases and two pairs of observationally equivalent worlds (804 cases / 4,020 axis checks). The evaluator receives only each case's observed graph; the scorer reads latent labels from a separate oracle object after prediction. The generator and labels are public, deterministic and synthetic, so this is an oracle-separated benchmark—not an independent blind trial.

The generator writes separate input, oracle-label, result and axis-casebook files. Do not commit the generated input/oracle corpus by default; CI attaches it as a reproducible artifact. Tests cover visible overlap, hidden common causes, false identifier merges, incomplete coverage and identical-input/opposite-truth twin cases.
