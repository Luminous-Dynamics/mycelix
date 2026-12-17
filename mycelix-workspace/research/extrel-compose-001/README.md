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

## Run locally

From this directory:

```bash
python validate_extrel_fixture.py
python -m jsonschema --instance EXTREL_COMPOSITION_TRACE_001.json EXTREL_COMPOSITION_TRACE_001.schema.json
python trace_replay_reference.py
python -m unittest -v
python -m py_compile *.py
```

The GitHub Actions workflow runs these checks on the exact PR head. The larger companion research package also contains a more extensive 50-test trace oracle and benchmark scripts; its results are reported separately and are not substituted for the committed GitHub CI checks.

## Claim ceiling

These are synthetic structural/reference checks. They do not authenticate owner references, credentials, signatures, authority or consent; determine law or diplomatic recognition; establish evidence truth or observer independence; validate Holochain DHT behavior; prove physical effects; or demonstrate field outcomes. No external actor contact or field deployment is authorized.

See [tracking issue #6978](https://github.com/Luminous-Dynamics/mycelix/issues/6978) and [draft PR #6979](https://github.com/Luminous-Dynamics/mycelix/pull/6979).
