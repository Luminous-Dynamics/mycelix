# AURELIA v1.1 research tranche — release status

**Status:** reference implementation and research protocol prepared for review.

## Local checks

- Python standard-library unit tests: 13 expected after current revision.
- JSON Schema: Draft 2020-12; validated locally when jsonschema is available.
- CLI fixture: deterministic synthetic before/after example.
- Python compile check: python3 -m compileall -q tools tests.

## Not established

- No external benchmark or independent annotation has been completed.
- No trial-level accuracy or SOTA comparison has been measured.
- The synthetic fixture is not clinical evidence.
- The tool does not retrieve registry snapshots or parse PDFs; ingestion and semantic extraction are separate stages.
- No production Rust or Holochain integration is included in this tranche.

## Review requested

Review the benchmark protocol, canonical event mapping, source-licensing policy, and the distinction between structural difference, semantic change, and materiality before adding automated extraction or any production API.
