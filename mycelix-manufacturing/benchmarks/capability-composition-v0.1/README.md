# Capability Composition Benchmark v0.1

Run the deterministic reference suite:

```bash
python -m unittest -v
```

Run the pinned-schema fixture audit after installing `jsonschema==4.26.0`:

```bash
python audit_fixtures.py
```

This release contains 24 frozen synthetic scenarios and 32 unit/adversarial tests. See [BENCHMARK_PROTOCOL.md](BENCHMARK_PROTOCOL.md) for scope, owner boundaries, invariants, baselines, metrics and claim limits.

This is a synthetic cross-owner conformance benchmark. It is not production manufacturing software and does not qualify a physical supplier, site, process, laboratory, product or reservation.
