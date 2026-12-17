# LISE S15 W3 Measurement Admission — Research Reference

A fail-closed structural validator for candidate water-service measurement packages.

## Claim ceiling

The validator emits READY_FOR_OWNER_REVIEW, BLOCKED or INDETERMINATE. Every output hard-codes w3_admitted=false. It does not authenticate publishers, prove physical truth, authenticate calibration labs, establish source independence, decide legal authority, or verify service delivery. It checks structural completeness and metadata consistency only.

## Local run

Install the optional schema validation dependency with python3 -m pip install -r requirements-dev.txt, then run ./run_all.sh.

The generated panel contains 27 synthetic cases and a public author-generated development oracle. The combined regression suite has 32 tests and includes exact-deadline censoring, post-deadline failure and non-finite calibration controls. The combined local regression suite now has 29 tests, including temporal-cutoff and full-interval coverage controls. Two positive controls mean only structurally complete for owner review. They are not W3 field-admitted observations.

## Scope

Checks raw-series, expected-coverage-manifest and calibration-certificate SHA-256 bytes; timezone/schedule/order; expected-vs-observed time/site/metric/unit coverage; missing/duplicate samples; calibration interval and uncertainty; instrument identity; and known/unknown dependency handling.

## Service-obligation metrics

The obligations directory provides a 33-obligation machine-readable crosswalk to the 2025 South African compulsory water-service standards, with explicit populations, denominators, missing-data rules and claim ceilings. src/obligation_metrics.py implements selected denominator-explicit metrics for household-month volume, leak response burst isolation, plus the four clause 16(8) KPI target bands. It does not certify legal compliance or calculate pressure, availability, SANS 241 quality compliance or the clause 16(8) aggregate KPI bands.

See the [CivBench Water Operations Benchmark](../../docs/research/CIVBENCH_WATER_OPERATIONAL_BENCHMARK_v0.1.md), the [service-obligation profiles v0.2](../../docs/research/SA_SERVICE_OBLIGATION_PROFILES_v0.2.md) and [denominator protocol](../../docs/research/IPB_S15_OBLIGATION_METRIC_DENOMINATORS_v0.1.md).
\n\nThe original `sa_water_obligations_v0.1.json` is retained as a historical draft. The corrected clause mapping and expanded 33-record profile are in `obligations/sa_water_obligations_v0.2.json`.\n