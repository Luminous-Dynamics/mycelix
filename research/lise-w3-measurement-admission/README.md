# LISE S15 W3 Measurement Admission — Research Reference

A fail-closed structural validator for candidate water-service measurement packages.

## Claim ceiling

The validator emits READY_FOR_OWNER_REVIEW, BLOCKED or INDETERMINATE. Every output hard-codes w3_admitted=false. It does not authenticate publishers, prove physical truth, authenticate calibration labs, establish source independence, decide legal authority, or verify service delivery. It checks structural completeness and metadata consistency only.

## Local run

Install the optional schema validation dependency with python3 -m pip install -r requirements-dev.txt, then run ./run_all.sh.

The generated panel contains 27 synthetic cases and a public author-generated development oracle. Two positive controls mean only structurally complete for owner review. They are not W3 field-admitted observations.

## Scope

Checks raw-series, expected-coverage-manifest and calibration-certificate SHA-256 bytes; timezone/schedule/order; expected-vs-observed time/site/metric/unit coverage; missing/duplicate samples; calibration interval and uncertainty; instrument identity; and known/unknown dependency handling.

## Service-obligation metrics

The obligations directory provides a machine-readable crosswalk to the 2025 South African compulsory water-service standards, with explicit populations, denominators, missing-data rules and claim ceilings. src/obligation_metrics.py implements selected denominator-explicit metrics for household-month volume, leak response and burst isolation. It does not certify legal compliance or calculate pressure, availability or SANS 241 quality compliance.

See the [service-obligation profiles](../../docs/research/SA_SERVICE_OBLIGATION_PROFILES_v0.1.md) and [denominator protocol](../../docs/research/IPB_S15_OBLIGATION_METRIC_DENOMINATORS_v0.1.md).
