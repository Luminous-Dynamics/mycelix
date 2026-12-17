# LISE S15 W3 Measurement Admission — Research Reference

A fail-closed structural validator for candidate water-service measurement packages.

## Claim ceiling

The validator emits:
- `READY_FOR_OWNER_REVIEW`
- `BLOCKED`
- `INDETERMINATE`

Every output hard-codes `w3_admitted=false`. This code does not authenticate publishers, prove physical truth, authenticate calibration labs, establish source independence, decide legal authority, or verify service delivery. It only checks structural completeness and explicit metadata consistency. See the parent LISE document: [IPB S15 W3 Measurement Admission v0.1](../../docs/research/IPB_S15_W3_MEASUREMENT_ADMISSION_v0.1.md).

## Local run

Install the optional schema-check dependency with `python3 -m pip install -r requirements-dev.txt`, then run:

```bash
python3 tools.py
python3 -m unittest discover -s tests -v
./run_all.sh
```

The generator writes 27 synthetic cases and a public author-generated development oracle. The two positive controls mean only structurally complete for owner review. They are not W3 field-admitted observations.

## Scope

Checks raw-artifact, expected-coverage-manifest and calibration-certificate SHA-256 bytes; time/scope/unit/metric matching; missing/duplicate samples; sample order; calibration date intervals; uncertainty field presence; instrument identity; and shared/unknown dependency handling.

All data, sensors, owners and calibration certificate are synthetic. Do not present this pack as field evidence or as a blinded confirmatory benchmark.
