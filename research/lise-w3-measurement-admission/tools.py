#!/usr/bin/env python3
"""Generate public synthetic W3 measurement-admission development controls."""
from __future__ import annotations

import csv
import hashlib
import json
from copy import deepcopy
from datetime import datetime, timedelta, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
FIX = ROOT / "fixtures"
FIX.mkdir(parents=True, exist_ok=True)
(ROOT / "oracle").mkdir(exist_ok=True)

def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()

start = datetime(2026, 12, 16, 0, 0, tzinfo=timezone.utc)
expected = []
observed = []
for i in range(24):
    timestamp = (start + timedelta(hours=i)).isoformat().replace("+00:00", "Z")
    expected.append({"timestamp_utc": timestamp, "site_id": "DMA-SYNTHETIC-01", "metric_code": "pressure_head_distribution_and_exceedance", "unit": "m water"})
    observed.append({"timestamp_utc": timestamp, "site_id": "DMA-SYNTHETIC-01", "metric_code": "pressure_head_distribution_and_exceedance", "value": str(round(32.0 - i * 0.18, 3)), "unit": "m water", "instrument_id": "PS-SYNTHETIC-01", "quality_flag": "GOOD"})

for name, rows, fields in (
    ("expected-pressure-samples.csv", expected, list(expected[0])),
    ("synthetic-pressure-series.csv", observed, list(observed[0])),
):
    with (FIX / name).open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

PROFILE_PATH = ROOT / "obligations" / "sa_water_obligations_v0.3.json"
PROFILE = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
PROFILE_SHA256 = sha(PROFILE_PATH)

cert = FIX / "synthetic-calibration-certificate.txt"
if not cert.exists():
    cert.write_text(
        "SYNTHETIC TEST FIXTURE ONLY\n"
        "This is not a real calibration certificate, accredited laboratory record, or traceability chain.\n",
        encoding="utf-8",
    )

base = {
    "case_id": "W3-POS-01",
    "evidence_kind": "INSTRUMENT_READING_EXPORT",
    "clock_quality": "UTC_SYNCHRONIZED_WITH_EVIDENCE",
    "owner_review_status": "PENDING",
    "obligation_binding": {
        "profile_id": PROFILE["profile_id"],
        "profile_sha256": PROFILE_SHA256,
        "obligation_id": "SA-WATER-PRESSURE-MANAGEMENT-2025",
        "scope_level": "ZONE",
    },
    "measurement": {
        "metric_code": "pressure_head_distribution_and_exceedance", "unit": "m water", "site_id": "DMA-SYNTHETIC-01",
        "service_obligation_ref": "SA-WATER-PRESSURE-MANAGEMENT-2025",
        "interval_start_utc": "2026-12-16T00:00:00Z",
        "interval_end_exclusive_utc": "2026-12-17T00:00:00Z",
        "sample_period_seconds": 3600, "aggregation": "RAW_INTERVAL_SAMPLE",
    },
    "source": {
        "owner_id": "SYNTHETIC-TEST-OWNER", "system_id": "SYNTHETIC-HISTORIAN",
        "artifact_ref": "synthetic://w3/demo/pressure-series",
        "raw_artifact_path": "fixtures/synthetic-pressure-series.csv",
        "raw_artifact_sha256": sha(FIX / "synthetic-pressure-series.csv"),
        "exported_at_utc": "2026-12-17T00:15:00Z",
        "normalization_profile": "csv-utf8-utc-v1",
        "contract_status": "SYNTHETIC_NOT_OWNER_APPROVED",
    },
    "instruments": [{
        "instrument_id": "PS-SYNTHETIC-01",
        "instrument_type": "PRESSURE_TRANSDUCER",
        "calibration": {
            "status": "DECLARED_VALID_FOR_TEST_INTERVAL",
            "certificate_ref": "synthetic://calibration/cert-001",
            "certificate_sha256": sha(cert),
            "certificate_path": "fixtures/synthetic-calibration-certificate.txt",
            "calibrated_at_utc": "2026-11-01T00:00:00Z",
            "valid_until_utc": "2027-11-01T00:00:00Z",
            "expanded_uncertainty": 0.15,
            "coverage_factor": 2,
            "unit": "m water",
            "traceability_ref": "synthetic-lab-chain-not-real",
        },
    }],
    "coverage": {
        "expected_manifest_path": "fixtures/expected-pressure-samples.csv",
        "expected_manifest_sha256": sha(FIX / "expected-pressure-samples.csv"),
        "expected_manifest_owner_ref": "synthetic://coverage/expected-24-hourly-samples",
        "expected_count": 24, "observed_count": 24, "missing_count": 0,
    },
    "dependencies": {
        "status": "PENDING_OWNER_REVIEW",
        "assessment_ref": "synthetic://dependency-review/NOT-A-REAL-OWNER-RECEIPT",
        "inventory_complete": True,
        "nodes": ["sensor", "power", "gateway", "network", "historian", "operator", "clock"],
    },
}

cases = []
oracle = []

def add(case_id, mutate=None, dataset_mutate=None, expected_label="READY_FOR_OWNER_REVIEW", rationale=""):
    package = deepcopy(base)
    package["case_id"] = case_id
    if mutate:
        mutate(package)
    path = FIX / f"{case_id.lower()}.csv"
    rows = deepcopy(observed)
    if dataset_mutate:
        dataset_mutate(rows)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(observed[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    package["source"]["raw_artifact_path"] = f"fixtures/{path.name}"
    package["source"]["raw_artifact_sha256"] = sha(path)
    package["coverage"]["observed_count"] = len(rows)
    cases.append(package)
    oracle.append({
        "case_id": case_id, "structural_disposition": expected_label,
        "w3_admitted": False,
        "claim_ceiling": "STRUCTURAL_PACKAGE_COMPLETENESS_ONLY",
        "rationale": rationale,
    })

add("W3-POS-01")
add("W3-POS-02", lambda p: p["source"].update({"exported_at_utc": "2026-12-17T01:00:00+01:00"}))
add("W3-NEG-01", lambda p: p.update({"evidence_kind": "MODELLED_OUTPUT"}), expected_label="BLOCKED", rationale="Simulation output is not a direct measurement export.")
add("W3-NEG-02", lambda p: p.update({"evidence_kind": "PROVIDER_ACKNOWLEDGEMENT"}), expected_label="BLOCKED", rationale="Acknowledgement is not an instrument series.")
add("W3-NEG-03", lambda p: p["source"].update({"raw_artifact_sha256": "0" * 64}), expected_label="BLOCKED", rationale="Raw artifact digest mismatch.")
add("W3-NEG-04", lambda p: p["coverage"].update({"expected_manifest_sha256": "f" * 64}), expected_label="BLOCKED", rationale="Expected-coverage manifest digest mismatch.")
add("W3-NEG-05", dataset_mutate=lambda r: r.pop(4), expected_label="BLOCKED", rationale="Required time sample missing.")
add("W3-NEG-06", dataset_mutate=lambda r: r.append(deepcopy(r[0])), expected_label="BLOCKED", rationale="Duplicate sample key.")
add("W3-NEG-07", dataset_mutate=lambda r: r.reverse(), expected_label="BLOCKED", rationale="Timestamp order invalid.")
add("W3-NEG-08", lambda p: p["instruments"][0]["calibration"].update({"status": "MISSING"}), expected_label="BLOCKED", rationale="Calibration is not valid for the period.")
add("W3-NEG-09", lambda p: p["instruments"][0]["calibration"].update({"valid_until_utc": "2026-12-16T12:00:00Z"}), expected_label="BLOCKED", rationale="Calibration expires inside measurement interval.")
add("W3-NEG-10", lambda p: p["instruments"][0]["calibration"].update({"calibrated_at_utc": "2026-12-16T01:00:00Z"}), expected_label="BLOCKED", rationale="Calibration date follows observation start.")
add("W3-NEG-11", lambda p: p["instruments"][0]["calibration"].update({"expanded_uncertainty": 0}), expected_label="BLOCKED", rationale="Uncertainty must be positive and explicit.")
add("W3-NEG-12", dataset_mutate=lambda r: [x.update({"unit": "bar"}) for x in r], expected_label="BLOCKED", rationale="Observation unit does not match claim and manifest.")
add("W3-NEG-13", dataset_mutate=lambda r: [x.update({"site_id": "DMA-OTHER"}) for x in r], expected_label="BLOCKED", rationale="Spatial scope mismatch.")
add("W3-NEG-14", lambda p: p["measurement"].update({"interval_start_utc": "2026-12-16T00:00:00"}), expected_label="BLOCKED", rationale="Timezone-naive interval rejected.")
add("W3-NEG-15", dataset_mutate=lambda r: [x.update({"quality_flag": "INVALID"}) for x in r], expected_label="BLOCKED", rationale="Non-good instrument quality flags.")
add("W3-NEG-16", lambda p: p["source"].update({"owner_id": ""}), expected_label="BLOCKED", rationale="Source owner binding missing.")
add("W3-NEG-17", lambda p: p["coverage"].update({"missing_count": 1}), expected_label="BLOCKED", rationale="Declared coverage gap remains unresolved.")
add("W3-NEG-18", lambda p: p["measurement"].update({"unit": "bar"}), expected_label="BLOCKED", rationale="Claim unit conflicts with expected samples.")
add("W3-NEG-19", lambda p: p["dependencies"].update({"status": "KNOWN_SHARED_DEPENDENCY", "assessment_ref": "synthetic://shared-dep"}), expected_label="BLOCKED", rationale="Known shared source dependency blocks independent-source claim.")
add("W3-IND-01", lambda p: p["dependencies"].update({"status": "UNKNOWN", "assessment_ref": ""}), expected_label="INDETERMINATE", rationale="Unknown dependency closure must not be treated as independence.")
add("W3-IND-02", lambda p: p.update({"clock_quality": "NOT_ASSESSED"}), expected_label="INDETERMINATE", rationale="Clock synchronization is not evidenced.")
add("W3-IND-03", lambda p: p["dependencies"].update({"status": "OWNER_REVIEW_PENDING", "assessment_ref": "", "inventory_complete": False}), expected_label="INDETERMINATE", rationale="Dependency review and completeness remain unresolved.")
add("W3-IND-04", lambda p: p["source"].update({"contract_status": "NOT_OWNER_VERIFIED"}), expected_label="INDETERMINATE", rationale="Owner export approval state is unresolved.")
add("W3-NEG-20", lambda p: p["instruments"][0]["calibration"].update({"certificate_sha256": "a" * 64}), expected_label="BLOCKED", rationale="Calibration certificate digest mismatch.")
add("W3-NEG-21", lambda p: p["instruments"][0]["calibration"].update({"certificate_path": "fixtures/no-such-certificate.txt"}), expected_label="BLOCKED", rationale="Calibration certificate bytes are unavailable.")

panel = {"panel_id": "IPB-S15-W3-STRUCTURAL-DEVELOPMENT-0.1", "synthetic_only": True, "cases": cases}
(ROOT / "fixtures" / "panel.json").write_text(json.dumps(panel, indent=2) + "\n", encoding="utf-8")
(ROOT / "oracle" / "development_oracle.json").write_text(
    json.dumps({"oracle_status": "PUBLIC_AUTHOR_AUTHORED_DEVELOPMENT_ORACLE_NOT_BLINDED", "cases": oracle}, indent=2) + "\n",
    encoding="utf-8",
)
print(f"generated {len(cases)} cases; {len(oracle)} expected labels")
