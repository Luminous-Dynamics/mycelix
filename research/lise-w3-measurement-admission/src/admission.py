#!/usr/bin/env python3
"""Fail-closed structural admission checks for water-service measurement packages.

This reference validator does NOT verify publisher identity, physical truth, sensor
accuracy, legal authority, or source independence. It only checks whether a synthetic
or owner-supplied package is structurally complete enough for owner review.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from datetime import datetime, timezone, timedelta
from pathlib import Path
from typing import Any
from src.obligation_binding import resolve_obligation_binding

ALLOWED_EVIDENCE_KINDS = {"INSTRUMENT_READING_EXPORT", "PROVIDER_TELEMETRY_EXPORT"}


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(65536), b""):
            h.update(block)
    return h.hexdigest()


def parse_time(value: str) -> datetime:
    if not isinstance(value, str) or not value:
        raise ValueError("missing timestamp")
    dt = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if dt.tzinfo is None or dt.utcoffset() is None:
        raise ValueError("timestamp must include a UTC offset")
    return dt.astimezone(timezone.utc)


def read_csv(path: Path) -> tuple[list[dict[str, str]], list[str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames or len(reader.fieldnames) != len(set(reader.fieldnames)):
            raise ValueError("CSV header missing or contains duplicate columns")
        rows = list(reader)
        if any(None in row or any(v is None for v in row.values()) for row in rows):
            raise ValueError("CSV row malformed or has missing columns")
        return rows, list(reader.fieldnames)


def evaluate_package(package: dict[str, Any], root: Path, registry_path: Path | None = None) -> dict[str, Any]:
    blockers: list[str] = []
    uncertainties: list[str] = []
    warnings: list[str] = []
    selected_registry = registry_path or (root / "obligations" / "sa_water_obligations_v0.3.json")
    obligation_resolution = resolve_obligation_binding(package, selected_registry)
    if obligation_resolution["status"] == "BLOCKED":
        blockers.append("OBLIGATION_BINDING_" + obligation_resolution.get("reason", "UNKNOWN"))
    elif obligation_resolution["evaluation_status"] == "UNSUPPORTED":
        warnings.append("OBLIGATION_EVALUATOR_UNSUPPORTED")
    elif obligation_resolution["evaluation_status"] == "SUPPORTED_NOT_EVALUATED":
        warnings.append("OBLIGATION_RESOLVED_BUT_RESULT_NOT_EVALUATED")

    def need(obj: Any, key: str, label: str | None = None) -> Any:
        if not isinstance(obj, dict) or key not in obj or obj[key] in (None, ""):
            blockers.append(f"MISSING_{(label or key).upper()}")
            return None
        return obj[key]

    if package.get("evidence_kind") not in ALLOWED_EVIDENCE_KINDS:
        blockers.append("EVIDENCE_KIND_NOT_DIRECT_INSTRUMENT_EXPORT")

    measurement = package.get("measurement") or {}
    source = package.get("source") or {}
    coverage = package.get("coverage") or {}
    dependencies = package.get("dependencies") or {}

    metric = need(measurement, "metric_code", "metric_code")
    unit = need(measurement, "unit", "unit")
    site = need(measurement, "site_id", "site_id")
    need(measurement, "service_obligation_ref", "service_obligation_ref")
    interval_start = need(measurement, "interval_start_utc", "interval_start_utc")
    interval_end = need(measurement, "interval_end_exclusive_utc", "interval_end_exclusive_utc")
    period = need(measurement, "sample_period_seconds", "sample_period_seconds")
    aggregation = need(measurement, "aggregation", "aggregation")

    start = end = None
    try:
        if interval_start is not None:
            start = parse_time(interval_start)
        if interval_end is not None:
            end = parse_time(interval_end)
        if start and end and end <= start:
            blockers.append("INVALID_MEASUREMENT_INTERVAL")
    except Exception:
        blockers.append("INVALID_OR_TIMEZONE_NAIVE_MEASUREMENT_INTERVAL")

    source_owner = need(source, "owner_id", "source_owner_id")
    need(source, "system_id", "source_system_id")
    artifact_ref = need(source, "artifact_ref", "source_artifact_ref")
    raw_rel = need(source, "raw_artifact_path", "raw_artifact_path")
    raw_expected = need(source, "raw_artifact_sha256", "raw_artifact_sha256")
    exported_at = need(source, "exported_at_utc", "exported_at_utc")
    need(source, "normalization_profile", "normalization_profile")
    contract_status = source.get("contract_status")
    if contract_status == "NOT_OWNER_VERIFIED":
        uncertainties.append("OWNER_EXPORT_APPROVAL_STATUS_UNRESOLVED")
    elif contract_status != "OWNER_APPROVED_EXPORT":
        warnings.append("OWNER_EXPORT_APPROVAL_REMAINS_PENDING")
    try:
        if exported_at:
            parse_time(exported_at)
    except Exception:
        blockers.append("INVALID_EXPORT_TIMESTAMP")

    raw_path = (root / raw_rel).resolve() if raw_rel else None
    if raw_path is not None:
        try:
            raw_path.relative_to(root.resolve())
        except ValueError:
            blockers.append("ARTIFACT_PATH_ESCAPES_PACKAGE_ROOT")
            raw_path = None

    rows: list[dict[str, str]] = []
    if raw_path is not None:
        if not raw_path.is_file():
            blockers.append("RAW_ARTIFACT_NOT_FOUND")
        else:
            if raw_expected and sha256(raw_path) != raw_expected:
                blockers.append("RAW_ARTIFACT_SHA256_MISMATCH")
            try:
                rows, columns = read_csv(raw_path)
                required = {"timestamp_utc", "site_id", "metric_code", "value", "unit", "instrument_id", "quality_flag"}
                if not required.issubset(set(columns)):
                    blockers.append("RAW_ARTIFACT_MISSING_REQUIRED_COLUMNS")
            except Exception:
                blockers.append("RAW_ARTIFACT_PARSE_FAILURE")

    expected_rel = need(coverage, "expected_manifest_path", "expected_manifest_path")
    expected_sha = need(coverage, "expected_manifest_sha256", "expected_manifest_sha256")
    need(coverage, "expected_manifest_owner_ref", "expected_manifest_owner_ref")
    expected_path = (root / expected_rel).resolve() if expected_rel else None
    expected_rows: list[dict[str, str]] = []
    if expected_path is not None:
        try:
            expected_path.relative_to(root.resolve())
        except ValueError:
            blockers.append("EXPECTED_MANIFEST_PATH_ESCAPES_PACKAGE_ROOT")
            expected_path = None
    if expected_path is not None:
        if not expected_path.is_file():
            blockers.append("EXPECTED_MANIFEST_NOT_FOUND")
        else:
            if expected_sha and sha256(expected_path) != expected_sha:
                blockers.append("EXPECTED_MANIFEST_SHA256_MISMATCH")
            try:
                expected_rows, columns = read_csv(expected_path)
                required = {"timestamp_utc", "site_id", "metric_code", "unit"}
                if not required.issubset(set(columns)):
                    blockers.append("EXPECTED_MANIFEST_MISSING_REQUIRED_COLUMNS")
            except Exception:
                blockers.append("EXPECTED_MANIFEST_PARSE_FAILURE")

    if metric and unit and site:
        expected_keys = [
            (r.get("timestamp_utc", ""), r.get("site_id", ""), r.get("metric_code", ""), r.get("unit", ""))
            for r in expected_rows if r.get("metric_code") == metric
        ]
        if not expected_keys:
            blockers.append("NO_EXPECTED_SAMPLES_FOR_CLAIMED_METRIC")
        if len(expected_keys) != len(set(expected_keys)):
            blockers.append("DUPLICATE_EXPECTED_COVERAGE_KEYS")
        try:
            if start and end and period:
                expected_times = [parse_time(k[0]) for k in expected_keys]
                if expected_times != sorted(expected_times):
                    blockers.append("EXPECTED_COVERAGE_NOT_TIME_ORDERED")
                step = int(period)
                duration_seconds = (end - start).total_seconds()
                if step <= 0 or duration_seconds <= 0:
                    blockers.append("INVALID_SAMPLE_SCHEDULE_OR_INTERVAL")
                else:
                    required_count = math.ceil(duration_seconds / step)
                    if len(expected_times) != required_count:
                        blockers.append("EXPECTED_COVERAGE_COUNT_DOES_NOT_SPAN_DECLARED_INTERVAL")
                for index, timestamp in enumerate(expected_times):
                    if timestamp != start + timedelta(seconds=step * index):
                        blockers.append("EXPECTED_COVERAGE_DOES_NOT_MATCH_DECLARED_SAMPLE_PERIOD")
                        break
                    if timestamp >= end:
                        blockers.append("EXPECTED_SAMPLE_OUTSIDE_DECLARED_INTERVAL")
                        break
        except Exception:
            blockers.append("EXPECTED_COVERAGE_TIMESTAMP_INVALID")
        if any(k[1] != site for k in expected_keys):
            blockers.append("EXPECTED_MANIFEST_SCOPE_MISMATCH")
        if any(k[3] != unit for k in expected_keys):
            blockers.append("EXPECTED_MANIFEST_UNIT_MISMATCH")

        actual_keys = []
        seen_times = []
        instrument_ids: set[str] = set()
        for row in rows:
            if row.get("metric_code") != metric:
                continue
            actual_keys.append((row.get("timestamp_utc", ""), row.get("site_id", ""), row.get("metric_code", ""), row.get("unit", "")))
            instrument_ids.add(row.get("instrument_id", ""))
            if row.get("site_id") != site:
                blockers.append("OBSERVATION_SCOPE_MISMATCH")
            if row.get("unit") != unit:
                blockers.append("OBSERVATION_UNIT_MISMATCH")
            if row.get("quality_flag") not in {"GOOD", "VALID"}:
                blockers.append("NON_GOOD_SAMPLE_QUALITY_FLAG")
            try:
                value = float(row.get("value", ""))
                if not (value == value and abs(value) != float("inf")):
                    blockers.append("NON_FINITE_SAMPLE_VALUE")
            except Exception:
                blockers.append("NON_NUMERIC_SAMPLE_VALUE")
            try:
                timestamp = parse_time(row.get("timestamp_utc", ""))
                seen_times.append(timestamp)
                if (start and timestamp < start) or (end and timestamp >= end):
                    blockers.append("OBSERVATION_OUTSIDE_DECLARED_INTERVAL")
            except Exception:
                blockers.append("INVALID_OR_TIMEZONE_NAIVE_SAMPLE_TIMESTAMP")
        if len(actual_keys) != len(set(actual_keys)):
            blockers.append("DUPLICATE_OBSERVATION_KEYS")
        if seen_times != sorted(seen_times):
            blockers.append("OBSERVATIONS_NOT_TIME_ORDERED")
        if sorted(actual_keys) != sorted(expected_keys):
            blockers.append("EXPECTED_OBSERVATION_COVERAGE_MISMATCH")
        if len(actual_keys) != len(expected_keys):
            blockers.append("OBSERVED_SAMPLE_COUNT_MISMATCH")
        if coverage.get("expected_count") != len(expected_keys):
            blockers.append("DECLARED_EXPECTED_COUNT_MISMATCH")
        if coverage.get("observed_count") != len(actual_keys):
            blockers.append("DECLARED_OBSERVED_COUNT_MISMATCH")
        if coverage.get("missing_count") != 0:
            blockers.append("MISSING_OR_UNDECLARED_COVERAGE_GAPS")
    else:
        instrument_ids = set()

    instruments = package.get("instruments")
    if not isinstance(instruments, list) or not instruments:
        blockers.append("INSTRUMENT_RECORDS_MISSING")
        instruments = []
    instrument_by_id: dict[str, dict[str, Any]] = {}
    for instrument in instruments:
        iid = need(instrument, "instrument_id", "instrument_id")
        need(instrument, "instrument_type", "instrument_type")
        calibration = instrument.get("calibration") or {}
        status = need(calibration, "status", "calibration_status")
        need(calibration, "certificate_ref", "calibration_certificate_ref")
        cert_sha = need(calibration, "certificate_sha256", "calibration_certificate_sha256")
        cert_rel = need(calibration, "certificate_path", "calibration_certificate_path")
        calibrated_at = need(calibration, "calibrated_at_utc", "calibrated_at_utc")
        valid_until = need(calibration, "valid_until_utc", "calibration_valid_until_utc")
        uncertainty = need(calibration, "expanded_uncertainty", "expanded_uncertainty")
        coverage_factor = need(calibration, "coverage_factor", "coverage_factor")
        calibration_unit = need(calibration, "unit", "calibration_unit")
        if calibration_unit is not None and unit is not None and calibration_unit != unit:
            blockers.append("CALIBRATION_UNIT_MISMATCH_WITH_MEASUREMENT")
        need(calibration, "traceability_ref", "traceability_ref")
        try:
            if calibrated_at and start and parse_time(calibrated_at) > start:
                blockers.append("CALIBRATION_AFTER_MEASUREMENT_START")
            if valid_until and end and parse_time(valid_until) < end:
                blockers.append("CALIBRATION_EXPIRED_DURING_MEASUREMENT_INTERVAL")
            if calibrated_at and valid_until and parse_time(valid_until) <= parse_time(calibrated_at):
                blockers.append("INVALID_CALIBRATION_VALIDITY_INTERVAL")
        except Exception:
            blockers.append("INVALID_CALIBRATION_TIMESTAMPS")
        if status != "DECLARED_VALID_FOR_TEST_INTERVAL":
            blockers.append("CALIBRATION_NOT_VALID_FOR_DECLARED_INTERVAL")
        cert_path = (root / cert_rel).resolve() if cert_rel else None
        if cert_path is not None:
            try:
                cert_path.relative_to(root.resolve())
            except ValueError:
                blockers.append("CALIBRATION_CERTIFICATE_PATH_ESCAPES_PACKAGE_ROOT")
                cert_path = None
        if cert_path is not None:
            if not cert_path.is_file():
                blockers.append("CALIBRATION_CERTIFICATE_NOT_FOUND")
            elif cert_sha and sha256(cert_path) != cert_sha:
                blockers.append("CALIBRATION_CERTIFICATE_SHA256_MISMATCH")
        try:
            if uncertainty is not None:
                uncertainty_value = float(uncertainty)
                if not math.isfinite(uncertainty_value):
                    blockers.append("NON_FINITE_MEASUREMENT_UNCERTAINTY")
                elif uncertainty_value <= 0:
                    blockers.append("NON_POSITIVE_MEASUREMENT_UNCERTAINTY")
            if coverage_factor is not None:
                coverage_value = float(coverage_factor)
                if not math.isfinite(coverage_value) or coverage_value <= 0:
                    blockers.append("INVALID_UNCERTAINTY_COVERAGE_FACTOR")
        except Exception:
            blockers.append("INVALID_UNCERTAINTY_VALUE")
        if iid:
            instrument_by_id[iid] = instrument
    if instrument_ids and not instrument_ids.issubset(set(instrument_by_id)):
        blockers.append("OBSERVATION_INSTRUMENT_ID_UNBOUND")

    if aggregation != "RAW_INTERVAL_SAMPLE" and aggregation is not None:
        warnings.append("AGGREGATION_SEMANTICS_REQUIRE_OWNER_REVIEW")
    if period is not None:
        try:
            if int(period) <= 0:
                blockers.append("INVALID_SAMPLE_PERIOD")
        except Exception:
            blockers.append("INVALID_SAMPLE_PERIOD")

    if package.get("clock_quality") != "UTC_SYNCHRONIZED_WITH_EVIDENCE":
        uncertainties.append("CLOCK_SYNCHRONIZATION_NOT_EVIDENCED")

    dep_status = dependencies.get("status")
    if dep_status == "KNOWN_SHARED_DEPENDENCY":
        blockers.append("KNOWN_SHARED_SOURCE_DEPENDENCY")
    elif dep_status == "PENDING_OWNER_REVIEW":
        warnings.append("SOURCE_DEPENDENCY_QUALIFICATION_PENDING")
    elif dep_status != "OWNER_QUALIFIED_DEPENDENCY_REVIEW":
        uncertainties.append("SOURCE_DEPENDENCY_INDEPENDENCE_NOT_QUALIFIED")
    if not dependencies.get("assessment_ref"):
        uncertainties.append("DEPENDENCY_ASSESSMENT_REFERENCE_MISSING")
    if not dependencies.get("inventory_complete"):
        uncertainties.append("DEPENDENCY_INVENTORY_NOT_CONFIRMED_COMPLETE")

    if not source_owner or not artifact_ref:
        blockers.append("SOURCE_OWNER_OR_ARTIFACT_BINDING_MISSING")
    if package.get("owner_review_status") != "PENDING":
        warnings.append("OWNER_REVIEW_NOT_PENDING_OR_NOT_RECORDED")

    blockers = sorted(set(blockers))
    uncertainties = sorted(set(uncertainties))
    warnings = sorted(set(warnings))
    if blockers:
        disposition = "BLOCKED"
    elif uncertainties:
        disposition = "INDETERMINATE"
    else:
        disposition = "READY_FOR_OWNER_REVIEW"

    return {
        "case_id": package.get("case_id", "UNKNOWN"),
        "structural_disposition": disposition,
        "w3_admitted": False,
        "claim_ceiling": "STRUCTURAL_PACKAGE_COMPLETENESS_ONLY",
        "obligation_resolution": obligation_resolution,
        "blockers": blockers,
        "uncertainties": uncertainties,
        "warnings": warnings,
    }


def evaluate_panel(panel_path: Path, output_path: Path) -> list[dict[str, Any]]:
    root = panel_path.parent.parent.resolve() if panel_path.parent.name == "fixtures" else panel_path.parent.resolve()
    panel = json.loads(panel_path.read_text(encoding="utf-8"))
    results = [evaluate_package(item, root) for item in panel["cases"]]
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(results, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return results


def main() -> int:
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("panel", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    results = evaluate_panel(args.panel, args.output)
    counts = Counter(x["structural_disposition"] for x in results)
    print(f"cases={len(results)} ready={counts['READY_FOR_OWNER_REVIEW']} blocked={counts['BLOCKED']} indeterminate={counts['INDETERMINATE']} w3_admitted=0")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
