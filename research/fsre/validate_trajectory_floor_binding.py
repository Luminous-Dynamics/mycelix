#!/usr/bin/env python3
"""FSRE trajectory-floor binding reference checker (stdlib only).

Consumes an existing service-trajectory report and owner-qualified binding data.
It does not recalculate service trajectories, authenticate owner records, run a
physical model, grant authority, or establish delivered service.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

SCHEMA_ID = "luminous.fsre.trajectory-floor-binding"
SCHEMA_VERSION = "0.1.0"
QUALIFIED_STANDBY = "QUALIFIED_STANDBY_OPTION_WITHIN_DECLARED_SCOPE"
QUALIFIED_HANDOFF = "QUALIFIED_ACCEPTED_HANDOFF_OPTION_WITHIN_DECLARED_SCOPE"
SUB_UNKNOWN = "UNKNOWN"
SUB_UNAVAILABLE = "UNAVAILABLE_FOR_SCENARIO"
SUB_INVALID = "INVALID_INPUT"
PASS_SIMULATION = "PROSPECTIVE_SUBSTITUTE_FLOOR_MET_WITHIN_MODEL_SCOPE"
PASS_HANDOFF = "PROSPECTIVE_ACCEPTED_HANDOFF_FLOOR_MET_WITHIN_MODEL_SCOPE"
OBSERVED_ONLY = "OBSERVED_HISTORY_FLOOR_MET_ONLY"
FLOOR_BREACHED = "SERVICE_FLOOR_BREACHED"
UNKNOWN = "UNKNOWN"
UNAVAILABLE = "SUBSTITUTE_UNAVAILABLE_FOR_SCENARIO"
INVALID = "INVALID_INPUT"
_DIGEST = re.compile(r"^sha256:[0-9a-f]{64}$")
_REPORT_REQUIRED = {
    "report_schema", "service_id", "horizon_seconds", "known_seconds", "unknown_seconds",
    "full_service_seconds", "safe_degraded_seconds", "below_minimum_service_seconds",
    "quality_noncompliant_seconds", "unsafe_service_seconds", "longest_unsafe_episode_seconds",
    "service_deficit_fraction_seconds", "first_known_breach_at_seconds", "recovery_status",
    "safe_recovery_at_seconds", "time_to_safe_recovery_seconds", "full_recovery_at_seconds",
    "time_to_full_recovery_seconds",
}


class ContractError(ValueError):
    pass


def _obj(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ContractError(f"{name.upper()}_NOT_OBJECT")
    return value


def _required(obj: dict[str, Any], key: str) -> Any:
    if key not in obj:
        raise ContractError(f"MISSING_{key.upper()}")
    return obj[key]


def _str(value: Any, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ContractError(f"INVALID_{name.upper()}")
    return value


def _uint(value: Any, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ContractError(f"INVALID_{name.upper()}")
    return value


def _bool(value: Any, name: str) -> bool:
    if not isinstance(value, bool):
        raise ContractError(f"INVALID_{name.upper()}")
    return value


def _digest(value: Any, name: str) -> str:
    if not isinstance(value, str) or not _DIGEST.fullmatch(value):
        raise ContractError(f"INVALID_{name.upper()}")
    return value


def _report(text: Any) -> dict[str, str]:
    if not isinstance(text, str):
        raise ContractError("TRAJECTORY_REPORT_NOT_TEXT")
    if not text.endswith("\n"):
        raise ContractError("TRAJECTORY_REPORT_MUST_END_WITH_LF")
    result: dict[str, str] = {}
    for line_no, line in enumerate(text.splitlines(), start=1):
        if not line or "=" not in line:
            raise ContractError(f"MALFORMED_TRAJECTORY_REPORT_LINE_{line_no}")
        key, value = line.split("=", 1)
        if not key or key in result:
            raise ContractError(f"DUPLICATE_OR_EMPTY_TRAJECTORY_REPORT_KEY_{line_no}")
        result[key] = value
    if set(result) != _REPORT_REQUIRED:
        missing = sorted(_REPORT_REQUIRED - set(result))
        extra = sorted(set(result) - _REPORT_REQUIRED)
        raise ContractError(f"TRAJECTORY_REPORT_KEYS_MISMATCH:missing={missing}:extra={extra}")
    if result["report_schema"] != "fsre-service-trajectory-report.v0.1":
        raise ContractError("UNSUPPORTED_TRAJECTORY_REPORT_SCHEMA")
    return result


def _report_uint(report: dict[str, str], key: str) -> int:
    raw = report[key]
    if not raw.isascii() or not raw.isdigit():
        raise ContractError(f"INVALID_REPORT_{key.upper()}")
    return int(raw)


def _report_optional_uint(report: dict[str, str], key: str) -> int | None:
    raw = report[key]
    if raw in ("none", "not_observed"):
        return None
    if not raw.isascii() or not raw.isdigit():
        raise ContractError(f"INVALID_REPORT_{key.upper()}")
    return int(raw)


def _validate_report(report: dict[str, str], binding: dict[str, Any], manifest: dict[str, Any]) -> list[str]:
    reasons: list[str] = []
    horizon = _uint(_required(binding, "interval_end_seconds"), "interval_end_seconds") - _uint(
        _required(binding, "interval_start_seconds"), "interval_start_seconds"
    )
    if horizon <= 0:
        raise ContractError("INVALID_BINDING_INTERVAL")
    if report["service_id"] != manifest["service_id"]:
        raise ContractError("TRAJECTORY_REPORT_SERVICE_ID_MISMATCH")
    if _report_uint(report, "horizon_seconds") != horizon:
        raise ContractError("TRAJECTORY_REPORT_HORIZON_MISMATCH")
    known = _report_uint(report, "known_seconds")
    unknown = _report_uint(report, "unknown_seconds")
    full = _report_uint(report, "full_service_seconds")
    degraded = _report_uint(report, "safe_degraded_seconds")
    below = _report_uint(report, "below_minimum_service_seconds")
    quality_bad = _report_uint(report, "quality_noncompliant_seconds")
    unsafe = _report_uint(report, "unsafe_service_seconds")
    longest = _report_uint(report, "longest_unsafe_episode_seconds")
    if known + unknown != horizon:
        raise ContractError("TRAJECTORY_TIME_ACCOUNTING_MISMATCH")
    if full + degraded + unsafe != known:
        raise ContractError("TRAJECTORY_SERVICE_STATE_ACCOUNTING_MISMATCH")
    if max(full, degraded, unsafe, below, quality_bad, longest) > horizon or longest > unsafe:
        raise ContractError("TRAJECTORY_METRIC_EXCEEDS_HORIZON")
    if below > unsafe:
        raise ContractError("BELOW_FLOOR_TIME_EXCEEDS_UNSAFE_TIME")
    first_breach = _report_optional_uint(report, "first_known_breach_at_seconds")
    start = _uint(_required(binding, "interval_start_seconds"), "interval_start_seconds")
    end = _uint(_required(binding, "interval_end_seconds"), "interval_end_seconds")
    if unsafe > 0 and first_breach is None:
        raise ContractError("UNSAFE_TRAJECTORY_MISSING_FIRST_BREACH")
    if unsafe == 0 and first_breach is not None:
        raise ContractError("FIRST_BREACH_WITHOUT_UNSAFE_SERVICE")
    if first_breach is not None and not (start <= first_breach < end):
        raise ContractError("FIRST_BREACH_OUTSIDE_DECLARED_INTERVAL")
    safe_recovery = _report_optional_uint(report, "safe_recovery_at_seconds")
    safe_elapsed = _report_optional_uint(report, "time_to_safe_recovery_seconds")
    full_recovery = _report_optional_uint(report, "full_recovery_at_seconds")
    full_elapsed = _report_optional_uint(report, "time_to_full_recovery_seconds")
    if unsafe == 0:
        if report["recovery_status"] != "NO_KNOWN_BREACH" or any(x is not None for x in (safe_recovery, safe_elapsed, full_recovery, full_elapsed)):
            raise ContractError("RECOVERY_FIELDS_INCONSISTENT_WITH_NO_BREACH")
    else:
        if report["recovery_status"] == "SAFE_RECOVERY_OBSERVED":
            if first_breach is None or safe_recovery is None or safe_elapsed != safe_recovery - first_breach:
                raise ContractError("SAFE_RECOVERY_FIELDS_INCONSISTENT")
        elif report["recovery_status"] == "SAFE_RECOVERY_NOT_OBSERVED_WITHIN_HORIZON":
            if safe_recovery is not None or safe_elapsed is not None:
                raise ContractError("UNOBSERVED_SAFE_RECOVERY_FIELDS_INCONSISTENT")
        else:
            raise ContractError("UNSUPPORTED_RECOVERY_STATUS")
        if safe_recovery is not None and not (start <= safe_recovery < end):
            raise ContractError("SAFE_RECOVERY_OUTSIDE_DECLARED_INTERVAL")
        if full_recovery is not None:
            if safe_recovery is None or full_recovery < safe_recovery or not (start <= full_recovery < end):
                raise ContractError("FULL_RECOVERY_OUTSIDE_DECLARED_INTERVAL_OR_BEFORE_SAFE_RECOVERY")
            if first_breach is None or full_elapsed != full_recovery - first_breach:
                raise ContractError("FULL_RECOVERY_FIELDS_INCONSISTENT")
        elif full_elapsed is not None:
            raise ContractError("FULL_RECOVERY_DURATION_WITHOUT_RECOVERY_TIME")
    try:
        deficit = float(report["service_deficit_fraction_seconds"])
    except ValueError as exc:
        raise ContractError("INVALID_SERVICE_DEFICIT") from exc
    if not math.isfinite(deficit) or deficit < 0 or deficit > known:
        raise ContractError("INVALID_SERVICE_DEFICIT")
    if unknown > 0:
        reasons.append("TRAJECTORY_HAS_UNKNOWN_INTERVALS")
    floor = binding["minimum_safe_service_fraction"]
    if floor == 0 and below > 0:
        raise ContractError("BELOW_FLOOR_TIME_CONTRADICTS_ZERO_FLOOR")
    if floor == 1 and degraded > 0:
        raise ContractError("SAFE_DEGRADED_TIME_CONTRADICTS_FULL_SERVICE_FLOOR")
    if below > 0:
        reasons.append("SERVICE_BELOW_DECLARED_MINIMUM_FLOOR")
    if binding["quality_required"] and quality_bad > 0:
        reasons.append("REQUIRED_QUALITY_NONCOMPLIANCE")
    if unsafe > 0 and not reasons:
        raise ContractError("UNSAFE_TIME_NOT_EXPLAINED_BY_DECLARED_FLOOR_OR_QUALITY")
    return reasons


def evaluate_case(case: dict[str, Any]) -> dict[str, Any]:
    case_id = str(case.get("case_id", "MISSING_CASE_ID"))
    try:
        manifest = _obj(case.get("manifest"), "manifest")
        binding = _obj(case.get("binding"), "binding")
        subst = _obj(case.get("substitutability"), "substitutability")
        required_manifest = {
            "service_id", "cohort_id", "scenario_id", "scenario_digest", "interval_id",
            "interval_start_seconds", "interval_end_seconds", "time_basis_id", "source_manifest_digest",
        }
        if set(manifest) != required_manifest:
            raise ContractError("MANIFEST_KEYS_MISMATCH")
        required_binding = {
            "schema_id", "schema_version", "service_id", "cohort_id", "scenario_id", "scenario_digest",
            "interval_id", "interval_start_seconds", "interval_end_seconds", "time_basis_id",
            "safe_service_floor_ref", "minimum_safe_service_fraction", "quality_policy_ref", "quality_required",
            "trajectory_kind", "model_owner", "model_ref", "model_version", "model_domain_disposition",
            "trajectory_report_ref", "trajectory_report_digest", "source_manifest_digest",
            "model_domain_evidence_ref", "decision_cutoff_seconds", "source_frontier_max_available_at_seconds", "future_information_used",
        }
        if set(binding) != required_binding:
            raise ContractError("BINDING_KEYS_MISMATCH")
        if binding["schema_id"] != SCHEMA_ID or binding["schema_version"] != SCHEMA_VERSION:
            raise ContractError("UNSUPPORTED_BINDING_SCHEMA")
        for key in ("service_id", "cohort_id", "scenario_id", "interval_id", "time_basis_id"):
            if _str(_required(binding, key), key) != _str(_required(manifest, key), key):
                raise ContractError(f"BINDING_{key.upper()}_MISMATCH")
        for key in ("interval_start_seconds", "interval_end_seconds"):
            if _uint(binding[key], key) != _uint(manifest[key], key):
                raise ContractError(f"BINDING_{key.upper()}_MISMATCH")
        for key in ("scenario_digest", "source_manifest_digest"):
            if _digest(binding[key], key) != _digest(manifest[key], key):
                raise ContractError(f"BINDING_{key.upper()}_MISMATCH")
        _digest(binding["trajectory_report_digest"], "trajectory_report_digest")
        _str(binding["trajectory_report_ref"], "trajectory_report_ref")
        _str(binding["safe_service_floor_ref"], "safe_service_floor_ref")
        _str(binding["quality_policy_ref"], "quality_policy_ref")
        floor = binding["minimum_safe_service_fraction"]
        if isinstance(floor, bool) or not isinstance(floor, (int, float)) or not math.isfinite(floor) or not (0 <= floor <= 1):
            raise ContractError("INVALID_MINIMUM_SAFE_SERVICE_FRACTION")
        _bool(binding["quality_required"], "quality_required")
        cutoff = _uint(binding["decision_cutoff_seconds"], "decision_cutoff_seconds")
        frontier_available = _uint(binding["source_frontier_max_available_at_seconds"], "source_frontier_max_available_at_seconds")
        if frontier_available > cutoff:
            raise ContractError("SOURCE_FRONTIER_AFTER_DECISION_CUTOFF")
        _str(binding["model_domain_evidence_ref"], "model_domain_evidence_ref")
        if _bool(binding["future_information_used"], "future_information_used"):
            raise ContractError("FUTURE_INFORMATION_USED")
        if binding["time_basis_id"] != "UTC_UNIX_SECONDS_V1":
            raise ContractError("UNSUPPORTED_TIME_BASIS")

        raw_report = _required(case, "trajectory_report")
        actual_digest = "sha256:" + hashlib.sha256(raw_report.encode("utf-8")).hexdigest()
        if actual_digest != binding["trajectory_report_digest"]:
            raise ContractError("TRAJECTORY_REPORT_DIGEST_MISMATCH")
        report = _report(raw_report)
        trajectory_reasons = _validate_report(report, binding, manifest)

        kind = _str(binding["trajectory_kind"], "trajectory_kind")
        model_status = _str(binding["model_domain_disposition"], "model_domain_disposition")
        _str(binding["model_owner"], "model_owner")
        _str(binding["model_ref"], "model_ref")
        _str(binding["model_version"], "model_version")
        if kind not in {"SCENARIO_SIMULATION", "FORECAST", "OBSERVED"}:
            raise ContractError("UNSUPPORTED_TRAJECTORY_KIND")
        if kind == "OBSERVED" and model_status != "NOT_APPLICABLE":
            raise ContractError("OBSERVED_TRAJECTORY_MODEL_STATUS_MUST_BE_NOT_APPLICABLE")
        if kind != "OBSERVED" and model_status not in {"QUALIFIED_FOR_SCOPE", "OUT_OF_DOMAIN", "NOT_QUALIFIED", "UNKNOWN"}:
            raise ContractError("INVALID_MODEL_DOMAIN_DISPOSITION")

        sub_disposition = _str(_required(subst, "disposition"), "substitutability_disposition")
        transfer_accepted = _bool(_required(subst, "transfer_accepted"), "transfer_accepted")
        service_delivery = _bool(_required(subst, "service_delivery_established"), "service_delivery_established")
        owner_before = _str(_required(subst, "current_owner_before"), "current_owner_before")
        owner_after = _str(_required(subst, "current_owner_after"), "current_owner_after")
        if service_delivery:
            raise ContractError("HANDOFF_OR_PROVIDER_ASSERTION_CANNOT_ESTABLISH_DELIVERY")
        if transfer_accepted and owner_before == owner_after:
            raise ContractError("ACCEPTED_HANDOFF_WITHOUT_OWNER_CHANGE")
        if not transfer_accepted and owner_before != owner_after:
            raise ContractError("OWNER_CHANGED_WITHOUT_ACCEPTED_HANDOFF")
        if sub_disposition == QUALIFIED_HANDOFF and not transfer_accepted:
            raise ContractError("ACCEPTED_HANDOFF_DISPOSITION_WITHOUT_ACCEPTANCE")
        if sub_disposition not in {QUALIFIED_STANDBY, QUALIFIED_HANDOFF, SUB_UNKNOWN, SUB_UNAVAILABLE, SUB_INVALID}:
            raise ContractError("UNSUPPORTED_SUBSTITUTABILITY_DISPOSITION")

        if sub_disposition == SUB_INVALID:
            disposition, reasons = INVALID, ["SUBSTITUTABILITY_INPUT_INVALID"]
        elif model_status != "QUALIFIED_FOR_SCOPE" and kind != "OBSERVED":
            disposition, reasons = UNKNOWN, ["MODEL_DOMAIN_NOT_QUALIFIED"]
        elif trajectory_reasons and any(r != "TRAJECTORY_HAS_UNKNOWN_INTERVALS" for r in trajectory_reasons):
            disposition, reasons = FLOOR_BREACHED, trajectory_reasons
        elif sub_disposition == SUB_UNAVAILABLE:
            disposition, reasons = UNAVAILABLE, ["SUBSTITUTABILITY_UNAVAILABLE_FOR_SCENARIO"]
        elif sub_disposition == SUB_UNKNOWN:
            disposition, reasons = UNKNOWN, ["SUBSTITUTABILITY_NOT_ESTABLISHED"]
        elif trajectory_reasons:
            disposition, reasons = UNKNOWN, trajectory_reasons
        elif kind == "FORECAST":
            disposition, reasons = UNKNOWN, ["FORECAST_REQUIRES_SEPARATE_CALIBRATION_PROFILE"]
        elif kind == "OBSERVED":
            disposition, reasons = OBSERVED_ONLY, ["HISTORICAL_OBSERVATION_DOES_NOT_ESTABLISH_FUTURE_SUBSTITUTABILITY"]
        elif sub_disposition == QUALIFIED_HANDOFF:
            disposition, reasons = PASS_HANDOFF, ["SERVICE_FLOOR_MET_IN_DECLARED_SCENARIO_MODEL", "HANDOFF_ACCEPTANCE_REMAINS_SEPARATE_FROM_DELIVERY"]
        else:
            disposition, reasons = PASS_SIMULATION, ["SERVICE_FLOOR_MET_IN_DECLARED_SCENARIO_MODEL", "MODEL_RESULT_IS_NOT_FIELD_DELIVERY"]

        return {
            "case_id": case_id,
            "disposition": disposition,
            "reason_codes": sorted(set(reasons)),
            "trajectory_kind": kind,
            "transfer_accepted": transfer_accepted,
            "current_owner_before": owner_before,
            "current_owner_after": owner_after,
            "service_delivery_established": False,
            "underlying_need_resolved": False,
            "claim_ceiling": "A passing scenario result is a model-bound prospective assessment only. It is not observed delivery, causal benefit, physical/statistical independence, legal entitlement, or authority to dispatch.",
        }
    except (ContractError, KeyError, TypeError) as exc:
        return {
            "case_id": case_id,
            "disposition": INVALID,
            "reason_codes": [str(exc) if isinstance(exc, ContractError) else "MALFORMED_CASE"],
            "trajectory_kind": None,
            "transfer_accepted": False,
            "current_owner_before": None,
            "current_owner_after": None,
            "service_delivery_established": False,
            "underlying_need_resolved": False,
            "claim_ceiling": "Invalid input; no service or delivery claim is made.",
        }


def validate_fixture(payload: dict[str, Any]) -> list[dict[str, Any]]:
    if payload.get("profile_version") != SCHEMA_VERSION or payload.get("fixture_status") != "SYNTHETIC_PUBLIC_DEVELOPMENT_ONLY":
        raise ContractError("UNSUPPORTED_FIXTURE_PROFILE")
    cases = payload.get("cases")
    if not isinstance(cases, list) or not cases:
        raise ContractError("CASES_MUST_BE_NONEMPTY_ARRAY")
    ids = [case.get("case_id") for case in cases if isinstance(case, dict)]
    if len(ids) != len(cases) or len(ids) != len(set(ids)):
        raise ContractError("CASE_IDS_MISSING_OR_DUPLICATED")
    reports = []
    for case in cases:
        report = evaluate_case(case)
        expected = _obj(case.get("expected"), "expected")
        if report["disposition"] != _required(expected, "disposition"):
            raise ContractError(f"{report['case_id']}:EXPECTED_DISPOSITION_MISMATCH:{expected.get('disposition')}!={report['disposition']}")
        if report["reason_codes"] != sorted(set(_required(expected, "reason_codes"))):
            raise ContractError(f"{report['case_id']}:EXPECTED_REASON_MISMATCH")
        reports.append(report)
    return reports


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        payload = json.loads(args.fixture.read_text(encoding="utf-8"))
        reports = validate_fixture(payload)
        output = json.dumps({"profile_version": SCHEMA_VERSION, "reports": reports}, sort_keys=True, indent=2) + "\n"
    except (OSError, json.JSONDecodeError, ContractError) as exc:
        print(f"VALIDATION_ERROR: {exc}", file=sys.stderr)
        return 2
    if args.output:
        args.output.write_text(output, encoding="utf-8")
    else:
        sys.stdout.write(output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
