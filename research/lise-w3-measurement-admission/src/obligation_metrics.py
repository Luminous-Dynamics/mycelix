"""Separate denominator-explicit evaluators for selected SA water obligations.

These functions calculate only declared metric logic over supplied records. They
are not legal compliance certification, instrument validation, or W3 admission.
"""
from __future__ import annotations
from datetime import datetime, timezone
import math
from typing import Any, Iterable


def _finite_real(value: Any) -> bool:
    """Accept finite JSON-like numbers, never bools or numeric strings."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _dt(value: str) -> datetime:
    parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if parsed.tzinfo is None or parsed.utcoffset() is None:
        raise ValueError("timestamp must be timezone-aware")
    return parsed.astimezone(timezone.utc)


def _base(metric_id: str, expected_ids: list[str], roster_complete: bool) -> dict[str, Any]:
    return {
        "metric_id": metric_id, "denominator": len(expected_ids),
        "expected_roster_complete": bool(roster_complete),
        "expected_roster_has_duplicate_ids": len(expected_ids) != len(set(expected_ids)),
        "numerator": 0, "known_failures": 0, "indeterminate": 0, "pending": 0,
        "coverage_fraction": 0.0 if expected_ids else None,
        "lower_bound_rate": None, "upper_bound_rate": None, "disposition": "INDETERMINATE",
        "missing_record_ids": [], "unexpected_record_ids": [], "duplicate_record_ids": [], "notes": [],
    }


def evaluate_minimum_threshold(*, metric_id: str, expected_ids: Iterable[str],
                               records: Iterable[dict[str, Any]], value_field: str,
                               minimum: float, roster_complete: bool,
                               expected_unit: str) -> dict[str, Any]:
    """Evaluate a per-subject minimum threshold, retaining unknown subjects."""
    ids = list(expected_ids)
    result = _base(metric_id, ids, roster_complete)
    if not _finite_real(minimum):
        result["indeterminate"] = len(ids)
        result["notes"].append("invalid minimum threshold: finite numeric value required")
        return result
    by_id: dict[str, dict[str, Any]] = {}
    duplicate_ids: set[str] = set()
    for record in records:
        subject = record.get("subject_id")
        if subject in by_id:
            duplicate_ids.add(str(subject))
            result["notes"].append(f"duplicate record for subject {subject}")
        by_id[subject] = record
    result["duplicate_record_ids"] = sorted(duplicate_ids)
    expected = set(ids)
    result["missing_record_ids"] = sorted(expected - set(by_id))
    result["unexpected_record_ids"] = sorted(set(by_id) - expected)
    success = failures = unknown = 0
    for subject in ids:
        row = by_id.get(subject)
        if row is None or row.get("quality") != "VALID" or row.get("unit") != expected_unit:
            unknown += 1
            continue
        raw_value = row.get(value_field)
        if not _finite_real(raw_value):
            unknown += 1
            result["notes"].append(f"subject {subject} has a non-numeric or non-finite measurement")
            continue
        if raw_value >= minimum:
            success += 1
        else:
            failures += 1
    denominator = len(ids)
    result.update({
        "numerator": success, "known_failures": failures, "indeterminate": unknown,
        "coverage_fraction": ((success + failures) / denominator) if denominator else None,
        "lower_bound_rate": (success / denominator) if denominator else None,
        "upper_bound_rate": ((success + unknown) / denominator) if denominator else None,
    })
    if result["expected_roster_has_duplicate_ids"]:
        result["notes"].append("expected roster contains duplicate IDs")
    if result["unexpected_record_ids"]:
        result["notes"].append("unexpected records make the expected roster inconsistent")
    if (not roster_complete or result["expected_roster_has_duplicate_ids"]
            or result["duplicate_record_ids"] or result["unexpected_record_ids"]):
        result["disposition"] = "INDETERMINATE"
    elif failures:
        result["disposition"] = "FAIL"
    elif unknown:
        result["disposition"] = "INDETERMINATE"
    elif denominator and success == denominator:
        result["disposition"] = "PASS"
    return result


def evaluate_elapsed_target(*, metric_id: str, expected_incident_ids: Iterable[str],
                            incidents: Iterable[dict[str, Any]], start_field: str,
                            completion_field: str, maximum_hours: float,
                            minimum_on_time_fraction: float, observation_cutoff: str,
                            roster_complete: bool,
                            event_state_field: str = "state_as_of_cutoff") -> dict[str, Any]:
    """Evaluate an elapsed-time cohort target with conservative denominator bounds."""
    ids = list(expected_incident_ids)
    result = _base(metric_id, ids, roster_complete)
    if (not _finite_real(maximum_hours) or maximum_hours <= 0
            or not _finite_real(minimum_on_time_fraction)
            or not 0.0 <= minimum_on_time_fraction <= 1.0):
        result["notes"].append("invalid elapsed-time target parameters")
        return result
    if any(not isinstance(item, str) or not item for item in ids):
        result["notes"].append("expected incident IDs must be non-empty strings")
        return result
    try:
        cutoff = _dt(observation_cutoff)
    except Exception:
        result["notes"].append("invalid observation cutoff")
        return result
    by_id: dict[str, dict[str, Any]] = {}
    duplicate_ids: set[str] = set()
    for item in incidents:
        incident_id = item.get("incident_id")
        if incident_id in by_id:
            duplicate_ids.add(str(incident_id))
            result["notes"].append(f"duplicate incident record {incident_id}")
        by_id[incident_id] = item
    result["duplicate_record_ids"] = sorted(duplicate_ids)
    expected = set(ids)
    result["missing_record_ids"] = sorted(expected - set(by_id))
    result["unexpected_record_ids"] = sorted(set(by_id) - expected)
    success = failure = unknown = pending = 0
    for incident_id in ids:
        item = by_id.get(incident_id)
        if item is None:
            unknown += 1
            continue
        try:
            start = _dt(item[start_field])
        except Exception:
            unknown += 1
            continue
        if start > cutoff:
            unknown += 1
            result["notes"].append(f"incident {incident_id} starts after the evaluation cutoff")
            continue
        completion_raw = item.get(completion_field)
        if completion_raw in (None, ""):
            # Missing telemetry is not proof that the incident remained open.
            # Only an explicit state recorded as of the cutoff can establish that.
            if item.get(event_state_field) != "OPEN":
                unknown += 1
                result["notes"].append(
                    f"incident {incident_id} has no completion time and no explicit OPEN state at cutoff")
                continue
            elapsed_at_cutoff = (cutoff - start).total_seconds() / 3600
            if elapsed_at_cutoff > maximum_hours:
                failure += 1
            else:
                pending += 1
            continue
        try:
            completion = _dt(completion_raw)
            elapsed = (completion - start).total_seconds() / 3600
        except Exception:
            unknown += 1
            continue
        if elapsed < 0:
            unknown += 1
        elif completion > cutoff:
            # Ignore the future completion. Use only an explicit as-of state to
            # determine whether the incident was known to remain OPEN at cutoff.
            if item.get(event_state_field) != "OPEN":
                unknown += 1
                result["notes"].append(
                    f"incident {incident_id} completion is after cutoff without an explicit OPEN state")
                continue
            elapsed_at_cutoff = (cutoff - start).total_seconds() / 3600
            if elapsed_at_cutoff > maximum_hours:
                failure += 1
            else:
                pending += 1
            result["notes"].append(f"incident {incident_id} completion occurs after the evaluation cutoff")
        elif elapsed <= maximum_hours:
            success += 1
        else:
            failure += 1
    denominator = len(ids)
    lower = success / denominator if denominator else None
    upper = (success + unknown + pending) / denominator if denominator else None
    result.update({
        "numerator": success, "known_failures": failure, "indeterminate": unknown, "pending": pending,
        "coverage_fraction": ((success + failure) / denominator) if denominator else None,
        "lower_bound_rate": lower, "upper_bound_rate": upper,
        "minimum_required_fraction": minimum_on_time_fraction, "maximum_elapsed_hours": maximum_hours,
    })
    if (result["expected_roster_has_duplicate_ids"] or not roster_complete
            or result["duplicate_record_ids"] or result["unexpected_record_ids"]):
        result["disposition"] = "INDETERMINATE"
    elif lower is not None and lower >= minimum_on_time_fraction:
        result["disposition"] = "PASS_LOWER_BOUND"
    elif upper is not None and upper < minimum_on_time_fraction:
        result["disposition"] = "FAIL"
    else:
        result["disposition"] = "INDETERMINATE"
    if result["unexpected_record_ids"]:
        result["notes"].append("unexpected incidents make the expected roster inconsistent")
    if pending:
        result["notes"].append("pending incidents remain in the denominator and are not counted as on-time")
    if unknown:
        result["notes"].append("incidents with missing/invalid evidence remain in the denominator")
    return result
