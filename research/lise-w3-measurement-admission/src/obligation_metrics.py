"""Denominator-explicit obligation evaluators with strict numeric and as-of semantics.

This module computes selected metrics only. Missing evidence is indeterminate unless
an explicit, time-bounded OPEN state proves that an incident remained unresolved.
It is not legal compliance certification or physical-truth verification.
"""
from __future__ import annotations

from datetime import datetime, timezone
import math
from typing import Any, Iterable


def _dt(value: str) -> datetime:
    if not isinstance(value, str) or not value:
        raise ValueError("timestamp must be a non-empty string")
    parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if parsed.tzinfo is None or parsed.utcoffset() is None:
        raise ValueError("timestamp must be timezone-aware")
    return parsed.astimezone(timezone.utc)


def _finite_number(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(float(value))
    except (OverflowError, TypeError, ValueError):
        return False


def _base(metric_id: str, expected_ids: list[str], roster_complete: bool) -> dict[str, Any]:
    return {
        "metric_id": metric_id,
        "denominator": len(expected_ids),
        "expected_roster_complete": bool(roster_complete),
        "expected_roster_has_duplicate_ids": len(expected_ids) != len(set(expected_ids)),
        "numerator": 0,
        "known_failures": 0,
        "indeterminate": 0,
        "pending": 0,
        "invalid": 0,
        "coverage_fraction": 0.0 if expected_ids else None,
        "lower_bound_rate": None,
        "upper_bound_rate": None,
        "disposition": "INDETERMINATE",
        "missing_record_ids": [],
        "unexpected_record_ids": [],
        "duplicate_record_ids": [],
        "invalid_record_ids": [],
        "input_errors": [],
        "notes": [],
    }


def evaluate_minimum_threshold(
    *,
    metric_id: str,
    expected_ids: Iterable[str],
    records: Iterable[dict[str, Any]],
    value_field: str,
    minimum: float,
    roster_complete: bool,
    expected_unit: str,
) -> dict[str, Any]:
    """Evaluate a per-subject minimum threshold without coercing string/bool values."""
    ids = list(expected_ids)
    result = _base(metric_id, ids, roster_complete)
    if not _finite_number(minimum):
        result["input_errors"].append("minimum threshold must be a finite JSON number (boolean/string rejected)")
        result["disposition"] = "BLOCKED"
        return result
    if not isinstance(expected_unit, str) or not expected_unit:
        result["input_errors"].append("expected unit must be a non-empty string")
        result["disposition"] = "BLOCKED"
        return result
    if any(not isinstance(item, str) or not item for item in ids):
        result["input_errors"].append("expected subject IDs must be non-empty strings")
        result["disposition"] = "BLOCKED"
        return result

    by_id: dict[str, dict[str, Any]] = {}
    duplicate_ids: set[str] = set()
    for index, record in enumerate(records):
        if not isinstance(record, dict):
            result["invalid_record_ids"].append(f"record_index:{index}:not_object")
            continue
        subject = record.get("subject_id")
        if not isinstance(subject, str) or not subject:
            result["invalid_record_ids"].append(f"record_index:{index}:missing_subject_id")
            continue
        if subject in by_id:
            duplicate_ids.add(subject)
        by_id[subject] = record
    result["duplicate_record_ids"] = sorted(duplicate_ids)
    expected = set(ids)
    result["missing_record_ids"] = sorted(expected - set(by_id))
    result["unexpected_record_ids"] = sorted(set(by_id) - expected)

    success = failures = unknown = invalid = 0
    for subject in ids:
        row = by_id.get(subject)
        if row is None or row.get("quality") != "VALID" or row.get("unit") != expected_unit:
            unknown += 1
            continue
        value = row.get(value_field)
        if not _finite_number(value):
            invalid += 1
            result["invalid_record_ids"].append(subject)
            result["notes"].append(f"measurement for {subject} must be a finite JSON number; booleans and numeric strings are rejected")
        elif value >= minimum:
            success += 1
        else:
            failures += 1

    denominator = len(ids)
    result.update({
        "numerator": success,
        "known_failures": failures,
        "indeterminate": unknown,
        "invalid": invalid,
        "coverage_fraction": ((success + failures + invalid) / denominator) if denominator else None,
        "lower_bound_rate": (success / denominator) if denominator else None,
        "upper_bound_rate": ((success + unknown) / denominator) if denominator else None,
    })
    result["invalid_record_ids"] = sorted(set(result["invalid_record_ids"]))
    if result["expected_roster_has_duplicate_ids"]:
        result["notes"].append("expected roster contains duplicate IDs")
    if result["unexpected_record_ids"]:
        result["notes"].append("unexpected records are excluded from the declared denominator")
    if invalid:
        result["disposition"] = "BLOCKED"
    elif result["invalid_record_ids"]:
        result["disposition"] = "BLOCKED"
        result["input_errors"].append("one or more measurement records cannot be joined to an expected subject ID")
    elif (not roster_complete or result["expected_roster_has_duplicate_ids"]
          or result["duplicate_record_ids"] or result["unexpected_record_ids"]):
        result["disposition"] = "INDETERMINATE"
    elif failures:
        result["disposition"] = "FAIL"
    elif unknown:
        result["disposition"] = "INDETERMINATE"
    elif denominator and success == denominator:
        result["disposition"] = "PASS"
    return result


def evaluate_elapsed_target(
    *,
    metric_id: str,
    expected_incident_ids: Iterable[str],
    incidents: Iterable[dict[str, Any]],
    start_field: str,
    completion_field: str,
    maximum_hours: float,
    minimum_on_time_fraction: float,
    observation_cutoff: str,
    roster_complete: bool,
    state_field: str = "status",
    state_observed_at_field: str = "status_observed_at",
) -> dict[str, Any]:
    """Evaluate elapsed-time compliance using only evidence known at cutoff.

    Missing completion is indeterminate unless the source explicitly reports the
    event OPEN at/before the cutoff. Only that explicit as-of state can establish
    a known overdue miss. A future completion must never be used to reconstruct a
    historical status unless a contemporaneous OPEN observation exists.
    """
    ids = list(expected_incident_ids)
    result = _base(metric_id, ids, roster_complete)
    if not _finite_number(maximum_hours) or maximum_hours <= 0:
        result["input_errors"].append("maximum_hours must be a finite positive JSON number")
    if not _finite_number(minimum_on_time_fraction) or not 0.0 <= minimum_on_time_fraction <= 1.0:
        result["input_errors"].append("minimum_on_time_fraction must be a finite JSON number in [0,1]")
    if result["input_errors"]:
        result["disposition"] = "BLOCKED"
        return result
    if any(not isinstance(item, str) or not item for item in ids):
        result["input_errors"].append("expected incident IDs must be non-empty strings")
        result["disposition"] = "BLOCKED"
        return result
    try:
        cutoff = _dt(observation_cutoff)
    except Exception:
        result["input_errors"].append("invalid observation cutoff")
        result["disposition"] = "BLOCKED"
        return result

    by_id: dict[str, dict[str, Any]] = {}
    duplicate_ids: set[str] = set()
    for index, item in enumerate(incidents):
        if not isinstance(item, dict):
            result["invalid_record_ids"].append(f"record_index:{index}:not_object")
            continue
        incident_id = item.get("incident_id")
        if not isinstance(incident_id, str) or not incident_id:
            result["invalid_record_ids"].append(f"record_index:{index}:missing_incident_id")
            continue
        if incident_id in by_id:
            duplicate_ids.add(incident_id)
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
        completion = None
        completion_is_future = False
        if completion_raw not in (None, ""):
            try:
                completion = _dt(completion_raw)
                if completion < start:
                    unknown += 1
                    result["notes"].append(f"incident {incident_id} has completion before awareness")
                    continue
                completion_is_future = completion > cutoff
            except Exception:
                unknown += 1
                continue

        if completion is not None and not completion_is_future:
            elapsed = (completion - start).total_seconds() / 3600
            if elapsed <= maximum_hours:
                success += 1
            else:
                failure += 1
            continue

        explicit_open = item.get(state_field) == "OPEN"
        try:
            status_at = _dt(item.get(state_observed_at_field, ""))
            status_is_as_of = status_at <= cutoff
        except Exception:
            status_is_as_of = False
        if not (explicit_open and status_is_as_of):
            unknown += 1
            if completion_is_future:
                result["notes"].append(f"future completion for {incident_id} ignored; no contemporaneous OPEN state exists at cutoff")
            else:
                result["notes"].append(f"incident {incident_id} lacks completion and explicit OPEN evidence at cutoff")
            continue

        elapsed_at_cutoff = (cutoff - start).total_seconds() / 3600
        if elapsed_at_cutoff > maximum_hours:
            failure += 1
        else:
            pending += 1

    denominator = len(ids)
    lower = success / denominator if denominator else None
    upper = (success + unknown + pending) / denominator if denominator else None
    result.update({
        "numerator": success,
        "known_failures": failure,
        "indeterminate": unknown,
        "pending": pending,
        "coverage_fraction": ((success + failure) / denominator) if denominator else None,
        "lower_bound_rate": lower,
        "upper_bound_rate": upper,
        "minimum_required_fraction": minimum_on_time_fraction,
        "maximum_elapsed_hours": maximum_hours,
    })
    result["invalid_record_ids"] = sorted(set(result["invalid_record_ids"]))
    if result["invalid_record_ids"]:
        result["disposition"] = "BLOCKED"
        result["input_errors"].append("one or more incident records cannot be joined to an expected incident ID")
    elif result["expected_roster_has_duplicate_ids"] or not roster_complete or result["duplicate_record_ids"] or result["unexpected_record_ids"]:
        result["disposition"] = "INDETERMINATE"
    elif lower is not None and lower >= minimum_on_time_fraction:
        result["disposition"] = "PASS_LOWER_BOUND"
    elif upper is not None and upper < minimum_on_time_fraction:
        result["disposition"] = "FAIL"
    else:
        result["disposition"] = "INDETERMINATE"
    if result["unexpected_record_ids"]:
        result["notes"].append("unexpected incidents are excluded from the declared denominator")
    if pending:
        result["notes"].append("explicitly OPEN incidents remain pending until the deadline is strictly exceeded")
    if unknown:
        result["notes"].append("incidents with missing or unobserved completion/state evidence remain indeterminate")
    return result


SUPPORTED_EVALUATORS = {
    "household_month_delivered_volume": "minimum_threshold",
    "leak_awareness_to_repair_hours": "elapsed_target",
    "burst_awareness_to_isolation_rate": "elapsed_target",
}


def evaluator_support(metric_code: str) -> dict[str, Any]:
    """Return an explicit support disposition for every registry metric."""
    evaluator = SUPPORTED_EVALUATORS.get(metric_code)
    if evaluator is None:
        return {"status": "UNSUPPORTED", "evaluator": None, "reason": "No obligation-specific evaluator is implemented for this metric."}
    return {"status": "SUPPORTED_NOT_EVALUATED", "evaluator": evaluator, "reason": "Metric family is supported; a scoped case and its required evidence must still be evaluated."}
