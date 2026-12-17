"""Global scheduled-window availability measurement with local-threshold binding.

This evaluator measures qualified AVAILABLE/UNAVAILABLE time inside declared
expected-service windows. It does not define a universal threshold, infer
JMP household-reported "available when needed", prove water quantity/quality,
or establish legal applicability or physical truth.
"""
from __future__ import annotations

from datetime import datetime, timezone
import math
import re
from typing import Any, Iterable


_ALLOWED_STATES = {"AVAILABLE", "UNAVAILABLE", "UNKNOWN"}
_ALLOWED_AGGREGATIONS = {
    "COHORT_TIME_WEIGHTED",
    "EQUAL_SERVICE_UNIT_MEAN",
    "EACH_SERVICE_UNIT",
}


def _parse_time(value: Any) -> datetime:
    if not isinstance(value, str) or not value:
        raise ValueError("timestamp must be a non-empty string")
    parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if parsed.tzinfo is None or parsed.utcoffset() is None:
        raise ValueError("timestamp must include a UTC offset")
    return parsed.astimezone(timezone.utc)


def _finite_fraction(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(float(value)) and 0.0 <= value <= 1.0
    except (OverflowError, TypeError, ValueError):
        return False


def _seconds(start: datetime, end: datetime) -> float:
    return (end - start).total_seconds()


def _valid_threshold_binding(binding: Any) -> tuple[bool, str | None]:
    if binding is None:
        return True, None
    if not isinstance(binding, dict):
        return False, "threshold_binding must be an object or null"
    for key in ("profile_id", "profile_sha256", "rule_id", "aggregation_mode"):
        if not isinstance(binding.get(key), str) or not binding[key]:
            return False, f"threshold_binding.{key} must be a non-empty string"
    if not re.fullmatch(r"[0-9a-f]{64}", binding["profile_sha256"]):
        return False, "threshold_binding.profile_sha256 must be a lowercase SHA-256 digest"
    if binding["aggregation_mode"] not in _ALLOWED_AGGREGATIONS:
        return False, "threshold_binding.aggregation_mode is unsupported"
    if not _finite_fraction(binding.get("minimum_fraction")):
        return False, "threshold_binding.minimum_fraction must be a finite number in [0,1]"
    return True, None


def evaluate_global_service_availability(
    *,
    expected_service_unit_ids: Iterable[str],
    expected_windows: Iterable[dict[str, Any]],
    observations: Iterable[dict[str, Any]],
    service_modality: str,
    service_boundary: str,
    service_unit_kind: str,
    observation_cutoff: str,
    roster_complete: bool,
    threshold_binding: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Measure service availability over declared windows known at an as-of cutoff.

    Windows define when service is expected. Time outside those windows is not
    counted as unavailable. Gaps inside windows are unknown, not available.
    Valid observations recorded after the cutoff are ignored. Evidence is clipped
    to the elapsed part of each expected window.

    A local threshold is optional. If supplied, it must bind an exact profile
    digest, rule ID, threshold fraction and aggregation method. No global
    numeric service threshold or aggregation method is supplied by this module.
    """
    result: dict[str, Any] = {
        "evaluator": "scheduled_window_availability_v0.1",
        "status": "BLOCKED",
        "service_modality": service_modality,
        "service_boundary": service_boundary,
        "service_unit_kind": service_unit_kind,
        "observation_cutoff": observation_cutoff,
        "denominator_seconds": 0.0,
        "available_seconds": 0.0,
        "unavailable_seconds": 0.0,
        "unknown_seconds": 0.0,
        "qualified_coverage_fraction": None,
        "time_weighted_lower_bound_fraction": None,
        "time_weighted_upper_bound_fraction": None,
        "equal_service_unit_mean_lower_bound_fraction": None,
        "equal_service_unit_mean_upper_bound_fraction": None,
        "worst_service_unit_lower_bound_fraction": None,
        "service_units": [],
        "future_observations_ignored": 0,
        "future_valid_time_observations_ignored": 0,
        "future_windows_excluded": 0,
        "units_without_elapsed_windows": [],
        "invalid_record_refs": [],
        "overlapping_observation_refs": [],
        "input_errors": [],
        "notes": [],
        "threshold_binding": threshold_binding,
    }

    if not isinstance(service_modality, str) or not service_modality:
        result["input_errors"].append("service_modality must be a non-empty string")
    if not isinstance(service_boundary, str) or not service_boundary:
        result["input_errors"].append("service_boundary must be a non-empty string")
    if not isinstance(service_unit_kind, str) or not service_unit_kind:
        result["input_errors"].append("service_unit_kind must be a non-empty string")
    if type(roster_complete) is not bool:
        result["input_errors"].append("roster_complete must be boolean")

    try:
        cutoff = _parse_time(observation_cutoff)
    except Exception:
        cutoff = None
        result["input_errors"].append("observation_cutoff must be a timezone-aware timestamp")

    threshold_ok, threshold_error = _valid_threshold_binding(threshold_binding)
    if not threshold_ok and threshold_error:
        result["input_errors"].append(threshold_error)

    try:
        unit_ids = list(expected_service_unit_ids)
        windows = list(expected_windows)
        rows = list(observations)
    except Exception:
        result["input_errors"].append("expected IDs, windows and observations must be iterable")
        return result

    if not unit_ids:
        result["input_errors"].append("expected_service_unit_ids must not be empty")
    if any(not isinstance(value, str) or not value for value in unit_ids):
        result["input_errors"].append("expected service-unit IDs must be non-empty strings")
    valid_unit_ids = [value for value in unit_ids if isinstance(value, str) and value]
    if len(valid_unit_ids) != len(set(valid_unit_ids)):
        result["input_errors"].append("expected service-unit IDs must be unique")

    expected_units = set(value for value in unit_ids if isinstance(value, str))
    window_map: dict[tuple[str, str], dict[str, Any]] = {}
    windows_by_unit: dict[str, list[dict[str, Any]]] = {}
    for index, row in enumerate(windows):
        ref = f"window_index:{index}"
        if not isinstance(row, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        unit_id = row.get("service_unit_id")
        window_id = row.get("window_id")
        if not isinstance(unit_id, str) or not unit_id or not isinstance(window_id, str) or not window_id:
            result["invalid_record_refs"].append(f"{ref}:missing_service_unit_or_window_id")
            continue
        if unit_id not in expected_units:
            result["invalid_record_refs"].append(f"{ref}:unexpected_service_unit:{unit_id}")
            continue
        if row.get("service_modality") != service_modality or row.get("service_boundary") != service_boundary:
            result["invalid_record_refs"].append(f"{ref}:service_modality_or_boundary_mismatch")
            continue
        key = (unit_id, window_id)
        if key in window_map:
            result["invalid_record_refs"].append(f"{ref}:duplicate_window:{unit_id}/{window_id}")
            continue
        try:
            start = _parse_time(row.get("starts_at"))
            end = _parse_time(row.get("ends_at"))
            if end <= start:
                raise ValueError("window end must be after start")
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_window_interval")
            continue
        item = {
            "service_unit_id": unit_id,
            "window_id": window_id,
            "starts_at": start,
            "ends_at": end,
        }
        window_map[key] = item
        windows_by_unit.setdefault(unit_id, []).append(item)

    if not windows:
        result["input_errors"].append("expected_windows must not be empty")
    for unit_id, items in windows_by_unit.items():
        items.sort(key=lambda x: (x["starts_at"], x["ends_at"], x["window_id"]))
        for previous, current in zip(items, items[1:]):
            if current["starts_at"] < previous["ends_at"]:
                result["invalid_record_refs"].append(
                    f"overlapping_expected_windows:{unit_id}:{previous['window_id']}:{current['window_id']}"
                )

    if result["input_errors"] or result["invalid_record_refs"] or cutoff is None or not threshold_ok:
        result["input_errors"] = sorted(set(result["input_errors"]))
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        return result

    # Initialize each unit independently so missing schedules remain visible.
    totals: dict[str, dict[str, float]] = {
        unit_id: {
            "denominator_seconds": 0.0,
            "available_seconds": 0.0,
            "unavailable_seconds": 0.0,
            "unknown_seconds": 0.0,
        }
        for unit_id in unit_ids
    }
    elapsed_window_map: dict[tuple[str, str], tuple[datetime, datetime]] = {}
    for key, window in window_map.items():
        start = window["starts_at"]
        end = min(window["ends_at"], cutoff)
        if start >= cutoff:
            result["future_windows_excluded"] += 1
            continue
        if end <= start:
            continue
        elapsed_window_map[key] = (start, end)
        totals[key[0]]["denominator_seconds"] += _seconds(start, end)

    # Parse, bind and as-of filter observations before timeline construction.
    observations_by_window: dict[tuple[str, str], list[dict[str, Any]]] = {}
    observation_ids: set[str] = set()
    for index, row in enumerate(rows):
        ref = f"observation_index:{index}"
        if not isinstance(row, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        try:
            observed_at = _parse_time(row.get("observed_at"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_observed_at")
            continue
        # A record not observed until after the cutoff did not exist for this
        # historical evaluation. Ignore it before validating its other fields.
        if observed_at > cutoff:
            result["future_observations_ignored"] += 1
            continue
        obs_id = row.get("observation_id")
        unit_id = row.get("service_unit_id")
        window_id = row.get("window_id")
        if not isinstance(obs_id, str) or not obs_id:
            result["invalid_record_refs"].append(f"{ref}:missing_observation_id")
            continue
        if obs_id in observation_ids:
            result["invalid_record_refs"].append(f"{ref}:duplicate_observation_id:{obs_id}")
            continue
        observation_ids.add(obs_id)
        if not isinstance(unit_id, str) or not isinstance(window_id, str):
            result["invalid_record_refs"].append(f"{ref}:missing_service_unit_or_window_id")
            continue
        if unit_id not in expected_units:
            result["invalid_record_refs"].append(f"{ref}:unexpected_service_unit:{unit_id}")
            continue
        key = (unit_id, window_id)
        if key not in window_map:
            result["invalid_record_refs"].append(f"{ref}:unknown_expected_window:{unit_id}/{window_id}")
            continue
        if row.get("service_boundary") != service_boundary or row.get("service_modality") != service_modality:
            result["invalid_record_refs"].append(f"{ref}:service_modality_or_boundary_mismatch")
            continue
        state = row.get("state")
        if not isinstance(state, str) or state not in _ALLOWED_STATES:
            result["invalid_record_refs"].append(f"{ref}:invalid_state")
            continue
        try:
            start = _parse_time(row.get("starts_at"))
            end = _parse_time(row.get("ends_at"))
            if end <= start:
                raise ValueError("observation end must be after start")
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_observation_interval_or_time")
            continue

        # Forecast/future-valid-time rows cannot contribute to an as-of observation.
        if start >= cutoff:
            result["future_valid_time_observations_ignored"] += 1
            continue
        # Evidence unavailable at the historical cutoff cannot rewrite history.
        if key not in elapsed_window_map:
            continue
        window_start, window_end = elapsed_window_map[key]
        clipped_start = max(start, window_start)
        clipped_end = min(end, window_end)
        if clipped_end <= clipped_start:
            result["invalid_record_refs"].append(f"{ref}:observation_outside_expected_window")
            continue
        qualified = row.get("quality") == "VALID"
        effective_state = state if qualified else "UNKNOWN"
        observations_by_window.setdefault(key, []).append({
            "observation_id": obs_id,
            "starts_at": clipped_start,
            "ends_at": clipped_end,
            "state": effective_state,
        })

    if result["invalid_record_refs"]:
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        result["status"] = "BLOCKED"
        result["input_errors"].append("one or more windows or observations are malformed or cannot be joined")
        return result

    # Partition each expected window. Unobserved gaps are explicitly UNKNOWN.
    for key, (window_start, window_end) in elapsed_window_map.items():
        unit_id = key[0]
        intervals = sorted(
            observations_by_window.get(key, []),
            key=lambda x: (x["starts_at"], x["ends_at"], x["observation_id"]),
        )
        cursor = window_start
        for interval in intervals:
            start = interval["starts_at"]
            end = interval["ends_at"]
            if start < cursor:
                result["overlapping_observation_refs"].append(
                    f"{key[0]}/{key[1]}:{interval['observation_id']}"
                )
                continue
            if start > cursor:
                totals[unit_id]["unknown_seconds"] += _seconds(cursor, start)
            duration = _seconds(start, end)
            totals[unit_id][
                "available_seconds" if interval["state"] == "AVAILABLE"
                else "unavailable_seconds" if interval["state"] == "UNAVAILABLE"
                else "unknown_seconds"
            ] += duration
            cursor = end
        if cursor < window_end:
            totals[unit_id]["unknown_seconds"] += _seconds(cursor, window_end)

    if result["overlapping_observation_refs"]:
        result["overlapping_observation_refs"] = sorted(set(result["overlapping_observation_refs"]))
        result["status"] = "BLOCKED"
        result["input_errors"].append("overlapping observation intervals create ambiguous service state")
        return result

    unit_results: list[dict[str, Any]] = []
    for unit_id in unit_ids:
        item = totals[unit_id]
        denominator = item["denominator_seconds"]
        if denominator <= 0:
            result["units_without_elapsed_windows"].append(unit_id)
            lower = upper = coverage = None
        else:
            lower = item["available_seconds"] / denominator
            upper = (item["available_seconds"] + item["unknown_seconds"]) / denominator
            coverage = (
                item["available_seconds"] + item["unavailable_seconds"]
            ) / denominator
        unit_results.append({
            "service_unit_id": unit_id,
            **item,
            "qualified_coverage_fraction": coverage,
            "lower_bound_fraction": lower,
            "upper_bound_fraction": upper,
        })

    denominator = sum(item["denominator_seconds"] for item in totals.values())
    available = sum(item["available_seconds"] for item in totals.values())
    unavailable = sum(item["unavailable_seconds"] for item in totals.values())
    unknown = sum(item["unknown_seconds"] for item in totals.values())
    result.update({
        "denominator_seconds": denominator,
        "available_seconds": available,
        "unavailable_seconds": unavailable,
        "unknown_seconds": unknown,
        "qualified_coverage_fraction": (available + unavailable) / denominator if denominator else None,
        "time_weighted_lower_bound_fraction": available / denominator if denominator else None,
        "time_weighted_upper_bound_fraction": (available + unknown) / denominator if denominator else None,
        "service_units": unit_results,
    })

    evaluated_units = [item for item in unit_results if item["lower_bound_fraction"] is not None]
    if evaluated_units:
        result["equal_service_unit_mean_lower_bound_fraction"] = sum(
            item["lower_bound_fraction"] for item in evaluated_units
        ) / len(evaluated_units)
        result["equal_service_unit_mean_upper_bound_fraction"] = sum(
            item["upper_bound_fraction"] for item in evaluated_units
        ) / len(evaluated_units)
        result["worst_service_unit_lower_bound_fraction"] = min(
            item["lower_bound_fraction"] for item in evaluated_units
        )

    if not roster_complete or result["units_without_elapsed_windows"] or denominator <= 0:
        result["status"] = "INDETERMINATE"
        result["notes"].append("incomplete roster or expected-window coverage prevents a complete cohort claim")
        return result

    if threshold_binding is None:
        result["status"] = "MEASURED_NOT_EVALUATED"
        result["notes"].append("no local threshold supplied; no global availability pass/fail threshold is defined")
        return result

    threshold = float(threshold_binding["minimum_fraction"])
    mode = threshold_binding["aggregation_mode"]
    if mode == "COHORT_TIME_WEIGHTED":
        lower = result["time_weighted_lower_bound_fraction"]
        upper = result["time_weighted_upper_bound_fraction"]
    elif mode == "EQUAL_SERVICE_UNIT_MEAN":
        lower = result["equal_service_unit_mean_lower_bound_fraction"]
        upper = result["equal_service_unit_mean_upper_bound_fraction"]
    else:
        unit_lowers = [item["lower_bound_fraction"] for item in unit_results]
        unit_uppers = [item["upper_bound_fraction"] for item in unit_results]
        lower = min(unit_lowers)
        upper = min(unit_uppers)

    if lower is not None and lower >= threshold:
        result["status"] = "PASS_LOWER_BOUND"
    elif upper is not None and upper < threshold:
        result["status"] = "FAIL"
    else:
        result["status"] = "INDETERMINATE"
    result["notes"].append(
        f"threshold applied from local profile {threshold_binding['profile_id']} rule {threshold_binding['rule_id']}"
    )
    return result
