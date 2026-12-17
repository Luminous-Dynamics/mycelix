"""JMP expanded household drinking-water experience summaries.

This module preserves expanded household questions as separate weighted
variables. It does not create a composite service score or infer legal
thresholds, full SDG 6.1.1, design-based variance or physical service truth.
"""
from __future__ import annotations

import math
from datetime import datetime
from typing import Any, Iterable


W1_CODES = {"11", "12", "13", "14", "21", "31", "32", "41", "42", "51", "61", "62", "72", "81", "82", "91", "96"}
PIPED_CODES = {"11", "12", "13", "14"}
PACKAGED_CODES = {"81", "82"}
SPECIAL = {"NOT_ASKED", "NOT_APPLICABLE", "NO_RESPONSE", "DONT_KNOW"}

CATEGORIES = {
    "w3_source_location": {"IN_DWELLING", "IN_YARD_OR_PLOT", "ELSEWHERE"},
    "xw2_collector_role": {"ADULT_WOMAN", "ADULT_MAN", "GIRL", "BOY"},
    "xw4_piped_network_type": {"UTILITY_NETWORK", "COMMUNITY_NETWORK", "HOUSEHOLD_NETWORK"},
    "xw5_availability_frequency": {"ALWAYS", "MOST_OF_TIME", "SOME_OF_TIME", "RARELY"},
    "xw6_reason_unavailable": {"SOURCE_UNAVAILABLE", "TOO_EXPENSIVE", "SOURCE_INACCESSIBLE", "OTHER"},
    "xw7_piped_hours_category": {"HOURS_24", "HOURS_18_TO_24", "HOURS_12_TO_17", "HOURS_6_TO_11", "HOURS_LT_6"},
    "xw9_large_tank_present": {"YES", "NO"},
    "xw9_storage_insufficiency": {"YES_AT_LEAST_ONCE", "NO"},
    "xw9_fill_period": {"LAST_WEEK", "LAST_MONTH"},
    "xw10_small_container_status": {"NOT_STORED", "STORED_COVERED", "STORED_UNCOVERED", "UNABLE_TO_OBSERVE"},
    "xw13_household_treatment": {"YES", "NO"},
    "xw15_acceptability": {"ACCEPTABLE", "UNACCEPTABLE_TASTE", "UNACCEPTABLE_COLOUR", "UNACCEPTABLE_SMELL", "UNACCEPTABLE_MATERIALS", "UNACCEPTABLE_OTHER"},
}
NUMERIC = {
    "w4_collection_minutes": (1, 997),
    "xw3_trips_last_week": (0, 97),
    "xw8_days_unavailable": (0, 31),
    "xw9_capacity_litres": (1, 9997),
    "xw9_fill_count": (0, 97),
}
SOURCE_FIELDS = {"w1_main_source_code", "w2_secondary_source_code", "xw11_wet_source_code", "xw11_dry_source_code"}
MULTI_SELECT_FIELDS = {"xw1_other_source_codes", "xw14_treatment_methods"}
XW14_METHODS = {"BOIL", "BLEACH_CHLORINE", "CLOTH_FILTER", "WATER_FILTER", "SOLAR_DISINFECTION", "SETTLE", "OTHER"}
QUESTION_FIELDS = [
    "w1_main_source_code", "w2_secondary_source_code", "w3_source_location",
    "w4_collection_minutes", "xw1_other_source_codes", "xw2_collector_role",
    "xw3_trips_last_week", "xw4_piped_network_type", "xw5_availability_frequency",
    "xw6_reason_unavailable", "xw7_piped_hours_category", "xw8_days_unavailable",
    "xw9_large_tank_present", "xw9_capacity_litres", "xw9_fill_count",
    "xw9_fill_period", "xw9_storage_insufficiency", "xw10_small_container_status",
    "xw11_wet_source_code", "xw11_dry_source_code",
    "xw13_household_treatment", "xw14_treatment_methods", "xw15_acceptability",
]


def _parse_aware(value: Any) -> datetime:
    if not isinstance(value, str) or not value:
        raise ValueError("timestamp must be non-empty text")
    result = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if result.tzinfo is None or result.utcoffset() is None:
        raise ValueError("timestamp must be timezone-aware")
    return result


def _finite_positive(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(float(value)) and float(value) > 0
    except (OverflowError, TypeError, ValueError):
        return False


def _weight(row: dict[str, Any], basis: str) -> float | None:
    if basis == "HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE":
        weight, size = row.get("household_weight"), row.get("de_jure_household_size")
        if not _finite_positive(weight) or type(size) is not int or size <= 0:
            return None
        try:
            total = float(weight) * size
        except (OverflowError, TypeError, ValueError):
            return None
        return total if math.isfinite(total) and total > 0 else None
    if basis == "DIRECT_POPULATION_WEIGHT":
        value = row.get("population_weight")
        return float(value) if _finite_positive(value) else None
    return None


def _state_or_value(field: str, value: Any) -> Any:
    if value is None:
        return "NO_RESPONSE"
    if isinstance(value, str) and value in SPECIAL:
        return value
    if field in CATEGORIES:
        if not isinstance(value, str) or value not in CATEGORIES[field]:
            raise ValueError(f"{field}: invalid response category")
        return value
    if field in NUMERIC:
        if field == "w4_collection_minutes" and value == "NO_COLLECTION":
            return value
        low, high = NUMERIC[field]
        if type(value) is not int or value < low or value > high:
            raise ValueError(f"{field}: value outside valid integer range")
        return value
    if field in SOURCE_FIELDS:
        if not isinstance(value, str) or value not in W1_CODES:
            raise ValueError(f"{field}: unknown JMP source code")
        return value
    if field in MULTI_SELECT_FIELDS:
        allowed = W1_CODES if field == "xw1_other_source_codes" else XW14_METHODS
        if not isinstance(value, list) or any(not isinstance(x, str) or x not in allowed for x in value):
            raise ValueError(f"{field}: expected a list of recognized codes")
        if len(value) != len(set(value)):
            raise ValueError(f"{field}: duplicate code")
        return value
    if field == "w5_response":
        if not isinstance(value, str) or value not in {"YES_AT_LEAST_ONCE", "NO_ALWAYS_SUFFICIENT", "DONT_KNOW"}:
            raise ValueError("w5_response: invalid normalized W5 answer")
        return value
    if field == "xw14_treatment_methods" and value == "DONT_KNOW":
        return value
    raise ValueError(f"unknown field: {field}")


def _default_question_values(row: dict[str, Any] | None) -> dict[str, Any]:
    data = row or {}
    output = {
        field: _state_or_value(field, data.get(field))
        for field in QUESTION_FIELDS
    }
    output["w5_response"] = _state_or_value("w5_response", data.get("w5_response"))
    return output


def _normalise_skip_patterns(values: dict[str, Any]) -> None:
    main = values["w1_main_source_code"]
    secondary = values["w2_secondary_source_code"]

    if main in PACKAGED_CODES:
        effective_source = secondary if secondary not in SPECIAL else None
    elif main in W1_CODES:
        if secondary not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"}:
            raise ValueError("W2 is only applicable when the main source is packaged water")
        values["w2_secondary_source_code"] = "NOT_APPLICABLE"
        effective_source = main
    else:
        if secondary not in SPECIAL:
            raise ValueError("W2 cannot be joined without a packaged W1 main source")
        effective_source = None

    if main in W1_CODES and isinstance(values["xw1_other_source_codes"], list):
        if main in values["xw1_other_source_codes"]:
            raise ValueError("XW1 alternative sources must not duplicate the W1 main source")

    # JMP W3/W4 skip path. Missing source identity must not imply a structural skip.
    if effective_source in {"11", "12"}:
        if values["w3_source_location"] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"}:
            raise ValueError("W3 is structurally skipped for on-premises piped sources")
        if values["w4_collection_minutes"] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"} and values["w4_collection_minutes"] != "NO_COLLECTION":
            raise ValueError("W4 is structurally skipped for on-premises piped sources")
        values["w3_source_location"] = "NOT_APPLICABLE"
        values["w4_collection_minutes"] = "NOT_APPLICABLE"
    elif effective_source in {"13", "14", "61", "62", "72", "91"}:
        if values["w3_source_location"] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"}:
            raise ValueError("W3 is structurally skipped for this source code")
        values["w3_source_location"] = "NOT_APPLICABLE"
    elif effective_source in W1_CODES:
        if values["w3_source_location"] in {"IN_DWELLING", "IN_YARD_OR_PLOT"}:
            if values["w4_collection_minutes"] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"} and values["w4_collection_minutes"] != "NO_COLLECTION":
                raise ValueError("W4 is skipped when source is in the dwelling or yard/plot")
            values["w4_collection_minutes"] = "NOT_APPLICABLE"

    if effective_source is None:
        for field in ("w3_source_location", "w4_collection_minutes", "xw4_piped_network_type", "xw7_piped_hours_category"):
            if values[field] not in SPECIAL and values[field] != "NO_COLLECTION":
                raise ValueError(f"{field} cannot be scope-checked without a known W1/W2 source")
    is_piped = effective_source in PIPED_CODES
    if effective_source in W1_CODES and not is_piped:
        if values["xw4_piped_network_type"] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"}:
            raise ValueError("XW4 network type is only applicable to piped supplies")
        if values["xw7_piped_hours_category"] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"}:
            raise ValueError("XW7 piped-supply hours are only applicable to piped supplies")
        values["xw4_piped_network_type"] = "NOT_APPLICABLE"
        values["xw7_piped_hours_category"] = "NOT_APPLICABLE"

    if values["w5_response"] in {"NO_ALWAYS_SUFFICIENT", "DONT_KNOW"}:
        if values["xw6_reason_unavailable"] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"}:
            raise ValueError("XW6 reason is only applicable after W5 Yes")
        values["xw6_reason_unavailable"] = "NOT_APPLICABLE"
    elif values["w5_response"] == "NO_RESPONSE" and values["xw6_reason_unavailable"] not in SPECIAL:
        raise ValueError("XW6 cannot be interpreted when the W5 follow-up trigger is missing")

    if values["w4_collection_minutes"] in {"NO_COLLECTION", "NOT_ASKED", "NOT_APPLICABLE"}:
        for field in ("xw2_collector_role", "xw3_trips_last_week"):
            if values[field] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"}:
                raise ValueError(f"{field} cannot be answered when collection is not applicable")
            values[field] = "NOT_APPLICABLE"

    treatment = values["xw13_household_treatment"]
    methods = values["xw14_treatment_methods"]
    if treatment in {"NO", "DONT_KNOW", "NOT_ASKED", "NOT_APPLICABLE", "NO_RESPONSE"}:
        if methods not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE", "DONT_KNOW"}:
            raise ValueError("XW14 methods are a follow-up to XW13 Yes")
        values["xw14_treatment_methods"] = "NOT_APPLICABLE" if treatment in {"NO", "NOT_ASKED", "NOT_APPLICABLE"} else "NO_RESPONSE"
    elif treatment == "YES":
        if isinstance(methods, list) and not methods:
            raise ValueError("XW14 requires at least one selected method or Don't know")
    if values["xw9_large_tank_present"] == "NO":
        for field in ("xw9_capacity_litres", "xw9_fill_count", "xw9_fill_period", "xw9_storage_insufficiency"):
            if values[field] not in {"NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE"}:
                raise ValueError(f"{field} cannot be answered when no large storage tank is reported")
            values[field] = "NOT_APPLICABLE"

    if type(values["xw9_fill_count"]) is int and values["xw9_fill_period"] not in {"LAST_WEEK", "LAST_MONTH"}:
        raise ValueError("XW9 fill count must bind its last-week or last-month reference period")


def _summarize_field(field: str, values: list[tuple[Any, float]]) -> dict[str, Any]:
    not_asked = sum(w for v, w in values if v == "NOT_ASKED")
    not_applicable = sum(w for v, w in values if v == "NOT_APPLICABLE")
    eligible = [(v, w) for v, w in values if v not in {"NOT_ASKED", "NOT_APPLICABLE"}]
    eligible_weight = sum(w for _, w in eligible)
    no_response = sum(w for v, w in eligible if v == "NO_RESPONSE")
    dont_know = sum(w for v, w in eligible if v == "DONT_KNOW")
    result = {
        "eligible_population_weight": eligible_weight,
        "not_asked_population_weight": not_asked,
        "not_applicable_population_weight": not_applicable,
        "no_response_population_weight": no_response,
        "dont_know_population_weight": dont_know,
        "known_response_population_weight": 0.0,
        "known_response_coverage_fraction": None,
        "weighted_distribution": {},
    }
    if field in MULTI_SELECT_FIELDS:
        selected: dict[str, float] = {}
        known_weight = 0.0
        empty_selection_weight = 0.0
        for value, weight in eligible:
            if isinstance(value, list):
                known_weight += weight
                if not value:
                    empty_selection_weight += weight
                for code in value:
                    selected[code] = selected.get(code, 0.0) + weight
        result["weighted_selections"] = dict(sorted(selected.items()))
        if field == "xw1_other_source_codes":
            result["no_other_source_population_weight"] = empty_selection_weight
        else:
            result["no_method_list_population_weight"] = empty_selection_weight

    elif field in NUMERIC:
        numeric = [(v, w) for v, w in eligible if type(v) is int]
        no_collection_weight = sum(w for v, w in eligible if v == "NO_COLLECTION")
        numeric_weight = sum(w for _, w in numeric)
        known_weight = numeric_weight + no_collection_weight
        result["weighted_sum"] = sum(v * w for v, w in numeric)
        result["weighted_mean_among_observed"] = (
            result["weighted_sum"] / numeric_weight if numeric_weight else None
        )
        result["observed_min"] = min((v for v, _ in numeric), default=None)
        result["observed_max"] = max((v for v, _ in numeric), default=None)
        result["weighted_distribution"] = (
            {"NO_COLLECTION": no_collection_weight} if no_collection_weight else {}
        )
    else:
        distribution: dict[str, float] = {}
        known_weight = 0.0
        for value, weight in eligible:
            if value in SPECIAL:
                continue
            known_weight += weight
            distribution[value] = distribution.get(value, 0.0) + weight
        result["weighted_distribution"] = dict(sorted(distribution.items()))
    result["known_response_population_weight"] = known_weight
    result["known_response_coverage_fraction"] = (
        known_weight / eligible_weight if eligible_weight else None
    )
    return result


def evaluate_jmp_expanded_household_water(
    *,
    expected_households: Iterable[dict[str, Any]],
    responses: Iterable[dict[str, Any]],
    survey_round_id: str,
    weight_basis: str,
    source_crosswalk_binding: dict[str, str],
    expanded_question_mapping_binding: dict[str, str],
    assessment_cutoff: str,
    roster_complete: bool,
) -> dict[str, Any]:
    """Summarize JMP W3/W4 and XW1-XW11 without collapsing their meanings.

    Missing response rows count as NO_RESPONSE for all eligible questions.
    Explicit NOT_ASKED and NOT_APPLICABLE values are excluded from that
    question's eligible denominator but reported separately.
    """
    result: dict[str, Any] = {
        "evaluator": "jmp_expanded_household_water_v0.1",
        "status": "BLOCKED",
        "survey_round_id": survey_round_id,
        "weight_basis": weight_basis,
        "assessment_cutoff": assessment_cutoff,
        "expected_household_count": 0,
        "responding_household_count": 0,
        "future_interviews_ignored": 0,
        "missing_response_household_ids": [],
        "unexpected_response_household_ids": [],
        "duplicate_response_household_ids": [],
        "invalid_record_refs": [],
        "input_errors": [],
        "question_summaries": {},
        "source_crosswalk_binding": source_crosswalk_binding,
        "expanded_question_mapping_binding": expanded_question_mapping_binding,
        "design_variance_status": "NOT_ESTIMATED",
        "confidence_intervals": None,
        "claim_ceiling": "JMP_EXPANDED_HOUSEHOLD_WATER_DESCRIPTIVE_SUMMARIES_ONLY",
    }
    if not isinstance(survey_round_id, str) or not survey_round_id:
        result["input_errors"].append("survey_round_id must be non-empty text")
    if not isinstance(weight_basis, str) or weight_basis not in {"HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE", "DIRECT_POPULATION_WEIGHT"}:
        result["input_errors"].append("unsupported weight_basis")
    if type(roster_complete) is not bool:
        result["input_errors"].append("roster_complete must be boolean")
    for binding, label in (
        (source_crosswalk_binding, "source_crosswalk_binding"),
        (expanded_question_mapping_binding, "expanded_question_mapping_binding"),
    ):
        if (
            not isinstance(binding, dict)
            or not isinstance(binding.get("profile_id"), str)
            or not binding.get("profile_id")
            or not isinstance(binding.get("profile_sha256"), str)
        ):
            result["input_errors"].append(f"{label} requires profile_id and profile_sha256")
        elif len(binding["profile_sha256"]) != 64 or any(c not in "0123456789abcdef" for c in binding["profile_sha256"]):
            result["input_errors"].append(f"{label}.profile_sha256 must be lowercase SHA-256 hex")
    try:
        cutoff = _parse_aware(assessment_cutoff)
    except Exception:
        cutoff = None
        result["input_errors"].append("assessment_cutoff must be timezone-aware ISO-8601")

    try:
        frame = list(expected_households)
        rows = list(responses)
    except Exception:
        result["input_errors"].append("expected_households and responses must be iterable")
        return result
    result["expected_household_count"] = len(frame)
    if not frame:
        result["input_errors"].append("expected_households must not be empty")

    frame_by_id: dict[str, dict[str, Any]] = {}
    weights: dict[str, float] = {}
    for index, household in enumerate(frame):
        ref = f"frame_index:{index}"
        if not isinstance(household, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        household_id = household.get("household_id")
        if not isinstance(household_id, str) or not household_id:
            result["invalid_record_refs"].append(f"{ref}:missing_household_id")
            continue
        if household_id in frame_by_id:
            result["invalid_record_refs"].append(f"{ref}:duplicate_household_id")
            continue
        weight = _weight(household, weight_basis)
        if weight is None:
            result["invalid_record_refs"].append(f"{ref}:invalid_or_non_finite_population_weight")
            continue
        frame_by_id[household_id] = household
        weights[household_id] = weight

    response_by_id: dict[str, dict[str, Any]] = {}
    response_ids: set[str] = set()
    unexpected: list[str] = []
    duplicate_households: list[str] = []
    for index, row in enumerate(rows):
        ref = f"response_index:{index}"
        if not isinstance(row, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        try:
            interviewed = _parse_aware(row.get("interviewed_at"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_interviewed_at")
            continue
        if cutoff is not None and interviewed > cutoff:
            result["future_interviews_ignored"] += 1
            continue
        response_id = row.get("response_id")
        household_id = row.get("household_id")
        if not isinstance(response_id, str) or not response_id:
            result["invalid_record_refs"].append(f"{ref}:missing_response_id")
            continue
        if response_id in response_ids:
            result["invalid_record_refs"].append(f"{ref}:duplicate_response_id")
            continue
        response_ids.add(response_id)
        if not isinstance(household_id, str) or not household_id:
            result["invalid_record_refs"].append(f"{ref}:missing_household_id")
            continue
        if household_id not in frame_by_id:
            unexpected.append(household_id)
            continue
        if household_id in response_by_id:
            duplicate_households.append(household_id)
            continue
        if row.get("survey_round_id") != survey_round_id:
            result["invalid_record_refs"].append(f"{ref}:survey_round_mismatch")
            continue
        response_by_id[household_id] = row

    result["missing_response_household_ids"] = sorted(set(frame_by_id) - set(response_by_id))
    result["unexpected_response_household_ids"] = sorted(set(unexpected))
    result["duplicate_response_household_ids"] = sorted(set(duplicate_households))
    if result["input_errors"] or result["invalid_record_refs"] or unexpected or duplicate_households:
        result["status"] = "BLOCKED"
        return result

    field_values: dict[str, list[tuple[Any, float]]] = {field: [] for field in QUESTION_FIELDS}
    xw9_fill_period_values: list[tuple[Any, Any, float]] = []
    for household_id, weight in weights.items():
        row = response_by_id.get(household_id)
        try:
            values = _default_question_values(row)
            _normalise_skip_patterns(values)
        except Exception as error:
            result["invalid_record_refs"].append(f"household:{household_id}:{error}")
            continue
        for field in QUESTION_FIELDS:
            field_values[field].append((values[field], weight))
        xw9_fill_period_values.append((
            values["xw9_fill_count"], values["xw9_fill_period"], weight
        ))
    if result["invalid_record_refs"]:
        result["status"] = "BLOCKED"
        return result

    for field, values in field_values.items():
        result["question_summaries"][field] = _summarize_field(field, values)

    # Refill counts are only comparable within the same reference period.
    # Do not publish one pooled mean mixing last-week and last-month counts.
    fill_summary = result["question_summaries"]["xw9_fill_count"]
    fill_summary.pop("weighted_mean_among_observed", None)
    fill_summary.pop("weighted_sum", None)
    fill_summary.pop("observed_min", None)
    fill_summary.pop("observed_max", None)
    by_period: dict[str, dict[str, float]] = {
        "LAST_WEEK": {"weighted_sum": 0.0, "observed_population_weight": 0.0},
        "LAST_MONTH": {"weighted_sum": 0.0, "observed_population_weight": 0.0},
    }
    for count, period, weight in xw9_fill_period_values:
        if type(count) is int and period in by_period:
            by_period[period]["weighted_sum"] += count * weight
            by_period[period]["observed_population_weight"] += weight
    for period, values in by_period.items():
        observed_weight = values["observed_population_weight"]
        values["weighted_mean"] = (
            values["weighted_sum"] / observed_weight if observed_weight > 0 else None
        )
    fill_summary["weighted_means_by_reference_period"] = by_period

    if not roster_complete or not frame_by_id:
        result["status"] = "INDETERMINATE"
        result["input_errors"].append("incomplete expected household roster")
    elif (
        result["missing_response_household_ids"]
        or result["future_interviews_ignored"]
        or any(
            summary["no_response_population_weight"] > 0
            or summary["dont_know_population_weight"] > 0
            for summary in result["question_summaries"].values()
        )
    ):
        result["status"] = "MEASURED_WITH_UNKNOWN"
    else:
        result["status"] = "MEASURED"
    result["responding_household_count"] = len(response_by_id)
    result["notes"] = [
        "Every question remains a separate measure; no weighted composite score is produced.",
        "XW5 and XW7 remain categorical; categories are not converted into exact uptime or litres.",
        "XW6 cost reason is not a complete affordability assessment.",
        "XW3 collector category is a survey aggregate and should not be published with household member identity.",
        "W5, operational interval availability, network supply, water quality and full SDG 6.1.1 are not inferred by this module.",
        "Design-based variance is not estimated.",
    ]
    return result
