"""JMP 2018 expanded household drinking-water measures XW5–XW9.

This is a survey-summary method, not official JMP estimation software.
It preserves separate question populations, skips, source references,
measurement periods and unknown states. It does not calculate SDG 6.1.1.
"""
from __future__ import annotations

import math
import re
from typing import Any, Iterable


SOURCE_CLASSES = {"IMPROVED", "UNIMPROVED", "SURFACE_WATER", "REVIEW_REQUIRED"}
XW5_FREQUENCY = {"ALWAYS_AVAILABLE", "MOST_OF_TIME", "SOME_OF_TIME", "RARELY", "DONT_KNOW"}
XW5_BINARY = {"ALWAYS_AVAILABLE", "NOT_ALWAYS_AVAILABLE", "DONT_KNOW"}
XW6_REASONS = {"SOURCE_UNAVAILABLE", "TOO_EXPENSIVE", "SOURCE_INACCESSIBLE", "OTHER", "DONT_KNOW", "NOT_ASKED"}
XW7_BANDS = {"HOURS_24", "HOURS_18_24", "HOURS_12_17", "HOURS_6_11", "HOURS_LT_6", "DONT_KNOW", "NOT_ASKED"}
XW9_TANK_PRESENCE = {"YES", "NO", "DONT_KNOW", "NOT_ASKED"}
XW9_STORAGE_SUFFICIENCY = {"YES_AT_LEAST_ONCE", "NO", "DONT_KNOW"}


def _finite_positive(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        number = float(value)
        return math.isfinite(number) and number > 0
    except (OverflowError, TypeError, ValueError):
        return False


def _binding_valid(value: Any, label: str) -> str | None:
    if not isinstance(value, dict):
        return f"{label} must be an object"
    if not isinstance(value.get("profile_id"), str) or not value["profile_id"]:
        return f"{label}.profile_id must be a non-empty string"
    digest = value.get("profile_sha256")
    if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
        return f"{label}.profile_sha256 must be a lowercase SHA-256 digest"
    return None


def _weighted_categories(
    rows: list[tuple[str, float, str]],
    categories: set[str],
) -> dict[str, Any]:
    counts = {category: 0 for category in sorted(categories)}
    weights = {category: 0.0 for category in sorted(categories)}
    denominator = 0.0
    for _, weight, category in rows:
        denominator += weight
        counts[category] += 1
        weights[category] += weight
    if not math.isfinite(denominator):
        raise OverflowError("weighted response denominator is non-finite")
    shares = {
        category: (weights[category] / denominator if denominator else None)
        for category in sorted(categories)
    }
    known_weight = sum(
        weights[category] for category in categories
        if category not in {"DONT_KNOW", "NO_RESPONSE", "NOT_ASKED"}
    )
    return {
        "unweighted_count": len(rows),
        "weighted_denominator": denominator,
        "category_counts": counts,
        "category_population_weights": weights,
        "category_weight_shares": shares,
        "known_response_coverage_fraction": known_weight / denominator if denominator else None,
        "unknown_weight": denominator - known_weight,
    }


def evaluate_jmp_expanded_household_water(
    *,
    expected_households: Iterable[dict[str, Any]],
    responses: Iterable[dict[str, Any]],
    survey_round_id: str,
    weight_basis: str,
    survey_design_binding: dict[str, Any],
    source_classification_binding: dict[str, Any],
    response_mapping_binding: dict[str, Any],
    storage_reference_period: str,
    assessment_cutoff: str,
    roster_complete: bool,
) -> dict[str, Any]:
    """Summarize JMP expanded XW5–XW9 separately with household population weights.

    expected_households fields:
      household_id, source_classification, availability_source_question,
      availability_source_code, xw7_applicability, and either
      household_weight + de_jure_household_size or population_weight.

    response fields:
      response_id, household_id, survey_round_id, interviewed_at, w5_response,
      xw5_availability, xw6_main_reason, xw7_hours_band, xw8_days_unavailable,
      xw9_has_large_tank, xw9_capacity_litres, xw9_fill_count,
      xw9_storage_insufficient. The storage reference period is supplied once
      at survey-round level and bound to the response mapping profile.

    XW6 is eligible only when W5=YES_AT_LEAST_ONCE. XW7 eligibility is
    supplied by the versioned survey mapping. XW9 follow-up variables are
    eligible only when the household reports a large storage tank.
    """
    result: dict[str, Any] = {
        "evaluator": "jmp_expanded_household_water_xw5_xw9_v0.1",
        "status": "BLOCKED",
        "survey_round_id": survey_round_id,
        "weight_basis": weight_basis,
        "survey_design_binding": survey_design_binding,
        "storage_reference_period": storage_reference_period,
        "assessment_cutoff": assessment_cutoff,
        "design_variance_status": "NOT_ESTIMATED",
        "confidence_intervals": None,
        "expected_household_count": 0,
        "matched_household_count": 0,
        "missing_response_household_ids": [],
        "duplicate_response_household_ids": [],
        "unexpected_response_household_ids": [],
        "invalid_record_refs": [],
        "input_errors": [],
        "source_class_population_weights": {
            source_class: 0.0 for source_class in sorted(SOURCE_CLASSES)
        },
        "xw5": {},
        "xw6": {},
        "xw7": {},
        "xw8": {},
        "xw9": {},
        "claim_ceiling": "JMP_EXPANDED_HOUSEHOLD_WATER_QUESTIONS_XW5_XW9_ONLY",
        "notes": [
            "XW5 is a categorical household report, not the core W5 sufficiency question or an uptime percentage.",
            "XW6 identifies one main access barrier; cost response is not a complete affordability measure.",
            "XW7 is typically for piped supplies; applicability is supplied by the survey instrument mapping.",
            "XW8 is a household-reported number of unavailable days, not an event-level outage log.",
            "XW9 refers to large storage tanks; capacity, fill counts and storage sufficiency are separate measures.",
            "No official JMP estimation, SDG 6.1.1 calculation or design-based variance is performed.",
        ],
    }

    if not isinstance(survey_round_id, str) or not survey_round_id:
        result["input_errors"].append("survey_round_id must be non-empty")
    if not isinstance(weight_basis, str) or weight_basis not in {
        "HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE", "DIRECT_POPULATION_WEIGHT"
    }:
        result["input_errors"].append("weight_basis is unsupported")
    if not isinstance(storage_reference_period, str) or storage_reference_period not in {"WEEK", "MONTH"}:
        result["input_errors"].append("storage_reference_period must be WEEK or MONTH")
    if type(roster_complete) is not bool:
        result["input_errors"].append("roster_complete must be boolean")
    for binding, label in (
        (survey_design_binding, "survey_design_binding"),
        (source_classification_binding, "source_classification_binding"),
        (response_mapping_binding, "response_mapping_binding"),
    ):
        error = _binding_valid(binding, label)
        if error:
            result["input_errors"].append(error)

    if not isinstance(response_mapping_binding, dict) or not isinstance(response_mapping_binding.get("xw5_scale"), str) or response_mapping_binding.get("xw5_scale") not in {"FREQUENCY_5_LEVEL", "BINARY"}:
        result["input_errors"].append("response_mapping_binding.xw5_scale must be FREQUENCY_5_LEVEL or BINARY")
    if not isinstance(response_mapping_binding, dict) or response_mapping_binding.get("storage_reference_period") != storage_reference_period:
        result["input_errors"].append("response mapping storage_reference_period must match the declared WEEK/MONTH period")

    if not isinstance(assessment_cutoff, str) or not assessment_cutoff:
        cutoff = None
        result["input_errors"].append("assessment_cutoff must be a timezone-aware ISO timestamp")
    else:
        try:
            from datetime import datetime
            cutoff = datetime.fromisoformat(assessment_cutoff.replace("Z", "+00:00"))
            if cutoff.tzinfo is None or cutoff.utcoffset() is None:
                raise ValueError("timezone required")
        except Exception:
            cutoff = None
            result["input_errors"].append("assessment_cutoff must be a timezone-aware ISO timestamp")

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
            result["invalid_record_refs"].append(f"{ref}:duplicate_household_id:{household_id}")
            continue
        source_class = household.get("source_classification")
        if not isinstance(source_class, str) or source_class not in SOURCE_CLASSES:
            result["invalid_record_refs"].append(f"{ref}:unknown_source_classification")
            continue
        source_question = household.get("availability_source_question")
        source_code = household.get("availability_source_code")
        if not isinstance(source_question, str) or source_question not in {"W1", "W2"} or not isinstance(source_code, str) or not re.fullmatch(r"[0-9]{2}", source_code):
            result["invalid_record_refs"].append(f"{ref}:invalid_availability_source_binding")
            continue
        xw7_applicability = household.get("xw7_applicability")
        if not isinstance(xw7_applicability, str) or xw7_applicability not in {"APPLICABLE", "NOT_APPLICABLE", "REVIEW_REQUIRED"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_xw7_applicability")
            continue
        xw9_applicability = household.get("xw9_applicability")
        if not isinstance(xw9_applicability, str) or xw9_applicability not in {"APPLICABLE", "NOT_APPLICABLE", "REVIEW_REQUIRED"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_xw9_applicability")
            continue

        if weight_basis == "HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE":
            survey_weight = household.get("household_weight")
            household_size = household.get("de_jure_household_size")
            if not _finite_positive(survey_weight):
                result["invalid_record_refs"].append(f"{ref}:invalid_household_weight")
                continue
            if type(household_size) is not int or household_size <= 0:
                result["invalid_record_refs"].append(f"{ref}:invalid_de_jure_household_size")
                continue
            try:
                population_weight = float(survey_weight) * household_size
            except (OverflowError, ValueError, TypeError):
                result["invalid_record_refs"].append(f"{ref}:population_weight_overflow")
                continue
        else:
            survey_weight = household.get("population_weight")
            if not _finite_positive(survey_weight):
                result["invalid_record_refs"].append(f"{ref}:invalid_population_weight")
                continue
            population_weight = float(survey_weight)
        if not math.isfinite(population_weight) or population_weight <= 0:
            result["invalid_record_refs"].append(f"{ref}:invalid_population_weight")
            continue
        frame_by_id[household_id] = household
        weights[household_id] = population_weight

    response_by_id: dict[str, dict[str, Any]] = {}
    response_ids: set[str] = set()
    future_interviews_ignored = 0
    for index, row in enumerate(rows):
        ref = f"response_index:{index}"
        if not isinstance(row, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        try:
            from datetime import datetime
            interviewed = datetime.fromisoformat(row.get("interviewed_at", "").replace("Z", "+00:00"))
            if interviewed.tzinfo is None or interviewed.utcoffset() is None:
                raise ValueError("timezone required")
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_interviewed_at")
            continue
        if cutoff is not None and interviewed > cutoff:
            future_interviews_ignored += 1
            continue
        response_id = row.get("response_id")
        household_id = row.get("household_id")
        if not isinstance(response_id, str) or not response_id:
            result["invalid_record_refs"].append(f"{ref}:missing_response_id")
            continue
        if response_id in response_ids:
            result["invalid_record_refs"].append(f"{ref}:duplicate_response_id:{response_id}")
            continue
        response_ids.add(response_id)
        if not isinstance(household_id, str) or not household_id:
            result["invalid_record_refs"].append(f"{ref}:missing_household_id")
            continue
        if household_id not in frame_by_id:
            result["unexpected_response_household_ids"].append(household_id)
            continue
        if household_id in response_by_id:
            result["duplicate_response_household_ids"].append(household_id)
            continue
        if row.get("survey_round_id") != survey_round_id:
            result["invalid_record_refs"].append(f"{ref}:survey_round_mismatch")
            continue
        response_by_id[household_id] = row

    result["missing_response_household_ids"] = sorted(set(frame_by_id) - set(response_by_id))
    result["unexpected_response_household_ids"] = sorted(set(result["unexpected_response_household_ids"]))
    result["duplicate_response_household_ids"] = sorted(set(result["duplicate_response_household_ids"]))
    if result["input_errors"] or result["invalid_record_refs"] or result["unexpected_response_household_ids"] or result["duplicate_response_household_ids"]:
        result["status"] = "BLOCKED"
        result["input_errors"].append("frame or response records are invalid, duplicated, or unjoinable")
        result["input_errors"] = sorted(set(result["input_errors"]))
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        return result

    # Every household in the declared frame contributes to source-class totals
    # and to XW5/XW8; per-question eligibility is handled separately.
    xw5_rows: list[tuple[str, float, str]] = []
    xw5_categories = XW5_FREQUENCY if response_mapping_binding.get("xw5_scale") == "FREQUENCY_5_LEVEL" else XW5_BINARY
    xw5_value_map = {
        "ALWAYS_AVAILABLE": "ALWAYS_AVAILABLE",
        "MOST_OF_TIME": "MOST_OF_TIME",
        "SOME_OF_TIME": "SOME_OF_TIME",
        "RARELY": "RARELY",
        "NOT_ALWAYS_AVAILABLE": "NOT_ALWAYS_AVAILABLE",
        "DONT_KNOW": "DONT_KNOW",
    }
    xw6_rows: list[tuple[str, float, str]] = []
    xw6_categories = XW6_REASONS | {"NO_RESPONSE"}
    xw7_rows: list[tuple[str, float, str]] = []
    xw7_categories = XW7_BANDS | {"NO_RESPONSE"}
    xw8_rows: list[tuple[str, float, int | str]] = []
    xw8_unknown_weight = 0.0
    xw8_eligible_weight = 0.0
    xw8_known_days_weight = 0.0
    xw8_known_response_weight = 0.0
    xw9_presence_rows: list[tuple[str, float, str]] = []
    xw9_presence_categories = XW9_TANK_PRESENCE | {"NO_RESPONSE"}
    xw9_capacity_rows: list[tuple[str, float, int | str]] = []
    xw9_fill_rows: list[tuple[str, float, int | str]] = []
    xw9_sufficiency_rows: list[tuple[str, float, str]] = []
    xw9_storage_sufficiency_categories = XW9_STORAGE_SUFFICIENCY | {"NO_RESPONSE"}
    xw6_not_applicable_weight = 0.0
    xw7_not_applicable_weight = 0.0
    xw7_review_required_weight = 0.0
    xw9_module_not_applicable_weight = 0.0
    xw9_no_tank_weight = 0.0
    xw9_unknown_eligibility_weight = 0.0
    xw9_dont_know_tank_weight = 0.0
    xw9_not_asked_tank_weight = 0.0
    xw9_no_response_tank_weight = 0.0
    xw9_review_required_weight = 0.0
    xw6_unknown_eligibility_weight = 0.0
    xw8_not_asked_weight = 0.0

    for household_id, household in frame_by_id.items():
        weight = weights[household_id]
        source_class = household["source_classification"]
        result["source_class_population_weights"][source_class] += weight
        row = response_by_id.get(household_id)
        w5 = row.get("w5_response") if row is not None else None
        if w5 not in (None, "YES_AT_LEAST_ONCE", "NO_ALWAYS_SUFFICIENT", "DONT_KNOW"):
            result["invalid_record_refs"].append(f"response:{household_id}:invalid_core_w5_followup_state")
            continue

        # XW5 frequency categories are not derived from core W5.
        xw5 = row.get("xw5_availability") if row is not None else None
        if xw5 is None or xw5 == "DONT_KNOW":
            xw5_value = "DONT_KNOW" if xw5 == "DONT_KNOW" else "NO_RESPONSE"
        elif not isinstance(xw5, str):
            xw5_value = "INVALID"
        else:
            xw5_value = xw5_value_map.get(xw5, "INVALID")
        if xw5_value == "INVALID":
            result["invalid_record_refs"].append(f"response:{household_id}:invalid_xw5_availability")
            continue
        if xw5_value not in xw5_categories and xw5_value not in {"DONT_KNOW", "NO_RESPONSE"}:
            result["invalid_record_refs"].append(f"response:{household_id}:xw5_category_not_allowed_by_profile")
            continue
        xw5_rows.append((household_id, weight, xw5_value))

        # XW6 is a select-one follow-up to core W5 YES_AT_LEAST_ONCE.
        xw6 = row.get("xw6_main_reason") if row is not None else None
        if w5 == "YES_AT_LEAST_ONCE":
            if xw6 is None:
                xw6_value = "NO_RESPONSE"
            elif isinstance(xw6, str) and xw6 in XW6_REASONS:
                xw6_value = xw6
            else:
                result["invalid_record_refs"].append(f"response:{household_id}:invalid_xw6_reason_or_skip")
                continue
            xw6_rows.append((household_id, weight, xw6_value))
        elif w5 == "NO_ALWAYS_SUFFICIENT":
            if xw6 not in (None, "NOT_ASKED", "NOT_APPLICABLE"):
                result["invalid_record_refs"].append(f"response:{household_id}:xw6_answer_when_w5_followup_not_eligible")
                continue
            xw6_not_applicable_weight += weight
        else:
            if xw6 not in (None, "NOT_ASKED", "NOT_APPLICABLE"):
                result["invalid_record_refs"].append(f"response:{household_id}:xw6_answer_with_unknown_w5_eligibility")
                continue
            xw6_unknown_eligibility_weight += weight

        # XW7 applicability is an externally reviewed survey-instrument decision.
        applicability = household["xw7_applicability"]
        xw7 = row.get("xw7_hours_band") if row is not None else None
        if applicability == "APPLICABLE":
            if xw7 is None:
                xw7_value = "NO_RESPONSE"
            elif isinstance(xw7, str) and xw7 in XW7_BANDS:
                xw7_value = xw7
            else:
                result["invalid_record_refs"].append(f"response:{household_id}:invalid_xw7_hours_or_skip")
                continue
            xw7_rows.append((household_id, weight, xw7_value))
        elif applicability == "NOT_APPLICABLE":
            if xw7 not in (None, "NOT_APPLICABLE"):
                result["invalid_record_refs"].append(f"response:{household_id}:xw7_answer_for_not_applicable_supply")
                continue
            xw7_not_applicable_weight += weight
        else:
            if xw7 not in (None, "REVIEW_REQUIRED"):
                result["invalid_record_refs"].append(f"response:{household_id}:xw7_answer_with_unresolved_applicability")
                continue
            xw7_review_required_weight += weight

        # XW8 counts unavailable days in a past month; no hourly conversion.
        xw8 = row.get("xw8_days_unavailable") if row is not None else None
        xw8_eligible_weight += weight
        if xw8 is None or xw8 == 98 or xw8 == "DONT_KNOW":
            xw8_unknown_weight += weight
        elif xw8 == "NOT_ASKED":
            xw8_unknown_weight += weight
            xw8_not_asked_weight += weight
        elif type(xw8) is int and 0 <= xw8 <= 31:
            xw8_rows.append((household_id, weight, xw8))
            xw8_known_days_weight += xw8 * weight
            xw8_known_response_weight += weight
        else:
            result["invalid_record_refs"].append(f"response:{household_id}:invalid_xw8_days_unavailable")
            continue

        # XW9 tank owner question gates capacity/fills/storage follow-ups.
        tank = row.get("xw9_has_large_tank") if row is not None else None
        xw9_applicability = household["xw9_applicability"]
        if xw9_applicability == "NOT_APPLICABLE":
            if any(value not in (None, "NOT_APPLICABLE") for value in (
                row.get("xw9_has_large_tank") if row else None,
                row.get("xw9_capacity_litres") if row else None,
                row.get("xw9_fill_count") if row else None,
                row.get("xw9_storage_insufficient") if row else None,
            )):
                result["invalid_record_refs"].append(f"response:{household_id}:xw9_answer_for_not_applicable_household")
                continue
            xw9_module_not_applicable_weight += weight
            continue
        if xw9_applicability == "REVIEW_REQUIRED":
            if any(value not in (None, "NOT_APPLICABLE") for value in (
                row.get("xw9_has_large_tank") if row else None,
                row.get("xw9_capacity_litres") if row else None,
                row.get("xw9_fill_count") if row else None,
                row.get("xw9_storage_insufficient") if row else None,
            )):
                result["invalid_record_refs"].append(f"response:{household_id}:xw9_answer_with_unresolved_applicability")
                continue
            xw9_review_required_weight += weight
            continue
        if tank is None:
            tank_value = "NO_RESPONSE"
        elif isinstance(tank, str) and tank in XW9_TANK_PRESENCE:
            tank_value = tank
        else:
            result["invalid_record_refs"].append(f"response:{household_id}:invalid_xw9_tank_presence")
            continue
        xw9_presence_rows.append((household_id, weight, tank_value))

        capacity = row.get("xw9_capacity_litres") if row is not None else None
        fills = row.get("xw9_fill_count") if row is not None else None
        storage_suff = row.get("xw9_storage_insufficient") if row is not None else None
        if tank == "YES":
            if capacity is None or capacity == 9998 or capacity == "DONT_KNOW":
                capacity_value: int | str = "DONT_KNOW"
            elif type(capacity) is int and 1 <= capacity <= 9997:
                capacity_value = capacity
            else:
                result["invalid_record_refs"].append(f"response:{household_id}:invalid_xw9_capacity")
                continue
            xw9_capacity_rows.append((household_id, weight, capacity_value))

            if fills is None or fills == 98 or fills == "DONT_KNOW":
                fills_value: int | str = "DONT_KNOW"
            elif type(fills) is int and 0 <= fills <= 97:
                fills_value = fills
            else:
                result["invalid_record_refs"].append(f"response:{household_id}:invalid_xw9_fill_count")
                continue
            xw9_fill_rows.append((household_id, weight, fills_value))

            if storage_suff is None:
                storage_value = "NO_RESPONSE"
            elif isinstance(storage_suff, str) and storage_suff in XW9_STORAGE_SUFFICIENCY:
                storage_value = storage_suff
            else:
                result["invalid_record_refs"].append(f"response:{household_id}:invalid_xw9_storage_sufficiency")
                continue
            xw9_sufficiency_rows.append((household_id, weight, storage_value))
        elif tank == "NO":
            if any(value not in (None, "NOT_APPLICABLE") for value in (capacity, fills, storage_suff)):
                result["invalid_record_refs"].append(f"response:{household_id}:xw9_detail_given_without_large_tank")
                continue
            xw9_no_tank_weight += weight
        else:
            if any(value not in (None, "NOT_APPLICABLE") for value in (capacity, fills, storage_suff)):
                result["invalid_record_refs"].append(f"response:{household_id}:xw9_detail_given_with_unknown_tank_presence")
                continue
            xw9_unknown_eligibility_weight += weight
            if tank == "DONT_KNOW":
                xw9_dont_know_tank_weight += weight
            elif tank == "NOT_ASKED":
                xw9_not_asked_tank_weight += weight
            else:
                xw9_no_response_tank_weight += weight

    if result["invalid_record_refs"]:
        result["status"] = "BLOCKED"
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        result["input_errors"].append("one or more expanded survey answers violate mappings, denominators or skip patterns")
        return result

    try:
        xw5_result = _weighted_categories(xw5_rows, set(xw5_categories) | {"DONT_KNOW", "NO_RESPONSE"})
        xw6_result = _weighted_categories(xw6_rows, xw6_categories)
        xw7_result = _weighted_categories(xw7_rows, xw7_categories)
        xw9_presence_result = _weighted_categories(xw9_presence_rows, xw9_presence_categories)
        xw9_suff_result = _weighted_categories(xw9_sufficiency_rows, xw9_storage_sufficiency_categories)
    except OverflowError:
        result["status"] = "BLOCKED"
        result["input_errors"].append("one or more expanded-question weighted denominators are non-finite")
        return result

    if not all(math.isfinite(v) for v in (xw8_eligible_weight, xw8_unknown_weight, xw8_known_days_weight, xw8_known_response_weight)):
        result["status"] = "BLOCKED"
        result["input_errors"].append("XW8 weighted totals are non-finite")
        return result
    xw8_denominator = xw8_eligible_weight
    xw8_lower = xw8_known_days_weight / xw8_denominator if xw8_denominator else None
    xw8_upper = (
        (xw8_known_days_weight + 31 * xw8_unknown_weight) / xw8_denominator
        if xw8_denominator else None
    )
    if xw8_upper is not None and not math.isfinite(xw8_upper):
        result["status"] = "BLOCKED"
        result["input_errors"].append("XW8 upper-bound weighted mean is non-finite")
        return result
    xw8_result = {
        "eligible_weighted_denominator": xw8_denominator,
        "known_days_weighted_sum": xw8_known_days_weight,
        "known_response_weight": xw8_known_response_weight,
        "unknown_response_weight": xw8_unknown_weight,
        "not_asked_weight": xw8_not_asked_weight,
        "known_response_coverage_fraction": (
            xw8_known_response_weight / xw8_denominator if xw8_denominator else None
        ),
        "weighted_mean_days_lower_bound": xw8_lower,
        "weighted_mean_days_upper_bound": xw8_upper,
        "maximum_reportable_days": 31,
        "unit": "DAYS_IN_PAST_MONTH",
    }

    def numeric_measure(rows_numeric: list[tuple[str, float, int | str]], max_value: int, unit: str) -> dict[str, Any]:
        known_weight = sum(weight for _, weight, value in rows_numeric if isinstance(value, int))
        unknown_weight = sum(weight for _, weight, value in rows_numeric if value == "DONT_KNOW")
        weighted_sum = sum(weight * value for _, weight, value in rows_numeric if isinstance(value, int))
        denominator = known_weight + unknown_weight
        if not all(math.isfinite(v) for v in (known_weight, unknown_weight, weighted_sum, denominator)):
            raise OverflowError("numeric XW9 weighted totals are non-finite")
        lower = weighted_sum / denominator if denominator else None
        upper = (weighted_sum + max_value * unknown_weight) / denominator if denominator else None
        if (lower is not None and not math.isfinite(lower)) or (upper is not None and not math.isfinite(upper)):
            raise OverflowError("numeric XW9 weighted mean bound is non-finite")
        return {
            "eligible_weighted_denominator": denominator,
            "known_value_weight": known_weight,
            "unknown_value_weight": unknown_weight,
            "weighted_mean_lower_bound": lower,
            "weighted_mean_upper_bound": upper,
            "unit": unit,
        }

    result["matched_household_count"] = len(response_by_id)
    result["future_interviews_ignored"] = future_interviews_ignored
    if not math.isfinite(sum(result["source_class_population_weights"].values())):
        result["status"] = "BLOCKED"
        result["input_errors"].append("source-class population-weight totals are non-finite")
        return result
    result["xw5"] = {
        **xw5_result,
        "question": "categorical perceived availability frequency from main source",
        "measurement_not_equivalent_to": ["core_W5_sufficiency", "operational_uptime", "network_supply_hours"],
    }
    result["xw6"] = {
        **xw6_result,
        "eligible_after_core_w5_yes_weight": xw6_result["weighted_denominator"],
        "not_applicable_weight_when_core_w5_not_yes": xw6_not_applicable_weight,
        "unknown_core_w5_eligibility_weight": xw6_unknown_eligibility_weight,
        "question": "one main reason for inability to access sufficient quantities when needed",
        "affordability_claim": "NOT_ESTABLISHED_BY_XW6_ALONE",
    }
    result["xw7"] = {
        **xw7_result,
        "not_applicable_weight": xw7_not_applicable_weight,
        "review_required_applicability_weight": xw7_review_required_weight,
        "question": "average hours per day supplied",
        "eligibility_source": "versioned_survey_instrument_mapping",
        "ordinal_categories_not_exact_hour_values": True,
    }
    result["xw8"] = {
        **xw8_result,
        "question": "days water from main source unavailable when needed in past month",
        "not_equivalent_to": "event_level_outage_log_or_operational_uptime",
    }
    result["xw9"] = {
        "tank_presence": xw9_presence_result,
        "capacity_litres": numeric_measure(xw9_capacity_rows, 9997, "LITRES_PER_LARGE_TANK"),
        "fill_count": numeric_measure(xw9_fill_rows, 97, f"FILLS_PER_{storage_reference_period}"),
        "storage_sufficiency": xw9_suff_result,
        "module_not_applicable_weight": xw9_module_not_applicable_weight,
        "no_large_tank_weight": xw9_no_tank_weight,
        "review_required_applicability_weight": xw9_review_required_weight,
        "unknown_tank_eligibility_weight": xw9_unknown_eligibility_weight,
        "dont_know_tank_presence_weight": xw9_dont_know_tank_weight,
        "not_asked_tank_presence_weight": xw9_not_asked_tank_weight,
        "no_response_tank_presence_weight": xw9_no_response_tank_weight,
        "storage_reference_period": storage_reference_period,
        "question": "large household water storage tank and storage sufficiency",
    }

    if not roster_complete:
        result["status"] = "INDETERMINATE"
        result["input_errors"].append("incomplete expected household roster prevents complete population claim")
    else:
        result["status"] = "MEASURED_WITH_QUESTION_LEVEL_MISSINGNESS"
    return result
