"""JMP-aligned W5 household sufficiency microdata summary.

This module estimates a weighted response distribution for the W5 household
question only. It is not the JMP national estimation/regression process and
cannot calculate SDG 6.1.1 or complete safely-managed service.
"""
from __future__ import annotations

import math
import re
from typing import Any, Iterable


_SOURCE_CLASSES = {"IMPROVED", "UNIMPROVED", "SURFACE_WATER"}
_W5_RESPONSES = {
    "YES_AT_LEAST_ONCE",
    "NO_ALWAYS_SUFFICIENT",
    "DONT_KNOW",
    "NOT_ASKED",
    "REFUSED",
    "NO_RESPONSE",
}
_WEIGHT_BASES = {"HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE", "DIRECT_POPULATION_WEIGHT"}


def _finite_positive(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(float(value)) and float(value) > 0.0
    except (OverflowError, TypeError, ValueError):
        return False


def _valid_binding(value: Any, label: str) -> tuple[bool, str | None]:
    if not isinstance(value, dict):
        return False, f"{label} must be an object"
    for key in ("profile_id", "profile_sha256"):
        if not isinstance(value.get(key), str) or not value[key]:
            return False, f"{label}.{key} must be a non-empty string"
    if not re.fullmatch(r"[0-9a-f]{64}", value["profile_sha256"]):
        return False, f"{label}.profile_sha256 must be a lowercase SHA-256 digest"
    return True, None


def evaluate_jmp_w5_household_sufficiency(
    *,
    expected_households: Iterable[dict[str, Any]],
    responses: Iterable[dict[str, Any]],
    survey_round_id: str,
    weight_basis: str,
    survey_design_binding: dict[str, Any],
    source_classification_binding: dict[str, Any],
    response_mapping_binding: dict[str, Any],
    assessment_cutoff: str,
    roster_complete: bool,
) -> dict[str, Any]:
    """Summarize the W5 response distribution among households using improved sources.

    The W5 response "No, always sufficient" is the known sufficient category.
    "Yes, at least once" is known insufficiency. Don't-know, not-asked, refused,
    absent response rows and unobserved future interviews remain in the weighted
    denominator as unknown. The estimator reports conservative bounds and does
    not choose a legal threshold or calculate a design-based confidence interval.
    """
    result: dict[str, Any] = {
        "evaluator": "jmp_w5_household_sufficiency_v0.1",
        "status": "BLOCKED",
        "survey_round_id": survey_round_id,
        "reference_period_policy": "LAST_MONTH_BEFORE_INTERVIEW",
        "assessment_cutoff": assessment_cutoff,
        "weight_basis": weight_basis,
        "expected_household_count": 0,
        "improved_source_household_count": 0,
        "non_improved_source_household_count": 0,
        "improved_population_weight_denominator": 0.0,
        "sufficient_population_weight": 0.0,
        "known_insufficient_population_weight": 0.0,
        "unknown_response_population_weight": 0.0,
        "known_response_coverage_fraction": None,
        "lower_bound_sufficient_share": None,
        "upper_bound_sufficient_share": None,
        "kish_effective_sample_size": None,
        "response_counts": {
            "NO_ALWAYS_SUFFICIENT": 0,
            "YES_AT_LEAST_ONCE": 0,
            "DONT_KNOW": 0,
            "NOT_ASKED": 0,
            "REFUSED": 0,
            "NO_RESPONSE": 0,
        },
        "future_interviews_ignored": 0,
        "missing_response_household_ids": [],
        "unexpected_response_household_ids": [],
        "duplicate_response_household_ids": [],
        "invalid_record_refs": [],
        "input_errors": [],
        "design_variance_status": "NOT_ESTIMATED",
        "confidence_interval": None,
        "survey_design_binding": survey_design_binding,
        "source_classification_binding": source_classification_binding,
        "response_mapping_binding": response_mapping_binding,
        "claim_ceiling": "W5_WEIGHTED_HOUSEHOLD_SUFFICIENCY_RESPONSE_ONLY",
    }

    if not isinstance(survey_round_id, str) or not survey_round_id:
        result["input_errors"].append("survey_round_id must be a non-empty string")
    if not isinstance(weight_basis, str) or weight_basis not in _WEIGHT_BASES:
        result["input_errors"].append("weight_basis is unsupported")
    if type(roster_complete) is not bool:
        result["input_errors"].append("roster_complete must be boolean")
    if not isinstance(assessment_cutoff, str) or not assessment_cutoff:
        result["input_errors"].append("assessment_cutoff must be a non-empty ISO-8601 timestamp")
    else:
        try:
            from datetime import datetime
            cutoff = datetime.fromisoformat(assessment_cutoff.replace("Z", "+00:00"))
            if cutoff.tzinfo is None or cutoff.utcoffset() is None:
                raise ValueError("timezone required")
        except Exception:
            cutoff = None
            result["input_errors"].append("assessment_cutoff must be timezone-aware")
    if not isinstance(assessment_cutoff, str) or not assessment_cutoff:
        cutoff = None

    for binding, label in (
        (survey_design_binding, "survey_design_binding"),
        (source_classification_binding, "source_classification_binding"),
        (response_mapping_binding, "response_mapping_binding"),
    ):
        valid, error = _valid_binding(binding, label)
        if not valid and error:
            result["input_errors"].append(error)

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
    population_weights: dict[str, float] = {}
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
        if not isinstance(source_class, str) or source_class not in _SOURCE_CLASSES:
            result["invalid_record_refs"].append(f"{ref}:unknown_source_classification")
            continue

        if weight_basis == "HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE":
            weight = household.get("household_weight")
            size = household.get("de_jure_household_size")
            if not _finite_positive(weight):
                result["invalid_record_refs"].append(f"{ref}:invalid_household_weight")
                continue
            if type(size) is not int or size <= 0:
                result["invalid_record_refs"].append(f"{ref}:invalid_de_jure_household_size")
                continue
            try:
                population_weight = float(weight) * size
            except (OverflowError, TypeError, ValueError):
                result["invalid_record_refs"].append(f"{ref}:non_finite_population_weight")
                continue
            if not math.isfinite(population_weight) or population_weight <= 0.0:
                result["invalid_record_refs"].append(f"{ref}:non_finite_population_weight")
                continue
        elif weight_basis == "DIRECT_POPULATION_WEIGHT":
            weight = household.get("population_weight")
            if not _finite_positive(weight):
                result["invalid_record_refs"].append(f"{ref}:invalid_population_weight")
                continue
            population_weight = float(weight)
        else:
            continue

        frame_by_id[household_id] = household
        population_weights[household_id] = population_weight

    responses_by_household: dict[str, dict[str, Any]] = {}
    response_ids: set[str] = set()
    for index, row in enumerate(rows):
        ref = f"response_index:{index}"
        if not isinstance(row, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        interviewed_at = row.get("interviewed_at")
        try:
            from datetime import datetime
            interviewed = datetime.fromisoformat(interviewed_at.replace("Z", "+00:00"))
            if interviewed.tzinfo is None or interviewed.utcoffset() is None:
                raise ValueError("timezone required")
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
            result["invalid_record_refs"].append(f"{ref}:duplicate_response_id:{response_id}")
            continue
        response_ids.add(response_id)
        if not isinstance(household_id, str) or not household_id:
            result["invalid_record_refs"].append(f"{ref}:missing_household_id")
            continue
        if household_id not in frame_by_id:
            result["unexpected_response_household_ids"].append(household_id)
            continue
        if household_id in responses_by_household:
            result["duplicate_response_household_ids"].append(household_id)
            continue
        if row.get("survey_round_id") != survey_round_id:
            result["invalid_record_refs"].append(f"{ref}:survey_round_mismatch")
            continue
        response = row.get("w5_response")
        if not isinstance(response, str) or response not in _W5_RESPONSES:
            result["invalid_record_refs"].append(f"{ref}:invalid_w5_response")
            continue
        responses_by_household[household_id] = row

    result["missing_response_household_ids"] = sorted(
        set(frame_by_id) - set(responses_by_household)
    )
    result["unexpected_response_household_ids"] = sorted(
        set(result["unexpected_response_household_ids"])
    )
    result["duplicate_response_household_ids"] = sorted(
        set(result["duplicate_response_household_ids"])
    )

    if result["input_errors"] or result["invalid_record_refs"] or result["unexpected_response_household_ids"] or result["duplicate_response_household_ids"]:
        result["status"] = "BLOCKED"
        if result["invalid_record_refs"] or result["unexpected_response_household_ids"] or result["duplicate_response_household_ids"]:
            result["input_errors"].append("one or more frame/response records are invalid, duplicated or unjoinable")
        result["input_errors"] = sorted(set(result["input_errors"]))
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        return result

    weights: list[float] = []
    for household_id, household in frame_by_id.items():
        population_weight = population_weights[household_id]
        source_class = household["source_classification"]
        if source_class != "IMPROVED":
            result["non_improved_source_household_count"] += 1
            continue

        result["improved_source_household_count"] += 1
        result["improved_population_weight_denominator"] += population_weight
        weights.append(population_weight)
        response_row = responses_by_household.get(household_id)
        response = response_row.get("w5_response") if response_row else "NO_RESPONSE"
        result["response_counts"][response] += 1

        if response == "NO_ALWAYS_SUFFICIENT":
            result["sufficient_population_weight"] += population_weight
        elif response == "YES_AT_LEAST_ONCE":
            result["known_insufficient_population_weight"] += population_weight
        else:
            result["unknown_response_population_weight"] += population_weight

    denominator = result["improved_population_weight_denominator"]
    if denominator > 0:
        known = (
            result["sufficient_population_weight"]
            + result["known_insufficient_population_weight"]
        )
        result["known_response_coverage_fraction"] = known / denominator
        result["lower_bound_sufficient_share"] = result["sufficient_population_weight"] / denominator
        result["upper_bound_sufficient_share"] = (
            result["sufficient_population_weight"] + result["unknown_response_population_weight"]
        ) / denominator
    if weights:
        # Scale before squaring so large but finite survey weights do not overflow.
        max_weight = max(weights)
        scaled_weights = [weight / max_weight for weight in weights]
        result["kish_effective_sample_size"] = (
            sum(scaled_weights) ** 2 / sum(weight * weight for weight in scaled_weights)
        )
    if not math.isfinite(result["improved_population_weight_denominator"]):
        result["status"] = "BLOCKED"
        result["input_errors"].append("improved-source population-weight denominator is non-finite")
        return result

    if not roster_complete or denominator <= 0:
        result["status"] = "INDETERMINATE"
        result["input_errors"].append("incomplete sample frame or no eligible improved-source households")
    elif result["unknown_response_population_weight"] > 0:
        result["status"] = "MEASURED_WITH_UNCERTAINTY"
    else:
        result["status"] = "MEASURED"
    result["notes"] = [
        "W5 response distribution only; not the complete SDG 6.1.1 safely-managed estimator.",
        "Household responses are population-weighted using the declared weight basis.",
        "Kish effective sample size is descriptive and is not a design-based variance estimate.",
        "Design-based confidence intervals require validated strata/PSU/replicate-weight methods and are not calculated here.",
        "Missing, don't-know, not-asked and refused responses remain in the improved-source denominator as unknown.",
    ]
    return result
