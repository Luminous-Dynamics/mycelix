"""Paired source/household E. coli evidence for JMP W6 and XW12.

This is a scoped household-survey sample summary. It is not a complete water
quality risk assessment, priority-chemical evaluation or safely-managed service
estimate. Source-point and point-of-consumption tests are never pooled.
"""
from __future__ import annotations

import math
import re
from datetime import date, datetime, timezone
from typing import Any, Iterable


POINTS = {"W6_SOURCE", "XW12_HOUSEHOLD"}
QUALITY_CONTEXT_TREATMENT = {"YES", "NO", "DONT_KNOW", "NO_RESPONSE"}
XW14_METHODS = {
    "BOIL", "BLEACH_CHLORINE", "CLOTH_FILTER", "WATER_FILTER",
    "SOLAR_DISINFECTION", "SETTLE", "OTHER",
}
XW15_ACCEPTABILITY = {
    "ACCEPTABLE", "UNACCEPTABLE_TASTE", "UNACCEPTABLE_COLOUR",
    "UNACCEPTABLE_SMELL", "UNACCEPTABLE_MATERIALS",
    "UNACCEPTABLE_OTHER", "DONT_KNOW", "NO_RESPONSE",
}


def _parse_aware(value: Any) -> datetime:
    if not isinstance(value, str) or not value:
        raise ValueError("timestamp must be a non-empty string")
    parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if parsed.tzinfo is None or parsed.utcoffset() is None:
        raise ValueError("timestamp must include a timezone")
    return parsed.astimezone(timezone.utc)


def _finite_positive(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(float(value)) and float(value) > 0.0
    except (OverflowError, TypeError, ValueError):
        return False


def _binding_valid(value: Any, label: str) -> str | None:
    if not isinstance(value, dict):
        return f"{label} must be an object"
    if not isinstance(value.get("profile_id"), str) or not value["profile_id"]:
        return f"{label}.profile_id must be non-empty text"
    digest = value.get("profile_sha256")
    if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
        return f"{label}.profile_sha256 must be lowercase SHA-256"
    return None


def _result_class(value: Any) -> tuple[str, int | None]:
    if value is None or value == "NO_RESPONSE":
        return "UNKNOWN_NO_RESPONSE", None
    if value == "UNREADABLE_OR_LOST" or (type(value) is int and value == 998):
        return "UNKNOWN_UNREADABLE_OR_LOST", None
    if type(value) is not int or value < 0 or value > 101:
        raise ValueError("E. coli result must be integer 0..101 or UNREADABLE_OR_LOST")
    if value == 0:
        return "NO_ECOLI_DETECTED", 0
    if value == 101:
        return "ECOLI_DETECTED_AT_LEAST_101", None
    return "ECOLI_DETECTED", value


def _point_summary(
    expected_pairs: list[dict[str, Any]],
    point_results: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    denominator = math.fsum(row["final_population_weight"] for row in expected_pairs)
    no_detect = detected = unknown = topcoded = exact_count_weight = 0.0
    exact_count_weighted_values: list[tuple[int, float]] = []
    missing = unreadable = timing_bad = qc_bad = expired = 0
    for pair in expected_pairs:
        pair_id = pair["sample_pair_id"]
        row = point_results.get(pair_id)
        weight = pair["final_population_weight"]
        if row is None:
            unknown += weight
            missing += 1
            continue
        cls = row["result_class"]
        if cls == "NO_ECOLI_DETECTED":
            no_detect += weight
        elif cls in {"ECOLI_DETECTED", "ECOLI_DETECTED_AT_LEAST_101"}:
            detected += weight
            if cls == "ECOLI_DETECTED_AT_LEAST_101":
                topcoded += weight
            if row["exact_count"] is not None:
                exact_count_weight += weight
                exact_count_weighted_values.append((row["exact_count"], weight))
        else:
            unknown += weight
            if cls == "UNKNOWN_UNREADABLE_OR_LOST":
                unreadable += 1
            if row.get("timing_status") == "NONCONFORMING":
                timing_bad += 1
            if row.get("quality_control_status") != "PASS":
                qc_bad += 1
            if row.get("kit_expired"):
                expired += 1
    known = no_detect + detected
    if exact_count_weighted_values:
        scale = max(weight for _, weight in exact_count_weighted_values)
        scaled_weights = [weight / scale for _, weight in exact_count_weighted_values]
        weighted_mean_exact = (
            sum(count * scaled for (count, _), scaled in zip(exact_count_weighted_values, scaled_weights))
            / sum(scaled_weights)
        )
    else:
        weighted_mean_exact = None
    return {
        "expected_sample_pair_count": len(expected_pairs),
        "expected_population_weight_denominator": denominator,
        "no_ecoli_detected_weight": no_detect,
        "ecoli_detected_weight": detected,
        "unknown_weight": unknown,
        "known_test_coverage_fraction": known / denominator if denominator else None,
        "no_ecoli_detected_lower_share": no_detect / denominator if denominator else None,
        "no_ecoli_detected_upper_share": (no_detect + unknown) / denominator if denominator else None,
        "ecoli_detected_lower_share": detected / denominator if denominator else None,
        "ecoli_detected_upper_share": (detected + unknown) / denominator if denominator else None,
        "topcoded_at_least_101_weight": topcoded,
        "exact_count_weight": exact_count_weight,
        "weighted_mean_among_exact_counts_only": weighted_mean_exact,
        "missing_test_pair_count": missing,
        "unreadable_or_lost_pair_count": unreadable,
        "timing_nonconforming_pair_count": timing_bad,
        "quality_control_nonpass_pair_count": qc_bad,
        "expired_kit_pair_count": expired,
    }


def evaluate_jmp_household_water_quality(
    *,
    expected_sample_pairs: Iterable[dict[str, Any]],
    test_records: Iterable[dict[str, Any]],
    household_context_responses: Iterable[dict[str, Any]],
    survey_round_id: str,
    quality_sampling_design_binding: dict[str, Any],
    test_method_binding: dict[str, Any],
    assessment_cutoff: str,
    roster_complete: bool,
) -> dict[str, Any]:
    """Summarize paired W6 source and XW12 household E. coli tests.

    Each selected sample pair requires two distinct point records. The final
    population weight must be produced by the declared survey/test subsampling
    design and must include any two-stage selection adjustments. This evaluator
    does not derive sampling probabilities or design-based variance.
    """
    result: dict[str, Any] = {
        "evaluator": "jmp_paired_household_water_quality_v0.1",
        "status": "BLOCKED",
        "survey_round_id": survey_round_id,
        "assessment_cutoff": assessment_cutoff,
        "expected_sample_pair_count": 0,
        "future_tests_ignored": 0,
        "missing_source_pair_ids": [],
        "missing_household_pair_ids": [],
        "unmatched_test_pair_ids": [],
        "duplicate_test_ids": [],
        "duplicate_point_tests": [],
        "invalid_record_refs": [],
        "input_errors": [],
        "point_summaries": {},
        "paired_outcomes": {},
        "quality_context_summaries": {},
        "quality_sampling_design_binding": quality_sampling_design_binding,
        "test_method_binding": test_method_binding,
        "design_variance_status": "NOT_ESTIMATED",
        "confidence_intervals": None,
        "claim_ceiling": "PAIRED_ECOLI_SAMPLE_RESULTS_AT_DECLARED_POINTS_AND_TIMES_ONLY",
        "notes": [
            "W6_SOURCE and XW12_HOUSEHOLD are separate sample points and are never pooled.",
            "E. coli absence in 100 mL is not proof of chemical/radiological safety or year-round safety.",
            "101 is right-censored (101 or more), not an exact count.",
            "998 is normalized as UNREADABLE_OR_LOST and is unknown, never zero.",
            "Treatment self-report and acceptability are not laboratory evidence.",
            "The 30-minute collection-to-test rule is a method-quality condition, not a universal legal threshold.",
        ],
    }

    if not isinstance(survey_round_id, str) or not survey_round_id:
        result["input_errors"].append("survey_round_id must be non-empty text")
    if type(roster_complete) is not bool:
        result["input_errors"].append("roster_complete must be boolean")
    if not isinstance(assessment_cutoff, str) or not assessment_cutoff:
        cutoff = None
        result["input_errors"].append("assessment_cutoff must be timezone-aware ISO-8601")
    else:
        try:
            cutoff = _parse_aware(assessment_cutoff)
        except Exception:
            cutoff = None
            result["input_errors"].append("assessment_cutoff must be timezone-aware ISO-8601")
    for binding, label in (
        (quality_sampling_design_binding, "quality_sampling_design_binding"),
        (test_method_binding, "test_method_binding"),
    ):
        error = _binding_valid(binding, label)
        if error:
            result["input_errors"].append(error)

    try:
        pairs = list(expected_sample_pairs)
        tests = list(test_records)
        contexts = list(household_context_responses)
    except Exception:
        result["input_errors"].append("sample pairs, test records and household context must be iterable")
        return result
    result["expected_sample_pair_count"] = len(pairs)
    if not pairs:
        result["input_errors"].append("expected_sample_pairs must not be empty")

    pair_by_id: dict[str, dict[str, Any]] = {}
    household_ids: set[str] = set()
    for index, pair in enumerate(pairs):
        ref = f"pair_index:{index}"
        if not isinstance(pair, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        pair_id = pair.get("sample_pair_id")
        household_id = pair.get("household_id")
        cluster_id = pair.get("cluster_id")
        weight = pair.get("final_population_weight")
        if not isinstance(pair_id, str) or not pair_id:
            result["invalid_record_refs"].append(f"{ref}:missing_sample_pair_id")
            continue
        if pair_id in pair_by_id:
            result["invalid_record_refs"].append(f"{ref}:duplicate_sample_pair_id")
            continue
        if not isinstance(household_id, str) or not household_id:
            result["invalid_record_refs"].append(f"{ref}:missing_household_id")
            continue
        if household_id in household_ids:
            result["invalid_record_refs"].append(f"{ref}:duplicate_household_in_quality_sample")
            continue
        if not isinstance(cluster_id, str) or not cluster_id:
            result["invalid_record_refs"].append(f"{ref}:missing_cluster_id")
            continue
        if not _finite_positive(weight):
            result["invalid_record_refs"].append(f"{ref}:invalid_final_population_weight")
            continue
        household_ids.add(household_id)
        pair_by_id[pair_id] = {
            "sample_pair_id": pair_id,
            "household_id": household_id,
            "cluster_id": cluster_id,
            "final_population_weight": float(weight),
        }

    if result["input_errors"] or result["invalid_record_refs"] or cutoff is None:
        result["status"] = "BLOCKED"
        return result
    try:
        total_frame_weight = math.fsum(row["final_population_weight"] for row in pair_by_id.values())
    except OverflowError:
        total_frame_weight = math.inf
    if not math.isfinite(total_frame_weight) or total_frame_weight <= 0.0:
        result["status"] = "BLOCKED"
        result["input_errors"].append("selected-sample population-weight denominator is non-finite")
        return result

    records_by_point: dict[str, dict[str, dict[str, Any]]] = {
        "W6_SOURCE": {},
        "XW12_HOUSEHOLD": {},
    }
    seen_test_ids: set[str] = set()
    seen_pair_point: set[tuple[str, str]] = set()
    result["unmatched_test_pair_ids"] = []
    for index, row in enumerate(tests):
        ref = f"test_index:{index}"
        if not isinstance(row, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        try:
            tested_at = _parse_aware(row.get("tested_at"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_tested_at")
            continue
        if tested_at > cutoff:
            result["future_tests_ignored"] += 1
            continue
        test_id = row.get("test_id")
        pair_id = row.get("sample_pair_id")
        if not isinstance(test_id, str) or not test_id:
            result["invalid_record_refs"].append(f"{ref}:missing_test_id")
            continue
        if test_id in seen_test_ids:
            result["duplicate_test_ids"].append(test_id)
            continue
        seen_test_ids.add(test_id)
        if pair_id not in pair_by_id:
            result["unmatched_test_pair_ids"].append(str(pair_id))
            continue
        pair = pair_by_id[pair_id]
        if row.get("household_id") != pair["household_id"] or row.get("cluster_id") != pair["cluster_id"]:
            result["invalid_record_refs"].append(f"{ref}:household_or_cluster_join_mismatch")
            continue
        point = row.get("point")
        if not isinstance(point, str) or point not in POINTS:
            result["invalid_record_refs"].append(f"{ref}:invalid_sampling_point")
            continue
        key = (pair_id, point)
        if key in seen_pair_point:
            result["duplicate_point_tests"].append(f"{pair_id}:{point}")
            continue
        seen_pair_point.add(key)
        if row.get("test_method_profile_id") != test_method_binding.get("profile_id"):
            result["invalid_record_refs"].append(f"{ref}:test_method_profile_mismatch")
            continue

        try:
            collected_at = _parse_aware(row.get("collected_at"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_collected_at")
            continue
        if tested_at < collected_at:
            result["invalid_record_refs"].append(f"{ref}:test_precedes_collection")
            continue
        elapsed = (tested_at - collected_at).total_seconds()
        timing_status = "CONFORMING" if elapsed <= 1800 else "NONCONFORMING"

        kit_id = row.get("kit_id")
        lot_id = row.get("lot_id")
        analyst = row.get("analyst_pseudonym")
        if not all(isinstance(value, str) and value for value in (kit_id, lot_id, analyst)):
            result["invalid_record_refs"].append(f"{ref}:missing_kit_lot_or_analyst_binding")
            continue
        try:
            expiry = date.fromisoformat(row.get("kit_expiry_date"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_kit_expiry_date")
            continue
        expired = tested_at.date() > expiry
        qc_status = row.get("quality_control_status")
        if not isinstance(qc_status, str) or qc_status not in {"PASS", "FAIL", "NOT_ASSESSED"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_quality_control_status")
            continue
        try:
            result_class, exact_count = _result_class(row.get("ecoli_cfu_per_100ml"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_ecoli_result")
            continue
        if timing_status != "CONFORMING" or expired or qc_status != "PASS":
            if result_class != "UNKNOWN_UNREADABLE_OR_LOST":
                result_class = "UNKNOWN_METHOD_NOT_QUALIFIED"
                exact_count = None
        records_by_point[point][pair_id] = {
            "test_id": test_id,
            "result_class": result_class,
            "exact_count": exact_count,
            "timing_status": timing_status,
            "elapsed_seconds": elapsed,
            "quality_control_status": qc_status,
            "kit_expired": expired,
        }

    result["duplicate_test_ids"] = sorted(set(result["duplicate_test_ids"]))
    result["duplicate_point_tests"] = sorted(set(result["duplicate_point_tests"]))
    result["unmatched_test_pair_ids"] = sorted(set(result["unmatched_test_pair_ids"]))
    if result["invalid_record_refs"] or result["duplicate_test_ids"] or result["duplicate_point_tests"] or result["unmatched_test_pair_ids"]:
        result["status"] = "BLOCKED"
        result["input_errors"].append("one or more test records are malformed, duplicated or do not join to the expected sample frame")
        return result

    ordered_pairs = list(pair_by_id.values())
    result["missing_source_pair_ids"] = sorted(
        pair_id for pair_id in pair_by_id if pair_id not in records_by_point["W6_SOURCE"]
    )
    result["missing_household_pair_ids"] = sorted(
        pair_id for pair_id in pair_by_id if pair_id not in records_by_point["XW12_HOUSEHOLD"]
    )
    result["point_summaries"] = {
        point: _point_summary(ordered_pairs, records_by_point[point])
        for point in ("W6_SOURCE", "XW12_HOUSEHOLD")
    }

    paired = {
        "both_qualified_pair_count": 0,
        "source_no_ecoli_household_no_ecoli_weight": 0.0,
        "source_no_ecoli_household_detected_weight": 0.0,
        "source_detected_household_no_ecoli_weight": 0.0,
        "source_detected_household_detected_weight": 0.0,
    }
    for pair in ordered_pairs:
        pair_id = pair["sample_pair_id"]
        source = records_by_point["W6_SOURCE"].get(pair_id)
        household = records_by_point["XW12_HOUSEHOLD"].get(pair_id)
        if not source or not household:
            continue
        source_group = (
            "no_ecoli" if source["result_class"] == "NO_ECOLI_DETECTED"
            else "detected" if source["result_class"] in {"ECOLI_DETECTED", "ECOLI_DETECTED_AT_LEAST_101"}
            else "unknown"
        )
        household_group = (
            "no_ecoli" if household["result_class"] == "NO_ECOLI_DETECTED"
            else "detected" if household["result_class"] in {"ECOLI_DETECTED", "ECOLI_DETECTED_AT_LEAST_101"}
            else "unknown"
        )
        if source_group == "unknown" or household_group == "unknown":
            continue
        paired["both_qualified_pair_count"] += 1
        key = f"source_{source_group}_household_{household_group}_weight"
        paired[key] += pair["final_population_weight"]
    result["paired_outcomes"] = paired

    context_by_pair: dict[str, dict[str, Any]] = {}
    context_ids: set[str] = set()
    for index, row in enumerate(contexts):
        ref = f"context_index:{index}"
        if not isinstance(row, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        pair_id = row.get("sample_pair_id")
        if not isinstance(pair_id, str) or not pair_id:
            result["invalid_record_refs"].append(f"{ref}:missing_or_invalid_sample_pair_id")
            continue
        if pair_id not in pair_by_id:
            result["invalid_record_refs"].append(f"{ref}:unknown_sample_pair")
            continue
        if pair_id in context_ids:
            result["invalid_record_refs"].append(f"{ref}:duplicate_context_pair")
            continue
        context_ids.add(pair_id)
        if row.get("household_id") != pair_by_id[pair_id]["household_id"]:
            result["invalid_record_refs"].append(f"{ref}:context_household_mismatch")
            continue
        try:
            context_interviewed_at = _parse_aware(row.get("interviewed_at"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_context_interviewed_at")
            continue
        if context_interviewed_at > cutoff:
            continue
        treatment = row.get("xw13_household_treatment", "NO_RESPONSE")
        if not isinstance(treatment, str) or treatment not in QUALITY_CONTEXT_TREATMENT | {"NOT_ASKED", "NOT_APPLICABLE"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_xw13_treatment")
            continue
        methods = row.get("xw14_treatment_methods", "NO_RESPONSE")
        if treatment == "YES":
            if methods == "DONT_KNOW":
                pass
            elif not isinstance(methods, list) or any(m not in XW14_METHODS for m in methods) or len(methods) != len(set(methods)):
                result["invalid_record_refs"].append(f"{ref}:invalid_xw14_treatment_method_list")
                continue
        elif not isinstance(methods, str) or methods not in {"NOT_ASKED", "NOT_APPLICABLE", "NO_RESPONSE"}:
            result["invalid_record_refs"].append(f"{ref}:xw14_inapplicable_without_xw13_yes")
            continue
        acceptability = row.get("xw15_acceptability", "NO_RESPONSE")
        if not isinstance(acceptability, str) or acceptability not in XW15_ACCEPTABILITY:
            result["invalid_record_refs"].append(f"{ref}:invalid_xw15_acceptability")
            continue
        context_by_pair[pair_id] = {
            "xw13_household_treatment": treatment,
            "xw14_treatment_methods": methods,
            "xw15_acceptability": acceptability,
        }
    if result["invalid_record_refs"]:
        result["status"] = "BLOCKED"
        result["input_errors"].append("one or more household water-quality context records are invalid")
        return result

    context_weights = {pair["sample_pair_id"]: pair["final_population_weight"] for pair in ordered_pairs}
    context_fields = {
        "xw13_household_treatment": {},
        "xw15_acceptability": {},
    }
    xw14_selection_weights: dict[str, float] = {}
    for pair_id, weight in context_weights.items():
        row = context_by_pair.get(pair_id, {})
        for field in context_fields:
            value = row.get(field, "NO_RESPONSE")
            context_fields[field][value] = context_fields[field].get(value, 0.0) + weight
        methods = row.get("xw14_treatment_methods", "NO_RESPONSE")
        if isinstance(methods, list):
            for method in methods:
                xw14_selection_weights[method] = xw14_selection_weights.get(method, 0.0) + weight
        elif methods == "DONT_KNOW":
            xw14_selection_weights["DONT_KNOW"] = xw14_selection_weights.get("DONT_KNOW", 0.0) + weight
    result["quality_context_summaries"] = {
        field: dict(sorted(values.items())) for field, values in context_fields.items()
    }
    result["quality_context_summaries"]["xw14_treatment_method_selection_weights"] = dict(sorted(xw14_selection_weights.items()))
    result["quality_context_summaries"]["xw14_unknown_or_not_applicable_weight"] = math.fsum(
        context_weights[pair_id] for pair_id in context_weights
        if pair_id not in context_by_pair
        or context_by_pair[pair_id]["xw14_treatment_methods"] in {
            "NO_RESPONSE", "NOT_ASKED", "NOT_APPLICABLE", "DONT_KNOW"
        }
    )

    if not roster_complete:
        result["status"] = "INDETERMINATE"
        result["input_errors"].append("incomplete selected-sample roster prevents a cohort claim")
    elif result["missing_source_pair_ids"] or result["missing_household_pair_ids"] or len(context_by_pair) < len(pair_by_id):
        result["status"] = "MEASURED_WITH_UNKNOWN"
    else:
        result["status"] = "MEASURED"
    return result
