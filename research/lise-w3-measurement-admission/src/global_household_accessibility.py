"""JMP W3/W4 household source-location and collection-burden summary.

This method follows the 2018 JMP household core-question skip paths. It
preserves instrument skips, unknowns and source-category evidence separately.
It does not infer household accessibility from source class or telemetry.
"""
from __future__ import annotations

import math
import re
from typing import Any, Iterable


W3_LOCATIONS = {"IN_OWN_DWELLING", "IN_OWN_YARD_PLOT", "ELSEWHERE"}
W4_STATES = {"MEMBERS_DO_NOT_COLLECT", "DONT_KNOW", "MINUTES"}
WEIGHT_BASES = {"HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE", "DIRECT_POPULATION_WEIGHT"}


def _finite_positive(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        value = float(value)
        return math.isfinite(value) and value > 0
    except (TypeError, ValueError, OverflowError):
        return False


def _valid_binding(value: Any, label: str) -> str | None:
    if not isinstance(value, dict):
        return f"{label} must be an object"
    if not isinstance(value.get("profile_id"), str) or not value["profile_id"]:
        return f"{label}.profile_id must be a non-empty string"
    digest = value.get("profile_sha256")
    if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
        return f"{label}.profile_sha256 must be a lowercase SHA-256 digest"
    return None


def _weighted_categories(rows: list[tuple[float, str]], categories: set[str]) -> dict[str, Any]:
    counts = {key: 0 for key in sorted(categories)}
    weights = {key: 0.0 for key in sorted(categories)}
    denominator = 0.0
    for weight, category in rows:
        denominator += weight
        counts[category] += 1
        weights[category] += weight
    if not all(math.isfinite(v) for v in [denominator, *weights.values()]):
        raise OverflowError("weighted categorical totals are non-finite")
    shares = {key: weights[key] / denominator if denominator else None for key in sorted(categories)}
    known = sum(weights[key] for key in categories if key not in {"NO_RESPONSE", "DONT_KNOW", "NOT_ASKED"})
    return {
        "unweighted_count": len(rows),
        "eligible_weighted_denominator": denominator,
        "category_counts": counts,
        "category_population_weights": weights,
        "category_weight_shares": shares,
        "known_response_weight": known,
        "unknown_weight": denominator - known,
        "known_response_coverage_fraction": known / denominator if denominator else None,
    }


def evaluate_jmp_w3_w4_household_accessibility(
    *,
    expected_households: Iterable[dict[str, Any]],
    responses: Iterable[dict[str, Any]],
    survey_round_id: str,
    weight_basis: str,
    survey_design_binding: dict[str, Any],
    source_crosswalk_binding: dict[str, Any],
    source_skip_mapping_binding: dict[str, Any],
    assessment_cutoff: str,
    roster_complete: bool,
) -> dict[str, Any]:
    """Summarize W3 reported source location and W4 round-trip collection time.

    Expected-household fields: household_id, availability_source_question
    (W1/W2), availability_source_code, source_classification, and either
    household_weight + de_jure_household_size or population_weight.

    Response fields: response_id, household_id, survey_round_id, interviewed_at,
    optional w3_location, optional w4_response, optional w4_minutes.

    The mapping profile supplies source-code skip flow and W4 numeric minute
    bound. Household weights are never multiplied twice.
    """
    result: dict[str, Any] = {
        "evaluator": "jmp_w3_w4_household_accessibility_v0.1",
        "status": "BLOCKED",
        "survey_round_id": survey_round_id,
        "source_question_scope": None,
        "weight_basis": weight_basis,
        "assessment_cutoff": assessment_cutoff,
        "survey_design_binding": survey_design_binding,
        "source_crosswalk_binding": source_crosswalk_binding,
        "source_skip_mapping_binding": source_skip_mapping_binding,
        "design_variance_status": "NOT_ESTIMATED",
        "confidence_intervals": None,
        "expected_household_count": 0,
        "matched_household_count": 0,
        "missing_response_household_ids": [],
        "duplicate_response_household_ids": [],
        "unexpected_response_household_ids": [],
        "future_interviews_ignored": 0,
        "invalid_record_refs": [],
        "input_errors": [],
        "source_category_on_premises_weight": 0.0,
        "on_premises_by_w3_weight": 0.0,
        "off_premises_by_w3_weight": 0.0,
        "not_established_by_w3_skip_weight": 0.0,
        "unknown_w3_weight": 0.0,
        "w3_skipped_by_source_category_weight": 0.0,
        "w3_skipped_by_instrument_path_weight": 0.0,
        "w2_secondary_source_required_weight": 0.0,
        "w3": {},
        "w4": {},
        "claim_ceiling": "JMP_W3_SOURCE_LOCATION_AND_W4_ONE_TRIP_COLLECTION_TIME_ONLY",
        "scope_note": "W1 results concern the main drinking-water source; W2 results concern the secondary water source used for other household purposes and are never substituted for W1."
        "notes": [
            "W3 measures where the household reports collecting water, not source design/construction.",
            "W4 measures one total round trip including queueing, not one-way time or minutes/day.",
            "W4 MEMBERS_DO_NOT_COLLECT is categorical and is not recoded as zero minutes.",
            "W4-only and W3/W4-skip source paths do not establish on-premises status through W3.",
            "The method does not infer the collector's identity, gender, safety, affordability or household sufficiency.",
            "No official JMP estimation, design-based variance or SDG 6.1.1 calculation is performed.",
        ],
    }

    if not isinstance(survey_round_id, str) or not survey_round_id:
        result["input_errors"].append("survey_round_id must be non-empty")
    if not isinstance(weight_basis, str) or weight_basis not in WEIGHT_BASES:
        result["input_errors"].append("weight_basis is unsupported")
    if type(roster_complete) is not bool:
        result["input_errors"].append("roster_complete must be boolean")
    if not isinstance(assessment_cutoff, str) or not assessment_cutoff:
        cutoff = None
        result["input_errors"].append("assessment_cutoff must be timezone-aware ISO timestamp")
    else:
        try:
            from datetime import datetime
            cutoff = datetime.fromisoformat(assessment_cutoff.replace("Z", "+00:00"))
            if cutoff.tzinfo is None or cutoff.utcoffset() is None:
                raise ValueError("timezone required")
        except Exception:
            cutoff = None
            result["input_errors"].append("assessment_cutoff must be timezone-aware ISO timestamp")

    for binding, label in (
        (survey_design_binding, "survey_design_binding"),
        (source_crosswalk_binding, "source_crosswalk_binding"),
        (source_skip_mapping_binding, "source_skip_mapping_binding"),
    ):
        error = _valid_binding(binding, label)
        if error:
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

    # The source-code skip map is expected to be resolved and digest-verified by
    # the upstream registry layer before this evaluator is called. This local
    # normalized table is the only mapping consumed by the evaluator.
    raw_source_paths = source_skip_mapping_binding.get("source_code_paths") if isinstance(source_skip_mapping_binding, dict) else None
    source_paths: dict[str, dict[str, Any]] = {}
    if isinstance(raw_source_paths, list):
        for item in raw_source_paths:
            if not isinstance(item, dict):
                result["input_errors"].append("source_skip_mapping_binding contains a non-object source path")
                continue
            code = item.get("code")
            question = item.get("source_question")
            if (not isinstance(code, str) or not re.fullmatch(r"[0-9]{2}", code)
                    or not isinstance(question, str) or question not in {"W1", "W2"}):
                result["input_errors"].append("source_skip_mapping_binding contains an invalid source question/code key")
                continue
            key = f"{question}:{code}"
            if key in source_paths:
                result["input_errors"].append("source_skip_mapping_binding contains a duplicate question/code pair")
                continue
            source_paths[key] = item
    elif isinstance(raw_source_paths, dict):
        source_paths = raw_source_paths
    else:
        result["input_errors"].append("source_skip_mapping_binding.source_code_paths must be a list or map")
    if not source_paths:
        result["input_errors"].append("source_skip_mapping_binding.source_code_paths must not be empty")
    w4_max = source_skip_mapping_binding.get("w4_max_minutes") if isinstance(source_skip_mapping_binding, dict) else None
    if type(w4_max) is not int or not (1 <= w4_max <= 999):
        result["input_errors"].append("source_skip_mapping_binding.w4_max_minutes must be 1..999")
    if result["input_errors"]:
        return result

    frame_by_id: dict[str, dict[str, Any]] = {}
    weights: dict[str, float] = {}
    frame_source_questions: set[str] = set()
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
        if not isinstance(source_class, str) or source_class not in {"IMPROVED", "UNIMPROVED", "SURFACE_WATER", "REVIEW_REQUIRED"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_source_classification")
            continue
        question = household.get("availability_source_question")
        code = household.get("availability_source_code")
        if not isinstance(question, str) or question not in {"W1", "W2"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_W1_W2_source_question")
            continue
        if not isinstance(code, str) or not re.fullmatch(r"[0-9]{2}", code):
            result["invalid_record_refs"].append(f"{ref}:invalid_source_code")
            continue
        key = f"{question}:{code}"
        if key not in source_paths:
            result["invalid_record_refs"].append(f"{ref}:source_question_code_not_in_skip_mapping:{key}")
            continue
        path_definition = source_paths[key]
        frame_source_questions.add(question)
        if not isinstance(path_definition, dict):
            result["invalid_record_refs"].append(f"{ref}:invalid_source_skip_mapping_entry:{code}")
            continue
        flow = path_definition.get("flow")
        if not isinstance(flow, str) or flow not in {
            "SKIP_W3_W4_TO_W5",
            "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
            "ASK_W4_ONLY",
            "ROUTE_TO_W2_SECONDARY_SOURCE",
        }:
            result["invalid_record_refs"].append(f"{ref}:unsupported_source_skip_flow:{key}")
            continue
        if weight_basis == "HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE":
            hweight = household.get("household_weight")
            size = household.get("de_jure_household_size")
            if not _finite_positive(hweight):
                result["invalid_record_refs"].append(f"{ref}:invalid_household_weight")
                continue
            if type(size) is not int or size <= 0:
                result["invalid_record_refs"].append(f"{ref}:invalid_de_jure_household_size")
                continue
            try:
                population_weight = float(hweight) * size
            except (TypeError, ValueError, OverflowError):
                result["invalid_record_refs"].append(f"{ref}:population_weight_overflow")
                continue
        else:
            pweight = household.get("population_weight")
            if not _finite_positive(pweight):
                result["invalid_record_refs"].append(f"{ref}:invalid_population_weight")
                continue
            population_weight = float(pweight)
        if not math.isfinite(population_weight) or population_weight <= 0:
            result["invalid_record_refs"].append(f"{ref}:invalid_population_weight")
            continue
        frame_by_id[household_id] = household
        weights[household_id] = population_weight

    if len(frame_source_questions) > 1:
        result["input_errors"].append("one evaluation run must contain either W1 main-source rows or W2 secondary-source rows, not a mixture")
    elif frame_source_questions:
        result["source_question_scope"] = next(iter(frame_source_questions))
        result["source_question_scope_label"] = (
            "MAIN_DRINKING_WATER_SOURCE" if result["source_question_scope"] == "W1"
            else "SECONDARY_WATER_SOURCE_OTHER_DOMESTIC_USES"
        )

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
        rid = row.get("response_id")
        household_id = row.get("household_id")
        if not isinstance(rid, str) or not rid:
            result["invalid_record_refs"].append(f"{ref}:missing_response_id")
            continue
        if rid in response_ids:
            result["invalid_record_refs"].append(f"{ref}:duplicate_response_id:{rid}")
            continue
        response_ids.add(rid)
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

    result["future_interviews_ignored"] = future_interviews_ignored
    result["matched_household_count"] = len(response_by_id)
    response_expected_household_ids = {
        household_id
        for household_id, household in frame_by_id.items()
        if source_paths[f"{household['availability_source_question']}:{household['availability_source_code']}"]["flow"]
        not in {"SKIP_W3_W4_TO_W5", "ROUTE_TO_W2_SECONDARY_SOURCE"}
    }
    result["missing_response_household_ids"] = sorted(
        response_expected_household_ids - set(response_by_id)
    )
    result["unexpected_response_household_ids"] = sorted(set(result["unexpected_response_household_ids"]))
    result["duplicate_response_household_ids"] = sorted(set(result["duplicate_response_household_ids"]))
    if result["input_errors"] or result["invalid_record_refs"] or result["unexpected_response_household_ids"] or result["duplicate_response_household_ids"]:
        result["status"] = "BLOCKED"
        result["input_errors"].append("household frame or response records are invalid, duplicated or unjoinable")
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        result["input_errors"] = sorted(set(result["input_errors"]))
        return result

    w3_rows: list[tuple[float, str]] = []
    w4_rows: list[tuple[float, str]] = []
    w3_categories = {"IN_OWN_DWELLING", "IN_OWN_YARD_PLOT", "ELSEWHERE", "NO_RESPONSE"}
    w4_categories = {"MEMBERS_DO_NOT_COLLECT", "MINUTES", "DONT_KNOW", "NO_RESPONSE"}
    w3_requested_weight = 0.0
    w3_not_asked_weight = 0.0
    w4_requested_weight = 0.0
    w4_not_applicable_by_w3_weight = 0.0
    w4_not_asked_by_instrument_weight = 0.0
    w4_eligibility_unknown_weight = 0.0
    on_premises_source_weight = 0.0
    on_premises_w3_weight = 0.0
    off_premises_w3_weight = 0.0
    not_established_by_skip_weight = 0.0
    unknown_w3_weight = 0.0
    w4_members_do_not_collect_weight = 0.0
    w4_unknown_weight = 0.0
    w4_known_minutes_weight = 0.0
    w4_minutes_weighted_sum = 0.0
    total_population_weight = sum(weights.values())
    if not math.isfinite(total_population_weight):
        result["status"] = "BLOCKED"
        result["input_errors"].append("total household population weight is non-finite")
        return result

    for household_id, household in frame_by_id.items():
        weight = weights[household_id]
        code = household["availability_source_code"]
        question = household["availability_source_question"]
        path_definition = source_paths[f"{question}:{code}"]
        flow = path_definition["flow"]
        row = response_by_id.get(household_id)
        w3 = row.get("w3_location") if row is not None else None
        w4_state = row.get("w4_response") if row is not None else None
        w4_minutes = row.get("w4_minutes") if row is not None else None

        if flow == "ROUTE_TO_W2_SECONDARY_SOURCE":
            result["w2_secondary_source_required_weight"] += weight
            w3_not_asked_weight += weight
            w4_not_asked_by_instrument_weight += weight
            if path_definition.get("premises_claim") == "ON_PREMISES_BY_SOURCE_CATEGORY":
                result["source_category_on_premises_weight"] += weight
                result["w3_skipped_by_source_category_weight"] += weight
            else:
                result["w3_skipped_by_instrument_path_weight"] += weight
                not_established_by_skip_weight += weight
            if w3 is not None or w4_state not in (None, "NOT_ASKED", "NOT_APPLICABLE") or w4_minutes is not None:
                result["invalid_record_refs"].append(f"response:{household_id}:W3_W4_answer_before_W2_secondary_source")
            continue

        if flow == "SKIP_W3_W4_TO_W5":
            w3_not_asked_weight += weight
            w4_not_asked_by_instrument_weight += weight
            if path_definition.get("premises_claim") == "ON_PREMISES_BY_SOURCE_CATEGORY":
                result["source_category_on_premises_weight"] += weight
                result["w3_skipped_by_source_category_weight"] += weight
            else:
                result["w3_skipped_by_instrument_path_weight"] += weight
                not_established_by_skip_weight += weight
            if w3 is not None or w4_state not in (None, "NOT_ASKED", "NOT_APPLICABLE") or w4_minutes is not None:
                result["invalid_record_refs"].append(f"response:{household_id}:W3_W4_answer_when_instrument_skips")
            continue

        # W3 asked for this source path except W4_ONLY.
        if flow == "ASK_W4_ONLY":
            result["w3_skipped_by_instrument_path_weight"] += weight
            w3_not_asked_weight += weight
            not_established_by_skip_weight += weight
            if w3 is not None:
                result["invalid_record_refs"].append(f"response:{household_id}:W3_answer_for_W4_only_source_path")
            w3_state = "NOT_ASKED"
            w4_eligible = True
        else:
            w3_requested_weight += weight
            if w3 is None:
                w3_state = "NO_RESPONSE"
                unknown_w3_weight += weight
                w4_eligibility_unknown_weight += weight
                w4_eligible = False
            elif isinstance(w3, str) and w3 in W3_LOCATIONS:
                w3_state = w3
                if w3 in {"IN_OWN_DWELLING", "IN_OWN_YARD_PLOT"}:
                    on_premises_w3_weight += weight
                    w4_not_applicable_by_w3_weight += weight
                    w4_eligible = False
                else:
                    off_premises_w3_weight += weight
                    w4_eligible = True
            else:
                result["invalid_record_refs"].append(f"response:{household_id}:invalid_W3_location")
                continue
            w3_rows.append((weight, w3_state))

        if not w4_eligible:
            if w4_state not in (None, "NOT_ASKED", "NOT_APPLICABLE") or w4_minutes is not None:
                result["invalid_record_refs"].append(f"response:{household_id}:W4_answer_when_not_eligible")
            continue

        w4_requested_weight += weight
        if w4_state is None:
            w4_state = "NO_RESPONSE"
        if not isinstance(w4_state, str) or (w4_state not in W4_STATES and w4_state != "NO_RESPONSE"):
            result["invalid_record_refs"].append(f"response:{household_id}:invalid_W4_response_state")
            continue
        if w4_state == "MINUTES":
            if type(w4_minutes) is not int or not (1 <= w4_minutes <= source_skip_mapping_binding["w4_max_minutes"]) or w4_minutes == 998:
                result["invalid_record_refs"].append(f"response:{household_id}:invalid_W4_minutes")
                continue
            w4_known_minutes_weight += weight
            w4_minutes_weighted_sum += weight * w4_minutes
        else:
            if w4_minutes is not None:
                result["invalid_record_refs"].append(f"response:{household_id}:W4_minutes_without_MINUTES_state")
                continue
            if w4_state == "MEMBERS_DO_NOT_COLLECT":
                w4_members_do_not_collect_weight += weight
            elif w4_state in {"DONT_KNOW", "NO_RESPONSE"}:
                w4_unknown_weight += weight
        w4_rows.append((weight, w4_state))

    if result["invalid_record_refs"]:
        result["status"] = "BLOCKED"
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        result["input_errors"].append("W3/W4 responses violate source skip paths, units or answer semantics")
        return result

    try:
        w3_summary = _weighted_categories(w3_rows, w3_categories)
        w4_summary = _weighted_categories(w4_rows, w4_categories)
    except OverflowError:
        result["status"] = "BLOCKED"
        result["input_errors"].append("W3/W4 weighted categorical totals are non-finite")
        return result

    w4_numeric_denominator = w4_known_minutes_weight + w4_unknown_weight
    w4_max = source_skip_mapping_binding["w4_max_minutes"]
    if not all(math.isfinite(v) for v in (
        w3_requested_weight, w4_requested_weight, w4_not_applicable_by_w3_weight,
        w4_eligibility_unknown_weight, w4_known_minutes_weight,
        w4_unknown_weight, w4_minutes_weighted_sum, w4_numeric_denominator,
        w4_max * w4_unknown_weight
    )):
        result["status"] = "BLOCKED"
        result["input_errors"].append("W3/W4 numeric weighted totals are non-finite")
        return result
    w4_lower = w4_minutes_weighted_sum / w4_numeric_denominator if w4_numeric_denominator else None
    w4_upper = (
        (w4_minutes_weighted_sum + w4_max * w4_unknown_weight) / w4_numeric_denominator
        if w4_numeric_denominator else None
    )
    result["w3"] = {
        **w3_summary,
        "eligible_weighted_denominator": w3_requested_weight,
        "skipped_by_source_category_weight": result["w3_skipped_by_source_category_weight"],
        "skipped_by_instrument_path_weight": result["w3_skipped_by_instrument_path_weight"],
        "question": "reported household source collection location",
        "on_premises_categories": ["IN_OWN_DWELLING", "IN_OWN_YARD_PLOT"],
    }
    result["w4"] = {
        **w4_summary,
        "eligible_weighted_denominator": w4_requested_weight,
        "not_applicable_after_W3_on_premises_weight": w4_not_applicable_by_w3_weight,
        "not_asked_by_instrument_weight": w4_not_asked_by_instrument_weight,
        "eligibility_unknown_after_missing_W3_weight": w4_eligibility_unknown_weight,
        "members_do_not_collect_weight": w4_members_do_not_collect_weight,
        "numeric_minute_denominator": w4_numeric_denominator,
        "known_numeric_minutes_weight": w4_known_minutes_weight,
        "unknown_minutes_weight": w4_unknown_weight,
        "weighted_mean_round_trip_minutes_lower_bound": w4_lower,
        "weighted_mean_round_trip_minutes_upper_bound": w4_upper,
        "maximum_field_minutes": w4_max,
        "unit": "MINUTES_PER_SINGLE_ROUND_TRIP_INCLUDING_QUEUE",
        "members_do_not_collect_is_not_zero_minutes": True,
    }
    result["on_premises_by_w3_weight"] = on_premises_w3_weight
    result["off_premises_by_w3_weight"] = off_premises_w3_weight
    result["not_established_by_w3_skip_weight"] = not_established_by_skip_weight
    result["unknown_w3_weight"] = unknown_w3_weight
    result["w4_not_applicable_by_w3_weight"] = w4_not_applicable_by_w3_weight
    on_premises_known_weight = result["source_category_on_premises_weight"] + on_premises_w3_weight
    on_premises_unknown_weight = unknown_w3_weight + not_established_by_skip_weight
    result["on_premises"] = {
        "population_weight_denominator": total_population_weight,
        "known_on_premises_weight": on_premises_known_weight,
        "known_off_premises_weight": off_premises_w3_weight,
        "unknown_w3_response_weight": unknown_w3_weight,
        "not_established_by_instrument_skip_weight": not_established_by_skip_weight,
        "known_classification_coverage_fraction": (
            (on_premises_known_weight + off_premises_w3_weight) / total_population_weight
            if total_population_weight else None
        ),
        "lower_bound_population_share": (
            on_premises_known_weight / total_population_weight if total_population_weight else None
        ),
        "upper_bound_population_share": (
            (on_premises_known_weight + on_premises_unknown_weight) / total_population_weight
            if total_population_weight else None
        ),
        "claim_scope": "SOURCE_CATEGORY_11_12_OR_REPORTED_W3_ONLY",
        "not_established_from_w3_skip": True,
    }

    if not roster_complete or len(frame_by_id) != len(frame):
        result["status"] = "INDETERMINATE"
        result["input_errors"].append("incomplete expected household roster prevents complete population claim")
    elif unknown_w3_weight > 0 or w4_unknown_weight > 0:
        result["status"] = "MEASURED_WITH_QUESTION_LEVEL_MISSINGNESS"
    else:
        result["status"] = "MEASURED"
    return result
