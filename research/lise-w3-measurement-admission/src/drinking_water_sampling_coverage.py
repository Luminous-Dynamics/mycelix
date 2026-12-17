"""Global drinking-water sampling-plan coverage and evidence reconciler.

This evaluator measures whether predeclared sampling slots were populated by
appropriately scoped sample records with declared evidence-quality metadata.
It does not evaluate health limits, certify laboratories, or establish safety.
"""
from __future__ import annotations

from datetime import datetime, timezone
import math
from typing import Any, Iterable


_SLOT_STATES = {"MISSING", "PARTIAL", "COMPLETE", "UNQUALIFIED", "QC_INCOMPLETE", "QC_FAILED"}
_BAD_RESULT_STATES = {"INVALID", "CANCELLED", "UNKNOWN"}


def _parse_time(value: Any) -> datetime:
    if not isinstance(value, str) or not value:
        raise ValueError("timestamp must be a non-empty string")
    parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if parsed.tzinfo is None or parsed.utcoffset() is None:
        raise ValueError("timestamp must include timezone")
    return parsed.astimezone(timezone.utc)


def _sha_binding(value: Any, name: str) -> str | None:
    if not isinstance(value, dict):
        return f"{name} must be an object"
    if not isinstance(value.get("profile_id"), str) or not value["profile_id"]:
        return f"{name}.profile_id must be non-empty"
    digest = value.get("profile_sha256")
    if not isinstance(digest, str) or len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest):
        return f"{name}.profile_sha256 must be a lowercase SHA-256 digest"
    return None


def evaluate_drinking_water_sampling_coverage(
    *,
    assessment_cutoff: str,
    survey_or_assessment_period: dict[str, Any],
    sampling_plan_binding: dict[str, Any],
    jurisdiction_rule_binding: dict[str, Any] | None,
    target_population: dict[str, Any],
    water_systems: Iterable[dict[str, Any]],
    sampling_points: Iterable[dict[str, Any]],
    expected_sample_slots: Iterable[dict[str, Any]],
    samples: Iterable[dict[str, Any]],
    quality_control_records: Iterable[dict[str, Any]],
) -> dict[str, Any]:
    """Reconcile samples to predeclared sampling slots.

    A slot is the expected combination of system, sampling point, analyte,
    required unit, planned time-window and method profile. Multiple required
    replicates are represented by required_sample_count. Sample results do not
    gain safety meaning from this evaluator; no global threshold is applied.
    """
    result: dict[str, Any] = {
        "evaluator": "drinking_water_sampling_coverage_v0.1",
        "status": "BLOCKED",
        "assessment_cutoff": assessment_cutoff,
        "sampling_plan_binding": sampling_plan_binding,
        "jurisdiction_rule_binding": jurisdiction_rule_binding,
        "target_population": target_population,
        "expected_slot_count": 0,
        "expected_sample_count": 0,
        "observed_sample_count": 0,
        "counted_sample_count": 0,
        "qualified_sample_count": 0,
        "unqualified_sample_count": 0,
        "invalid_sample_count": 0,
        "future_samples_ignored": 0,
        "missing_sample_count": 0,
        "partial_slot_count": 0,
        "complete_slot_count": 0,
        "qc_incomplete_slot_count": 0,
        "qc_failed_slot_count": 0,
        "out_of_plan_sample_count": 0,
        "excess_sample_count": 0,
        "duplicate_sample_ids": [],
        "laboratory_claim_status_counts": {},
        "duplicate_slot_ids": [],
        "invalid_record_refs": [],
        "input_errors": [],
        "slots": [],
        "coverage_by_system": [],
        "coverage_by_point": [],
        "coverage_by_parameter": [],
        "coverage_by_period": [],
        "qc_summary": {
            "record_count": 0,
            "pass_count": 0,
            "fail_count": 0,
            "indeterminate_count": 0,
            "not_reviewed_count": 0,
            "orphan_record_ids": [],
            "control_type_counts": {},
        },
        "claim_ceiling": "SAMPLING_PLAN_COVERAGE_AND_EVIDENCE_INTEGRITY_ONLY_NOT_WATER_SAFETY_CERTIFICATION",
        "safety_disposition": "NOT_EVALUATED",
        "notes": [
            "Coverage is not water safety or regulatory compliance.",
            "No contaminant limits or global sampling frequencies are defined by this evaluator.",
            "A passing sample cannot represent a different point, parameter, source or period.",
            "Missing samples remain uncovered; a missing sample is never a passing result.",
            "Laboratory identity/accreditation claims are reported, not authenticated.",
            "QC records do not increase the expected sample denominator.",
            "System-wide or population-wide representativeness requires a separately reviewed sampling design.",
        ],
    }

    try:
        cutoff = _parse_time(assessment_cutoff)
        period_start = _parse_time(survey_or_assessment_period.get("starts_at"))
        period_end = _parse_time(survey_or_assessment_period.get("ends_at"))
        if period_end <= period_start:
            raise ValueError("assessment period end must follow start")
    except Exception:
        cutoff = None
        period_start = period_end = None
        result["input_errors"].append("assessment cutoff and period must be timezone-aware, ordered timestamps")

    for binding, label in (
        (sampling_plan_binding, "sampling_plan_binding"),
        (jurisdiction_rule_binding, "jurisdiction_rule_binding"),
    ):
        if binding is None and label == "jurisdiction_rule_binding":
            continue
        error = _sha_binding(binding, label)
        if error:
            result["input_errors"].append(error)

    if not isinstance(target_population, dict):
        result["input_errors"].append("target_population must be an object")
    else:
        for key in ("population_id", "description", "geography_ref", "population_basis"):
            if not isinstance(target_population.get(key), str) or not target_population[key]:
                result["input_errors"].append(f"target_population.{key} must be non-empty")

    try:
        systems = list(water_systems)
        points = list(sampling_points)
        slots = list(expected_sample_slots)
        sample_rows = list(samples)
        qc_rows = list(quality_control_records)
    except Exception:
        result["input_errors"].append("systems, points, slots, samples and QC records must be iterable")
        return result

    system_by_id: dict[str, dict[str, Any]] = {}
    for index, system in enumerate(systems):
        ref = f"system_index:{index}"
        if not isinstance(system, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        system_id = system.get("system_id")
        if not isinstance(system_id, str) or not system_id:
            result["invalid_record_refs"].append(f"{ref}:missing_system_id")
            continue
        if system_id in system_by_id:
            result["invalid_record_refs"].append(f"{ref}:duplicate_system_id:{system_id}")
            continue
        system_by_id[system_id] = system

    point_by_id: dict[str, dict[str, Any]] = {}
    for index, point in enumerate(points):
        ref = f"point_index:{index}"
        if not isinstance(point, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        point_id = point.get("point_id")
        system_id = point.get("system_id")
        if not isinstance(point_id, str) or not point_id or not isinstance(system_id, str) or not system_id:
            result["invalid_record_refs"].append(f"{ref}:missing_point_or_system_id")
            continue
        if point_id in point_by_id:
            result["invalid_record_refs"].append(f"{ref}:duplicate_point_id:{point_id}")
            continue
        if system_id not in system_by_id:
            result["invalid_record_refs"].append(f"{ref}:unknown_system_id:{system_id}")
            continue
        point_by_id[point_id] = point

    slot_by_id: dict[str, dict[str, Any]] = {}
    for index, slot in enumerate(slots):
        ref = f"slot_index:{index}"
        if not isinstance(slot, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        slot_id = slot.get("slot_id")
        if not isinstance(slot_id, str) or not slot_id:
            result["invalid_record_refs"].append(f"{ref}:missing_slot_id")
            continue
        if slot_id in slot_by_id:
            result["duplicate_slot_ids"].append(slot_id)
            continue
        system_id = slot.get("system_id")
        point_id = slot.get("point_id")
        if system_id not in system_by_id or point_id not in point_by_id:
            result["invalid_record_refs"].append(f"{ref}:unknown_system_or_point")
            continue
        if point_by_id[point_id].get("system_id") != system_id:
            result["invalid_record_refs"].append(f"{ref}:point_system_mismatch")
            continue
        if not all(isinstance(slot.get(key), str) and slot[key] for key in (
            "parameter_id", "parameter_name", "required_unit",
            "required_method_profile_id", "population_scope_ref"
        )):
            result["invalid_record_refs"].append(f"{ref}:missing_parameter_unit_method_or_scope")
            continue
        try:
            start = _parse_time(slot.get("planned_window", {}).get("starts_at"))
            end = _parse_time(slot.get("planned_window", {}).get("ends_at"))
            if end <= start or period_start is None or start < period_start or end > period_end:
                raise ValueError("slot period outside assessment window")
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_or_out_of_assessment_window")
            continue
        required_count = slot.get("required_sample_count")
        if type(required_count) is not int or required_count < 1:
            result["invalid_record_refs"].append(f"{ref}:invalid_required_sample_count")
            continue
        qc_types = slot.get("required_qc_types", [])
        if not isinstance(qc_types, list) or any(not isinstance(v, str) for v in qc_types):
            result["invalid_record_refs"].append(f"{ref}:invalid_required_qc_types")
            continue
        normalized = dict(slot)
        normalized["_start"] = start
        normalized["_end"] = end
        slot_by_id[slot_id] = normalized

    result["expected_slot_count"] = len(slot_by_id)
    result["expected_sample_count"] = sum(slot["required_sample_count"] for slot in slot_by_id.values())
    if not systems or not points or not slots:
        result["input_errors"].append("at least one system, point and expected sample slot is required")

    if result["input_errors"] or result["invalid_record_refs"] or result["duplicate_slot_ids"]:
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        result["duplicate_slot_ids"] = sorted(set(result["duplicate_slot_ids"]))
        return result

    samples_by_slot: dict[str, list[dict[str, Any]]] = {slot_id: [] for slot_id in slot_by_id}
    sample_ids: set[str] = set()
    for index, sample in enumerate(sample_rows):
        ref = f"sample_index:{index}"
        if not isinstance(sample, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        sample_id = sample.get("sample_id")
        if not isinstance(sample_id, str) or not sample_id:
            result["invalid_record_refs"].append(f"{ref}:missing_sample_id")
            continue
        try:
            recorded_at = _parse_time(sample.get("recorded_at"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_recorded_at")
            continue
        if cutoff is not None and recorded_at > cutoff:
            result["future_samples_ignored"] += 1
            continue
        if sample_id in sample_ids:
            result["duplicate_sample_ids"].append(sample_id)
            continue
        sample_ids.add(sample_id)
        slot_id = sample.get("slot_id")
        if not isinstance(slot_id, str) or slot_id not in slot_by_id:
            result["out_of_plan_sample_count"] += 1
            result["invalid_record_refs"].append(f"{ref}:unknown_or_unjoinable_slot")
            continue
        slot = slot_by_id[slot_id]
        if any(sample.get(key) != slot.get(slot_key) for key, slot_key in (
            ("system_id", "system_id"),
            ("point_id", "point_id"),
            ("parameter_id", "parameter_id"),
            ("unit", "required_unit"),
            ("analytical_method_id", "required_method_profile_id"),
        )):
            result["invalid_record_refs"].append(f"{ref}:system_point_parameter_unit_or_method_mismatch")
            continue
        try:
            collected_at = _parse_time(sample.get("collected_at"))
            received_at = _parse_time(sample.get("received_at"))
            analyzed_at = _parse_time(sample.get("analyzed_at"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_sample_timestamps")
            continue
        if not (slot["_start"] <= collected_at <= slot["_end"]):
            result["invalid_record_refs"].append(f"{ref}:collection_outside_planned_window")
            continue
        if received_at < collected_at or analyzed_at < received_at or recorded_at < analyzed_at:
            result["invalid_record_refs"].append(f"{ref}:sample_timestamp_order_invalid")
            continue
        if cutoff is not None and (received_at > cutoff or analyzed_at > cutoff):
            result["invalid_record_refs"].append(f"{ref}:result_not_available_by_assessment_cutoff")
            continue
        if sample.get("result_state") not in {"NUMERIC_RESULT","DETECTED","NOT_DETECTED","BELOW_REPORTING_LIMIT","ABOVE_REPORTING_LIMIT","INVALID","CANCELLED","UNKNOWN"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_result_state")
            continue
        value = sample.get("result_value")
        if type(value) in (int, float) and not math.isfinite(float(value)):
            result["invalid_record_refs"].append(f"{ref}:non_finite_result_value")
            continue
        if sample.get("result_state") == "NUMERIC_RESULT" and type(value) not in (int, float):
            result["invalid_record_refs"].append(f"{ref}:numeric_result_state_without_numeric_value")
            continue
        if not isinstance(sample.get("analytical_method_sha256"), str) or len(sample["analytical_method_sha256"]) != 64 or any(c not in "0123456789abcdef" for c in sample["analytical_method_sha256"]):
            result["invalid_record_refs"].append(f"{ref}:invalid_method_digest")
            continue
        if not isinstance(sample.get("evidence_digest_sha256"), str) or len(sample["evidence_digest_sha256"]) != 64 or any(c not in "0123456789abcdef" for c in sample["evidence_digest_sha256"]):
            result["invalid_record_refs"].append(f"{ref}:invalid_evidence_digest")
            continue
        if sample.get("chain_of_custody_status") not in {"COMPLETE", "INCOMPLETE", "CONTESTED", "NOT_PROVIDED"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_chain_of_custody_state")
            continue
        if sample.get("sample_quality_state") not in {"VALID", "INVALID", "UNQUALIFIED", "CONTESTED", "UNKNOWN"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_sample_quality_state")
            continue
        if sample.get("laboratory_claim_status") not in {"UNVERIFIED", "OWNER_DECLARED", "INDEPENDENTLY_VERIFIED", "CONTESTED", "UNKNOWN"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_laboratory_claim_state")
            continue
        result["observed_sample_count"] += 1
        evidence_ok = (
            sample["sample_quality_state"] == "VALID"
            and sample["chain_of_custody_status"] == "COMPLETE"
            and sample["result_state"] not in _BAD_RESULT_STATES
        )
        samples_by_slot[slot_id].append({
            "sample": sample,
            "evidence_ok": evidence_ok,
        })
        lab_state = sample["laboratory_claim_status"]
        result["laboratory_claim_status_counts"][lab_state] = result["laboratory_claim_status_counts"].get(lab_state, 0) + 1

    if result["invalid_record_refs"] or result["duplicate_sample_ids"]:
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        result["duplicate_sample_ids"] = sorted(set(result["duplicate_sample_ids"]))
        return result

    qc_by_sample: dict[str, list[dict[str, Any]]] = {}
    qc_ids: set[str] = set()
    qc_sample_type_pairs: set[tuple[str, str]] = set()
    for index, qc in enumerate(qc_rows):
        ref = f"qc_index:{index}"
        if not isinstance(qc, dict):
            result["invalid_record_refs"].append(f"{ref}:not_object")
            continue
        qc_id = qc.get("qc_id")
        sample_id = qc.get("associated_sample_id")
        if not isinstance(qc_id, str) or not qc_id or qc_id in qc_ids:
            result["invalid_record_refs"].append(f"{ref}:missing_or_duplicate_qc_id")
            continue
        qc_ids.add(qc_id)
        if sample_id not in sample_ids:
            result["qc_summary"]["orphan_record_ids"].append(qc_id)
            result["invalid_record_refs"].append(f"{ref}:orphan_qc_record")
            continue
        qc_type = qc.get("control_type")
        qc_state = qc.get("qc_state")
        if qc_type not in {"FIELD_BLANK", "TRIP_BLANK", "DUPLICATE", "MATRIX_SPIKE", "LAB_CONTROL", "REFERENCE_MATERIAL", "OTHER"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_qc_type")
            continue
        if qc_state not in {"PASS", "FAIL", "INDETERMINATE", "NOT_REVIEWED"}:
            result["invalid_record_refs"].append(f"{ref}:invalid_qc_state")
            continue
        try:
            qc_time = _parse_time(qc.get("performed_at"))
        except Exception:
            result["invalid_record_refs"].append(f"{ref}:invalid_qc_timestamp")
            continue
        if cutoff is not None and qc_time > cutoff:
            continue
        digest = qc.get("evidence_digest_sha256")
        if not isinstance(digest, str) or len(digest) != 64:
            result["invalid_record_refs"].append(f"{ref}:invalid_qc_digest")
            continue
        pair = (sample_id, qc_type)
        if pair in qc_sample_type_pairs:
            result["invalid_record_refs"].append(f"{ref}:duplicate_qc_type_for_sample")
            continue
        qc_sample_type_pairs.add(pair)
        qc_by_sample.setdefault(sample_id, []).append(qc)
        result["qc_summary"]["record_count"] += 1
        result["qc_summary"][{
            "PASS":"pass_count","FAIL":"fail_count","INDETERMINATE":"indeterminate_count","NOT_REVIEWED":"not_reviewed_count"
        }[qc_state]] += 1
        result["qc_summary"]["control_type_counts"][qc_type] = result["qc_summary"]["control_type_counts"].get(qc_type, 0) + 1

    if result["invalid_record_refs"]:
        result["invalid_record_refs"] = sorted(set(result["invalid_record_refs"]))
        return result

    def summarize(group_rows: list[dict[str, Any]], key: str) -> list[dict[str, Any]]:
        groups: dict[str, dict[str, int]] = {}
        for item in group_rows:
            name = item[key]
            bucket = groups.setdefault(name, {"expected":0,"observed":0,"qualified":0,"unqualified":0,"missing":0})
            bucket["expected"] += item["required_sample_count"]
            bucket["observed"] += item["observed_count"]
            bucket["qualified"] += item["qualified_count"]
            bucket["unqualified"] += item["unqualified_count"]
            bucket["missing"] += max(0,item["required_sample_count"]-item["observed_count"])
        return [{"key":name,**counts,
                 "observed_coverage_fraction":counts["observed"]/counts["expected"] if counts["expected"] else None,
                 "qualified_coverage_fraction":counts["qualified"]/counts["expected"] if counts["expected"] else None}
                for name,counts in sorted(groups.items())]

    slot_results=[]
    group_slots=[]
    for slot_id, slot in slot_by_id.items():
        items=samples_by_slot[slot_id]
        observed=len(items)
        required=slot["required_sample_count"]
        if observed > required:
            result["excess_sample_count"] += observed - required
        # Deterministic as-of slot assignment: retain all records, but only the
        # earliest required number of collection events can fill planned replicates.
        ordered_items=sorted(
            items,
            key=lambda item: (_parse_time(item["sample"]["collected_at"]), item["sample"]["sample_id"])
        )
        counted_items=ordered_items[:required]
        effective_observed=len(counted_items)
        qualified=sum(1 for item in counted_items if item["evidence_ok"])
        unqualified=effective_observed-qualified
        required_qc=set(slot.get("required_qc_types",[]))
        qc_missing=0
        qc_fail=0
        for item in counted_items:
            sample_id=item["sample"]["sample_id"]
            present=qc_by_sample.get(sample_id,[])
            by_type={row["control_type"]:row["qc_state"] for row in present}
            for control in required_qc:
                state=by_type.get(control)
                if state is None or state in {"INDETERMINATE","NOT_REVIEWED"}:
                    qc_missing+=1
                elif state=="FAIL":
                    qc_fail+=1
        missing=max(0,required-effective_observed)
        if observed==0:
            state="MISSING"
        elif effective_observed<required:
            state="PARTIAL"
        elif unqualified>0:
            state="UNQUALIFIED"
        elif qc_fail>0:
            state="QC_FAILED"
        elif qc_missing>0:
            state="QC_INCOMPLETE"
        else:
            state="COMPLETE"
        result["missing_sample_count"]+=missing
        result["counted_sample_count"]+=effective_observed
        result["qualified_sample_count"]+=qualified
        result["unqualified_sample_count"]+=unqualified
        if state=="PARTIAL":
            result["partial_slot_count"]+=1
        if state=="COMPLETE":
            result["complete_slot_count"]+=1
        if state=="QC_INCOMPLETE":
            result["qc_incomplete_slot_count"]+=1
        if state=="QC_FAILED":
            result["qc_failed_slot_count"]+=1
        entry={
            "slot_id":slot_id,"system_id":slot["system_id"],"point_id":slot["point_id"],
            "parameter_id":slot["parameter_id"],"parameter_name":slot["parameter_name"],
            "required_unit":slot["required_unit"],"planned_window":slot["planned_window"],
            "required_sample_count":required,"observed_sample_count":observed,
            "counted_sample_count":effective_observed,"excess_sample_count":max(0,observed-required),
            "qualified_sample_count":qualified,"unqualified_sample_count":unqualified,
            "missing_sample_count":missing,"required_qc_types":sorted(required_qc),
            "counted_sample_ids":[item["sample"]["sample_id"] for item in counted_items],
            "excess_sample_ids":[item["sample"]["sample_id"] for item in ordered_items[required:]],
            "qc_missing_count":qc_missing,"qc_fail_count":qc_fail,"slot_status":state,
            "results":[item["sample"] for item in items]
        }
        slot_results.append(entry)
        group_slots.append({
            "system":slot["system_id"],"point":slot["point_id"],
            "parameter":slot["parameter_id"],"period":slot["planned_window"]["starts_at"][:10],
            "required_sample_count":required,"observed_count":effective_observed,
            "qualified_count":qualified,"unqualified_count":unqualified
        })

    result["slots"]=slot_results
    result["coverage_by_system"]=summarize(group_slots,"system")
    result["coverage_by_point"]=summarize(group_slots,"point")
    result["coverage_by_parameter"]=summarize(group_slots,"parameter")
    result["coverage_by_period"]=summarize(group_slots,"period")
    result["status"]="MEASURED_COVERAGE_ONLY"
    if result["expected_sample_count"]>0:
        result["observed_coverage_fraction"]=result["counted_sample_count"]/result["expected_sample_count"]
        result["qualified_coverage_fraction"]=result["qualified_sample_count"]/result["expected_sample_count"]
        result["missing_coverage_fraction"]=result["missing_sample_count"]/result["expected_sample_count"]
    else:
        result["observed_coverage_fraction"]=None
        result["qualified_coverage_fraction"]=None
        result["missing_coverage_fraction"]=None
    result["invalid_sample_count"]=result["unqualified_sample_count"]
    return result
