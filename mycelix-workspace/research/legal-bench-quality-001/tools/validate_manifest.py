#!/usr/bin/env python3
"""Validate only the synthetic legal benchmark manifest shell."""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "fixtures" / "legal-bench-task-shells-v0.1.json"
HEX = re.compile(r"^[0-9a-f]{64}$")

class ManifestError(ValueError):
    pass

def exact_object(value: Any, fields: set[str], label: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ManifestError(f"{label}: object required")
    if value.keys() != fields:
        raise ManifestError(f"{label}: missing={sorted(fields-value.keys())} extra={sorted(value.keys()-fields)}")
    return value

def validate(manifest: Any) -> int:
    exact_object(manifest, {"profile","notice","evaluation_lanes","comparison_arms","source_permissions","tasks"}, "manifest")
    if manifest["profile"] != {"id":"LEGAL-BENCH-QUALITY-001","version":"0.1","claim_ceiling":"BENCHMARK_PROTOCOL_ONLY"}:
        raise ManifestError("unsupported profile")
    if manifest["notice"] != "SYNTHETIC_TASK_SHELLS_NO_REAL_LEGAL_TEXT":
        raise ManifestError("synthetic-only notice is required")
    lanes = exact_object(manifest["evaluation_lanes"], {"integrity","expert_quality","operations"}, "evaluation_lanes")
    integ = lanes["integrity"]
    if integ["non_compensatory"] is not True or integ["leaderboard_eligibility_requires_all_pass"] is not True:
        raise ManifestError("integrity gates must be non-compensatory")
    expert = lanes["expert_quality"]
    if expert["minimum_reviewers_per_task"] < 3 or expert["human_labels_primary"] is not True:
        raise ManifestError("qualified human review must remain primary")
    if expert["model_grader_requires_heldout_calibration"] is not True:
        raise ManifestError("model grader requires held-out human calibration")
    if lanes["operations"]["weighted_composite_forbidden"] is not True:
        raise ManifestError("weighted composite is forbidden")
    if len(manifest["comparison_arms"]) < 5:
        raise ManifestError("at least five matched baseline arms are required")
    sources = {}
    for src in manifest["source_permissions"]:
        exact_object(src, {"source_ref","content_version","content_sha256","terms_version","terms_sha256",
                           "permission_receipt_ref","permitted_operations","permission_status","content_class"}, "source")
        for k in ("content_sha256","terms_sha256"):
            if not isinstance(src[k], str) or not HEX.fullmatch(src[k]) or src[k] == "0"*64:
                raise ManifestError(f"{k}: invalid synthetic digest")
        if src["permission_status"] != "SYNTHETIC_ALLOW" or src["content_class"] != "SYNTHETIC_METADATA_ONLY":
            raise ManifestError("fixture source must remain explicitly synthetic")
        if not src["source_ref"].startswith("urn:mycelix:synthetic-") or not src["permission_receipt_ref"].startswith("urn:mycelix:synthetic-"):
            raise ManifestError("only synthetic source/permission references are admitted")
        if src["source_ref"] in sources:
            raise ManifestError("duplicate source reference")
        sources[src["source_ref"]] = src
    task_ids = set()
    if len(manifest["tasks"]) < 12:
        raise ManifestError("at least 12 task shells required")
    for task in manifest["tasks"]:
        exact_object(task, {"task_id","family","task_shell_title","deliverable_type","jurisdiction_scope",
                            "partition","source_refs","as_of","valid_at","known_at","task_content_class",
                            "hard_gate_requirements","hard_gate_oracle_state","expert_review_state","prompt_text_included"}, "task")
        task_id = task["task_id"]
        if not isinstance(task_id,str) or not re.fullmatch(r"LEGAL-QUAL-[0-9]{3}",task_id) or task_id in task_ids:
            raise ManifestError("invalid or duplicate task ID")
        task_ids.add(task_id)
        if task["task_content_class"] != "SYNTHETIC_SHELL_ONLY" or task["prompt_text_included"] is not False:
            raise ManifestError(f"{task_id}: real prompt text is not admitted in shell fixture")
        if task["hard_gate_oracle_state"] != "NOT_ADJUDICATED" or task["expert_review_state"] != "NOT_ADJUDICATED":
            raise ManifestError(f"{task_id}: cannot pretend synthetic task has adjudicated labels")
        if task["partition"] == "HOLDOUT":
            raise ManifestError("public fixture cannot contain evaluator-controlled hidden holdout")
        if not task["source_refs"] or any(ref not in sources for ref in task["source_refs"]):
            raise ManifestError(f"{task_id}: source reference missing from manifest")
        for time_key in ("as_of","valid_at","known_at"):
            value=task[time_key]
            if not isinstance(value,str) or not re.search(r"(Z|[+-][0-9]{2}:[0-9]{2})$",value):
                raise ManifestError(f"{task_id}: timezone-qualified {time_key} required")
        if len(set(task["hard_gate_requirements"])) != len(task["hard_gate_requirements"]):
            raise ManifestError(f"{task_id}: duplicate hard-gate axis")
    return len(task_ids)


def validate_review_record(record: Any) -> None:
    """Ensure failed hard gates cannot enter expert-preference leaderboards."""
    fields = {
        "review_id", "task_id", "reviewer_pseudonym", "qualification_reference",
        "jurisdiction_expertise", "candidate_a", "candidate_b", "hard_gate_a",
        "hard_gate_b", "eligible_for_preference", "usable_a", "complete_a",
        "usable_b", "complete_b", "preferred_candidate", "attribute_ratings",
        "conflict_disclosed", "rubric_version", "reviewed_at"
    }
    exact_object(record, fields, "review_record")
    if not re.fullmatch(r"LEGAL-QUAL-[0-9]{3}", str(record["task_id"])):
        raise ManifestError("review_record: invalid task ID")
    if not str(record["reviewer_pseudonym"]).startswith("reviewer-pseudo:"):
        raise ManifestError("review_record: reviewer must be pseudonymized")
    if not str(record["qualification_reference"]).startswith("urn:mycelix:reviewer-qualification:"):
        raise ManifestError("review_record: qualification reference must be opaque")
    if record["candidate_a"] == record["candidate_b"]:
        raise ManifestError("review_record: candidate IDs must differ")
    timestamp = record["reviewed_at"]
    if not isinstance(timestamp, str) or not re.search(r"(Z|[+-][0-9]{2}:[0-9]{2})$", timestamp):
        raise ManifestError("review_record: timezone-qualified reviewed_at required")
    axes = {"reasoning", "accuracy", "completeness", "task_fit", "counterauthority", "clarity"}
    ratings = exact_object(record["attribute_ratings"], axes, "attribute_ratings")
    if any(type(value) is not int or value < 1 or value > 5 for value in ratings.values()):
        raise ManifestError("attribute_ratings: all dimensions must be integers in [1,5]")
    gates_pass = record["hard_gate_a"] == "PASS" and record["hard_gate_b"] == "PASS"
    if gates_pass:
        if record["eligible_for_preference"] is not True:
            raise ManifestError("both candidates pass gates; preference eligibility must be true")
        if record["preferred_candidate"] == "NOT_RANKED_GATE_FAILURE":
            raise ManifestError("passing candidates cannot be marked gate-failed")
    else:
        if record["eligible_for_preference"] is not False:
            raise ManifestError("a failed/indeterminate/not-run candidate cannot enter preference leaderboard")
        if record["preferred_candidate"] != "NOT_RANKED_GATE_FAILURE":
            raise ManifestError("failed/indeterminate/not-run comparison must not receive a preference rank")

def main() -> int:
    try:
        manifest=json.loads(MANIFEST.read_text(encoding="utf-8"))
        count=validate(manifest)
    except (OSError,json.JSONDecodeError,ManifestError) as exc:
        print(f"LEGAL_BENCH_MANIFEST_FAIL: {exc}",file=sys.stderr)
        return 1
    print(f"LEGAL_BENCH_MANIFEST_PASS synthetic_task_shells={count}")
    print("NONCLAIMS: no real legal tasks, expert labels, model results or SOTA comparisons")
    return 0

if __name__=="__main__":
    raise SystemExit(main())
