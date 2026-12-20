#!/usr/bin/env python3
"""Independent composition verifier for synthetic ITOPS stage receipts."""
from __future__ import annotations

import copy
import json
import pathlib
import re
import sys
from typing import Any

from jsonschema import Draft202012Validator, FormatChecker

import receipt_reference

ROOT = pathlib.Path(__file__).resolve().parent
SCHEMA_PATH = ROOT / "receipt.schema.json"
EXPECTED_PATH = ROOT / "expected-dispositions.v0.1.json"
STAGE_ORDER = [
    "decision_input", "recovery_plan", "acquisition", "evidence_qualification",
    "decision", "authority", "execution", "outcome_ledger", "postcondition",
]
DIGEST_RE = re.compile(r"^[0-9a-f]{64}$")
SUCCESS_DISPOSITION = "VERIFIED_RESTORATION"


class ReceiptError(ValueError):
    pass


def require(condition: bool, message: str) -> None:
    if not condition:
        raise ReceiptError(message)


def canonical(value: Any) -> bytes:
    return receipt_reference.canonical(value)


def digest(value: Any) -> str:
    return receipt_reference.digest(value)


def load_json(path: pathlib.Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ReceiptError(f"cannot load {path.name}: {exc}") from exc


def validate_schema(receipt: dict[str, Any], schema: dict[str, Any]) -> None:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(validator.iter_errors(receipt), key=lambda error: list(error.path))
    if errors:
        error = errors[0]
        raise ReceiptError(f"schema violation at {list(error.path)}: {error.message}")


def stage_index(receipt: dict[str, Any]) -> dict[str, dict[str, Any]]:
    stages = receipt["stages"]
    ids = [stage["stage_id"] for stage in stages]
    require(ids == STAGE_ORDER, "stage set or order is not canonical")
    require(len(ids) == len(set(ids)), "duplicate stage receipt")
    return {stage["stage_id"]: stage for stage in stages}


def validate_integrity(receipt: dict[str, Any]) -> dict[str, dict[str, Any]]:
    bindings = receipt["bindings"]
    binding_digest = digest(bindings)
    require(receipt["binding_digest"] == binding_digest, "top-level binding digest mismatch")
    run = receipt["run"]
    require(bindings["action_denominator_digest"] == digest(sorted(run["action_ids"])),
            "action denominator digest mismatch")
    require(bindings["operation_denominator_digest"] == digest(sorted(run["operation_ids"])),
            "operation denominator digest mismatch")

    stages = stage_index(receipt)
    previous = None
    for stage_id in STAGE_ORDER:
        stage = stages[stage_id]
        require(stage["binding_digest"] == binding_digest,
                f"{stage_id}: stage binding differs from receipt binding")
        require(stage["payload_digest"] == digest(stage["payload"]),
                f"{stage_id}: payload digest mismatch")
        stage_without_digest = {key: value for key, value in stage.items() if key != "stage_digest"}
        require(stage["stage_digest"] == digest(stage_without_digest),
                f"{stage_id}: stage receipt digest mismatch")
        expected_consumes = [previous] if previous else []
        require(stage["consumes"] == expected_consumes,
                f"{stage_id}: producer-consumer digest chain mismatch")
        previous = stage["stage_digest"]

    initial = stages["decision_input"]["payload"]
    require(initial.get("action_ids") == run["action_ids"], "decision-input action set mismatch")
    require(initial.get("operation_ids") == run["operation_ids"], "decision-input operation set mismatch")
    require(initial.get("scope_digest") == bindings["scope_digest"], "decision-input scope mismatch")
    require(initial.get("frontier_digest") == bindings["frontier_digest"], "decision-input frontier mismatch")
    return stages


def has_independent_verifier(stage: dict[str, Any]) -> bool:
    return (
        stage["verifier_independence"] == "QUALIFIED_INDEPENDENT"
        and stage["producer_id"] != stage["verifier_id"]
        and stage["producer_artifact_digest"] != stage["verifier_artifact_digest"]
    )


def stage_is_independently_verified(stage: dict[str, Any]) -> bool:
    return stage["status"] == "VERIFIED" and has_independent_verifier(stage)


def classify(receipt: dict[str, Any]) -> tuple[str, list[str]]:
    """Derive a disposition; no receipt-supplied final status is trusted."""
    try:
        stages = validate_integrity(receipt)
    except ReceiptError as exc:
        return "INVALID", [str(exc)]

    if not stage_is_independently_verified(stages["decision_input"]):
        return "INDETERMINATE", ["decision input lacks an independent verifier"]

    run = receipt["run"]
    action_ids = run["action_ids"]
    operation_ids = run["operation_ids"]
    plan = stages["recovery_plan"]["payload"]
    acquisition = stages["acquisition"]["payload"]
    evidence = stages["evidence_qualification"]["payload"]
    decision = stages["decision"]["payload"]
    authority = stages["authority"]["payload"]
    execution = stages["execution"]["payload"]
    outcome = stages["outcome_ledger"]["payload"]
    post = stages["postcondition"]["payload"]
    notes: list[str] = []

    if plan.get("status") == "NO_ADMISSIBLE_PLAN":
        if has_independent_verifier(stages["recovery_plan"]):
            return "NO_RECOVERY_ESCALATE", ["independently verified no admissible recovery plan; preserve Unknown"]
        return "INDETERMINATE", ["no-plan result lacks an independent verifier"]
    if plan.get("status") == "INVALIDATED" or not plan.get("correction_current", True):
        if has_independent_verifier(stages["recovery_plan"]):
            return "REPLAN_REQUIRED", ["independent correction verification invalidated the prior plan"]
        return "INDETERMINATE", ["correction invalidation lacks an independent verifier"]
    if plan.get("status") == "SEARCH_LIMIT_REACHED":
        return "INDETERMINATE", ["search limit does not establish optimality or infeasibility"]
    if plan.get("status") != "OPTIMAL":
        return "INVALID", ["unknown recovery-plan status"]
    if not stage_is_independently_verified(stages["recovery_plan"]):
        return "INDETERMINATE", ["optimal recovery plan lacks independent verification"]
    if (
        not plan.get("optimality_proven")
        or not plan.get("obligations_preserved")
        or plan.get("plan_disposition") != "PLAN_ONLY_EVIDENCE_NOT_YET_QUALIFIED_NO_ACTION_AUTHORIZED"
    ):
        return "INVALID", ["recovery plan is not independently proven or widens its claim"]

    if acquisition.get("status") == "NOT_ACQUIRED":
        if not stage_is_independently_verified(stages["acquisition"]):
            return "INDETERMINATE", ["absence of acquisition is not independently verified"]
        if stages["evidence_qualification"]["status"] != "NOT_EVALUATED":
            return "INVALID", ["unacquired artifact must not receive evidence qualification"]
        return "PLAN_ONLY_HOLD", ["plan exists; no acquisition or evidence promotion occurred"]
    if acquisition.get("status") != "ACQUIRED":
        return "INDETERMINATE", ["acquisition did not produce a qualified acquired state"]
    if not stage_is_independently_verified(stages["acquisition"]):
        return "INDETERMINATE", ["acquired artifacts lack independent custody verification"]
    if sorted(acquisition.get("acquired_candidate_ids", [])) != sorted(plan.get("selected_candidate_ids", [])):
        return "INVALID", ["acquired candidate set differs from selected plan"]
    acquired_digests = acquisition.get("artifact_digests", [])
    if not acquired_digests or len(acquired_digests) != len(set(acquired_digests)):
        return "INVALID", ["acquisition artifacts are missing or duplicated"]

    if not stage_is_independently_verified(stages["evidence_qualification"]):
        return "INDETERMINATE", ["evidence qualification verifier is not independently qualified"]
    if (
        evidence.get("status") != "QUALIFIED"
        or evidence.get("evidence_kind") != "INDEPENDENT_OBSERVATION"
        or evidence.get("source_relationship") != "QUALIFIED_INDEPENDENT"
        or evidence.get("coverage") != "COMPLETE"
        or evidence.get("freshness") != "CURRENT"
        or "service.effect" not in evidence.get("qualified_predicates", [])
        or sorted(evidence.get("artifact_digests", [])) != sorted(acquired_digests)
    ):
        return "INDETERMINATE", ["acquired artifact does not establish the required independent, complete, current proposition"]

    if decision.get("result") == "ESCALATE":
        return "INDETERMINATE", ["decision owner escalated rather than selecting a supported action"]
    if decision.get("result") != "ACTION_SELECTED" or decision.get("decision_sufficiency") != "SUFFICIENT":
        return "INDETERMINATE", ["decision stage is not sufficient"]
    if not stage_is_independently_verified(stages["decision"]):
        return "INDETERMINATE", ["decision-sufficiency result lacks independent verification"]
    if sorted(decision.get("action_ids", [])) != sorted(action_ids):
        return "INVALID", ["decision action set differs from immutable action denominator"]
    if authority.get("result") == "DENIED":
        if has_independent_verifier(stages["authority"]):
            return "NOT_AUTHORIZED", ["authority owner independently denied the exact action set; no action may execute"]
        return "INDETERMINATE", ["authority denial lacks an independent verifier; no action may execute"]
    if not stage_is_independently_verified(stages["authority"]):
        return "INDETERMINATE", ["authority grant lacks independent verification"]
    if authority.get("result") != "GRANTED":
        return "INDETERMINATE", ["authority is not affirmatively granted"]
    if sorted(authority.get("action_ids", [])) != sorted(action_ids):
        return "INVALID", ["authority action set differs from immutable action denominator"]
    if authority.get("authority_epoch_digest") != receipt["bindings"]["authority_epoch_digest"]:
        return "INVALID", ["authority epoch changed"]

    if execution.get("duplicate_effect"):
        return "INVALID", ["duplicate effect is a hard invalidation"]
    if execution.get("result") == "UNKNOWN":
        return "INDETERMINATE", ["unknown execution outcome blocks further mutation"]
    if execution.get("result") in {"PARTIAL", "FAILED"}:
        return "FAILED", ["execution was partial or failed"]
    if execution.get("result") != "COMPLETED":
        return "INDETERMINATE", ["execution is not complete"]
    if not stage_is_independently_verified(stages["execution"]):
        return "INDETERMINATE", ["execution transcript lacks independent verification"]
    if sorted(execution.get("action_ids", [])) != sorted(action_ids):
        return "INVALID", ["executed action set differs from authorized denominator"]
    attempt_ids = execution.get("attempt_ids", [])
    if not attempt_ids or len(attempt_ids) != len(set(attempt_ids)):
        return "INVALID", ["execution attempt identities are missing or duplicated"]

    if outcome.get("result") == "INVALID":
        return "INVALID", ["outcome ledger reports a duplicate or invalid effect"]
    if outcome.get("result") == "UNKNOWN":
        return "INDETERMINATE", ["one or more outcomes remain Unknown"]
    records = outcome.get("records", [])
    record_ids = [record.get("operation_id") for record in records]
    if len(record_ids) != len(set(record_ids)):
        return "INVALID", ["duplicate outcome record for an offered operation"]
    if set(record_ids) != set(operation_ids):
        return "OUTCOME_INCOMPLETE", ["outcome ledger does not cover the exact offered operation denominator"]
    if outcome.get("result") != "COMPLETE":
        return "OUTCOME_INCOMPLETE", ["outcome ledger is not complete"]
    if not stage_is_independently_verified(stages["outcome_ledger"]):
        return "INDETERMINATE", ["complete outcome ledger lacks an independent verifier"]
    for record in records:
        if record.get("outcome") == "DuplicateEffect":
            return "INVALID", ["duplicate external effect"]
        if record.get("outcome") == "Unknown":
            return "INDETERMINATE", ["offered operation has an Unknown outcome"]
        if record.get("outcome") not in {"QualifiedSuccess", "CorrectDenial"}:
            return "FAILED", ["offered operation has no qualified successful terminal outcome"]
        if (
            record.get("evidence_kind") != "INDEPENDENT_OBSERVATION"
            or record.get("source_relationship") != "QUALIFIED_INDEPENDENT"
            or record.get("evidence_digest") not in acquired_digests
            or record.get("attempt_id") not in attempt_ids
        ):
            return "INDETERMINATE", ["terminal outcome is not bound to qualified independent effect evidence and an exact attempt"]

    if post.get("result") == "FAILED":
        if has_independent_verifier(stages["postcondition"]):
            return "FAILED", ["independent postcondition verifier rejected service restoration"]
        return "INDETERMINATE", ["postcondition failure was not independently verified"]
    if not stage_is_independently_verified(stages["postcondition"]):
        return "INDETERMINATE", ["postcondition verifier is not independent of the service observer/executor"]
    if post.get("result") != "VERIFIED":
        return "INDETERMINATE", ["postcondition is not independently verified"]
    checks = post.get("checks", {})
    required_checks = [
        "functional_behavior", "unrelated_behavior",
        "persistence_after_restart", "safety_invariants",
    ]
    if (
        post.get("verifier_independence") != "QUALIFIED_INDEPENDENT"
        or post.get("observed_subject_digest") != receipt["bindings"]["subject_digest"]
        or post.get("observation_horizon_seconds", 0) <= 0
        or not all(checks.get(name) is True for name in required_checks)
    ):
        return "INDETERMINATE", ["postcondition evidence does not cover the exact subject and all required checks"]

    return SUCCESS_DISPOSITION, ["all nine stages independently compose within the exact scope and denominators"]


def run() -> int:
    schema = load_json(SCHEMA_PATH)
    expected_doc = load_json(EXPECTED_PATH)
    expected = {item["case_id"]: item["expected_disposition"] for item in expected_doc["cases"]}
    fixtures = receipt_reference.build_fixtures()
    require = lambda condition, message: (_ for _ in ()).throw(ReceiptError(message)) if not condition else None

    require(fixtures["benchmark_id"] == expected_doc["benchmark_id"], "benchmark ID mismatch")
    require(set(expected) == {case["receipt"]["receipt_id"] for case in fixtures["cases"]},
            "expected disposition set differs from generated fixture identities")
    total_stages = 0
    results = []
    for case in fixtures["cases"]:
        receipt = case["receipt"]
        validate_schema(receipt, schema)
        disposition, reasons = classify(receipt)
        wanted = expected[case["case_id"]]
        if disposition != wanted:
            raise ReceiptError(
                f"{case['case_id']}: expected {wanted}, derived {disposition}; {reasons}"
            )
        results.append((case["case_id"], disposition))
        total_stages += len(receipt["stages"])

    print(f"PASS: {len(results)} stage-separated composition receipts")
    print(f"PASS: {total_stages} stage records with canonical payload and digest-chain verification")
    for case_id, disposition in results:
        print(f"CASE\t{case_id}\t{disposition}")
    print("PASS: no caller-supplied final PASS/restored disposition is consumed")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(run())
    except (ReceiptError, KeyError, TypeError, ValueError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        raise SystemExit(1)
