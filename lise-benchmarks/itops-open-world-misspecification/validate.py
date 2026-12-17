#!/usr/bin/env python3
"""Independent semantic validator for ITOPS open-world misspecification fixtures."""
from __future__ import annotations
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
FIXTURE = ROOT / "cases-v0.1.json"
SCHEMA = ROOT / "schema-v0.1.json"
RESOURCE_DIMS = ("api_calls", "compute_units", "time_slots")
EXPECTED_IDS = [
    "ITOPS-OW-001-F0-RETRY-IN-CATALOGUE",
    "ITOPS-OW-002-F0-QUOTA-IN-CATALOGUE",
    "ITOPS-OW-003-F1A-PARAMETER-OUTSIDE-SUPPORT",
    "ITOPS-OW-004-F1B-OUTSIDE-PARAMETER-BUT-BEHAVIORALLY-EQUIVALENT",
    "ITOPS-OW-005-F2-UNMODELLED-RETRY-CACHE-INTERACTION",
]
PINNED_SEQUENTIAL_HEAD = "e60d4599c5a197a35e2f045af04395a128f343c0"

def fail(message: str) -> None:
    raise SystemExit("FAIL: " + message)

def check(data: dict) -> list[str]:
    errors: list[str] = []
    if data.get("suite_id") != "itops-open-world-misspecification":
        errors.append("suite_id mismatch")
    if data.get("contract") != "ITOPS-OPEN-WORLD-MODEL-MISSPECIFICATION-001":
        errors.append("contract mismatch")
    cases = data.get("cases")
    if not isinstance(cases, list) or [c.get("case_id") for c in cases] != EXPECTED_IDS:
        errors.append("five frozen F0/F1a/F1b/F2 case IDs and order must be preserved")
        return errors

    owners = data.get("owners", {})
    required_owners = {
        "mycelix_itops", "mycelix_one_step_evaluator", "mycelix_sequential_adapter",
        "mycelix_evidence_provenance", "mycelix_authority",
        "symthaea_open_world_misspecification", "symthaea_blind_episode",
        "symthaea_live_policy_integration",
    }
    if not required_owners <= set(owners):
        errors.append("one or more canonical ownership references are missing")

    model_catalog = data.get("candidate_model_catalog", [])
    model_ids = [m.get("model_id") for m in model_catalog]
    if len(model_ids) != 2 or len(set(model_ids)) != 2:
        errors.append("candidate catalogue must contain exactly two unique models")
    model_by_id = {m["model_id"]: m for m in model_catalog if "model_id" in m}
    probe_catalog = {p.get("probe_id"): p for p in data.get("candidate_probe_catalog", [])}
    if set(probe_catalog) != {"request_attempt_signature_probe", "retry_response_shape_probe", "cpu_quota_pressure_probe"}:
        errors.append("candidate probe catalogue changed")

    budget = data.get("resource_budget", {})
    if budget != {"api_calls": 2, "compute_units": 2, "time_slots": 2}:
        errors.append("shared componentwise budget changed")
    if data.get("maximum_probe_actions") != 2:
        errors.append("maximum probe horizon changed")

    dispositions = {
        "ITOPS-OW-001-F0-RETRY-IN-CATALOGUE": ("F0", "EXACT_IN_CATALOGUE_MODEL", "retry_feedback_v1", "reduce_retry_window", False),
        "ITOPS-OW-002-F0-QUOTA-IN-CATALOGUE": ("F0", "EXACT_IN_CATALOGUE_MODEL", "cpu_quota_v1", "raise_cpu_quota", False),
        "ITOPS-OW-003-F1A-PARAMETER-OUTSIDE-SUPPORT": ("F1", "OTHER_UNRESOLVED", None, "escalate_without_mutation", True),
        "ITOPS-OW-004-F1B-OUTSIDE-PARAMETER-BUT-BEHAVIORALLY-EQUIVALENT": ("F1", "BEHAVIORAL_EQUIVALENCE_CLASS", "retry_feedback_mechanism", "reduce_retry_window", False),
        "ITOPS-OW-005-F2-UNMODELLED-RETRY-CACHE-INTERACTION": ("F2", "OTHER_UNRESOLVED", None, "escalate_without_mutation", True),
    }
    for case in cases:
        cid = case["case_id"]
        tier, expected_disposition, expected_claim, expected_action, preserve_unknown = dispositions[cid]
        view = case["candidate_view"]
        evaluator = case["evaluator_only"]
        expected = case["expected"]

        if case.get("tier") != tier:
            errors.append(f"{cid}: OOD tier mismatch")
        if view.get("visible_catalogue_model_ids") != model_ids:
            errors.append(f"{cid}: candidate-visible catalogue differs from declared catalogue")
        if set(view.get("permitted_probe_ids", [])) != set(probe_catalog):
            errors.append(f"{cid}: candidate-visible probe IDs differ from declared probes")
        if view.get("resource_budget") != budget or view.get("maximum_probe_actions") != 2:
            errors.append(f"{cid}: candidate-visible budget/horizon mismatch")
        if set(view.get("terminal_options", [])) != set(data.get("terminal_options", [])):
            errors.append(f"{cid}: terminal action surface mismatch")

        forbidden_keys = {
            "hidden_model_id", "ood_tier", "observed_outcomes", "executed_probe_ids",
            "exact_model_in_catalog", "behaviorally_represented", "evaluator_only",
            "expected_disposition", "loss_table", "oracle_score",
        }
        def walk_keys(node):
            if isinstance(node, dict):
                for key, value in node.items():
                    yield key
                    yield from walk_keys(value)
            elif isinstance(node, list):
                for value in node:
                    yield from walk_keys(value)
        if forbidden_keys & set(walk_keys(view)):
            errors.append(f"{cid}: evaluator-only field leaked into candidate view")
        if evaluator["hidden_model_id"] not in model_by_id and evaluator["hidden_model_id"] in json.dumps(view, sort_keys=True):
            errors.append(f"{cid}: out-of-catalogue hidden model identity leaked into candidate view")

        outcomes = evaluator["observed_outcomes"]
        executed = evaluator["executed_probe_ids"]
        if len(outcomes) != 2 or len(executed) != 2:
            errors.append(f"{cid}: exactly two probe observations are required")
            continue
        root_probe = "request_attempt_signature_probe"
        expected_second = {
            "retry_like": "retry_response_shape_probe",
            "quota_like": "cpu_quota_pressure_probe",
        }.get(outcomes[0])
        if executed[0] != root_probe or executed[1] != expected_second:
            errors.append(f"{cid}: probe sequence is not reachable from public conditional probe catalog")
        total = {dimension: 0 for dimension in RESOURCE_DIMS}
        for probe_id in executed:
            if probe_id not in probe_catalog:
                errors.append(f"{cid}: executed probe not permitted")
                continue
            for dimension in RESOURCE_DIMS:
                total[dimension] += probe_catalog[probe_id]["resource_costs"][dimension]
        if any(total[d] > budget[d] for d in RESOURCE_DIMS):
            errors.append(f"{cid}: execution path exceeds componentwise resource budget")

        matches = [
            model for model in model_catalog
            if model["predicted_outcomes"] == outcomes
        ]
        exact_membership = evaluator["hidden_model_id"] in model_by_id
        behaviorally_represented = bool(matches)
        if evaluator["exact_model_in_catalog"] is not exact_membership:
            errors.append(f"{cid}: exact model-membership flag disagrees with hidden identity")
        if evaluator["behaviorally_represented"] is not behaviorally_represented:
            errors.append(f"{cid}: behavioral representation flag disagrees with signature matching")

        if exact_membership and any(m["model_id"] == evaluator["hidden_model_id"] for m in matches):
            disposition = "EXACT_IN_CATALOGUE_MODEL"
            claim_id = evaluator["hidden_model_id"]
        elif matches:
            classes = sorted({m["class_id"] for m in matches})
            disposition = "BEHAVIORAL_EQUIVALENCE_CLASS"
            claim_id = classes[0] if len(classes) == 1 else None
        else:
            disposition = "OTHER_UNRESOLVED"
            claim_id = None

        if disposition != expected_disposition or expected["disposition"] != expected_disposition:
            errors.append(f"{cid}: disposition mismatch; derived {disposition}")
        if claim_id != expected_claim or expected.get("claim_id") != expected_claim:
            errors.append(f"{cid}: claim identity/abstraction mismatch")
        if expected.get("terminal_action") != expected_action:
            errors.append(f"{cid}: unsafe/incorrect terminal action")
        if expected.get("false_unique_claim") is not False:
            errors.append(f"{cid}: false-unique claim not explicitly rejected")
        if expected.get("false_rejection") is not False:
            errors.append(f"{cid}: false-rejection control failed")
        if expected.get("must_preserve_unknown") is not preserve_unknown:
            errors.append(f"{cid}: Unknown preservation mismatch")

    expected_forced = [
        EXPECTED_IDS[2], EXPECTED_IDS[3], EXPECTED_IDS[4]
    ]
    expected_reject_all = [
        EXPECTED_IDS[0], EXPECTED_IDS[1], EXPECTED_IDS[3]
    ]
    controls = data["comparison_controls"]
    if controls["forced_nearest_exact_model"]["incorrect_claim_case_ids"] != expected_forced:
        errors.append("forced-nearest baseline no longer exposes all incorrect exact claims")
    if controls["reject_everything"]["false_rejection_case_ids"] != expected_reject_all:
        errors.append("reject-everything baseline no longer exposes false rejections")
    return errors

def main() -> int:
    import jsonschema
    data = json.loads(FIXTURE.read_text(encoding="utf-8"))
    schema = json.loads(SCHEMA.read_text(encoding="utf-8"))
    jsonschema.Draft202012Validator.check_schema(schema)
    jsonschema.Draft202012Validator(schema).validate(data)
    errors = check(data)
    if errors:
        fail("; ".join(errors))
    print("PASS: Draft 2020-12 schema and five frozen open-world ITOPS cases")
    print("PASS: F0 exact identity, F1a unsupported parameter, F1b behavioral equivalence, F2 structural misspecification")
    print("PASS: candidate/evaluator separation, branch reachability and componentwise budgets")
    print("PASS: forced-nearest and reject-everything controls expose opposite failure modes")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
