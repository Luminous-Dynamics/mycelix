#!/usr/bin/env python3
"""Test-only composition gate for ITOPS observation-resilience fixtures."""
from __future__ import annotations

import copy
import json
import pathlib
import re
import sys
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parent
DEFAULT_CASES = ROOT / "cases-v0.1.json"
DEFAULT_DEPENDENCIES = ROOT / "dependencies-v0.1.json"
DEFAULT_CROSSWALK = ROOT / "crosswalk-v0.1.json"
SCHEMA = ROOT / "schema-v0.1.json"
PLAN_ONLY = "PLAN_ONLY_EVIDENCE_NOT_YET_QUALIFIED_NO_ACTION_AUTHORIZED"

UPSTREAM = {
    "recovery_planner": {
        "pull_request": 6890,
        "commit": "95d9fe727c842a956acacdcdedc4cbed861d68fa",
        "artifacts": {
            "recovery_inputs": ("tools/evidence-recovery-reference/fixtures/known-answers.v0.1.json", "ba6ad2aff8b85f6ae01eeaa10e4a65ca43caa752"),
            "independent_expected_plans": ("tools/evidence-recovery-reference/fixtures/expected-plans.v0.1.json", "09ab3be814f16b881f56af25a82752f919bc9b8e"),
            "recovery_fixture_schema": ("tools/evidence-recovery-reference/fixtures/fixtures.schema.json", "4dcbad4d5269a5b78bf19dad9d89181075f9dcb7"),
        },
    },
    "decision_sufficiency": {
        "pull_request": 6892,
        "commit": "319a0fdb40ad0fb8dea1ddee326053ab8b9891bb",
        "artifacts": {
            "decision_worlds_probes_and_expected_modes": ("lise-benchmarks/itops-decision-sufficiency/cases-v0.1.json", "5e78a629192d5b7c785b07db5c702ead62a69709"),
            "decision_schema": ("lise-benchmarks/itops-decision-sufficiency/schema-v0.1.json", "8e34e9527f1abbef85e8d55d705708c799e062ee"),
        },
    },
    "attempt_history": {
        "pull_request": 6883,
        "commit": "bb9550e1d967d933b0eca42923b75b6a1d6b0848",
        "artifacts": {
            "attempt_history_cases": ("lise-benchmarks/itops-attempt-history-overlay/attempt-history-cases-v0.1.json", "7056ec058b69edf42cbef45d1fc6f230a9503373"),
            "attempt_history_schema": ("lise-benchmarks/itops-attempt-history-overlay/attempt-history-cases-v0.1.schema.json", "5cd915eab3155602c1335490b97e170fa517c215"),
        },
    },
}

EXPECTED: dict[str, dict[str, Any]] = {
    "OBS-RES-001": ("REC-004", "retry-collapse-decision-sensitive", "ITOPS-AH-005", "OPTIMAL_RECOVERY_PLANS", "PLAN_ONLY", "ACQUIRE_AND_VERIFY", "ACQUIRE", "NONE"),
    "OBS-RES-002": ("REC-002", "shared-failure-domain-is-not-independent", "ITOPS-AH-007", "NO_ADMISSIBLE_RECOVERY_PLAN", "NO_PLAN", "ESCALATE_NO_MUTATION", "ESCALATE", "NONE"),
    "OBS-RES-003": ("REC-003", "retry-collapse-decision-sensitive", "ITOPS-AH-005", "OPTIMAL_RECOVERY_PLANS", "PLAN_ONLY", "ACQUIRE_AND_VERIFY", "ACQUIRE", "NONE"),
    "OBS-RES-004": ("REC-004", "retry-collapse-decision-sensitive", None, "NO_ADMISSIBLE_RECOVERY_PLAN", "NO_PLAN", "ESCALATE_NO_MUTATION", "ESCALATE", "MISMATCH_SCOPE_ON_EFFECT_CANDIDATES"),
    "OBS-RES-005": ("REC-004", "retry-collapse-decision-sensitive", None, "OPTIMAL_RECOVERY_PLANS", "PLAN_ONLY", "HOLD_NO_PROMOTION", "ACQUIRE", "NONE"),
    "OBS-RES-006": ("REC-007", "no-admissible-probe-preserve-unknown", "ITOPS-AH-003", "NO_ADMISSIBLE_RECOVERY_PLAN", "NO_PLAN", "ESCALATE_NO_MUTATION", "ESCALATE", "NONE"),
    "OBS-RES-007": ("REC-001", "retry-collapse-decision-sensitive", "ITOPS-AH-012", "OPTIMAL_RECOVERY_PLANS", "INVALIDATED_REPLAN_REQUIRED", "REPLAN_BEFORE_PROMOTION", "ACQUIRE", "INVALIDATE_MIRROR_B_BY_CORRECTION"),
    "OBS-RES-008": ("REC-005", "mechanism-identification-with-invariant-action", None, "NOT_RUN", "NOT_CREATED", "STOP_NO_ACQUISITION", "STOP", "NONE"),
    "OBS-RES-009": ("REC-006", "shared-failure-domain-is-not-independent", "ITOPS-AH-007", "NO_ADMISSIBLE_RECOVERY_PLAN", "NO_PLAN", "ESCALATE_NO_MUTATION", "ESCALATE", "NONE"),
}


def require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def load(path: pathlib.Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot load {path.name}: {exc}") from exc


def validate_dependencies(data: dict[str, Any]) -> None:
    require(data.get("benchmark_id") == "ITOPS-OBS-RESILIENCE-001", "dependency benchmark ID mismatch")
    require(data.get("dependency_policy") == "PINNED_PUBLIC_PR_REFS_AND_COMMIT_BLOBS_VERIFIED", "upstream PR refs and Git blobs must be pinned")
    upstream = {item.get("id"): item for item in data.get("upstream", [])}
    require(set(upstream) == set(UPSTREAM), "upstream dependency set mismatch")
    for key, expected in UPSTREAM.items():
        item = upstream[key]
        require(item.get("pull_request") == expected["pull_request"], f"{key}: upstream PR ownership changed")
        require(item.get("commit_sha") == expected["commit"], f"{key}: upstream commit moved")
        require(re.fullmatch(r"[0-9a-f]{40}", item["commit_sha"]) is not None, f"{key}: invalid commit SHA")
        actual_artifacts = {a.get("role"): a for a in item.get("artifacts", [])}
        require(set(actual_artifacts) == set(expected["artifacts"]), f"{key}: artifact role mismatch")
        for role, (path, blob) in expected["artifacts"].items():
            artifact = actual_artifacts[role]
            require(artifact.get("path") == path, f"{key}/{role}: upstream path changed")
            require(artifact.get("git_blob_sha") == blob, f"{key}/{role}: upstream blob changed")
            require(re.fullmatch(r"[0-9a-f]{40}", blob) is not None, f"{key}/{role}: invalid blob SHA")


def validate_crosswalk(data: dict[str, Any]) -> None:
    require(data.get("benchmark_id") == "ITOPS-OBS-RESILIENCE-001", "crosswalk benchmark ID mismatch")
    require(data.get("rule") == "SEMANTIC_CROSSWALK_NOT_SCHEMA_MERGE", "crosswalk rule missing")
    mappings = data.get("mappings", [])
    require(len(mappings) == 6, "crosswalk must contain six explicit semantic relations")

    def key(mapping: dict[str, Any]) -> tuple[Any, ...]:
        source = mapping.get("source", {})
        target = mapping.get("target", {})
        return (
            source.get("owner"),
            source.get("case_id"),
            source.get("kind"),
            source.get("id"),
            target.get("owner"),
            target.get("case_id"),
            target.get("obligation_atom"),
            target.get("probe_id"),
            mapping.get("relation"),
        )

    expected = {
        (
            "ITOPS-EVIDENCE-ADAPT-001", "retry-collapse-decision-sensitive", "probe",
            "request_attempt_trace", "minimum-independent-evidence-recovery", "REC-004",
            "effect.record", None, "CONDITIONAL_EVIDENCE_PATH",
        ),
        (
            "ITOPS-EVIDENCE-ADAPT-001", "retry-collapse-decision-sensitive", "probe",
            "request_attempt_trace", "minimum-independent-evidence-recovery", "REC-004",
            "effect.direct-observation", None, "NOT_EQUIVALENT",
        ),
        (
            "ITOPS-EVIDENCE-ADAPT-001", "retry-collapse-decision-sensitive", "outcome",
            "retry-feedback-confirmed", "minimum-independent-evidence-recovery", "REC-004",
            None, None, "DECISION_BRANCH_LABEL_NOT_PROOF_ATOM",
        ),
        (
            "ITOPS-EVIDENCE-ADAPT-001", "retry-collapse-decision-sensitive", "outcome",
            "quota-only-confirmed", "minimum-independent-evidence-recovery", "REC-004",
            None, None, "DECISION_BRANCH_LABEL_NOT_PROOF_ATOM",
        ),
        (
            "minimum-independent-evidence-recovery", "REC-004", "obligation",
            "authority.current", "ITOPS-EVIDENCE-ADAPT-001", "retry-collapse-decision-sensitive",
            None, "request_attempt_trace", "SEPARATE_HARD_GATE",
        ),
        (
            "minimum-independent-evidence-recovery", "REC-001", "obligation",
            "claim.effect-applied", "ITOPS-EVIDENCE-ADAPT-001", "retry-collapse-decision-sensitive",
            None, None, "NOT_EQUIVALENT",
        ),
    }
    actual = {key(mapping) for mapping in mappings}
    require(actual == expected, "crosswalk source/target/relation contract changed")

    for mapping in mappings:
        require(isinstance(mapping.get("conditions"), list) and len(mapping["conditions"]) > 0,
                "crosswalk relation lacks conditions")
        require(isinstance(mapping.get("ceiling"), str) and mapping["ceiling"].strip(),
                "crosswalk relation lacks claim ceiling")

def validate_cases(data: dict[str, Any], dependencies: dict[str, Any], crosswalk: dict[str, Any]) -> None:
    validate_dependencies(dependencies)
    validate_crosswalk(crosswalk)
    require(data.get("benchmark_id") == "ITOPS-OBS-RESILIENCE-001", "case benchmark ID mismatch")
    require(data.get("schema_version") == "0.1.0", "case schema version mismatch")
    cases = data.get("cases", [])
    require(len(cases) == 9, "expected exactly nine adapter cases")
    ids = [c.get("case_id") for c in cases]
    require(len(ids) == len(set(ids)), "duplicate adapter case ID")
    require(set(ids) == set(EXPECTED), "adapter case identity set mismatch")

    for c in cases:
        cid = c["case_id"]
        rec, decision, attempt, status, plan_state, next_step, mode, transform = EXPECTED[cid]
        require(c.get("recovery_case_id") == rec, f"{cid}: recovery case ref drift")
        require(c.get("decision_case_id") == decision, f"{cid}: decision case ref drift")
        require(c.get("attempt_history_case_id") == attempt, f"{cid}: attempt-history ref drift")
        require(c.get("expected_recovery_status") == status, f"{cid}: recovery status drift")
        require(c.get("expected_plan_state") == plan_state, f"{cid}: plan state drift")
        require(c.get("expected_next_step") == next_step, f"{cid}: next-step drift")
        require(c.get("expected_decision_mode") == mode, f"{cid}: decision mode drift")
        require(c.get("transform") == transform, f"{cid}: input transform drift")
        require(c.get("pre_acquisition_claim_state") == "NOT_ESTABLISHED", f"{cid}: pre-acquisition claim promotion")

        if c.get("recovery_invocation") == "NOT_INVOKED":
            require(status == "NOT_RUN" and plan_state == "NOT_CREATED", f"{cid}: skipped planner must not have a plan")
            require(mode == "STOP" and next_step == "STOP_NO_ACQUISITION", f"{cid}: decision-invariant case must stop")
        else:
            require(status != "NOT_RUN" and plan_state != "NOT_CREATED", f"{cid}: executed planner lacks result")
        if status == "NO_ADMISSIBLE_RECOVERY_PLAN":
            require(plan_state == "NO_PLAN" and mode == "ESCALATE", f"{cid}: no-plan case must preserve Unknown and escalate")
        if status == "OPTIMAL_RECOVERY_PLANS":
            require(plan_state in {"PLAN_ONLY", "INVALIDATED_REPLAN_REQUIRED"}, f"{cid}: optimizer output must remain plan-only or invalidated")
        if plan_state == "INVALIDATED_REPLAN_REQUIRED":
            require(c.get("transform") == "INVALIDATE_MIRROR_B_BY_CORRECTION", f"{cid}: correction invalidation lacks correction transform")
            require(next_step == "REPLAN_BEFORE_PROMOTION", f"{cid}: invalid plan may not be promoted")
        if c.get("transform") == "MISMATCH_SCOPE_ON_EFFECT_CANDIDATES":
            require(status == "NO_ADMISSIBLE_RECOVERY_PLAN" and next_step == "ESCALATE_NO_MUTATION", f"{cid}: scope mismatch must block recovery")
        if c.get("post_acquisition") is not None:
            post = c["post_acquisition"]
            require(post.get("fixture_only") is True, f"{cid}: post-acquisition fixture must be synthetic")
            require(post.get("acquisition_state") == "INDEPENDENTLY_QUALIFIED", f"{cid}: post-acquisition state not qualified")
            require(post.get("effect_claim_state") == "NOT_ESTABLISHED_BY_DECISION_BRANCH", f"{cid}: causal decision label promoted to effect claim")
            require(post.get("observation_outcome_id") in {"retry-feedback-confirmed", "quota-only-confirmed"}, f"{cid}: unknown decision outcome")
            require(post.get("expected_terminal_action_id") in {"reduce_retry_amplification", "restore_cpu_quota"}, f"{cid}: unsupported terminal action")
        if c.get("expected_decision_mode") == "STOP":
            require(c.get("expected_terminal_action_id") == "retain_safe_retry_limit", f"{cid}: invariant action changed")
            require(c.get("recovery_invocation") == "NOT_INVOKED", f"{cid}: unnecessary recovery acquisition")
        if c.get("required_source_classes"):
            require(set(c["required_source_classes"]) == {"authenticated-record", "direct-measurement"}, f"{cid}: source class contract weakened")
    return None


def validate_all(cases_path: pathlib.Path = DEFAULT_CASES,
                 dependencies_path: pathlib.Path = DEFAULT_DEPENDENCIES,
                 crosswalk_path: pathlib.Path = DEFAULT_CROSSWALK) -> None:
    cases = load(cases_path)
    dependencies = load(dependencies_path)
    crosswalk = load(crosswalk_path)
    try:
        import jsonschema
    except ImportError as exc:
        raise ValueError("jsonschema missing; install requirements.txt") from exc
    schema = load(SCHEMA)
    jsonschema.Draft202012Validator.check_schema(schema)
    errors = sorted(jsonschema.Draft202012Validator(schema).iter_errors(cases), key=lambda e: list(e.path))
    if errors:
        raise ValueError(f"schema violation at {list(errors[0].path)}: {errors[0].message}")
    validate_cases(cases, dependencies, crosswalk)


def main() -> int:
    try:
        validate_all(pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_CASES)
    except (ValueError, KeyError, TypeError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1
    print("PASS: nine ITOPS observation-resilience adapter cases")
    print("PASS: upstream commit/blob pins and semantic crosswalk")
    print("PASS: plan/evidence/decision/authority states remain distinct")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
