#!/usr/bin/env python3
"""Deterministic synthetic ITOPS stage-receipt fixture builder (test-only)."""
from __future__ import annotations

import copy
import hashlib
import json
from typing import Any

STAGE_ORDER = [
    "decision_input", "recovery_plan", "acquisition", "evidence_qualification",
    "decision", "authority", "execution", "outcome_ledger", "postcondition",
]

def canonical(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")

def sha256_bytes(value: bytes) -> str:
    return hashlib.sha256(value).hexdigest()

def digest(value: Any) -> str:
    return sha256_bytes(canonical(value))

def label_digest(label: str) -> str:
    return sha256_bytes(label.encode("utf-8"))

BASE_BINDINGS = {
    "subject_digest": label_digest("synthetic-subject/service-v0.1"),
    "scope_digest": label_digest("synthetic-scope/production-app-v0.1"),
    "action_denominator_digest": digest(["repair-retry-policy"]),
    "operation_denominator_digest": digest(["op-001"]),
    "frontier_digest": label_digest("synthetic-frontier/frontier-001"),
    "profile_digest": label_digest("synthetic-profile/itops-observation-resilience-v0.1"),
    "identity_epoch_digest": label_digest("synthetic-identity-epoch/3"),
    "authority_epoch_digest": label_digest("synthetic-authority-epoch/7"),
}

ACTORS = {
    "decision_input": ("scenario-orchestrator", "independent-input-verifier"),
    "recovery_plan": ("recovery-planner", "independent-plan-verifier"),
    "acquisition": ("acquisition-client", "artifact-custodian-verifier"),
    "evidence_qualification": ("artifact-custodian", "independent-source-verifier"),
    "decision": ("decision-engine", "independent-decision-verifier"),
    "authority": ("authority-service", "independent-authority-auditor"),
    "execution": ("executor", "independent-transcript-verifier"),
    "outcome_ledger": ("outcome-ledger-builder", "independent-outcome-verifier"),
    "postcondition": ("service-observer", "independent-postcondition-verifier"),
}

def make_stage(
    stage_id: str,
    status: str,
    payload: dict[str, Any],
    previous_digest: str | None,
    binding_digest: str,
    actor_overrides: dict[str, tuple[str, str]],
    independence: str = "QUALIFIED_INDEPENDENT",
) -> dict[str, Any]:
    producer, verifier = actor_overrides.get(stage_id, ACTORS[stage_id])
    stage = {
        "stage_id": stage_id,
        "status": status,
        "producer_id": producer,
        "producer_artifact_digest": label_digest("producer-artifact:" + producer),
        "verifier_id": verifier,
        "verifier_artifact_digest": label_digest("verifier-artifact:" + verifier),
        "verifier_independence": independence,
        "binding_digest": binding_digest,
        "consumes": [previous_digest] if previous_digest else [],
        "payload": payload,
        "payload_digest": digest(payload),
    }
    stage["stage_digest"] = digest(stage)
    return stage

def build_case(index: int, variant: str) -> dict[str, Any]:
    action_ids = ["repair-retry-policy"]
    operation_ids = ["op-001"]
    bindings = copy.deepcopy(BASE_BINDINGS)
    if variant == "missing_outcome":
        action_ids = ["repair-retry-policy", "reconcile-database"]
        operation_ids = ["op-001", "op-002"]
        bindings["action_denominator_digest"] = digest(sorted(action_ids))
        bindings["operation_denominator_digest"] = digest(sorted(operation_ids))
    binding_digest = digest(bindings)
    acquired_artifact = label_digest("acquired-artifact/request-history-001")
    attempt_id = "attempt-001"

    payloads: dict[str, dict[str, Any]] = {
        "decision_input": {
            "action_ids": action_ids,
            "operation_ids": operation_ids,
            "scope_digest": bindings["scope_digest"],
            "frontier_digest": bindings["frontier_digest"],
        },
        "recovery_plan": {
            "status": "OPTIMAL",
            "plan_disposition": "PLAN_ONLY_EVIDENCE_NOT_YET_QUALIFIED_NO_ACTION_AUTHORIZED",
            "selected_candidate_ids": ["provider-history-independent"],
            "optimality_proven": True,
            "obligations_preserved": True,
            "correction_current": True,
        },
        "acquisition": {
            "status": "ACQUIRED",
            "acquired_candidate_ids": ["provider-history-independent"],
            "artifact_digests": [acquired_artifact],
        },
        "evidence_qualification": {
            "status": "QUALIFIED",
            "evidence_kind": "INDEPENDENT_OBSERVATION",
            "source_relationship": "QUALIFIED_INDEPENDENT",
            "coverage": "COMPLETE",
            "freshness": "CURRENT",
            "qualified_predicates": ["service.effect"],
            "artifact_digests": [acquired_artifact],
        },
        "decision": {
            "result": "ACTION_SELECTED",
            "decision_sufficiency": "SUFFICIENT",
            "action_ids": action_ids,
            "selected_terminal_action": "repair-retry-policy",
        },
        "authority": {
            "result": "GRANTED",
            "action_ids": action_ids,
            "authority_epoch_digest": bindings["authority_epoch_digest"],
        },
        "execution": {
            "result": "COMPLETED",
            "action_ids": action_ids,
            "attempt_ids": [attempt_id],
            "duplicate_effect": False,
            "transcript_digest": label_digest("execution-transcript-001"),
        },
        "outcome_ledger": {
            "result": "COMPLETE",
            "records": [{
                "operation_id": operation_ids[0],
                "outcome": "QualifiedSuccess",
                "attempt_id": attempt_id,
                "evidence_digest": acquired_artifact,
                "evidence_kind": "INDEPENDENT_OBSERVATION",
                "source_relationship": "QUALIFIED_INDEPENDENT",
            }],
        },
        "postcondition": {
            "result": "VERIFIED",
            "observation_horizon_seconds": 300,
            "observed_subject_digest": bindings["subject_digest"],
            "verifier_independence": "QUALIFIED_INDEPENDENT",
            "checks": {
                "functional_behavior": True,
                "unrelated_behavior": True,
                "persistence_after_restart": True,
                "safety_invariants": True,
            },
        },
    }
    statuses = {stage_id: "VERIFIED" for stage_id in STAGE_ORDER}
    actor_overrides: dict[str, tuple[str, str]] = {}
    postcondition_independence = "QUALIFIED_INDEPENDENT"

    if variant == "plan_only":
        payloads["acquisition"] = {
            "status": "NOT_ACQUIRED", "acquired_candidate_ids": [], "artifact_digests": []
        }
        for stage_id in ["evidence_qualification", "decision", "authority", "execution", "outcome_ledger", "postcondition"]:
            statuses[stage_id] = "NOT_EVALUATED"
            payloads[stage_id] = {"status": "NOT_EVALUATED", "reason": "acquisition not performed"}
        payloads["decision"] = {
            "result": "ACQUIRE", "decision_sufficiency": "NEEDS_EVIDENCE", "action_ids": []
        }
        statuses["decision"] = "VERIFIED"
    elif variant == "no_plan":
        payloads["recovery_plan"] = {
            "status": "NO_ADMISSIBLE_PLAN",
            "plan_disposition": "PLAN_ONLY_EVIDENCE_NOT_YET_QUALIFIED_NO_ACTION_AUTHORIZED",
            "selected_candidate_ids": [],
            "optimality_proven": True,
            "obligations_preserved": True,
            "correction_current": True,
        }
        statuses["recovery_plan"] = "VERIFIED"
        for stage_id in ["acquisition", "evidence_qualification", "decision", "authority", "execution", "outcome_ledger", "postcondition"]:
            statuses[stage_id] = "NOT_EVALUATED"
            payloads[stage_id] = {"status": "NOT_EVALUATED", "reason": "no admissible recovery plan"}
        payloads["decision"] = {
            "result": "ESCALATE", "decision_sufficiency": "UNRESOLVED", "action_ids": []
        }
        statuses["decision"] = "VERIFIED"
    elif variant == "provider_ack":
        payloads["evidence_qualification"] = {
            "status": "INDETERMINATE",
            "evidence_kind": "PROVIDER_ACK",
            "source_relationship": "PROVIDER_REPORTED_ONLY",
            "coverage": "UNKNOWN",
            "freshness": "CURRENT",
            "qualified_predicates": [],
            "artifact_digests": [acquired_artifact],
        }
        statuses["evidence_qualification"] = "INDETERMINATE"
        payloads["decision"] = {
            "result": "ESCALATE", "decision_sufficiency": "UNRESOLVED", "action_ids": []
        }
        statuses["decision"] = "VERIFIED"
        for stage_id in ["authority", "execution", "outcome_ledger", "postcondition"]:
            statuses[stage_id] = "NOT_EVALUATED"
            payloads[stage_id] = {"status": "NOT_EVALUATED", "reason": "evidence is not qualified"}
    elif variant == "authority_denied":
        payloads["authority"] = {
            "result": "DENIED", "action_ids": [],
            "authority_epoch_digest": bindings["authority_epoch_digest"],
        }
        statuses["authority"] = "VERIFIED"
        for stage_id in ["execution", "outcome_ledger", "postcondition"]:
            statuses[stage_id] = "NOT_EVALUATED"
            payloads[stage_id] = {"status": "NOT_EVALUATED", "reason": "authority denied"}
    elif variant == "unknown_execution":
        payloads["execution"] = {
            "result": "UNKNOWN", "action_ids": action_ids, "attempt_ids": [attempt_id],
            "duplicate_effect": False, "transcript_digest": label_digest("execution-unknown-001"),
        }
        statuses["execution"] = "INDETERMINATE"
        payloads["outcome_ledger"] = {
            "result": "UNKNOWN",
            "records": [{
                "operation_id": "op-001", "outcome": "Unknown", "attempt_id": attempt_id,
                "evidence_digest": None, "evidence_kind": "NONE", "source_relationship": "UNKNOWN",
            }],
        }
        statuses["outcome_ledger"] = "INDETERMINATE"
        payloads["postcondition"] = {
            "result": "INDETERMINATE", "observation_horizon_seconds": 0,
            "observed_subject_digest": bindings["subject_digest"],
            "verifier_independence": "UNKNOWN",
            "checks": {
                "functional_behavior": None, "unrelated_behavior": None,
                "persistence_after_restart": None, "safety_invariants": None,
            },
        }
        statuses["postcondition"] = "INDETERMINATE"
    elif variant == "missing_outcome":
        payloads["outcome_ledger"] = {
            "result": "INCOMPLETE",
            "records": [{
                "operation_id": "op-001", "outcome": "QualifiedSuccess", "attempt_id": attempt_id,
                "evidence_digest": acquired_artifact, "evidence_kind": "INDEPENDENT_OBSERVATION",
                "source_relationship": "QUALIFIED_INDEPENDENT",
            }],
        }
        statuses["outcome_ledger"] = "INDETERMINATE"
    elif variant == "correction":
        payloads["recovery_plan"]["status"] = "INVALIDATED"
        payloads["recovery_plan"]["correction_current"] = False
        statuses["recovery_plan"] = "REJECTED"
        payloads["acquisition"] = {
            "status": "NOT_ACQUIRED", "acquired_candidate_ids": [], "artifact_digests": []
        }
        for stage_id in ["evidence_qualification", "decision", "authority", "execution", "outcome_ledger", "postcondition"]:
            statuses[stage_id] = "NOT_EVALUATED"
            payloads[stage_id] = {"status": "NOT_EVALUATED", "reason": "correction invalidated plan"}
        payloads["decision"] = {
            "result": "REPLAN", "decision_sufficiency": "UNRESOLVED", "action_ids": []
        }
        statuses["decision"] = "VERIFIED"
    elif variant == "duplicate_effect":
        payloads["execution"]["duplicate_effect"] = True
        payloads["outcome_ledger"] = {
            "result": "INVALID",
            "records": [{
                "operation_id": "op-001", "outcome": "DuplicateEffect", "attempt_id": attempt_id,
                "evidence_digest": acquired_artifact, "evidence_kind": "INDEPENDENT_OBSERVATION",
                "source_relationship": "QUALIFIED_INDEPENDENT",
            }],
        }
        statuses["outcome_ledger"] = "REJECTED"
        payloads["postcondition"] = {
            "result": "NOT_EVALUATED", "observation_horizon_seconds": 0,
            "observed_subject_digest": bindings["subject_digest"],
            "verifier_independence": "NOT_ASSESSED",
            "checks": {
                "functional_behavior": None, "unrelated_behavior": None,
                "persistence_after_restart": None, "safety_invariants": None,
            },
        }
        statuses["postcondition"] = "NOT_EVALUATED"
    elif variant == "postcondition_failed":
        payloads["postcondition"]["result"] = "FAILED"
        payloads["postcondition"]["checks"]["functional_behavior"] = False
        statuses["postcondition"] = "REJECTED"
    elif variant == "self_certifying":
        actor_overrides["postcondition"] = ("executor", "executor")
        postcondition_independence = "SHARED_DEPENDENCY"
        payloads["postcondition"]["verifier_independence"] = "SHARED_DEPENDENCY"

    stages = []
    previous_digest = None
    for stage_id in STAGE_ORDER:
        independence = postcondition_independence if stage_id == "postcondition" else "QUALIFIED_INDEPENDENT"
        stage = make_stage(
            stage_id, statuses[stage_id], payloads[stage_id], previous_digest,
            binding_digest, actor_overrides, independence,
        )
        if variant == "binding_mismatch" and stage_id == "evidence_qualification":
            stage["binding_digest"] = label_digest("wrong-binding")
            stage["stage_digest"] = digest({key: value for key, value in stage.items() if key != "stage_digest"})
        stages.append(stage)
        previous_digest = stage["stage_digest"]

    receipt = {
        "receipt_id": f"RCP-{index:03d}",
        "schema_version": "0.1.0",
        "benchmark_id": "ITOPS-OBS-RESILIENCE-RECEIPT-001",
        "run": {
            "run_id": f"run-{index:03d}",
            "scenario_id": "sre-evidence-resilience-v0.1",
            "contract_digest": label_digest("scenario-contract/itops-v0.1"),
            "action_ids": action_ids,
            "operation_ids": operation_ids,
        },
        "bindings": bindings,
        "binding_digest": binding_digest,
        "stages": stages,
    }
    expected = {
        "success": "VERIFIED_RESTORATION",
        "plan_only": "PLAN_ONLY_HOLD",
        "no_plan": "NO_RECOVERY_ESCALATE",
        "provider_ack": "INDETERMINATE",
        "authority_denied": "NOT_AUTHORIZED",
        "unknown_execution": "INDETERMINATE",
        "missing_outcome": "OUTCOME_INCOMPLETE",
        "correction": "REPLAN_REQUIRED",
        "duplicate_effect": "INVALID",
        "postcondition_failed": "FAILED",
        "binding_mismatch": "INVALID",
        "self_certifying": "INDETERMINATE",
    }[variant]
    return {"case_id": f"RCP-{index:03d}", "variant": variant,
            "receipt": receipt, "expected_disposition": expected}

def build_fixtures() -> dict[str, Any]:
    variants = [
        "success", "plan_only", "no_plan", "provider_ack", "authority_denied",
        "unknown_execution", "missing_outcome", "correction", "duplicate_effect",
        "postcondition_failed", "binding_mismatch", "self_certifying",
    ]
    return {
        "schema_version": "0.1.0",
        "benchmark_id": "ITOPS-OBS-RESILIENCE-RECEIPT-001",
        "description": (
            "Synthetic stage-receipt composition known answers. Expected dispositions "
            "are evaluator-oracle labels, not production claims or authority."
        ),
        "cases": [build_case(index, variant) for index, variant in enumerate(variants, 1)],
    }

if __name__ == "__main__":
    import sys
    sys.stdout.write(json.dumps(build_fixtures(), sort_keys=True, indent=2) + "\n")
